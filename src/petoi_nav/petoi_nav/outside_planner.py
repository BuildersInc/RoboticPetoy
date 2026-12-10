"""Plans a route that keeps the robot body off the field and reaches the goal with the gripper.

The robot turns on the spot around its body (the ArUco marker centre) and walks straight. The gripper sits
`reference_offset` in front of the body. Around the body there is a zone of `body_radius` that must never touch
the field. The route is planned for the body:
  1. if the body (zone + margin) or the gripper is on/near the field: walk straight out, preferably backwards
  2. walk the body around the field outside its zone + margin (shortest way around the rectangle)
  3. stop at a staging point on the approach line
  4. walk straight in until the gripper is at the goal; the body zone ends outside the field

Approach directions whose final body position would touch the field are not used.
The waypoints handed to the motion controller are gripper positions (it steers the gripper and turns around
the body), so every body waypoint is converted: body at B after walking in direction u = gripper at B + offset * u.
"""
import heapq
import math
from dataclasses import dataclass

from petoi_nav.grid import crosses_any, point_segment_distance, segment_distance_between

_D = math.sqrt(0.5)
# final walking direction into the field (unit vectors) and a name for the log
APPROACHES = {'left': (1.0, 0.0), 'right': (-1.0, 0.0), 'bottom': (0.0, 1.0), 'top': (0.0, -1.0),
              'bottom left': (_D, _D), 'bottom right': (-_D, _D), 'top left': (_D, -_D), 'top right': (-_D, -_D)}


@dataclass
class Waypoint:
    x: float
    y: float
    backward: bool = False

    @property
    def xy(self):
        return (self.x, self.y)


@dataclass
class OutsideSettings:
    reference_offset: float = 0.15   # body (marker centre, turning point) -> gripper
    body_radius: float = 0.04        # zone around the marker centre that must never touch the field
    body_margin: float = 0.03        # extra distance of that zone while walking around the field
    approach_distance: float = 0.10  # the body walks this far straight in for the final approach
    exit_extra: float = 0.02         # walk this much further when leaving the field area
    inside_weight: float = 3.0       # cost of 1 m of gripper on the field compared to 1 m around it
    wall_clearance: float = 0.02     # distance to lines that must not be crossed
    obstacle_clearance: float = 0.04  # distance of the final gripper move to obstacle points


class Rect:
    def __init__(self, x0, y0, x1, y1):
        self.x0, self.y0, self.x1, self.y1 = x0, y0, x1, y1

    def grown(self, d):
        return Rect(self.x0 - d, self.y0 - d, self.x1 + d, self.y1 + d)

    def inside(self, p, eps=1e-9):
        return self.x0 + eps < p[0] < self.x1 - eps and self.y0 + eps < p[1] < self.y1 - eps

    def distance(self, p):
        """Distance of a point to the (filled) rectangle, 0 inside."""
        dx = max(self.x0 - p[0], 0.0, p[0] - self.x1)
        dy = max(self.y0 - p[1], 0.0, p[1] - self.y1)
        return math.hypot(dx, dy)

    def segment_distance(self, a, b):
        if self.passes_through(a, b) or self.inside(a) or self.inside(b):
            return 0.0
        edges = [((self.x0, self.y0), (self.x1, self.y0)), ((self.x1, self.y0), (self.x1, self.y1)),
                 ((self.x1, self.y1), (self.x0, self.y1)), ((self.x0, self.y1), (self.x0, self.y0))]
        return min(segment_distance_between(a, b, p, q) for p, q in edges)

    def corners(self, grow):
        return [(self.x0 - grow, self.y0 - grow), (self.x1 + grow, self.y0 - grow),
                (self.x1 + grow, self.y1 + grow), (self.x0 - grow, self.y1 + grow)]

    def passes_through(self, a, b, eps=1e-6):
        """True if the segment a-b runs through the open interior (Liang-Barsky clipping)."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        t0, t1 = 0.0, 1.0
        for p, q in ((-dx, a[0] - (self.x0 + eps)), (dx, (self.x1 - eps) - a[0]),
                     (-dy, a[1] - (self.y0 + eps)), (dy, (self.y1 - eps) - a[1])):
            if abs(p) < 1e-15:
                if q < 0:
                    return False
                continue
            t = q / p
            if p < 0:
                t0 = max(t0, t)
            else:
                t1 = min(t1, t)
            if t0 > t1:
                return False
        return (t1 - t0) * math.hypot(dx, dy) > eps

    def exit_distance(self, p, direction):
        """Distance along direction from a point p to where it leaves the rectangle (0 if already outside)."""
        if not self.inside(p):
            return 0.0
        distances = []
        for value, d, low, high in ((p[0], direction[0], self.x0, self.x1), (p[1], direction[1], self.y0, self.y1)):
            if d > 1e-12:
                distances.append((high - value) / d)
            elif d < -1e-12:
                distances.append((low - value) / d)
        return min(distances) if distances else math.inf


def _shortest_around(start, end, rect, corner_grow, walls):
    """Shortest polyline start -> end that does not enter rect (visibility graph over its grown corners)."""
    nodes = [start, end] + rect.corners(corner_grow)

    def free(a, b):
        return not rect.passes_through(a, b) and not crosses_any(a, b, walls)

    dist, parent, queue = {0: 0.0}, {0: None}, [(0.0, 0)]
    while queue:
        d, i = heapq.heappop(queue)
        if d > dist.get(i, math.inf):
            continue
        if i == 1:
            path = []
            while i is not None:
                path.append(nodes[i])
                i = parent[i]
            return path[::-1], d
        for j in range(len(nodes)):
            if j != i and free(nodes[i], nodes[j]):
                nd = d + math.dist(nodes[i], nodes[j])
                if nd < dist.get(j, math.inf):
                    dist[j], parent[j] = nd, i
                    heapq.heappush(queue, (nd, j))
    return None, math.inf


def _ahead(point, direction, distance):
    return (point[0] + distance * direction[0], point[1] + distance * direction[1])


def _unit(a, b):
    d = math.dist(a, b)
    return ((b[0] - a[0]) / d, (b[1] - a[1]) / d) if d > 1e-9 else None


def plan_outside(start, heading, goal, width, height, walls=(), obstacles=(), settings=OutsideSettings()):
    """start/goal: gripper positions (m); heading: robot heading (rad); obstacles: points (m) on the field.

    Returns (list of Waypoint as gripper targets, message); the list is None when no route exists.
    """
    s = settings
    walls = list(walls)
    field = Rect(0.0, 0.0, width, height)
    zone = s.body_radius                          # body zone must keep this distance to the field
    walk_area = field.grown(zone + s.body_margin)  # body stays outside of this while walking around
    if any(math.dist(goal, o) < s.obstacle_clearance for o in obstacles):
        return None, 'goal is next to an obstacle'
    if any(point_segment_distance(goal, w1, w2) < s.wall_clearance for w1, w2 in walls):
        return None, 'goal lies on a line that must not be crossed'

    h = (math.cos(heading), math.sin(heading))
    body = _ahead(start, h, -s.reference_offset)
    gripper = tuple(start)
    route = []

    # 1. leave the field area first: body outside the walk area and gripper off the field
    gripper_area = field.grown(s.exit_extra)
    if walk_area.inside(body) or gripper_area.inside(gripper):
        options = []
        for backward in (True, False):
            u = (-h[0], -h[1]) if backward else h
            distance = max(walk_area.exit_distance(body, u), gripper_area.exit_distance(gripper, u)) + s.exit_extra
            new_body = _ahead(body, u, distance)
            # walking forwards out would mostly drag the body over the field: only if the zone stays free
            if field.segment_distance(body, new_body) < zone - 1e-9 and not backward:
                continue
            new_gripper = _ahead(new_body, h, s.reference_offset)
            if crosses_any(gripper, new_gripper, walls) or crosses_any(body, new_body, walls):
                continue
            options.append((distance * (1.0 if backward else 1.2), backward, new_body, new_gripper))
        if not options:
            return None, 'cannot leave the field area without crossing a line'
        _, backward, body, gripper = min(options, key=lambda o: o[0])
        route.append(Waypoint(*gripper, backward))

    # 2.-4. best approach: final body zone off the field, little gripper way on the field, short walk
    best = None
    for name, d in APPROACHES.items():
        body_final = _ahead(goal, d, -s.reference_offset)
        body_stage = _ahead(body_final, d, -s.approach_distance)
        if field.segment_distance(body_stage, body_final) < zone:
            continue  # the body zone would touch the field
        if walk_area.inside(body_stage):
            continue
        gripper_stage = _ahead(body_stage, d, s.reference_offset)
        if any(segment_distance_between(gripper_stage, goal, w1, w2) < s.wall_clearance for w1, w2 in walls):
            continue
        if crosses_any(body_stage, body_final, walls):
            continue
        if any(point_segment_distance(o, gripper_stage, goal) < s.obstacle_clearance for o in obstacles):
            continue
        around, around_length = _shortest_around(body, body_stage, walk_area, 0.005, walls)
        if around is None:
            continue
        cost = around_length + s.approach_distance + s.inside_weight * _inside_length(field, gripper_stage, goal)
        if best is None or cost < best[0]:
            best = (cost, name, around)
    if best is None:
        return None, 'no approach keeps the body zone off the field'
    _, name, around = best
    # body polyline -> gripper targets: after walking a leg in direction u the gripper is offset ahead
    for a, b in zip(around, around[1:]):
        u = _unit(a, b)
        if u is not None:
            route.append(Waypoint(*_ahead(b, u, s.reference_offset)))
    route.append(Waypoint(*goal))
    return route, f'approach from {name}'


def _inside_length(rect, a, b, steps=50):
    """Length of the segment a-b that lies on the rectangle (sampled, good enough for a cost)."""
    inside = sum(1 for i in range(steps) if rect.distance(_ahead(a, _unit(a, b) or (0, 0),
                                                              math.dist(a, b) * (i + 0.5) / steps)) == 0.0)
    return math.dist(a, b) * inside / steps
