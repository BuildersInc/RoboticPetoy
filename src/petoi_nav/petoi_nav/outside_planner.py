"""Plans a route that keeps the robot off the field and reaches the goal from the nearest field edge.

The robot position is its gripper, which sits in front of the body. The route is:
  1. if the gripper is on (or close to) the field: leave it straight, backwards or forwards, whichever is shorter
  2. walk around the field outside a safety margin (shortest way around the rectangle, not crossing lines)
  3. stop at a staging point in front of the field edge closest to the goal
  4. walk straight in until the gripper reaches the goal; the body stays as far outside as possible
"""
import heapq
import math
from dataclasses import dataclass

from petoi_nav.grid import crosses_any, point_segment_distance, segment_distance_between

# approach directions: unit vector of the final straight move (from outside into the field)
APPROACHES = {'left edge': (1.0, 0.0), 'right edge': (-1.0, 0.0), 'bottom edge': (0.0, 1.0), 'top edge': (0.0, -1.0)}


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
    margin: float = 0.05            # the gripper stays this far outside the field while walking around it
    approach_distance: float = 0.10  # staging point distance in front of the field edge (> margin)
    exit_extra: float = 0.03        # how far beyond the margin the robot walks when leaving the field
    inside_weight: float = 3.0      # cost of 1 m walked on the field compared to 1 m around it
    wall_clearance: float = 0.02    # distance to lines that must not be crossed
    obstacle_clearance: float = 0.04  # distance of the final straight move to obstacle points


class Rect:
    def __init__(self, x0, y0, x1, y1):
        self.x0, self.y0, self.x1, self.y1 = x0, y0, x1, y1

    def inside(self, p, eps=1e-9):
        return self.x0 + eps < p[0] < self.x1 - eps and self.y0 + eps < p[1] < self.y1 - eps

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
        """Distance along direction from an inside point p to the border."""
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


def plan_outside(start, heading, goal, width, height, walls=(), obstacles=(), settings=OutsideSettings()):
    """start/goal: gripper positions (m); heading: robot heading (rad); obstacles: points (m) on the field.

    Returns (list of Waypoint, message); the list is None when no route exists.
    """
    s = settings
    walls = list(walls)
    field = Rect(0.0, 0.0, width, height)
    keep_out = Rect(-s.margin, -s.margin, width + s.margin, height + s.margin)
    if any(math.dist(goal, o) < s.obstacle_clearance for o in obstacles):
        return None, 'goal is next to an obstacle'
    if any(point_segment_distance(goal, w1, w2) < s.wall_clearance for w1, w2 in walls):
        return None, 'goal lies on a line that must not be crossed'

    # 1. leave the field first if the gripper is on it (or inside the margin)
    route, position = [], tuple(start)
    if keep_out.inside(position):
        options = []
        for backward in (True, False):
            direction = (math.cos(heading), math.sin(heading))
            if backward:
                direction = (-direction[0], -direction[1])
            distance = keep_out.exit_distance(position, direction) + s.exit_extra
            exit_point = (position[0] + distance * direction[0], position[1] + distance * direction[1])
            if not crosses_any(position, exit_point, walls):
                # prefer backwards: the body is behind the gripper, so it is usually the short way out
                options.append((distance * (1.0 if backward else 1.2), Waypoint(*exit_point, backward)))
        if not options:
            return None, 'cannot leave the field without crossing a line'
        exit_waypoint = min(options, key=lambda o: o[0])[1]
        route.append(exit_waypoint)
        position = exit_waypoint.xy

    # 2.-4. best edge to come in from: least distance on the field, then shortest walk around
    best = None
    for name, d in APPROACHES.items():
        # where the straight approach line through the goal crosses the field edge
        entry_distance = max(0.0, {'left edge': goal[0], 'right edge': width - goal[0],
                                   'bottom edge': goal[1], 'top edge': height - goal[1]}[name])
        entry = (goal[0] - entry_distance * d[0], goal[1] - entry_distance * d[1])
        staging = (entry[0] - s.approach_distance * d[0], entry[1] - s.approach_distance * d[1])
        if any(segment_distance_between(staging, goal, w1, w2) < s.wall_clearance for w1, w2 in walls):
            continue
        if any(point_segment_distance(o, staging, goal) < s.obstacle_clearance for o in obstacles):
            continue
        around, around_length = _shortest_around(position, staging, keep_out, s.margin * 0.1 + 0.005, walls)
        if around is None:
            continue
        cost = around_length + math.dist(staging, goal) + s.inside_weight * entry_distance
        if best is None or cost < best[0]:
            best = (cost, name, around[1:], goal)
    if best is None:
        return None, 'no free approach from outside the field'
    _, name, around, goal = best
    route += [Waypoint(*p) for p in around] + [Waypoint(*goal)]
    return route, f'approach from the {name}'
