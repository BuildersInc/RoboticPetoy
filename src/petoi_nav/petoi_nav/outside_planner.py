import heapq
import math
from dataclasses import dataclass

import numpy as np

from petoi_nav.grid import crosses_any, point_segment_distance, segment_distance_between

_D = math.sqrt(0.5)
# final walking direction into the field (unit vectors) and a name for the log
APPROACHES = {'left': (1.0, 0.0), 'right': (-1.0, 0.0), 'bottom': (0.0, 1.0), 'top': (0.0, -1.0),
              'bottom left': (_D, _D), 'bottom right': (-_D, _D), 'top left': (_D, -_D), 'top right': (-_D, -_D)}
STRAIGHT = ('left', 'right', 'bottom', 'top')  # at a right angle to the field edges / grid lines


def approaches(settings):
    return {k: v for k, v in APPROACHES.items() if settings.diagonal_approaches or k in STRAIGHT}


@dataclass
class Waypoint:
    x: float
    y: float
    backward: bool = False
    allow_field: bool = False  # the body zone may touch the field on the way here

    @property
    def xy(self):
        return (self.x, self.y)


@dataclass
class OutsideSettings:
    reference_offset: float = 0.15   # body (marker centre, turning point) -> gripper
    body_radius: float = 0.04        # zone around the marker centre that must never touch the field
    body_margin: float = 0.03        # extra distance of that zone while walking around the field
    approach_distance: float = 0.05  # the gripper walks this far straight onto the goal at the end
    align_distance: float = 0.05     # before that the body walks this far on the approach line (arrives aligned)
    line_tolerance: float = 0.015    # body this close to the approach line (and behind the start of the final
                                     # straight): only the final straight is left, no detour
    diagonal_approaches: bool = False  # False: only at right angles to the field edges (left/right/bottom/top)
    approach_from_outside: bool = True  # the final straight starts with the gripper outside the field
    entry_margin: float = 0.01       # ... this far outside
    direct_first: bool = True        # turn to the goal and walk straight onto it whenever the body zone stays off
                                     # the field that way (front to the goal the whole time); else walk around
    exit_extra: float = 0.02         # walk this much further when leaving the field area
    inside_weight: float = 3.0       # cost of 1 m of gripper on the field compared to 1 m around it
    wall_clearance: float = 0.02     # distance to lines that must not be crossed
    obstacle_clearance: float = 0.04  # distance of the final gripper move to obstacle points
    field_weight: float = 50.0       # fallback: cost of 1 m with the body zone on the field vs 1 m outside
    resolution: float = 0.01         # fallback: cell size of the cost grid (m)
    region: float = 0.6              # fallback: the cost grid reaches this far around the field and the robot
    min_leg: float = 0.03            # fallback: shorter straight legs are merged (every leg costs a turn)
    # orientation: every leg is walked forwards or backwards so that the front (gripper) points to the goal
    facing_weight: float = 3.0       # cost per m of walking with the back to the goal (1 = as much as 1 m extra)
    backward_factor: float = 1.3     # walking backwards costs this much more per m than forwards
    turn_cost: float = 0.05          # cost (m) per rad of turning on the spot, from the current heading on
    min_split: float = 0.05          # a leg passing the goal is split (turn around there) if both parts are longer
    edge_tolerance: float = 0.02     # a body this far inside the walk area is treated as standing on its edge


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


def _reaches_over(body_polyline, walls, offset, signs=None):
    if not walls:
        return False
    for k, (a, b) in enumerate(zip(body_polyline, body_polyline[1:])):
        u = _unit(a, b)
        if u is None:
            continue
        if signs is not None and k < len(signs) and signs[k] < 0:
            u = (-u[0], -u[1])
        ga, gb = _ahead(a, u, offset), _ahead(b, u, offset)
        if crosses_any(ga, gb, walls) or crosses_any(a, ga, walls) or crosses_any(b, gb, walls):
            return True
    return False


def _angle_between(a, b):
    return abs(math.atan2(a[0] * b[1] - a[1] * b[0], a[0] * b[0] + a[1] * b[1]))


def _facing_penalty(a, u, length, front, goal, weight, samples=5):
    penalty = 0.0
    for i in range(samples):
        g = _unit(_ahead(a, u, length * (i + 0.5) / samples), goal)
        if g is None:
            continue
        dot = front[0] * g[0] + front[1] * g[1]
        if dot < 0:
            penalty += weight * (1.0 - dot) * length / samples
    return penalty


def split_at_goal(body_polyline, goal, min_part):
    result = [body_polyline[0]]
    for a, b in zip(body_polyline, body_polyline[1:]):
        u = _unit(a, b)
        if u is not None:
            t = (goal[0] - a[0]) * u[0] + (goal[1] - a[1]) * u[1]
            if min_part <= t <= math.dist(a, b) - min_part:
                result.append(_ahead(a, u, t))
        result.append(b)
    return result


def orient_legs(body_polyline, heading, goal, settings, final_direction=None):
    """Walk every leg forwards or backwards, whichever keeps the front (gripper) pointing to the goal and needs
    little turning, starting from the robot's current heading (unit vector).

    Returns (signs per leg: +1 forwards / -1 backwards, extra cost in m). Dynamic programming over the legs.
    """
    s = settings
    legs = [(a, b, _unit(a, b), math.dist(a, b)) for a, b in zip(body_polyline, body_polyline[1:])]
    legs = [leg for leg in legs if leg[2] is not None]
    if not legs:
        return [], 0.0
    # state: sign of the previous leg -> (cost, signs so far, front direction after that leg)
    states = {0: (0.0, [], heading)}
    for a, b, u, length in legs:
        new_states = {}
        for sign in (1, -1):
            front = (sign * u[0], sign * u[1])
            facing = _facing_penalty(a, u, length, front, goal, s.facing_weight)
            walk = length * (s.backward_factor - 1.0 if sign < 0 else 0.0)
            for cost, signs, previous in states.values():
                total = cost + facing + walk + s.turn_cost * _angle_between(previous, front)
                if sign not in new_states or total < new_states[sign][0]:
                    new_states[sign] = (total, signs + [sign], front)
        states = new_states
    if final_direction is not None:
        states = {k: (c + s.turn_cost * _angle_between(f, final_direction), sg, f) for k, (c, sg, f) in states.items()}
    cost, signs, _ = min(states.values(), key=lambda v: v[0])
    # the legs without direction (zero length) were dropped: give them forwards
    result, k = [], 0
    for a, b in zip(body_polyline, body_polyline[1:]):
        if _unit(a, b) is None:
            result.append(1)
        else:
            result.append(signs[k])
            k += 1
    return result, cost


def _oriented_route(body_polyline, signs, offset, allow_field=False):
    """Gripper targets for walking the body along the polyline; a backward leg ends with the gripper behind."""
    route = []
    for (a, b), sign in zip(zip(body_polyline, body_polyline[1:]), signs):
        u = _unit(a, b)
        if u is not None:
            route.append(Waypoint(*_ahead(b, u, sign * offset), backward=sign < 0, allow_field=allow_field))
    return route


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

    # direct: turn to the goal and walk straight onto it, if the body zone stays off the field on that line
    if s.direct_first:
        direct, message = plan_direct(start, heading, goal, walls, obstacles, s)
        u = _unit(body, goal)
        if direct and u is not None and \
                field.segment_distance(body, _ahead(goal, u, -s.reference_offset)) >= zone - 1e-9:
            return direct, message

    # already on an approach line, behind the start of the final straight (the gripper may already be over the
    # field there): turn to the goal and walk straight onto it, no detour
    on_line = _on_approach_line(body, goal, field, walk_area, zone, walls, obstacles, s)
    if on_line:
        return [Waypoint(*goal)], f'on the approach line from {on_line}: straight to the goal'

    # measurement noise: a body just inside the walk area (e.g. after turning on a waypoint) counts as on its edge
    if walk_area.inside(body) and not walk_area.grown(-s.edge_tolerance).inside(body):
        x = min(max(body[0], walk_area.x0), walk_area.x1)
        y = min(max(body[1], walk_area.y0), walk_area.y1)
        edges = [(body[0] - walk_area.x0, (walk_area.x0 - 0.006, y)), (walk_area.x1 - body[0], (walk_area.x1 + 0.006, y)),
                 (body[1] - walk_area.y0, (x, walk_area.y0 - 0.006)), (walk_area.y1 - body[1], (x, walk_area.y1 + 0.006))]
        body = min(edges)[1]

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
            return plan_least_field(start, heading, goal, width, height, walls, obstacles, settings)
        _, backward, body, gripper = min(options, key=lambda o: o[0])
        route.append(Waypoint(*gripper, backward))

    # 2.-4. best approach: final body zone off the field, little gripper way on the field, short walk
    best = None
    for name, d in approaches(settings).items():
        # the gripper walks straight in from outside the field if possible (whole field part at a right angle),
        # otherwise only the last approach_distance
        straights = _straights(goal, d, field, s)
        for straight in straights:
            body_final = _ahead(goal, d, -s.reference_offset)
            body_stage = _ahead(body_final, d, -straight)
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
            # the body walks the last align_distance before the stage point on the approach line, so it arrives there
            # facing the goal at a right angle (not swinging in from the side)
            body_align = _ahead(body_stage, d, -s.align_distance)
            if walk_area.inside(body_align) or crosses_any(body_align, body_stage, walls):
                continue
            around, around_length = _shortest_around(body, body_align, walk_area, 0.005, walls)
            if around is None:
                continue
            # front to the goal: legs walking away from it are walked backwards; turning costs from the current pose
            if s.facing_weight > 0:
                around = split_at_goal(around, goal, s.min_split)
            signs, orient_cost = orient_legs(around, h, goal, s, final_direction=d)
            p = around[-2] if len(around) > 1 else None
            side = abs((body_stage[0] - p[0]) * d[1] - (body_stage[1] - p[1]) * d[0]) if p else math.inf
            if side < 1e-4 and signs[-1] > 0:
                around[-1] = body_stage  # the last leg already runs along the approach line: walk it on
            else:
                around, signs = around + [body_stage], signs + [1]
            around_length += s.align_distance
            if _reaches_over(around + [body_final], walls, s.reference_offset, signs + [1]):
                # walk the legs whose gripper would reach over a line the other way round (not the final straight)
                fixed = [-sign if k < len(signs) - 1 and
                         _reaches_over(around[k:k + 2], walls, s.reference_offset, [sign]) else sign
                         for k, sign in enumerate(signs)]
                if not _reaches_over(around + [body_final], walls, s.reference_offset, fixed + [1]):
                    signs = fixed
                else:
                    signs = [1] * (len(around) - 1)
                    if _reaches_over(around + [body_final], walls, s.reference_offset):
                        continue
                orient_cost = orient_legs_fixed(around, h, goal, s, d, signs)
            # a shorter straight than from outside: the gripper swings in over the field (counted twice)
            cost = around_length + straight + s.inside_weight * _inside_length(field, gripper_stage, goal) \
                + orient_cost + 2.0 * s.inside_weight * (straights[0] - straight)
            if best is None or cost < best[0]:
                best = (cost, name, around, signs, straight)
            break  # the longer straight worked: the shorter one is not needed
    if best is None:
        # no way keeps the body zone off the field: take the one with the least walking on it
        return plan_least_field(start, heading, goal, width, height, walls, obstacles, settings)
    _, name, around, signs, straight = best
    # body polyline -> gripper targets: after a forward leg the gripper is ahead, after a backward one behind
    route += _oriented_route(around, signs, s.reference_offset)
    route.append(Waypoint(*goal))
    backward = sum(1 for sign, (a, b) in zip(signs, zip(around, around[1:])) if sign < 0 and _unit(a, b))
    return route, f'approach from {name}, {len(route) - 1} moves' + (f' ({backward} backwards, front to the goal)'
                                                                     if backward else '') + \
        f', last {straight * 100:.0f} cm straight'


def plan_direct(start, heading, goal, walls=(), obstacles=(), settings=OutsideSettings()):
    """Turn on the spot to the goal and walk straight onto it: the front points to the goal the whole time.

    The robot cannot walk sideways, so this is the only way that keeps facing the goal; the body may cross the
    field. Returns (route, message), route None when a line or an obstacle is in the way.
    """
    s = settings
    h = (math.cos(heading), math.sin(heading))
    body = _ahead(start, h, -s.reference_offset)
    u = _unit(body, goal)
    if u is None:
        return None, 'robot stands on the goal'
    if any(point_segment_distance(goal, w1, w2) < s.wall_clearance for w1, w2 in walls):
        return None, 'goal lies on a line that must not be crossed'
    gripper = _ahead(body, u, s.reference_offset)   # after turning on the spot
    if crosses_any(body, goal, walls) or crosses_any(gripper, goal, walls) or \
            any(segment_distance_between(gripper, goal, w1, w2) < s.wall_clearance for w1, w2 in walls):
        return None, 'a line is in the way of the direct route'
    if any(math.dist(gripper, goal) > 1e-6 and point_segment_distance(o, gripper, goal) < s.obstacle_clearance
           for o in obstacles):
        return None, 'an obstacle is in the way of the direct route'
    distance = math.dist(body, goal) - s.reference_offset
    return [Waypoint(*goal, allow_field=True)], \
        f'direct: turn to the goal, then {abs(distance) * 100:.0f} cm straight ' + \
        ('forwards' if distance >= 0 else 'backwards (too close)')


def _straights(goal, d, field, s):
    """Lengths of the final straight of the gripper onto the goal to try: from outside the field first."""
    outside = field.exit_distance(goal, (-d[0], -d[1])) + s.entry_margin if s.approach_from_outside else 0.0
    return [outside, s.approach_distance] if outside > s.approach_distance + 1e-6 else [s.approach_distance]


def _on_approach_line(body, goal, field, walk_area, zone, walls, obstacles, s):
    """Name of the approach whose line the body stands on, behind the final straight (or None)."""
    for name, d in approaches(s).items():
        start = s.reference_offset + s.approach_distance        # body distance to the goal at the stage point
        longest = s.reference_offset + max(_straights(goal, d, field, s))
        rel = (goal[0] - body[0], goal[1] - body[1])
        along = rel[0] * d[0] + rel[1] * d[1]                    # body -> goal along the approach direction
        side = abs(rel[0] * d[1] - rel[1] * d[0])
        if side > s.line_tolerance or not start - s.line_tolerance <= along <= longest + s.align_distance + 0.02:
            continue
        body_final = _ahead(goal, d, -s.reference_offset)
        if field.segment_distance(body, body_final) < zone or walk_area.inside(body):
            continue
        gripper = _ahead(body, d, s.reference_offset)
        if crosses_any(body, body_final, walls) or \
                any(segment_distance_between(gripper, goal, w1, w2) < s.wall_clearance for w1, w2 in walls):
            continue
        if any(point_segment_distance(o, gripper, goal) < s.obstacle_clearance for o in obstacles):
            continue
        return name
    return None


def orient_legs_fixed(body_polyline, heading, goal, settings, final_direction, signs):
    """Cost of orient_legs for given signs (used when the best orientation would reach over a line)."""
    s, cost, front = settings, 0.0, heading
    for (a, b), sign in zip(zip(body_polyline, body_polyline[1:]), signs):
        u = _unit(a, b)
        if u is None:
            continue
        length = math.dist(a, b)
        new_front = (sign * u[0], sign * u[1])
        cost += _facing_penalty(a, u, length, new_front, goal, s.facing_weight)
        cost += length * (s.backward_factor - 1.0 if sign < 0 else 0.0) + s.turn_cost * _angle_between(front, new_front)
        front = new_front
    return cost + s.turn_cost * _angle_between(front, final_direction)


def _inside_length(rect, a, b, steps=50):
    """Length of the segment a-b that lies on the rectangle (sampled, good enough for a cost)."""
    inside = sum(1 for i in range(steps) if rect.distance(_ahead(a, _unit(a, b) or (0, 0),
                                                              math.dist(a, b) * (i + 0.5) / steps)) == 0.0)
    return math.dist(a, b) * inside / steps


def _segment_points_distance(px, py, a, b):
    """Vectorised distance of points (arrays) to the segment a-b."""
    ax, ay = a
    dx, dy = b[0] - ax, b[1] - ay
    length2 = dx * dx + dy * dy
    t = np.zeros_like(px) if length2 < 1e-18 else np.clip(((px - ax) * dx + (py - ay) * dy) / length2, 0.0, 1.0)
    return np.hypot(px - (ax + t * dx), py - (ay + t * dy))


def plan_least_field(start, heading, goal, width, height, walls=(), obstacles=(), settings=OutsideSettings()):
    """Fallback when no route keeps the body zone off the field: the route with the least body walking on it.

    The body (marker centre) moves on a cost grid: 1 per metre outside, field_weight per metre where its zone
    touches the field; cells near lines (body zone would touch them) and obstacles are blocked. The cheapest
    grid path to the staging point of every approach direction is simplified into straight legs.
    """
    s = settings
    walls = list(walls)
    field = Rect(0.0, 0.0, width, height)
    zone = s.body_radius
    h = (math.cos(heading), math.sin(heading))
    body = _ahead(start, h, -s.reference_offset)

    stages = []
    for name, d in approaches(settings).items():
        body_final = _ahead(goal, d, -s.reference_offset)
        body_stage = _ahead(body_final, d, -s.approach_distance)
        gripper_stage = _ahead(body_stage, d, s.reference_offset)
        if any(segment_distance_between(gripper_stage, goal, w1, w2) < s.wall_clearance for w1, w2 in walls):
            continue
        if crosses_any(body_stage, body_final, walls):
            continue
        if any(point_segment_distance(o, gripper_stage, goal) < s.obstacle_clearance for o in obstacles):
            continue
        stages.append((name, d, body_stage, body_final))
    if not stages:
        return None, 'no approach direction is free of lines and obstacles'

    # cost grid over the field, the robot and the staging points
    r = s.resolution
    xs = [0.0, width, body[0]] + [a[2][0] for a in stages]
    ys = [0.0, height, body[1]] + [a[2][1] for a in stages]
    x0, y0 = min(xs) - s.region, min(ys) - s.region
    nx, ny = int((max(xs) + s.region - x0) / r) + 1, int((max(ys) + s.region - y0) / r) + 1
    gx, gy = np.meshgrid(x0 + r * np.arange(nx), y0 + r * np.arange(ny))
    field_distance = np.hypot(np.maximum.reduce([-gx, np.zeros_like(gx), gx - width]),
                              np.maximum.reduce([-gy, np.zeros_like(gy), gy - height]))
    cost = np.where(field_distance < zone, s.field_weight, 1.0)
    cost = np.where((field_distance >= zone) & (field_distance < zone + s.body_margin), 1.5, cost)
    blocked = np.zeros(gx.shape, bool)
    for w1, w2 in walls:
        blocked |= _segment_points_distance(gx, gy, w1, w2) < zone + s.wall_clearance
    for o in obstacles:
        blocked |= np.hypot(gx - o[0], gy - o[1]) < zone + s.obstacle_clearance

    def cell(p):
        return (min(ny - 1, max(0, int(round((p[1] - y0) / r)))), min(nx - 1, max(0, int(round((p[0] - x0) / r)))))

    def point(c):
        return (x0 + c[1] * r, y0 + c[0] * r)

    start_cell = cell(body)
    blocked[start_cell] = False  # the robot is where it is
    # Dijkstra over the 8-connected grid
    dist = np.full(gx.shape, np.inf)
    parent = {}
    dist[start_cell] = 0.0
    queue = [(0.0, start_cell)]
    steps = [(dr, dc, math.hypot(dr, dc) * r) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    targets = {cell(a[2]) for a in stages}
    while queue and targets:
        d, (cr, cc) = heapq.heappop(queue)
        if d > dist[cr, cc]:
            continue
        targets.discard((cr, cc))
        for dr, dc, length in steps:
            nr, nc = cr + dr, cc + dc
            if 0 <= nr < ny and 0 <= nc < nx and not blocked[nr, nc]:
                nd = d + length * 0.5 * (cost[cr, cc] + cost[nr, nc])
                if nd < dist[nr, nc]:
                    dist[nr, nc] = nd
                    parent[(nr, nc)] = (cr, cc)
                    heapq.heappush(queue, (nd, (nr, nc)))

    def on_field_length(a, b):
        n = max(2, int(math.dist(a, b) / r))
        return sum(math.dist(a, b) / n for i in range(n)
                   if field.distance(_ahead(a, _unit(a, b) or (0, 0), math.dist(a, b) * (i + 0.5) / n)) < zone)

    candidates = []
    for name, d, body_stage, body_final in stages:
        c = cell(body_stage)
        if not np.isfinite(dist[c]):
            continue
        approach_cost = s.approach_distance + s.field_weight * on_field_length(body_stage, body_final) \
            + s.inside_weight * _inside_length(field, _ahead(body_stage, d, s.reference_offset), goal)
        candidates.append((dist[c] + approach_cost, name, c, body_final))
    if not candidates:
        return None, 'no route to any approach point (blocked by lines or obstacles)'
    # cheapest first; a candidate whose legs would make the robot reach over a line is skipped
    for _, name, target, body_final in sorted(candidates, key=lambda c: c[0]):
        result = _legs_to_route(name, target, body_final, body, start_cell, parent, cost, blocked, cell, point,
                                goal, walls, field, zone, on_field_length, s, h, APPROACHES[name])
        if result[0] is not None:
            return result
    return None, 'no route without reaching over a line'


def _legs_to_route(name, target, body_final, body, start_cell, parent, cost, blocked, cell, point, goal, walls,
                   field, zone, on_field_length, s, heading=(1.0, 0.0), final_direction=None):
    r = s.resolution
    # grid path -> straight legs: extend each leg as long as it is not more expensive than the grid path
    path = [target]
    while path[-1] != start_cell:
        path.append(parent[path[-1]])
    points = [body] + [point(c) for c in reversed(path[:-1])]
    if len(points) == 1:
        points.append(point(target))
    cumulative = [0.0]
    for a, b in zip(points, points[1:]):
        cumulative.append(cumulative[-1] + math.dist(a, b) * 0.5 * (cost[cell(a)] + cost[cell(b)]))

    def leg_allowed(i, j):
        """Hard limits: no blocked cell, the gripper does not cross a line while walking, and at both ends
        the robot (body -> gripper) does not reach over a line."""
        a, b = points[i], points[j]
        u = _unit(a, b)
        if u is None:
            return True
        n = max(2, int(math.dist(a, b) / r))
        if any(blocked[cell(_ahead(a, u, math.dist(a, b) * k / n))] for k in range(1, n + 1)) and j != 1:
            return False
        ga, gb = _ahead(a, u, s.reference_offset), _ahead(b, u, s.reference_offset)
        return not (crosses_any(ga, gb, walls) or crosses_any(a, ga, walls) or crosses_any(b, gb, walls))

    def leg_cheap(i, j):
        a, b = points[i], points[j]
        n = max(2, int(math.dist(a, b) / r))
        u = _unit(a, b) or (0.0, 0.0)
        leg_cost = sum(math.dist(a, b) / n * cost[cell(_ahead(a, u, math.dist(a, b) * k / n))] for k in range(1, n + 1))
        return leg_cost <= (cumulative[j] - cumulative[i]) * 1.02 + 1e-9

    legs, i = [points[0]], 0
    while i < len(points) - 1:
        j = i + 1
        # extend the leg while it is allowed and not more expensive; very short legs are always extended
        while j + 1 < len(points) and leg_allowed(i, j + 1) and \
                (leg_cheap(i, j + 1) or math.dist(points[i], points[j + 1]) < s.min_leg):
            j += 1
        if not leg_allowed(i, j):
            return None, 'no route without reaching over a line'
        legs.append(points[j])
        i = j

    if s.facing_weight > 0:
        legs = split_at_goal(legs, goal, s.min_split)
    signs, _ = orient_legs(legs, heading, goal, s, final_direction)
    if _reaches_over(legs + [body_final], walls, s.reference_offset, signs + [1]):
        signs = [1] * (len(legs) - 1)  # all forwards was checked leg by leg above
    route = _oriented_route(legs, signs, s.reference_offset, allow_field=True)
    route.append(Waypoint(*goal, allow_field=True))
    body_polyline = legs + [body_final]
    on_field = sum(on_field_length(a, b) for a, b in zip(body_polyline, body_polyline[1:]))
    return route, (f'no route keeps the body zone off the field; least field route, approach from {name}, '
                   f'body zone on the field for {on_field * 100:.0f} cm')
