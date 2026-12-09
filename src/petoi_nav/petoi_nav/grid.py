import heapq
import math

import numpy as np

FREE, OBSTACLE, ROBOT, GOAL = 0, 1, 2, 3


def heading_steps(num_headings):
    return [(int(round(math.sin(2 * math.pi * k / num_headings))),
             int(round(math.cos(2 * math.pi * k / num_headings)))) for k in range(num_headings)]


def heading_index(theta, num_headings):
    return int(round(theta / (2 * math.pi / num_headings))) % num_headings


def inflate(blocked, cells):
    if cells <= 0:
        return blocked
    rows, cols = blocked.shape
    result = blocked.copy()
    for r, c in zip(*np.nonzero(blocked)):
        result[max(0, r - cells):min(rows, r + cells + 1), max(0, c - cells):min(cols, c + cells + 1)] = True
    return result


def walls_from_flat(flat):
    """[x1, y1, x2, y2, ...] -> list of ((x1, y1), (x2, y2)); incomplete trailing values are ignored."""
    flat = list(flat)
    return [((flat[i], flat[i + 1]), (flat[i + 2], flat[i + 3])) for i in range(0, len(flat) - 3, 4)]


def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def segments_cross(p1, p2, q1, q2):
    """True if the segments intersect or touch."""
    d1, d2 = _cross(q1, q2, p1), _cross(q1, q2, p2)
    d3, d4 = _cross(p1, p2, q1), _cross(p1, p2, q2)
    if ((d1 > 0) != (d2 > 0)) and ((d3 > 0) != (d4 > 0)) and d1 and d2 and d3 and d4:
        return True
    eps = 1e-12
    return any(abs(d) < eps and _on_segment(a, b, c) for d, a, b, c in
               ((d1, q1, q2, p1), (d2, q1, q2, p2), (d3, p1, p2, q1), (d4, p1, p2, q2)))


def _on_segment(a, b, p):
    return min(a[0], b[0]) - 1e-12 <= p[0] <= max(a[0], b[0]) + 1e-12 and \
        min(a[1], b[1]) - 1e-12 <= p[1] <= max(a[1], b[1]) + 1e-12


def point_segment_distance(p, a, b):
    ab = np.subtract(b, a, dtype=float)
    t = 0.0 if not ab.any() else float(np.clip(np.dot(np.subtract(p, a), ab) / np.dot(ab, ab), 0.0, 1.0))
    return float(np.linalg.norm(np.subtract(p, np.add(a, t * ab))))


def segment_distance_between(p1, p2, q1, q2):
    if segments_cross(p1, p2, q1, q2):
        return 0.0
    return min(point_segment_distance(p1, q1, q2), point_segment_distance(p2, q1, q2),
               point_segment_distance(q1, p1, p2), point_segment_distance(q2, p1, p2))


def crosses_any(a, b, walls):
    return any(segments_cross(a, b, w1, w2) for w1, w2 in walls)


def wall_checker(walls, to_world, clearance, start=None):
    """Returns edge_blocked(cell_a, cell_b) for plan(): an edge is blocked if it comes closer than `clearance`
    to a line. Edges leaving `start` are only blocked if they really cross a line, so that a robot standing
    next to a line can still move away from it."""
    if not walls:
        return None
    cache = {}

    def blocked(a, b):
        key = (a, b) if a <= b else (b, a)
        if key not in cache:
            pa, pb = to_world(*a), to_world(*b)
            if start is not None and start in (a, b):
                cache[key] = crosses_any(pa, pb, walls)
            else:
                cache[key] = any(segment_distance_between(pa, pb, w1, w2) < clearance for w1, w2 in walls)
        return cache[key]
    return blocked


def plan(blocked, start, start_theta, goal, allow_diagonal=True, turn_cost=0.5, edge_blocked=None):
    rows, cols = blocked.shape
    if not (0 <= goal[0] < rows and 0 <= goal[1] < cols):
        return None, 'goal outside the grid'
    if not (0 <= start[0] < rows and 0 <= start[1] < cols):
        return None, 'start outside the grid'
    if blocked[goal]:
        return None, 'goal cell is blocked'
    num = 8 if allow_diagonal else 4
    steps = heading_steps(num)

    def heuristic(cell):
        dr, dc = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
        if allow_diagonal:
            return max(dr, dc) + (math.sqrt(2) - 1) * min(dr, dc)
        return dr + dc

    start_state = (start[0], start[1], heading_index(start_theta, num))
    queue = [(heuristic(start), 0.0, start_state)]
    cost = {start_state: 0.0}
    parent = {start_state: None}
    while queue:
        _, g, state = heapq.heappop(queue)
        if g > cost[state]:
            continue
        row, col, heading = state
        if (row, col) == tuple(goal):
            path = []
            while state is not None:
                if not path or path[-1] != state[:2]:
                    path.append(state[:2])
                state = parent[state]
            return path[::-1], 'ok'
        successors = [((row, col, (heading + 1) % num), turn_cost),
                      ((row, col, (heading - 1) % num), turn_cost)]
        dr, dc = steps[heading]
        nr, nc = row + dr, col + dc
        if 0 <= nr < rows and 0 <= nc < cols and not blocked[nr, nc] \
                and not (edge_blocked and edge_blocked((row, col), (nr, nc))):
            if dr == 0 or dc == 0 or not (blocked[row, nc] or blocked[nr, col]):
                successors.append(((nr, nc, heading), math.hypot(dr, dc)))
        for nxt, step_cost in successors:
            new_cost = g + step_cost
            if new_cost < cost.get(nxt, math.inf):
                cost[nxt] = new_cost
                parent[nxt] = state
                heapq.heappush(queue, (new_cost + heuristic(nxt[:2]), new_cost, nxt))
    return None, 'no collision-free path'


def corner_cells(path):
    if len(path) <= 2:
        return list(path[1:])
    result = []
    for prev, cur, nxt in zip(path, path[1:], path[2:]):
        if (cur[0] - prev[0], cur[1] - prev[1]) != (nxt[0] - cur[0], nxt[1] - cur[1]):
            result.append(cur)
    result.append(path[-1])
    return result
