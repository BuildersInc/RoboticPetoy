import numpy as np
from rclpy.node import Node

from petoi_nav.common import LATCHED, declare_lattice, run
from petoi_nav.grid import (OBSTACLE, crosses_any, inflate, plan, point_segment_distance, wall_checker,
                            walls_from_flat)
from petoi_nav.outside_planner import OutsideSettings, plan_direct, plan_outside
from petoi_nav_interfaces.msg import GridCell, GridState
from petoi_nav_interfaces.srv import PlanPath


class PlannerNode(Node):
    def __init__(self):
        super().__init__('path_planner')
        self.allow_diagonal = self.declare_parameter('allow_diagonal', True).value
        self.turn_cost = self.declare_parameter('turn_cost', 0.5).value
        self.inflation = self.declare_parameter('inflation_cells', 0).value
        # minimum distance (m) between a planned path segment and a line that must not be crossed
        self.wall_clearance = self.declare_parameter('wall_clearance_m', 0.02).value
        self.lattice = declare_lattice(self)
        # 'outside': walk around the field and reach the goal from the nearest edge (body stays off the field)
        # 'grid':    A* over the grid nodes across the field
        self.strategy = self.declare_parameter('strategy', 'outside').value
        p = lambda name, value: self.declare_parameter(f'outside.{name}', value).value
        self.outside = OutsideSettings(reference_offset=p('reference_offset_m', 0.15),
                                       body_radius=p('body_radius_m', 0.04), body_margin=p('body_margin_m', 0.03),
                                       approach_distance=p('approach_distance_m', 0.05),
                                       align_distance=p('align_distance_m', 0.05),
                                       line_tolerance=p('line_tolerance_m', 0.015),
                                       diagonal_approaches=p('diagonal_approaches', False),
                                       direct_first=p('direct_first', True),
                                       approach_from_outside=p('approach_from_outside', True),
                                       entry_margin=p('entry_margin_m', 0.01),
                                       exit_extra=p('exit_extra_m', 0.02), inside_weight=p('inside_weight', 3.0),
                                       wall_clearance=self.wall_clearance,
                                       obstacle_clearance=p('obstacle_clearance_m', 0.04),
                                       facing_weight=p('facing_weight', 3.0),
                                       backward_factor=p('backward_factor', 1.3),
                                       turn_cost=p('turn_cost_m_per_rad', 0.05),
                                       min_split=p('min_split_m', 0.05))
        self.grid = None
        self.walls = []
        self.create_subscription(GridState, 'grid/state', self.on_grid, LATCHED)
        self.create_service(PlanPath, 'planner/plan', self.on_plan)

    def on_grid(self, msg):
        self.grid = np.array(msg.cells, dtype=np.uint8).reshape(msg.rows, msg.cols)
        self.walls = walls_from_flat(msg.walls)

    def pick_start(self, request, blocked):
        """Nearest free node that the robot reaches from its real position without crossing a line."""
        start = (request.start.row, request.start.col)
        if not (request.has_start_position and self.walls):
            return start
        position = (request.start_x, request.start_y)
        candidates = sorted(
            (np.hypot(*np.subtract(self.lattice.to_world(r, c), position)), (r, c))
            for r in range(blocked.shape[0]) for c in range(blocked.shape[1]) if not blocked[r, c])
        for _, node in candidates:
            if not crosses_any(position, self.lattice.to_world(*node), self.walls):
                return node
        return start

    def on_plan(self, request, response):
        if self.grid is None:
            response.success, response.message = False, 'no grid received'
            return response
        if self.grid.shape != self.lattice.shape:
            response.success, response.message = False, f'grid {self.grid.shape} does not match lattice {self.lattice.shape}'
            return response
        goal = (request.goal.row, request.goal.col)
        if self.strategy in ('outside', 'direct'):
            return self.plan_outside(request, goal, response)
        blocked = inflate(self.grid == OBSTACLE, self.inflation)
        start = self.pick_start(request, blocked)
        if 0 <= start[0] < blocked.shape[0] and 0 <= start[1] < blocked.shape[1]:
            blocked[start] = False
        if 0 <= goal[0] < blocked.shape[0] and 0 <= goal[1] < blocked.shape[1] and self.grid[goal] != OBSTACLE:
            blocked[goal] = False
        if self.lattice.contains(*goal) and goal != start and any(
                point_segment_distance(self.lattice.to_world(*goal), w1, w2) < self.wall_clearance
                for w1, w2 in self.walls):
            response.success, response.message = False, 'goal lies on a line that must not be crossed'
            return response
        edge_blocked = wall_checker(self.walls, self.lattice.to_world, self.wall_clearance, start)
        path, message = plan(blocked, start, request.start_theta, goal, self.allow_diagonal, self.turn_cost,
                             edge_blocked)
        response.success, response.message = path is not None, message
        response.path = [GridCell(row=int(r), col=int(c)) for r, c in path or []]
        self.get_logger().info(f'plan {start} -> {goal}: {message}, {len(response.path)} cells')
        return response


    def plan_outside(self, request, goal, response):
        if not self.lattice.contains(*goal):
            response.success, response.message = False, 'goal outside the grid'
            return response
        if self.grid[goal] == OBSTACLE:
            response.success, response.message = False, 'goal cell is blocked'
            return response
        if not request.has_start_position:
            request.start_x, request.start_y = self.lattice.to_world(request.start.row, request.start.col)
        obstacles = [self.lattice.to_world(r, c) for r, c in zip(*np.nonzero(self.grid == OBSTACLE))]
        # exact target (e.g. the measured stone) instead of the node position, if given
        goal_xy = (request.goal_x, request.goal_y) if request.has_goal_position else self.lattice.to_world(*goal)
        route = None
        if self.strategy == 'direct':
            route, message = plan_direct((request.start_x, request.start_y), request.start_theta, goal_xy,
                                         self.walls, obstacles, self.outside)
            if route is None:
                self.get_logger().warning(f'{message}: walking around the field instead (not facing the goal)')
        if route is None:
            route, message = plan_outside((request.start_x, request.start_y), request.start_theta, goal_xy,
                                          self.lattice.width_m, self.lattice.height_m,
                                          self.walls, obstacles, self.outside)
        response.success, response.message = route is not None, message
        if route:
            response.waypoints = [float(v) for w in route for v in w.xy]
            response.backward = [bool(w.backward) for w in route]
            response.allow_field = [bool(w.allow_field) for w in route]
            response.path = [GridCell(row=goal[0], col=goal[1])]
        self.get_logger().info(f'{self.strategy} plan to {goal}: {message}: ' + ' -> '.join(
            f'({w.x:.2f}, {w.y:.2f}{" back" if w.backward else ""})' for w in route or []))
        return response


def main():
    run(PlannerNode)
