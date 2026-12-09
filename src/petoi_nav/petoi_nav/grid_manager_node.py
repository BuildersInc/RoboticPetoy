import json
import os

import numpy as np
from rclpy.node import Node

from petoi_nav.common import LATCHED, declare_lattice, run
from petoi_nav.grid import FREE, GOAL, OBSTACLE, ROBOT, point_segment_distance, walls_from_flat
from petoi_nav_interfaces.msg import GridState, NavigationStatus, RobotPose2D
from petoi_nav_interfaces.srv import SetCellState, SetWalls


class GridManagerNode(Node):
    def __init__(self):
        super().__init__('grid_manager')
        self.lattice = declare_lattice(self)
        self.width_m, self.height_m = self.lattice.width_m, self.lattice.height_m
        self.rows, self.cols = self.lattice.shape  # navigation nodes, not field cells
        self.obstacles = np.zeros((self.rows, self.cols), dtype=bool)
        flat = list(self.declare_parameter('obstacles', [-1]).value)
        for row, col in zip(flat[0::2], flat[1::2]):
            if 0 <= row < self.rows and 0 <= col < self.cols:
                self.obstacles[row, col] = True
        # lines that must not be crossed, kept across restarts in walls_file ('' = do not persist)
        self.walls_file = self.declare_parameter('walls_file', '~/.ros/petoi_walls.json').value
        self.walls = self.load_walls()
        self.robot = None
        self.goal = None
        self.publisher = self.create_publisher(GridState, 'grid/state', LATCHED)
        self.create_subscription(RobotPose2D, 'robot/pose', self.on_pose, 10)
        self.create_subscription(NavigationStatus, 'navigation/status', self.on_status, 10)
        self.create_service(SetCellState, 'grid/set_cells', self.on_set_cells)
        self.create_service(SetWalls, 'grid/set_walls', self.on_set_walls)
        self.create_timer(1.0 / self.declare_parameter('publish_rate', 5.0).value, self.publish)
        self.publish()

    def on_pose(self, msg):
        self.robot = (msg.cell.row, msg.cell.col) if msg.valid else None

    def on_status(self, msg):
        self.goal = (msg.goal.row, msg.goal.col) if msg.has_goal else None

    def on_set_cells(self, request, response):
        if request.state not in (FREE, OBSTACLE):
            response.success, response.message = False, 'only FREE and OBSTACLE can be set'
            return response
        invalid = [(c.row, c.col) for c in request.cells
                   if not (0 <= c.row < self.rows and 0 <= c.col < self.cols)]
        if invalid:
            response.success, response.message = False, f'cells outside the grid: {invalid}'
            return response
        for cell in request.cells:
            self.obstacles[cell.row, cell.col] = request.state == OBSTACLE
        response.success, response.message = True, f'{len(request.cells)} cells updated'
        self.publish()
        return response

    def load_walls(self):
        if not self.walls_file or not os.path.exists(os.path.expanduser(self.walls_file)):
            return []
        try:
            with open(os.path.expanduser(self.walls_file)) as file:
                walls = walls_from_flat(json.load(file)['walls'])
            self.get_logger().info(f'{len(walls)} lines loaded from {self.walls_file}')
            return walls
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'cannot read {self.walls_file}: {exc}')
            return []

    def save_walls(self):
        if not self.walls_file:
            return
        path = os.path.expanduser(self.walls_file)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        with open(path, 'w') as file:
            json.dump({'walls': [float(v) for wall in self.walls for point in wall for v in point]}, file)

    def on_set_walls(self, request, response):
        action, values = request.action.strip().lower(), list(request.walls)
        if action == 'add':
            if not values or len(values) % 4:
                response.success, response.message = False, 'add needs [x1, y1, x2, y2, ...]'
                return response
            new = [w for w in walls_from_flat(values) if w[0] != w[1]]
            self.walls.extend(new)
            response.message = f'{len(new)} lines added'
        elif action == 'remove':
            if len(values) != 2 or not self.walls:
                response.success, response.message = False, 'remove needs [x, y] and at least one line'
                return response
            nearest = min(range(len(self.walls)), key=lambda i: point_segment_distance(values, *self.walls[i]))
            self.walls.pop(nearest)
            response.message = 'line removed'
        elif action == 'clear':
            self.walls = []
            response.message = 'all lines removed'
        else:
            response.success, response.message = False, "action must be 'add', 'remove' or 'clear'"
            return response
        self.save_walls()
        self.publish()
        self.get_logger().info(f'{response.message}, {len(self.walls)} lines')
        response.success = True
        return response

    def publish(self):
        cells = np.where(self.obstacles, OBSTACLE, FREE).astype(np.uint8)
        if self.goal and 0 <= self.goal[0] < self.rows and 0 <= self.goal[1] < self.cols \
                and not self.obstacles[self.goal]:
            cells[self.goal] = GOAL
        if self.robot:
            cells[self.robot] = ROBOT
        msg = GridState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'field'
        msg.rows, msg.cols, msg.width_m, msg.height_m = self.rows, self.cols, self.width_m, self.height_m
        msg.cells = cells.flatten().tolist()
        msg.walls = [float(v) for wall in self.walls for point in wall for v in point]
        self.publisher.publish(msg)


def main():
    run(GridManagerNode)
