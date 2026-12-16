import math
import time

from geometry_msgs.msg import Point
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

from petoi_nav.common import LATCHED, declare_grid_parameters, run
from petoi_nav.field import Lattice, correct_parallax, model_from_msg
from petoi_nav.grid import FREE, OBSTACLE
from petoi_nav.image_conv import from_msg
from petoi_nav.objects import DEFAULT_COLORS, detect_objects, nodes_covered
from petoi_nav_interfaces.msg import FieldCalibration, GridCell, RobotPose2D
from petoi_nav_interfaces.srv import SetCellState


class AutoNode(Node):
    def __init__(self):
        super().__init__('auto')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.border = p('border_m', 0.02)                 # also look this far outside the field edge
        self.min_area = p('min_area_m2', 0.00008)         # smaller blobs are noise (0.8 cm²)
        self.obstacle_extra = p('obstacle_extra_m', 0.01)  # nodes within object radius + this are blocked
        self.robot_ignore = p('robot_ignore_m', 0.05)     # ignore blobs this close to the robot body
        self.reference_offset = p('reference_offset_m', 0.15)
        # drive the gripper to the measured stone centre instead of the nearest grid node
        self.exact_target = p('exact_target', True)
        self.max_target_offset = p('max_target_offset_m', 0.06)  # farther from its node: use the node
        self.stone_height = p('stone_height_m', 0.0)   # top face of the stone above the field (parallax)
        self.camera_height = p('camera_height_m', 0.0)
        self.colors = {name: [(tuple(p(f'{name}.low{i}', list(low))), tuple(p(f'{name}.high{i}', list(high))))
                              for i, (low, high) in enumerate(ranges)]
                       for name, ranges in DEFAULT_COLORS.items()}
        self.targets, self.cell_size = declare_grid_parameters(self)
        self.group = ReentrantCallbackGroup()
        self.image = self.model = self.lattice = self.pose = None
        self.auto_obstacles = []  # nodes set by the last detection
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data,
                                 callback_group=self.group)
        self.create_subscription(FieldCalibration, 'field/calibration', self.on_calibration, LATCHED,
                                 callback_group=self.group)
        self.create_subscription(RobotPose2D, 'robot/pose', lambda m: setattr(self, 'pose', m), 10,
                                 callback_group=self.group)
        self.cells_client = self.create_client(SetCellState, 'grid/set_cells', callback_group=self.group)
        self.goal_pub = self.create_publisher(GridCell, 'navigation/goal', 10)
        self.position_pub = self.create_publisher(Point, 'navigation/goal_position', 10)
        self.create_service(Trigger, 'auto/start', self.on_start, callback_group=self.group)

    def on_image(self, msg):
        self.image = (from_msg(msg), time.monotonic())

    def on_calibration(self, msg):
        self.model = model_from_msg(msg)
        self.lattice = Lattice.from_model(self.model, self.targets, self.cell_size) if self.model else None

    def robot_segments(self):
        if self.pose is None or not self.pose.valid:
            return []
        gripper = (self.pose.x, self.pose.y)
        body = (self.pose.x - self.reference_offset * math.cos(self.pose.theta),
                self.pose.y - self.reference_offset * math.sin(self.pose.theta))
        return [(gripper, body, self.robot_ignore)]

    def set_cells(self, cells, state):
        if not cells:
            return True
        if not self.cells_client.wait_for_service(timeout_sec=2.0):
            return False
        future = self.cells_client.call_async(
            SetCellState.Request(cells=[GridCell(row=r, col=c) for r, c in cells], state=state))
        deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return future.done() and future.result().success

    def on_start(self, _, response):
        if self.model is None:
            response.success, response.message = False, 'field not calibrated'
            return response
        if self.image is None or time.monotonic() - self.image[1] > 2.0:
            response.success, response.message = False, 'no current camera image'
            return response
        objects = detect_objects(self.image[0], self.model, self.colors, self.border, min_area_m2=self.min_area,
                                 ignore=self.robot_segments())
        blue = [o for o in objects if o.color == 'blue']
        red = [o for o in objects if o.color == 'red']
        if not blue:
            response.success, response.message = False, 'no blue target stone found on the field'
            return response
        stone = correct_parallax(self.model, [(blue[0].x, blue[0].y)], self.stone_height, self.camera_height)[0]
        target = self.lattice.from_world(*stone)
        offset = math.dist(stone, self.lattice.to_world(*target))
        obstacles = sorted({node for o in red for node in nodes_covered(self.lattice, o, self.obstacle_extra)})
        if target in obstacles:
            response.success, response.message = False, f'blue stone {target} is covered by a red obstacle'
            return response
        # replace the obstacles of the previous detection, keep the ones set by hand
        stale = [n for n in self.auto_obstacles if n not in obstacles]
        if not (self.set_cells(stale, FREE) and self.set_cells(obstacles, OBSTACLE)):
            response.success, response.message = False, 'grid manager not available'
            return response
        self.auto_obstacles = obstacles
        time.sleep(0.3)  # let planner and navigator receive the new grid before the goal
        exact = self.exact_target and offset <= self.max_target_offset
        if exact:
            self.position_pub.publish(Point(x=float(stone[0]), y=float(stone[1])))
        else:
            self.goal_pub.publish(GridCell(row=target[0], col=target[1]))
        response.success = True
        response.message = (f'blue stone at ({stone[0]:.3f}, {stone[1]:.3f}) m, node {target} '
                            f'({offset * 1000:.0f} mm away), red obstacles at {obstacles or "none"} -> driving to '
                            + (f'the stone centre' if exact else f'node {target}'))
        self.get_logger().info(response.message)
        return response


def main():
    run(AutoNode, multithreaded=True)
