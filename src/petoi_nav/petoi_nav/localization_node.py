import json
import math
import os
import time

import numpy as np
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from petoi_nav.common import LATCHED, declare_grid_parameters, run
from petoi_nav.field import Lattice, correct_parallax, model_from_msg, wrap_angle
from petoi_nav.image_conv import from_msg
from petoi_nav.localization import create_estimator
from petoi_nav_interfaces.msg import FieldCalibration, GridPoint, RobotPose2D
from petoi_nav_interfaces.srv import SetFront, SetRobotPosition


class LocalizationNode(Node):
    def __init__(self):
        super().__init__('localization')
        self.estimator = create_estimator(self.declare_parameter('method', 'aruco').value, self)
        self.heading_offset = math.radians(self.declare_parameter('heading_offset_deg', 0.0).value)
        self.marker_height = self.declare_parameter('marker_height_m', 0.0).value
        self.camera_height = self.declare_parameter('camera_height_m', 0.0).value
        self.max_outside = self.declare_parameter('max_outside_m', 0.05).value
        # reference point (e.g. the gripper) in front of the marker center, along the robot heading
        self.reference_offset = self.declare_parameter('reference_offset_m', 0.0).value
        self.targets, self.cell_size = declare_grid_parameters(self)
        self.model = self.lattice = None
        # heading offset set with the 'front' function is stored here and wins over the YAML value
        self.heading_file = self.declare_parameter('heading_file', '~/.ros/petoi_heading_offset.json').value
        self.load_heading_offset()
        self.last_marker = None  # (center xy in m, marker angle without offset, monotonic time)
        # position clicked by the user while the robot was lost: searched thoroughly for search_time_s
        self.search_radius = self.declare_parameter('position_search_radius_m', 0.20).value
        self.search_time = self.declare_parameter('position_search_time_s', 15.0).value
        self.hint = None  # (x, y, until monotonic)
        self.create_service(SetRobotPosition, 'localization/set_position', self.on_set_position)
        self.add_on_set_parameters_callback(self.on_parameters)
        self.create_service(SetFront, 'localization/set_front', self.on_set_front)
        self.publisher = self.create_publisher(RobotPose2D, 'robot/pose', 10)
        # grid node the gripper touches: x = column, y = row, (0, 0) bottom left; (-1, -1) = none
        self.touch_radius = self.declare_parameter('touch_radius_m', 0.03).value
        self.touch_publisher = self.create_publisher(GridPoint, 'robot/grid_xy', LATCHED)
        self.touched = None
        # detection statistics, logged every 5 s when frames are missed
        self.frames = self.detected = self.longest_gap = self.gap = 0
        self.create_timer(5.0, self.log_detection_rate)
        self.create_subscription(FieldCalibration, 'field/calibration', self.on_calibration, LATCHED)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_calibration(self, msg):
        self.model = model_from_msg(msg)
        self.lattice = Lattice.from_model(self.model, self.targets, self.cell_size) if self.model else None

    def load_heading_offset(self):
        path = os.path.expanduser(self.heading_file) if self.heading_file else ''
        if not path or not os.path.exists(path):
            return
        try:
            with open(path) as file:
                degrees = float(json.load(file)['heading_offset_deg'])
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'cannot read {self.heading_file}: {exc}')
            return
        self.heading_offset = math.radians(degrees)
        self.set_parameters([Parameter('heading_offset_deg', Parameter.Type.DOUBLE, degrees)])
        self.get_logger().info(f'heading offset {degrees:.1f} deg loaded from {self.heading_file}')

    def save_heading_offset(self):
        if not self.heading_file:
            return
        path = os.path.expanduser(self.heading_file)
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        with open(path, 'w') as file:
            json.dump({'heading_offset_deg': math.degrees(self.heading_offset)}, file)

    def on_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name == 'heading_offset_deg':
                self.heading_offset = math.radians(float(parameter.value))
                self.save_heading_offset()
                self.get_logger().info(f'heading offset set to {float(parameter.value):.1f} deg')
        return SetParametersResult(successful=True)

    def on_set_front(self, request, response):
        if self.last_marker is None or time.monotonic() - self.last_marker[2] > 1.0:
            response.success, response.message = False, 'robot marker not visible'
            return response
        center, marker_angle, _ = self.last_marker
        dx, dy = request.x - center[0], request.y - center[1]
        if math.hypot(dx, dy) < 0.02:
            response.success, response.message = False, 'point too close to the marker, click further in front'
            return response
        degrees = math.degrees(wrap_angle(math.atan2(dy, dx) - marker_angle))
        # goes through on_parameters, which applies and saves the value
        self.set_parameters([Parameter('heading_offset_deg', Parameter.Type.DOUBLE, degrees)])
        response.success, response.heading_offset_deg = True, degrees
        response.message = f'front set, heading offset {degrees:.1f} deg'
        return response

    def on_set_position(self, request, response):
        if self.model is None:
            response.success, response.message = False, 'field not calibrated'
            return response
        self.hint = (request.x, request.y, time.monotonic() + self.search_time)
        # forget the tracking window so that the next frame starts at the clicked position
        if hasattr(self.estimator, 'last_outline'):
            self.estimator.last_outline = None
        response.success = True
        response.message = f'searching the robot around ({request.x:.2f}, {request.y:.2f}) for {self.search_time:.0f} s'
        self.get_logger().info(response.message)
        return response

    def hint_pixels(self):
        if self.hint is None:
            return None
        if time.monotonic() > self.hint[2]:
            self.get_logger().warning('robot not found around the clicked position')
            self.hint = None
            return None
        x, y = self.hint[:2]
        (u, v), (u2, v2) = self.model.world_to_pixel([(x, y), (x + self.search_radius, y)])
        # radius in pixels, at least the size a marker could have
        return u, v, max(40.0, float(np.hypot(u2 - u, v2 - v)))

    def correct_parallax(self, points):
        return correct_parallax(self.model, points, self.marker_height, self.camera_height)

    def on_image(self, msg):
        pose = RobotPose2D()
        pose.header = msg.header
        pose.header.frame_id = 'field'
        if self.model is not None:
            detection = self.estimator.detect(from_msg(msg), self.hint_pixels())
            if detection is None and self.hint is not None:
                # not found yet: report the clicked position, but not as valid, so nothing drives blind
                pose.manual = True
                pose.x, pose.y = float(self.hint[0]), float(self.hint[1])
                pose.theta = wrap_angle(self.last_marker[1] + self.heading_offset) if self.last_marker else 0.0
                pose.cell.row, pose.cell.col = self.lattice.from_world(pose.x, pose.y)
            if detection is not None:
                if self.hint is not None:
                    self.get_logger().info('robot found again')
                    self.hint = None
                center, front = self.correct_parallax(
                    self.model.pixel_to_world(np.array([detection.center, detection.front])))
                marker_angle = math.atan2(front[1] - center[1], front[0] - center[0])
                self.last_marker = (tuple(center), marker_angle, time.monotonic())
                theta = wrap_angle(marker_angle + self.heading_offset)
                x = center[0] + self.reference_offset * math.cos(theta)
                y = center[1] + self.reference_offset * math.sin(theta)
                m = self.max_outside
                # max_outside_m < 0: accept poses anywhere in the image; the cell is clamped to the nearest field cell
                if m < 0 or (-m <= x <= self.model.width_m + m and -m <= y <= self.model.height_m + m):
                    pose.valid = True
                    pose.x, pose.y, pose.theta = float(x), float(y), theta
                    pose.cell.row, pose.cell.col = self.lattice.from_world(x, y)
                    pose.pixel_u, pose.pixel_v = (float(v) for v in self.model.world_to_pixel([(x, y)])[0])
        self.publisher.publish(pose)
        self.publish_touched(pose)
        if self.model is not None:
            self.frames += 1
            self.detected += pose.valid
            self.gap = 0 if pose.valid else self.gap + 1
            self.longest_gap = max(self.longest_gap, self.gap)

    def log_detection_rate(self):
        if self.frames and self.detected < self.frames:
            self.get_logger().warning(
                f'marker detected in {self.detected}/{self.frames} frames (last 5 s), '
                f'longest gap {self.longest_gap} frames')
        self.frames = self.detected = self.longest_gap = 0

    def publish_touched(self, pose):
        touched = (-1, -1)
        if pose.valid and self.lattice is not None:
            row, col = self.lattice.from_world(pose.x, pose.y)
            if math.dist(self.lattice.to_world(row, col), (pose.x, pose.y)) <= self.touch_radius:
                touched = (col, row)
        if touched != self.touched:  # only on change; latched, so new subscribers get the current value
            self.touched = touched
            self.touch_publisher.publish(GridPoint(x=touched[0], y=touched[1]))


def main():
    run(LocalizationNode)
