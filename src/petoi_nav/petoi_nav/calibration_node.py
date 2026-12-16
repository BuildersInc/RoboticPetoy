import os
import threading

from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from petoi_nav.common import LATCHED, declare_field_parameters, run
from petoi_nav.field import FieldModel, select_corners_manually
from petoi_nav.image_conv import from_msg
from petoi_nav_interfaces.msg import FieldCalibration
from petoi_nav_interfaces.srv import Calibrate


class CalibrationNode(Node):
    def __init__(self):
        super().__init__('field_calibration')
        self.width_m, self.height_m, self.rows, self.cols = declare_field_parameters(self)
        self.file = os.path.expanduser(
            self.declare_parameter('calibration_file', '~/.ros/petoi_field_calibration.json').value)
        self.lock = threading.Lock()
        self.frame = None
        self.model = None
        self.publisher = self.create_publisher(FieldCalibration, 'field/calibration', LATCHED)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        group = MutuallyExclusiveCallbackGroup()
        self.create_service(Calibrate, 'field/calibrate', self.on_calibrate, callback_group=group)
        self.create_timer(1.0, self.publish, callback_group=group)
        if os.path.exists(self.file):
            self.get_logger().info(self.calibrate('load')[1])
        else:
            self.get_logger().warning('not calibrated: press m in the visualization window or call field/calibrate')
        self.publish()

    def on_image(self, msg):
        frame = from_msg(msg)
        with self.lock:
            self.frame = frame

    def latest_frame(self):
        with self.lock:
            return None if self.frame is None else self.frame.copy()

    def calibrate(self, method):
        if method == 'load':
            try:
                model = FieldModel.load(self.file, self.width_m, self.height_m, self.rows, self.cols)
            except (OSError, ValueError, KeyError) as exc:
                return False, f'cannot load {self.file}: {exc}'
            message = f'calibration loaded from {self.file}'
        else:
            frame = self.latest_frame()
            if frame is None:
                return False, 'no camera image received'
            corners, reason = select_corners_manually(self.latest_frame)
            if corners is None:
                return False, reason
            model = FieldModel(corners, self.width_m, self.height_m, self.rows, self.cols, frame.shape[1::-1])
            model.save(self.file)
            message = f'calibration saved to {self.file}'
        self.model = model
        self.publish()
        return True, message

    def on_calibrate(self, request, response):
        response.success, response.message = self.calibrate('load' if request.method == 'load' else 'manual')
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().warning(response.message)
        return response

    def publish(self):
        msg = FieldCalibration()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera'
        msg.width_m, msg.height_m, msg.rows, msg.cols = self.width_m, self.height_m, self.rows, self.cols
        if self.model is not None:
            msg.valid = True
            msg.method = self.model.method
            msg.image_width, msg.image_height = (int(v) for v in self.model.image_size)
            msg.corners_px = self.model.corners_px.flatten().tolist()
            msg.image_to_world = self.model.image_to_world.flatten().tolist()
        self.publisher.publish(msg)


def main():
    run(CalibrationNode, multithreaded=True)
