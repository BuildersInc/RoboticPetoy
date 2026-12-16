import cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

from petoi_nav.common import run
from petoi_nav.image_conv import to_msg


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera')
        self.device = self.declare_parameter('device', '0').value
        self.width = self.declare_parameter('width', 1280).value
        self.height = self.declare_parameter('height', 720).value
        self.fps = self.declare_parameter('fps', 30.0).value
        self.fourcc = self.declare_parameter('fourcc', 'MJPG').value
        self.frame_id = self.declare_parameter('frame_id', 'camera').value
        # autofocus keeps refocusing and blurs the marker for several frames each time: fixed focus instead
        self.autofocus = self.declare_parameter('autofocus', False).value
        self.focus = self.declare_parameter('focus', -1).value  # manual focus value, -1 = leave as it is
        self.publisher = self.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        self.capture = None
        self.failures = 0
        self.create_timer(1.0 / self.fps, self.tick)

    def open(self):
        device = int(self.device) if str(self.device).isdigit() else self.device
        v4l2 = isinstance(device, int) or str(device).startswith('/dev/')
        capture = cv2.VideoCapture(device, cv2.CAP_V4L2) if v4l2 else cv2.VideoCapture(device)
        if not capture.isOpened():
            capture.release()
            return None
        if self.fourcc:
            capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*self.fourcc))
        capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        capture.set(cv2.CAP_PROP_FPS, self.fps)
        capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        capture.set(cv2.CAP_PROP_AUTOFOCUS, 1 if self.autofocus else 0)
        if not self.autofocus and self.focus >= 0:
            capture.set(cv2.CAP_PROP_FOCUS, self.focus)
        self.get_logger().info(
            f'focus: {"auto" if capture.get(cv2.CAP_PROP_AUTOFOCUS) else "fixed"} {capture.get(cv2.CAP_PROP_FOCUS):.0f}')
        self.get_logger().info(
            f'camera {self.device} opened: {int(capture.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
            f'{int(capture.get(cv2.CAP_PROP_FRAME_HEIGHT))} @ {capture.get(cv2.CAP_PROP_FPS):.0f} fps')
        return capture

    def tick(self):
        if self.capture is None:
            self.capture = self.open()
            if self.capture is None:
                self.get_logger().error(f'cannot open camera {self.device}', throttle_duration_sec=5.0)
                return
        ok, frame = self.capture.read()
        if not ok or frame is None:
            self.failures += 1
            if self.failures > 30:
                self.get_logger().warning('camera stopped delivering frames, reopening')
                self.capture.release()
                self.capture = None
                self.failures = 0
            return
        self.failures = 0
        self.publisher.publish(to_msg(frame, self.get_clock().now().to_msg(), self.frame_id))

    def destroy_node(self):
        if self.capture is not None:
            self.capture.release()
        super().destroy_node()


def main():
    run(CameraNode)
