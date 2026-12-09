import numpy as np
from sensor_msgs.msg import Image


def to_msg(frame, stamp, frame_id='camera'):
    msg = Image()
    msg.header.stamp = stamp
    msg.header.frame_id = frame_id
    msg.height, msg.width = frame.shape[:2]
    msg.encoding = 'bgr8'
    msg.step = frame.shape[1] * 3
    msg.data = np.ascontiguousarray(frame).tobytes()
    return msg


def from_msg(msg):
    data = np.frombuffer(msg.data, dtype=np.uint8)
    if msg.encoding in ('bgr8', 'rgb8'):
        frame = data.reshape(msg.height, msg.step)[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        return frame[:, :, ::-1].copy() if msg.encoding == 'rgb8' else frame.copy()
    if msg.encoding == 'mono8':
        gray = data.reshape(msg.height, msg.step)[:, :msg.width]
        return np.repeat(gray[:, :, None], 3, axis=2)
    raise ValueError(f'unsupported encoding {msg.encoding}')
