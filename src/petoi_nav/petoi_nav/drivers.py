from geometry_msgs.msg import Twist
from std_msgs.msg import String


class RobotDriver:
    def move(self, command, slow=False):
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError

    def timed_pulse(self, command, duration, slow=False):
        """Let the robot walk for duration and stop by itself. False if the driver cannot do that."""
        return False


class TwistDriver(RobotDriver):
    COMMANDS = {'forward': (1, 0), 'backward': (-1, 0), 'left': (0, 1), 'right': (0, -1), 'stop': (0, 0)}

    def __init__(self, node, topic, linear_speed, angular_speed, slow_linear_speed=None, pulse_topic=None):
        self.publisher = node.create_publisher(Twist, topic, 10)
        self.pulse_publisher = node.create_publisher(String, pulse_topic, 10) if pulse_topic else None
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed
        # small speed close to the goal; the bridge maps it to a slower gait (crawl instead of walk)
        self.slow_linear_speed = linear_speed if slow_linear_speed is None else slow_linear_speed

    def twist(self, command, slow=False):
        linear, angular = self.COMMANDS[command]
        msg = Twist()
        msg.linear.x = linear * (self.slow_linear_speed if slow else self.linear_speed)
        msg.angular.z = angular * self.angular_speed
        return msg

    def move(self, command, slow=False):
        self.publisher.publish(self.twist(command, slow))

    def timed_pulse(self, command, duration, slow=False):
        if self.pulse_publisher is None:
            return False
        msg = self.twist(command, slow)
        self.pulse_publisher.publish(String(data=f'{msg.linear.x:.4f} {msg.angular.z:.4f} {duration:.3f}'))
        return True

    def stop(self):
        self.publisher.publish(Twist())


def create_driver(kind, node):
    if kind == 'twist':
        node.declare_parameter('twist.topic', '/bittle_01/cmd_vel')
        node.declare_parameter('twist.linear_speed', 0.2)
        node.declare_parameter('twist.angular_speed', 0.6)
        node.declare_parameter('twist.slow_linear_speed', 0.05)
        node.declare_parameter('twist.pulse_topic', '/bittle_01/pulse')  # empty: no robot-timed pulses
        return TwistDriver(node, node.get_parameter('twist.topic').value,
                           node.get_parameter('twist.linear_speed').value,
                           node.get_parameter('twist.angular_speed').value,
                           node.get_parameter('twist.slow_linear_speed').value,
                           node.get_parameter('twist.pulse_topic').value or None)
    raise ValueError(f'unknown driver {kind}')
