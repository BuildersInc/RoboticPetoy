from geometry_msgs.msg import Twist


class RobotDriver:
    def move(self, command):
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError


class TwistDriver(RobotDriver):
    COMMANDS = {'forward': (1, 0), 'backward': (-1, 0), 'left': (0, 1), 'right': (0, -1), 'stop': (0, 0)}

    def __init__(self, node, topic, linear_speed, angular_speed):
        self.publisher = node.create_publisher(Twist, topic, 10)
        self.linear_speed = linear_speed
        self.angular_speed = angular_speed

    def move(self, command):
        linear, angular = self.COMMANDS[command]
        msg = Twist()
        msg.linear.x = linear * self.linear_speed
        msg.angular.z = angular * self.angular_speed
        self.publisher.publish(msg)

    def stop(self):
        self.publisher.publish(Twist())


def create_driver(kind, node):
    if kind == 'twist':
        node.declare_parameter('twist.topic', '/bittle_01/cmd_vel')
        node.declare_parameter('twist.linear_speed', 0.2)
        node.declare_parameter('twist.angular_speed', 0.6)
        return TwistDriver(node, node.get_parameter('twist.topic').value,
                           node.get_parameter('twist.linear_speed').value,
                           node.get_parameter('twist.angular_speed').value)
    raise ValueError(f'unknown driver {kind}')
