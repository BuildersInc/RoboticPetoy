import json
import os
import threading
import time
from collections import deque

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from petoi_nav.common import LATCHED, run


class GripperNode(Node):
    def __init__(self):
        super().__init__('gripper')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.grab_command = p('grab_command', 'kGreifen')
        self.release_command = p('release_command', 'kAblegen')
        self.confirm_timeout = p('confirm_timeout', 15.0)  # s to wait for the robot to confirm the skill
        # without confirmation (no bridge, or the skill does not exist yet): keep the state (False) or assume the
        # skill worked anyway (True)
        self.assume_done = p('assume_done_without_confirmation', False)
        self.state_file = os.path.expanduser(p('state_file', '~/.ros/petoi_gripper.json'))
        self.holding = self.load()
        self.lock = threading.Lock()
        self.executed = deque(maxlen=50)  # (monotonic time, command) confirmed by the robot
        group = ReentrantCallbackGroup()
        self.skill_pub = self.create_publisher(String, p('skill_topic', '/bittle_01/skill'), 10)
        self.holding_pub = self.create_publisher(Bool, 'gripper/holding', LATCHED)
        self.create_subscription(String, p('executed_topic', '/bittle_01/executed'),
                                 lambda m: self.executed.append((time.monotonic(), m.data)), 10, callback_group=group)
        self.create_service(Trigger, 'gripper/grab', lambda rq, rs: self.serve(rs, True), callback_group=group)
        self.create_service(Trigger, 'gripper/release', lambda rq, rs: self.serve(rs, False), callback_group=group)
        self.create_service(Trigger, 'gripper/at_goal', lambda rq, rs: self.serve(rs, not self.holding),
                            callback_group=group)
        self.create_service(SetBool, 'gripper/set_holding', self.on_set_holding, callback_group=group)
        self.publish()
        self.get_logger().info(f'gripper {"holds a stone" if self.holding else "is empty"} '
                               f'(grab: {self.grab_command}, release: {self.release_command})')

    def load(self):
        try:
            with open(self.state_file) as f:
                return bool(json.load(f).get('holding', False))
        except (OSError, ValueError):
            return False

    def save(self):
        try:
            os.makedirs(os.path.dirname(self.state_file), exist_ok=True)
            with open(self.state_file, 'w') as f:
                json.dump({'holding': self.holding}, f)
        except OSError as exc:
            self.get_logger().warning(f'could not save the gripper state: {exc}')

    def set_holding(self, holding):
        self.holding = holding
        self.save()
        self.publish()

    def publish(self):
        self.holding_pub.publish(Bool(data=self.holding))

    def on_set_holding(self, request, response):
        self.set_holding(bool(request.data))
        response.success, response.message = True, f'holding = {self.holding}'
        self.get_logger().info(f'state set by hand: {"holds a stone" if self.holding else "empty"}')
        return response

    def serve(self, response, grab):
        if not self.lock.acquire(blocking=False):
            response.success, response.message = False, 'the gripper is busy'
            return response
        try:
            response.success, response.message = self.act(grab)
        finally:
            self.lock.release()
        if response.success:
            self.get_logger().info(response.message)
        else:
            self.get_logger().warning(response.message)
        return response

    def act(self, grab):
        if grab and self.holding:
            return False, 'already holding a stone: put it down first'
        if not grab and not self.holding:
            return False, 'not holding a stone: nothing to put down'
        command = self.grab_command if grab else self.release_command
        what = 'pick up' if grab else 'put down'
        sent = time.monotonic()
        self.skill_pub.publish(String(data=command))
        self.get_logger().info(f'{what}: sent {command}, waiting for the robot')
        result = self.wait_for(command, sent)
        if result == 'done' or (result == 'timeout' and self.assume_done):
            self.set_holding(grab)
            note = '' if result == 'done' else ' (not confirmed, assumed done)'
            return True, f'{what}: {command} done{note}, gripper {"holds a stone" if grab else "is empty"}'
        if result == 'error':
            return False, f'{what}: the robot rejected {command}; state unchanged'
        return False, f'{what}: no confirmation for {command} within {self.confirm_timeout:.0f} s; state unchanged'

    def wait_for(self, command, sent):
        deadline = sent + self.confirm_timeout
        while time.monotonic() < deadline:
            for t, data in list(self.executed):
                if t >= sent and data == command:
                    return 'done'
                if t >= sent and data == f'error:{command}':
                    return 'error'
            time.sleep(0.05)
        return 'timeout'


def main():
    run(GripperNode, multithreaded=True)
