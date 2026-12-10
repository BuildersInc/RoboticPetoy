import math
import threading
import time

from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from petoi_nav.common import declare_field_parameters, run
from petoi_nav.drivers import create_driver
from petoi_nav.field import wrap_angle
from petoi_nav_interfaces.action import MoveToWaypoint
from petoi_nav_interfaces.msg import RobotPose2D
from petoi_nav_interfaces.srv import MotionStep


def clamp(value, low, high):
    return max(low, min(high, value))


class MotionControllerNode(Node):
    def __init__(self):
        super().__init__('motion_controller')
        p = lambda name, value: self.declare_parameter(name, value).value
        self.driver = create_driver(p('driver', 'twist'), self)
        self.command_rate = p('command_rate', 10.0)
        self.pose_timeout = p('pose_timeout', 0.5)
        self.lost_abort_after = p('localization_lost_abort_after', 10.0)
        self.settle_time = p('settle_time', 0.4)
        self.position_tolerance = p('position_tolerance', 0.03)
        self.heading_tolerance = math.radians(p('heading_tolerance_deg', 25.0))
        self.forward_speed = p('forward_speed', 0.05)
        self.turn_rate = math.radians(p('turn_rate_deg', 30.0))
        self.min_pulse = p('min_pulse', 0.3)
        self.max_forward_pulse = p('max_forward_pulse', 1.5)
        self.max_turn_pulse = p('max_turn_pulse', 1.5)
        self.adapt_gain = p('adapt_gain', 0.3)
        self.min_progress = p('min_progress', 0.005)
        self.max_failed_pulses = p('max_failed_pulses', 4)
        self.max_pulses = p('max_pulses', 60)
        self.backward_distance = p('backward_distance', 0.05)
        # distance from the turning center (body) to the pose reference (gripper); must match the localization
        self.reference_offset = p('reference_offset_m', 0.0)
        # zone around the marker centre (body) that must never touch the field; 0 = no check
        self.body_radius = p('body_radius_m', 0.0)
        self.body_speed_factor = p('body_check_speed_factor', 1.3)  # assume the step may be this much longer
        self.field_w, self.field_h = declare_field_parameters(self)[:2]

        self.group = ReentrantCallbackGroup()
        self.pose = None
        self.last_valid = 0.0
        self.busy = threading.Lock()
        self.create_subscription(RobotPose2D, 'robot/pose', self.on_pose, 10, callback_group=self.group)
        self.create_service(MotionStep, 'motion/step', self.on_step, callback_group=self.group)
        self.server = ActionServer(self, MoveToWaypoint, 'motion/move_to_waypoint', self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=self.group)

    def on_pose(self, msg):
        self.pose = msg
        if msg.valid:
            self.last_valid = time.monotonic()

    def localized(self):
        return self.pose is not None and self.pose.valid and time.monotonic() - self.last_valid < self.pose_timeout

    def wait_for_pose(self, after, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.localized() and self.last_valid >= after:
                return self.pose
            time.sleep(0.02)
        return None

    def pulse(self, command, duration):
        if command != 'stop' and not self.localized():
            self.driver.stop()
            return False
        end = time.monotonic() + duration
        period = 1.0 / self.command_rate
        while time.monotonic() < end:
            if not self.localized():
                self.driver.stop()
                return False
            self.driver.move(command)
            time.sleep(period)
        for _ in range(3):
            self.driver.stop()
            time.sleep(period)
        return True

    def on_step(self, request, response):
        command = request.command.strip().lower()
        if command not in ('forward', 'backward', 'left', 'right', 'stop'):
            response.success, response.message = False, 'command must be forward, backward, left, right or stop'
            return response
        if not self.busy.acquire(blocking=False):
            response.success, response.message = False, 'motion controller busy'
            return response
        try:
            if command == 'stop':
                self.driver.stop()
                response.success, response.message = True, 'stopped'
            elif not self.localized():
                response.success, response.message = False, 'localization lost, refusing to move'
            else:
                duration = clamp(request.duration or self.min_pulse, 0.05, max(self.max_forward_pulse, self.max_turn_pulse))
                response.success = self.pulse(command, duration)
                response.message = 'done' if response.success else 'interrupted: localization lost'
        finally:
            self.busy.release()
        return response

    def on_goal(self, _):
        return GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT

    def execute(self, goal_handle):
        if not self.busy.acquire(blocking=False):
            goal_handle.abort()
            return MoveToWaypoint.Result(success=False, message='motion controller busy')
        try:
            success, message = self.move_to(goal_handle)
        finally:
            self.driver.stop()
            self.busy.release()
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return MoveToWaypoint.Result(success=success, message=message)

    def move_to(self, goal_handle):
        goal = goal_handle.request
        tolerance = goal.tolerance or self.position_tolerance
        feedback = MoveToWaypoint.Feedback()
        failures, pulses, last_pulse_end = 0, 0, 0.0
        while pulses < self.max_pulses:
            if goal_handle.is_cancel_requested:
                return False, 'canceled'
            pose = self.wait_for_pose(last_pulse_end + self.settle_time, self.pose_timeout)
            if pose is None:
                self.driver.stop()
                feedback.state = 'localization_lost'
                goal_handle.publish_feedback(feedback)
                pose = self.wait_for_pose(last_pulse_end, self.lost_abort_after)
                if pose is None:
                    return False, 'localization lost'
                last_pulse_end = time.monotonic()
                continue
            dx, dy = goal.x - pose.x, goal.y - pose.y
            distance = math.hypot(dx, dy)
            heading = (math.cos(pose.theta), math.sin(pose.theta))
            # the robot turns around its body, not around the reference point (gripper) in front of it:
            # aim from the body, so that after the turn the waypoint lies on the line the gripper walks along
            body = (pose.x - self.reference_offset * heading[0], pose.y - self.reference_offset * heading[1])
            bx, by = goal.x - body[0], goal.y - body[1]
            bearing = math.atan2(by, bx) if math.hypot(bx, by) > 1e-3 else pose.theta
            # walking backwards: steer the rear of the robot towards the waypoint
            facing = pose.theta + (math.pi if goal.backward else 0.0)
            error = wrap_angle(bearing - facing)
            if goal.backward:
                # walking backwards the body passes the waypoint before the gripper does; what matters is that
                # the waypoint lies on the walking line, in front of or behind the body
                error -= math.pi * round(error / math.pi)
            along = dx * heading[0] + dy * heading[1]  # signed distance in walking direction
            feedback.distance, feedback.heading_error, feedback.pulses = distance, error, pulses
            if distance <= tolerance:
                feedback.state = 'reached'
                goal_handle.publish_feedback(feedback)
                return True, f'reached after {pulses} pulses'
            if abs(error) > math.radians(150) and distance < self.backward_distance:
                # just overshot: step the other way instead of turning around
                command = 'forward' if along > 0 else 'backward'
                duration = clamp(abs(along) / self.forward_speed, self.min_pulse, self.max_forward_pulse)
            elif abs(error) > self.heading_tolerance or (abs(along) < tolerance and abs(error) > math.radians(3)):
                # second case: the waypoint is beside the gripper, walking would not bring it closer
                command = 'left' if error > 0 else 'right'
                duration = clamp(abs(error) / self.turn_rate, self.min_pulse, self.max_turn_pulse)
            else:
                # aligned: the waypoint is ahead of (or, walking backwards, behind) the gripper on its line
                command = 'forward' if along > 0 else 'backward'
                duration = clamp(max(abs(along), 0.005) / self.forward_speed, self.min_pulse, self.max_forward_pulse)
            if command in ('forward', 'backward') and self.body_radius > 0:
                sign = 1.0 if command == 'forward' else -1.0
                step = self.forward_speed * duration * self.body_speed_factor
                allowed = self.allowed_body_step(body, (sign * heading[0], sign * heading[1]), step)
                if allowed < step:
                    if allowed < self.forward_speed * self.min_pulse * self.body_speed_factor:
                        return False, 'stopped: the body zone would touch the field'
                    duration = allowed / (self.forward_speed * self.body_speed_factor)
            feedback.state = command
            goal_handle.publish_feedback(feedback)
            self.get_logger().debug(f'{command} {duration:.2f}s  error={math.degrees(error):.0f}deg '
                                    f'along={along:.3f} dist={distance:.3f}')
            start = (pose.x, pose.y, pose.theta)
            if not self.pulse(command, duration):
                last_pulse_end = time.monotonic()
                continue
            pulses += 1
            last_pulse_end = time.monotonic()
            after = self.wait_for_pose(last_pulse_end + self.settle_time, self.pose_timeout + self.settle_time)
            if after is None:
                continue
            if self.verify(command, duration, start, after):
                failures = 0
            else:
                failures += 1
                self.get_logger().warning(f'{command} pulse had no measurable effect ({failures}/{self.max_failed_pulses})')
                if failures >= self.max_failed_pulses:
                    return False, f'robot does not respond to {command} commands'
        return False, 'pulse limit reached'

    def field_distance(self, p):
        return math.hypot(max(-p[0], 0.0, p[0] - self.field_w), max(-p[1], 0.0, p[1] - self.field_h))

    def allowed_body_step(self, body, direction, step, resolution=0.002):
        """How far the body may walk in direction before its zone would touch the field.
        Moving away from the field is always allowed, even if the zone already touches it."""
        previous = self.field_distance(body)
        for k in range(1, int(step / resolution) + 2):
            travelled = min(k * resolution, step)
            distance = self.field_distance((body[0] + travelled * direction[0], body[1] + travelled * direction[1]))
            if distance < self.body_radius and distance < previous - 1e-9:
                return max(0.0, travelled - resolution)
            previous = distance
        return step

    def verify(self, command, duration, start, pose):
        x0, y0, theta0 = start
        if command in ('forward', 'backward'):
            progress = (pose.x - x0) * math.cos(theta0) + (pose.y - y0) * math.sin(theta0)
            if command == 'backward':
                return -progress > self.min_progress
            if progress > self.min_progress:
                self.forward_speed = self.adapt(self.forward_speed, progress / duration, 0.005, 0.5)
            return progress > self.min_progress
        rotation = wrap_angle(pose.theta - theta0) * (1 if command == 'left' else -1)
        if rotation > math.radians(2):
            self.turn_rate = self.adapt(self.turn_rate, rotation / duration, math.radians(3), math.radians(180))
        return rotation > math.radians(2)

    def adapt(self, current, measured, low, high):
        return clamp((1 - self.adapt_gain) * current + self.adapt_gain * measured, low, high)

    def shutdown(self):
        try:
            self.driver.stop()
        except Exception:
            pass


def main():
    run(MotionControllerNode, multithreaded=True)
