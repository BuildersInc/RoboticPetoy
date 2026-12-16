import json
import math
import os
import threading
import time
from collections import deque

import numpy as np
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node

from petoi_nav.common import declare_field_parameters, run
from petoi_nav.drivers import create_driver
from petoi_nav.field import wrap_angle
from petoi_nav_interfaces.action import MoveToWaypoint
from petoi_nav_interfaces.msg import RobotPose2D
from petoi_nav_interfaces.srv import MotionStep
from std_msgs.msg import Float32, String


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
        self.face_tolerance = math.radians(p('face_tolerance_deg', 10.0))  # turn_only goals: front to the point
        self.forward_speed = p('forward_speed', 0.05)
        self.turn_rate = math.radians(p('turn_rate_deg', 30.0))
        self.min_pulse = p('min_pulse', 0.3)
        self.max_forward_pulse = p('max_forward_pulse', 1.5)
        self.max_turn_pulse = p('max_turn_pulse', 1.5)
        self.adapt_gain = p('adapt_gain', 0.3)
        self.min_progress = p('min_progress', 0.005)
        self.max_failed_pulses = p('max_failed_pulses', 4)
        self.max_pulses = p('max_pulses', 60)
        self.max_time = p('max_waypoint_time', 120.0)  # s per waypoint, then give up (the navigator replans)
        self.backward_distance = p('backward_distance', 0.05)
        # close to the waypoint: slower gait (crawl) and only part of the remaining way per step, then measure again
        self.slow_distance = p('slow_distance_m', 0.08)
        self.slow_forward_speed = p('slow_forward_speed', 0.025)  # initial estimate, adapted like forward_speed
        self.slow_step_fraction = p('slow_step_fraction', 0.7)
        self.slow_turn_fraction = p('slow_turn_fraction', 0.8)
        self.slow_max_pulse = p('slow_max_pulse', 0.8)
        # single steps: every move is one short command, then the robot stands still and the camera measures where
        # it is before the next one. A step never walks further than step.fraction of the remaining way, counting
        # that the robot keeps moving step.lag s after the stop (so it does not shoot past the waypoint).
        self.single_step = p('step.enabled', True)
        self.step_max_pulse = p('step.max_pulse', 0.5)
        self.step_max_turn = p('step.max_turn_pulse', 0.6)
        self.step_fraction = p('step.fraction', 0.6)
        self.step_turn_fraction = p('step.turn_fraction', 0.7)
        self.step_lag = p('step.lag', 0.2)
        # distance from the turning center (body) to the pose reference (gripper); must match the localization
        self.reference_offset = p('reference_offset_m', 0.0)
        # zone around the marker centre (body) that must never touch the field; 0 = no check
        self.body_radius = p('body_radius_m', 0.0)
        self.body_speed_factor = p('body_check_speed_factor', 1.3)  # assume the step may be this much longer
        self.field_w, self.field_h = declare_field_parameters(self)[:2]
        # fine positioning of precise (final) goals: averaged measurements while standing still and single small
        # steps whose effect is learned, so that the gripper lands repeatably on the goal
        self.precise_tolerance = p('fine.tolerance_m', 0.01)
        self.fine_settle = p('fine.settle_time', 0.6)        # wait after a step until the robot stands still
        self.fine_measure = p('fine.measure_time', 0.5)      # then average the pose over this time
        self.fine_min_samples = p('fine.min_samples', 5)
        self.fine_max_steps = p('fine.max_steps', 15)
        self.fine_patience = p('fine.patience', 4)           # stop after this many steps without a new best
        self.fine_min_gain = p('fine.min_gain_m', 0.002)     # a step must be expected to gain at least this
        self.fine_step_penalty = p('fine.step_penalty_m', 0.002)  # cost of a second step in the look-ahead
        self.fine_min_pulse = p('fine.min_pulse', 0.05)
        # a fine step that pushes the body zone 1 mm further onto the field must gain this many mm of accuracy
        self.fine_field_weight = p('fine.field_weight', 2.0)
        self.fine_max_pulse = p('fine.max_pulse', 0.8)
        self.fine_gain = p('fine.adapt_gain', 0.5)
        self.fine_model_file = p('fine.model_file', '~/.ros/petoi_fine_steps.json')
        # what one fine step does: effect = rate * (pulse duration + lag); the robot keeps moving for 'lag' seconds
        # after the stop command (gait cycle, bridge latency). Learned from every step and saved to fine.model_file.
        lag = p('fine.lag', 0.25)
        turn_rate = math.radians(p('fine.turn_rate_deg', 30.0))
        self.fine_model = {
            'forward': {'rate': p('fine.forward_rate', 0.025), 'lag': lag, 'history': []},  # crawl, m/s
            'backward': {'rate': p('fine.backward_rate', 0.04), 'lag': lag, 'history': []},
            'left': {'rate': turn_rate, 'lag': lag, 'history': []},  # rad/s
            'right': {'rate': turn_rate, 'lag': lag, 'history': []},
        }
        self.load_fine_model()
        # WiFi link to the robot (measured by the bridge): wait while it is slow, wait until the robot confirmed
        # the stop before measuring, and learn from the time the robot really walked
        self.link_enabled = p('link.enabled', True)
        self.max_latency = p('link.max_latency', 0.8)        # s round trip: above this no new step is started
        self.fine_max_latency = p('link.fine_max_latency', 0.5)  # stricter for fine steps (shortest step ~ latency)
        self.link_wait = p('link.wait_timeout', 30.0)         # give up waiting for a usable link after this
        self.confirm_timeout = p('link.confirm_timeout', 8.0)  # wait this long for the robot to confirm a command
        self.link_stale = p('link.stale_after', 2.0)          # no latency message for this long: no link info
        # robot-timed pulses: the robot walks the duration itself and stops by itself (firmware task queue), so the
        # WiFi only delays the start. Then a slow link does not matter, only a broken one (waits only while down).
        self.robot_timed = p('link.robot_timed', True)
        self.down_latency = p('link.down_latency', 5.0)       # s round trip: link counts as down
        self.latency, self.latency_time = None, 0.0
        self.executed = deque(maxlen=50)  # (monotonic time, bridge command) confirmed by the robot
        self.pulse_end = 0.0              # when the robot stopped (stop confirmed), or the stop was sent
        self.executed_duration = None     # how long the robot really walked in the last pulse (s)
        self.create_subscription(Float32, p('link.latency_topic', '/bittle_01/latency'), self.on_latency, 10)
        self.create_subscription(String, p('link.executed_topic', '/bittle_01/executed'),
                                 lambda m: self.executed.append((time.monotonic(), m.data)), 10)
        self.final = None
        self.samples = deque(maxlen=200)  # (monotonic time, x, y, theta) of valid poses
        # heartbeat: what the controller is doing right now, logged regularly while it works
        self.activity, self.activity_since, self.goal_text = 'idle', time.monotonic(), ''
        self.status_period = p('status_period', 2.0)   # s between status lines while a goal runs
        self.stall_warning = p('stall_warning', 15.0)  # s in the same state: logged as a warning

        self.group = ReentrantCallbackGroup()
        self.create_timer(self.status_period, self.log_status, callback_group=self.group)
        self.pose = None
        self.last_valid = 0.0
        self.busy = threading.Lock()
        self.create_subscription(RobotPose2D, 'robot/pose', self.on_pose, 10, callback_group=self.group)
        self.create_service(MotionStep, 'motion/step', self.on_step, callback_group=self.group)
        self.server = ActionServer(self, MoveToWaypoint, 'motion/move_to_waypoint', self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                                   callback_group=self.group)

    def on_pose(self, msg):
        # keep the last valid pose: single frames without a detection (motion blur, a missed ROI)
        # must not count as 'lost'; lost means no valid pose for pose_timeout
        if msg.valid:
            self.pose = msg
            self.last_valid = time.monotonic()
            self.samples.append((self.last_valid, msg.x, msg.y, msg.theta))

    def localized(self):
        return self.pose is not None and time.monotonic() - self.last_valid < self.pose_timeout

    def doing(self, text):
        if text != self.activity:
            self.activity, self.activity_since = text, time.monotonic()

    def log_status(self):
        if not self.busy.locked():
            return
        now = time.monotonic()
        age = now - self.activity_since
        pose_age = now - self.last_valid if self.pose is not None else math.inf
        latency = self.current_latency()
        link = ((f'link {latency:.2f} s' if latency < 50 else 'link DOWN') if self.link_active() else
                'link: no data from the bridge' if self.link_enabled else 'link: off')
        last = self.executed[-1] if self.executed else None
        robot = f'last robot confirmation {last[1]} {now - last[0]:.0f} s ago' if last else 'no robot confirmation yet'
        text = (f'[status] {self.goal_text}: {self.activity} for {age:.0f} s | pose {pose_age:.1f} s old | {link} | '
                f'{robot}')
        if age > self.stall_warning:
            self.get_logger().warning(text + ' -> NO PROGRESS')
        else:
            self.get_logger().info(text)

    def wait_for_pose(self, after, timeout):
        self.doing('waiting for a fresh pose from the camera')
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.localized() and self.last_valid >= after:
                return self.pose
            time.sleep(0.02)
        return None

    def on_latency(self, msg):
        self.latency, self.latency_time = float(msg.data), time.monotonic()

    def link_active(self):
        """The bridge reports the link (once it sent anything; without a bridge the old behaviour is used)."""
        return self.link_enabled and self.latency is not None

    def current_latency(self):
        if not self.link_active():
            return 0.0
        if time.monotonic() - self.latency_time > self.link_stale:
            return math.inf  # no news from the bridge (e.g. reconnecting): the link counts as down
        return self.latency

    def wait_for_link(self, max_latency):
        """True as soon as the round trip to the robot is below max_latency (immediately without link info)."""
        deadline = time.monotonic() + self.link_wait
        logged = False
        while self.link_active() and self.current_latency() > max_latency:
            latency = self.current_latency()
            state = 'down (bridge reconnecting)' if latency > 50 else f'slow (round trip {latency:.1f} s)'
            self.doing(f'waiting for the WiFi link: {state}')
            if not logged:
                self.get_logger().info(f'link to the robot {state}, waiting')
                logged = True
            if time.monotonic() > deadline:
                self.get_logger().warning(f'link to the robot still slow after {self.link_wait:.0f} s')
                return False
            self.driver.stop()
            time.sleep(0.1)
        if logged:
            self.get_logger().info(f'link ok again ({self.current_latency():.2f} s)')
        return True

    def confirmed(self, after, stop):
        """Time of the first move (stop=False) or stop (stop=True) confirmation after 'after', or None."""
        for t, command in list(self.executed):
            if t >= after and (command == 'kup') == stop:
                return t
        return None

    def use_robot_timing(self):
        return self.robot_timed and self.link_active()

    def timed_pulse(self, command, duration, slow):
        """The robot walks duration by itself. The bridge reports the start (move confirmed) and the end."""
        if not (self.localized() and self.wait_for_link(self.down_latency)):
            self.pulse_end = time.monotonic()
            return False
        sent = time.monotonic()
        if not self.driver.timed_pulse(command, duration, slow):
            return None
        self.doing(f'{command} pulse {duration:.2f} s (timed by the robot), waiting for the start')
        moved = stopped = None
        while time.monotonic() < sent + self.confirm_timeout + duration:
            moved = moved or self.confirmed(sent, stop=False)
            if moved is not None:
                self.doing(f'{command} pulse {duration:.2f} s (timed by the robot) running')
                stopped = self.confirmed(moved, stop=True)
                if stopped is not None:
                    break
            elif time.monotonic() > sent + self.confirm_timeout:
                break
            time.sleep(0.02)
        if moved is None:
            self.get_logger().warning(f'{command} pulse not confirmed by the robot within {self.confirm_timeout:.0f} s')
        elif stopped is None:
            self.get_logger().warning('the robot did not report the end of the pulse in time')
        self.pulse_end = stopped or time.monotonic()
        self.executed_duration = duration if stopped is not None else None
        return self.localized()  # an unconfirmed pulse is not fatal: the next measurement shows what happened

    def pulse(self, command, duration, slow=False, max_latency=None):
        """Walk/turn for duration. With link info from the bridge: the move is kept up until the robot confirmed it
        (the bridge sends the stop only after that anyway), then the stop is sent until the robot confirmed it.
        Sets pulse_end (robot stopped) and executed_duration (time between the two confirmations)."""
        self.executed_duration = None
        if command != 'stop' and self.use_robot_timing():
            ok = self.timed_pulse(command, duration, slow)
            if ok is not None:
                return ok
        if command != 'stop' and not (self.localized() and self.wait_for_link(max_latency or self.max_latency)):
            self.driver.stop()
            self.pulse_end = time.monotonic()
            return False
        link = self.link_active()
        sent = time.monotonic()
        end, period = sent + duration, 1.0 / self.command_rate
        ok, moved = True, None
        self.doing(f'{command} pulse {duration:.2f} s')
        while True:
            now = time.monotonic()
            if link and moved is None:
                moved = self.confirmed(sent, stop=False)
                if now >= end:
                    self.doing(f'waiting for the robot to confirm {command}')
            if now >= end and (not link or moved is not None or now > sent + self.confirm_timeout):
                break
            if not self.localized():
                ok = False
                break
            self.driver.move(command, slow)
            time.sleep(period)
        stop_sent = time.monotonic()
        stopped = None
        self.doing('waiting for the robot to confirm the stop' if link else 'stopping')
        for k in range(int(self.confirm_timeout * self.command_rate) if link else 3):
            self.driver.stop()
            time.sleep(period)
            if link:
                stopped = self.confirmed(max(moved or sent, sent), stop=True)
                if stopped is not None:
                    break
        if link and stopped is None:
            self.get_logger().warning('the robot did not confirm the stop in time')
        self.pulse_end = stopped or time.monotonic()
        if moved is not None and stopped is not None:
            self.executed_duration = stopped - moved
            if self.executed_duration > duration + 0.5:
                self.get_logger().info(f'{command}: commanded {duration:.2f} s, the robot walked about '
                                       f'{self.executed_duration:.2f} s (latency)')
        elif not link:
            self.pulse_end = stop_sent
        return ok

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
        self.final = None
        request = goal_handle.request
        self.goal_text = (f'turn to ({request.x:.2f}, {request.y:.2f})' if request.turn_only else
                          f'{"precise " if request.precise else ""}waypoint ({request.x:.2f}, {request.y:.2f})'
                          f'{" backwards" if request.backward else ""}')
        self.doing('starting')
        try:
            success, message = self.move_to(goal_handle)
        finally:
            self.driver.stop()
            self.doing('idle')
            self.busy.release()
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        result = MoveToWaypoint.Result(success=success, message=message)
        final = self.final or ((self.pose.x, self.pose.y) if self.pose is not None else None)
        if final is not None:
            request = goal_handle.request
            result.final_x, result.final_y = float(final[0]), float(final[1])
            result.final_error = math.hypot(request.x - final[0], request.y - final[1])
        return result

    def move_to(self, goal_handle):
        goal = goal_handle.request
        if goal.turn_only:
            return self.turn_to(goal_handle)
        tolerance = goal.tolerance or self.position_tolerance
        feedback = MoveToWaypoint.Feedback()
        failures, pulses, last_pulse_end = 0, 0, 0.0
        deadline = time.monotonic() + self.max_time
        while pulses < self.max_pulses:
            if goal_handle.is_cancel_requested:
                return False, 'canceled'
            if time.monotonic() > deadline:
                return False, f'waypoint not reached within {self.max_time:.0f} s'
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
                if goal.precise:
                    return self.fine_position(goal_handle, goal, pulses)
                feedback.state = 'reached'
                goal_handle.publish_feedback(feedback)
                return True, f'reached after {pulses} pulses'
            # close to the waypoint: approach in smaller steps (and crawl forwards) to avoid overshooting
            slow = distance < self.slow_distance
            fraction = self.slow_step_fraction if slow else 1.0
            max_walk = self.slow_max_pulse if slow else self.max_forward_pulse
            if abs(error) > math.radians(150) and distance < self.backward_distance:
                # just overshot: step the other way instead of turning around
                command = 'forward' if along > 0 else 'backward'
                slow, duration = self.walk_step(command, slow, abs(along), fraction, max_walk)
            elif abs(error) > self.heading_tolerance or (abs(along) < tolerance and abs(error) > math.radians(3)):
                # second case: the waypoint is beside the gripper, walking would not bring it closer
                command = 'left' if error > 0 else 'right'
                turn_fraction = self.slow_turn_fraction if slow else 1.0
                if self.single_step:
                    turn_fraction = min(turn_fraction, self.step_turn_fraction)
                    duration = clamp(turn_fraction * abs(error) / self.turn_rate - self.step_lag,
                                     self.min_pulse, min(self.max_turn_pulse, self.step_max_turn))
                else:
                    duration = clamp(turn_fraction * abs(error) / self.turn_rate, self.min_pulse, self.max_turn_pulse)
            else:
                # aligned: the waypoint is ahead of (or, walking backwards, behind) the gripper on its line
                command = 'forward' if along > 0 else 'backward'
                slow, duration = self.walk_step(command, slow, max(abs(along), 0.005), fraction, max_walk)
            if duration is None:
                # even the smallest step would walk past the waypoint
                if goal.precise:
                    return self.fine_position(goal_handle, goal, pulses)
                if distance <= 2 * tolerance:
                    return True, f'reached after {pulses} pulses ({distance * 100:.1f} cm, a step would overshoot)'
                duration = self.min_pulse
            if command in ('forward', 'backward') and self.body_radius > 0 and not goal.allow_field:
                sign = 1.0 if command == 'forward' else -1.0
                speed = self.walk_speed(command, slow)
                step = speed * duration * self.body_speed_factor
                allowed = self.allowed_body_step(body, (sign * heading[0], sign * heading[1]), step)
                if allowed < step:
                    if allowed >= speed * self.min_pulse * self.body_speed_factor:
                        # walk only up to the field and measure again: maybe the goal is reached from there
                        duration = allowed / (speed * self.body_speed_factor)
                    else:
                        # the goal cannot be reached without the body zone touching the field: no abort,
                        # walk on with the normal step and leave the field as soon as possible
                        self.get_logger().info('body zone touches the field to reach the waypoint, continuing',
                                               throttle_duration_sec=5.0)
            crawl = slow and command == 'forward'
            feedback.state = command
            goal_handle.publish_feedback(feedback)
            self.get_logger().debug(f'{command}{" slow" if crawl else ""} {duration:.2f}s  error={math.degrees(error):.0f}deg '
                                    f'along={along:.3f} dist={distance:.3f}')
            start = (pose.x, pose.y, pose.theta)
            if not self.pulse(command, duration, crawl):
                last_pulse_end = self.pulse_end
                continue
            pulses += 1
            last_pulse_end = self.pulse_end  # stop confirmed by the robot, not just sent
            after = self.wait_for_pose(last_pulse_end + self.settle_time, self.pose_timeout + self.settle_time)
            if after is None:
                continue
            if self.verify(command, self.executed_duration or duration, start, after, crawl):
                failures = 0
            else:
                failures += 1
                self.get_logger().warning(f'{command} pulse had no measurable effect ({failures}/{self.max_failed_pulses})')
                if failures >= self.max_failed_pulses:
                    return False, f'robot does not respond to {command} commands'
        return False, 'pulse limit reached'

    # ---------------------------------------------------------------- fine positioning

    def measure(self, after):
        """Average pose of the samples taken after 'after' + fine.settle_time (robot standing still)."""
        start = after + self.fine_settle
        deadline = start + self.fine_measure + self.pose_timeout + 1.0
        self.doing('fine positioning: standing still and measuring')
        while True:
            now = time.monotonic()
            window = [s for s in list(self.samples) if s[0] >= start]
            if now >= start + self.fine_measure and len(window) >= self.fine_min_samples:
                break
            if now > deadline:
                if len(window) < 2:
                    return None
                break
            time.sleep(0.02)
        xs, ys, thetas = (np.array([s[i] for s in window]) for i in (1, 2, 3))
        theta = math.atan2(np.sin(thetas).mean(), np.cos(thetas).mean())
        spread = float(np.hypot(xs.std(), ys.std()))
        return float(xs.mean()), float(ys.mean()), theta, spread

    def fine_effect(self, command, duration):
        model = self.fine_model[command]
        # with link info the robot walks at least about one round trip (the stop waits for the move confirmation)
        # (fine steps only start when the round trip is below fine_max_latency)
        latency = 0.0 if self.use_robot_timing() else min(self.current_latency(), self.fine_max_latency)
        return model['rate'] * (max(duration, latency) + model['lag'])

    def fine_action(self, pose, goal, command):
        """Pulse duration for command that is expected to bring the gripper closest to the goal, or None."""
        x, y, theta = pose[:3]
        if command in ('forward', 'backward'):
            along = (goal.x - x) * math.cos(theta) + (goal.y - y) * math.sin(theta)
            wanted = along if command == 'forward' else -along
        else:
            # turning swings the gripper on a circle around the body: closest to the goal towards body -> goal
            bx, by = x - self.reference_offset * math.cos(theta), y - self.reference_offset * math.sin(theta)
            angle = wrap_angle(math.atan2(goal.y - by, goal.x - bx) - theta)
            wanted = angle if command == 'left' else -angle
        if wanted <= 0:
            return None
        model = self.fine_model[command]
        return clamp(wanted / model['rate'] - model['lag'], self.fine_min_pulse, self.fine_max_pulse)

    def predict(self, pose, command, duration):
        """Gripper pose after a fine step: walking moves it along the heading, turning swings it around the body."""
        x, y, theta = pose[:3]
        effect = self.fine_effect(command, duration)
        if command in ('forward', 'backward'):
            sign = 1.0 if command == 'forward' else -1.0
            return x + sign * effect * math.cos(theta), y + sign * effect * math.sin(theta), theta
        bx, by = x - self.reference_offset * math.cos(theta), y - self.reference_offset * math.sin(theta)
        theta = wrap_angle(theta + (effect if command == 'left' else -effect))
        return bx + self.reference_offset * math.cos(theta), by + self.reference_offset * math.sin(theta), theta

    def fine_field_cost(self, pose, after, allow_field):
        """Soft limit: cost (m) of a step that brings the body zone (further) onto the field. Never forbidden,
        only weighed against the gain in accuracy, so that the robot is on the field as little as possible."""
        if self.body_radius <= 0 or allow_field:
            return 0.0
        def intrusion(p):
            body = (p[0] - self.reference_offset * math.cos(p[2]), p[1] - self.reference_offset * math.sin(p[2]))
            return max(0.0, self.body_radius - self.field_distance(body))
        return self.fine_field_weight * max(0.0, intrusion(after) - intrusion(pose))

    def fine_options(self, pose, goal, allow_field):
        for command in self.fine_model:
            duration = self.fine_action(pose, goal, command)
            if duration is not None:
                yield command, duration

    def choose_fine_step(self, pose, goal, allow_field):
        """Best first step of all one- and two-step sequences; None if no step is expected to help."""
        distance = math.hypot(goal.x - pose[0], goal.y - pose[1])
        best, best_score = None, distance - self.fine_min_gain
        for first, duration in self.fine_options(pose, goal, allow_field):
            p1 = self.predict(pose, first, duration)
            field1 = self.fine_field_cost(pose, p1, allow_field)
            score = math.hypot(goal.x - p1[0], goal.y - p1[1]) + field1
            for second, duration2 in self.fine_options(p1, goal, allow_field):
                p2 = self.predict(p1, second, duration2)
                score = min(score, math.hypot(goal.x - p2[0], goal.y - p2[1]) + self.fine_step_penalty + field1
                            + self.fine_field_cost(p1, p2, allow_field))
            if score < best_score:
                best, best_score = (first, duration), score
        return best

    def learn_fine_step(self, command, duration, before, after):
        model = self.fine_model[command]
        if command in ('forward', 'backward'):
            moved = (after[0] - before[0]) * math.cos(before[2]) + (after[1] - before[1]) * math.sin(before[2])
            effect, detectable = moved * (1 if command == 'forward' else -1), 0.002
        else:
            effect = wrap_angle(after[2] - before[2]) * (1 if command == 'left' else -1)
            detectable = math.radians(1.5)
        if effect <= detectable:
            # no measurable effect: the robot needs longer pulses than the model says
            model['lag'] = clamp(model['lag'] * 0.7 - 0.02, -self.fine_min_pulse * 0.5, 1.0)
            return False
        history = (model['history'] + [(duration, effect)])[-10:]
        model['history'] = history
        durations = np.array([h[0] for h in history])
        effects = np.array([h[1] for h in history])
        if len(history) >= 3 and durations.std() > 0.05:
            # several pulse lengths seen: fit effect = rate * duration + offset
            slope, offset = np.polyfit(durations, effects, 1)
            if slope > 0:
                rate = (1 - self.fine_gain) * model['rate'] + self.fine_gain * slope
                model['rate'] = float(rate)
                model['lag'] = float(clamp(offset / rate, 0.0, 1.0))
                return True
        # only similar pulse lengths so far: the rate stays, the lag (constant part) is adapted
        lag = effect / model['rate'] - duration
        model['lag'] = float(clamp((1 - self.fine_gain) * model['lag'] + self.fine_gain * lag, 0.0, 1.0))
        return True

    def fine_position(self, goal_handle, goal, pulses):
        tolerance = goal.precise_tolerance or self.precise_tolerance
        feedback = MoveToWaypoint.Feedback()
        pose = self.measure(time.monotonic())  # the last normal step may still be settling
        if pose is None:
            return False, 'localization lost during fine positioning'
        best, since_best, steps = math.inf, 0, 0
        try:
            while True:
                distance = math.hypot(goal.x - pose[0], goal.y - pose[1])
                self.final = pose[:2]
                feedback.distance, feedback.pulses = distance, pulses + steps
                if distance < best - 1e-4:
                    best, since_best = distance, 0
                else:
                    since_best += 1
                if distance <= tolerance:
                    feedback.state = 'reached'
                    goal_handle.publish_feedback(feedback)
                    return True, f'reached precisely: {distance * 1000:.0f} mm after {steps} fine steps'
                choice = self.choose_fine_step(pose, goal, goal.allow_field)
                command, duration = choice or (None, 0.0)
                if command is None or steps >= self.fine_max_steps or since_best >= self.fine_patience:
                    reason = ('no step brings it closer' if command is None else
                              'step limit' if steps >= self.fine_max_steps else 'no more improvement')
                    feedback.state = 'reached'
                    goal_handle.publish_feedback(feedback)
                    return True, (f'reached {distance * 1000:.0f} mm from the goal (fine tolerance '
                                  f'{tolerance * 1000:.0f} mm, {reason}) after {steps} fine steps')
                if goal_handle.is_cancel_requested:
                    return False, 'canceled'
                feedback.state = f'fine_{command}'
                goal_handle.publish_feedback(feedback)
                self.get_logger().info(f'fine: {distance * 1000:.1f} mm (spread {pose[3] * 1000:.1f} mm) -> {command} '
                                       f'{duration:.2f}s')
                if not self.pulse(command, duration, slow=command == 'forward', max_latency=self.fine_max_latency):
                    after = self.measure(self.pulse_end)
                    if after is None:
                        return False, 'localization lost during fine positioning'
                    pose = after
                    continue
                steps += 1
                after = self.measure(self.pulse_end)
                if after is None:
                    return False, 'localization lost during fine positioning'
                # learn from the time the robot really walked (latency makes short pulses longer)
                self.learn_fine_step(command, self.executed_duration or duration, pose, after)
                pose = after
        finally:
            self.save_fine_model()

    def load_fine_model(self):
        path = os.path.expanduser(self.fine_model_file) if self.fine_model_file else ''
        if not path or not os.path.exists(path):
            return
        try:
            with open(path) as file:
                data = json.load(file)
            for command, values in data.items():
                if command in self.fine_model:
                    self.fine_model[command].update(rate=float(values['rate']), lag=float(values['lag']),
                                                    history=[tuple(h) for h in values.get('history', [])][-10:])
            self.get_logger().info(f'fine step model loaded from {self.fine_model_file}')
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'cannot read {self.fine_model_file}: {exc}')

    def save_fine_model(self):
        if not self.fine_model_file:
            return
        try:
            path = os.path.expanduser(self.fine_model_file)
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            with open(path, 'w') as file:
                json.dump(self.fine_model, file, indent=1)
        except OSError as exc:
            self.get_logger().warning(f'cannot save {self.fine_model_file}: {exc}')

    # ---------------------------------------------------------------- body zone

    def turn_to(self, goal_handle):
        """Turn on the spot until the front (body -> gripper) points to the goal point."""
        goal = goal_handle.request
        feedback = MoveToWaypoint.Feedback()
        last_pulse_end = 0.0
        for pulses in range(self.max_pulses):
            if goal_handle.is_cancel_requested:
                return False, 'canceled'
            pose = self.wait_for_pose(last_pulse_end + self.settle_time, self.lost_abort_after)
            if pose is None:
                return False, 'localization lost'
            body = (pose.x - self.reference_offset * math.cos(pose.theta),
                    pose.y - self.reference_offset * math.sin(pose.theta))
            if math.hypot(goal.x - body[0], goal.y - body[1]) < 1e-3:
                return True, 'standing on the point'
            error = wrap_angle(math.atan2(goal.y - body[1], goal.x - body[0]) - pose.theta)
            feedback.heading_error, feedback.pulses = error, pulses
            if abs(error) <= self.face_tolerance:
                feedback.state = 'reached'
                goal_handle.publish_feedback(feedback)
                return True, f'facing the point ({math.degrees(error):.0f} deg) after {pulses} pulses'
            command = 'left' if error > 0 else 'right'
            feedback.state = command
            goal_handle.publish_feedback(feedback)
            if self.single_step:
                duration = clamp(self.step_turn_fraction * abs(error) / self.turn_rate - self.step_lag,
                                 self.min_pulse, min(self.max_turn_pulse, self.step_max_turn))
            else:
                duration = clamp(abs(error) / self.turn_rate, self.min_pulse, self.max_turn_pulse)
            start = (pose.x, pose.y, pose.theta)
            ok = self.pulse(command, duration)
            last_pulse_end = self.pulse_end
            if ok:
                after = self.wait_for_pose(last_pulse_end + self.settle_time, self.pose_timeout + self.settle_time)
                if after is not None:
                    self.verify(command, self.executed_duration or duration, start, after)
        return False, 'pulse limit reached while turning'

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

    def step_effect(self, command, slow, duration):
        """Expected way of one straight step (m); with single steps the robot walks on for step.lag s."""
        return self.walk_speed(command, slow) * (duration + (self.step_lag if self.single_step else 0.0))

    def walk_step(self, command, slow, remaining, fraction, max_walk):
        """(slow, duration) of a straight step towards a point 'remaining' m ahead/behind. Single steps: at most
        step.fraction of the way, crawling if a walking step would be too long; duration None if even the
        smallest step would go past the point."""
        if not self.single_step:
            return slow, clamp(fraction * remaining / self.walk_speed(command, slow), self.min_pulse, max_walk)
        wanted = min(fraction, self.step_fraction) * remaining
        options = [slow] + ([True] if command == 'forward' and not slow else [])
        # first choice: a gait whose shortest step stays within the wanted part; else the smallest step that
        # still stays before the point (crawling)
        fitting = [c for c in options if self.step_effect(command, c, self.min_pulse) <= wanted] or \
            [c for c in options[::-1] if self.step_effect(command, c, self.min_pulse) <= remaining]
        if not fitting:
            return slow, None
        crawl = fitting[0]
        duration = wanted / self.walk_speed(command, crawl) - self.step_lag
        limit = min(self.slow_max_pulse if crawl else max_walk, self.step_max_pulse)
        return crawl, clamp(duration, self.min_pulse, limit)

    def walk_speed(self, command, slow):
        """Expected speed of a straight step; only forwards has a slower gait (crawl)."""
        return self.slow_forward_speed if slow and command == 'forward' else self.forward_speed

    def verify(self, command, duration, start, pose, crawl=False):
        x0, y0, theta0 = start
        if self.single_step:
            duration += self.step_lag  # the robot walks on after the stop: speed = way / (pulse + lag)
        if command in ('forward', 'backward'):
            progress = (pose.x - x0) * math.cos(theta0) + (pose.y - y0) * math.sin(theta0)
            if command == 'backward':
                return -progress > self.min_progress
            if progress > self.min_progress:
                if crawl:
                    self.slow_forward_speed = self.adapt(self.slow_forward_speed, progress / duration, 0.003, 0.5)
                else:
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
