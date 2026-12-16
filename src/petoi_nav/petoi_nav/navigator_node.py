import math
import threading
import time

import numpy as np
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from petoi_nav.common import LATCHED, declare_lattice, run
from petoi_nav.grid import OBSTACLE, corner_cells, crosses_any, walls_from_flat
from petoi_nav_interfaces.action import MoveToWaypoint, NavigateToCell
from petoi_nav_interfaces.msg import GridCell, GridPoint, GridState, NavigationStatus, RobotPose2D
from petoi_nav_interfaces.srv import PlanPath


def segment_distance(p, a, b):
    ab = np.subtract(b, a)
    t = 0.0 if not ab.any() else np.clip(np.dot(np.subtract(p, a), ab) / np.dot(ab, ab), 0.0, 1.0)
    return float(np.linalg.norm(np.subtract(p, np.add(a, t * ab))))


class Abort(Exception):
    pass


class NavigatorNode(Node):
    def __init__(self):
        super().__init__('navigator')
        self.lattice = declare_lattice(self)
        self.rows, self.cols = self.lattice.shape  # navigation nodes, not field cells
        p = lambda name, value: self.declare_parameter(name, value).value
        self.rate = p('loop_rate', 5.0)
        self.goal_tolerance = p('goal_tolerance', 0.03)
        self.waypoint_tolerance = p('waypoint_tolerance', 0.04)
        self.deviation_threshold = p('deviation_threshold', 0.06)
        # beyond deviation_threshold the robot simply walks on from where it is (the motion controller aims at the
        # waypoint after every step anyway), as long as the direct way there crosses no line. Replanned only then,
        # or when it is further off than this.
        self.deviation_replan = p('deviation_replan_m', 0.15)
        self.pose_timeout = p('pose_timeout', 0.5)
        self.lost_abort_after = p('localization_lost_abort_after', 15.0)
        self.max_replans = p('max_replans', 20)
        self.service_timeout = p('service_timeout', 3.0)
        # final goal: the motion controller fine-positions the gripper (averaged measurements, small learned steps)
        self.precise_final = p('precise_final', True)
        # goal radius: the goal counts as reached when the gripper is this close to it (with precise_final the
        # fine positioning stops there; without, the normal approach). goal_tolerance stays the hand-over distance
        # from the normal approach to the fine positioning and is at least the goal radius.
        self.goal_radius = p('goal_radius_m', 0.01)
        self.precise_tolerance = self.goal_radius
        if self.precise_final:
            self.goal_tolerance = max(self.goal_tolerance, self.goal_radius)
        else:
            self.goal_tolerance = self.goal_radius
        self.get_logger().info(f'goal counts as reached within {self.goal_radius * 100:.1f} cm'
                               + (' (fine positioning)' if self.precise_final else ''))
        # after every intermediate waypoint: turn on the spot until the front points to the goal, then plan again
        # from there (the new plan starts from the real position and heading)
        self.face_goal = p('face_goal_between_steps', True)
        self.max_steps = p('max_steps', 40)  # limit for these step-wise replans per goal

        self.group = ReentrantCallbackGroup()
        self.pose = None
        self.pose_time = 0.0
        self.grid = None
        self.walls = []
        self.planned_obstacles = None
        self.active_id = None
        self.status = NavigationStatus(state='idle')
        self.status_lock = threading.Lock()

        self.create_subscription(RobotPose2D, 'robot/pose', self.on_pose, 10, callback_group=self.group)
        self.create_subscription(GridState, 'grid/state', self.on_grid, LATCHED, callback_group=self.group)
        self.create_subscription(GridCell, 'navigation/goal', self.on_goal_topic, 10, callback_group=self.group)
        # goal as integer grid coordinates: x = column, y = row, (0, 0) = bottom left
        self.create_subscription(GridPoint, 'navigation/goal_xy', self.on_goal_xy, 10, callback_group=self.group)
        # exact goal position in field coordinates (m), e.g. the measured stone; planned via the nearest node
        self.create_subscription(Point, 'navigation/goal_position', self.on_goal_position, 10,
                                 callback_group=self.group)
        self.create_subscription(Empty, 'navigation/cancel', self.on_cancel_topic, 10, callback_group=self.group)
        self.status_pub = self.create_publisher(NavigationStatus, 'navigation/status', 10)
        self.path_pub = self.create_publisher(Path, 'navigation/path', LATCHED)
        self.planner = self.create_client(PlanPath, 'planner/plan', callback_group=self.group)
        # at the goal: pick a stone up, or put the held one down (gripper node decides from what it holds)
        self.gripper_at_goal = p('gripper_at_goal', True)
        self.gripper_timeout = p('gripper_timeout', 20.0)
        self.gripper = self.create_client(Trigger, 'gripper/at_goal', callback_group=self.group)
        self.motion = ActionClient(self, MoveToWaypoint, 'motion/move_to_waypoint', callback_group=self.group)
        self.self_client = ActionClient(self, NavigateToCell, 'navigation/navigate_to_cell', callback_group=self.group)
        self.server = ActionServer(self, NavigateToCell, 'navigation/navigate_to_cell', self.execute,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
        self.create_timer(0.5, self.publish_status, callback_group=self.group)
        # heartbeat: what the navigation is doing, logged regularly while a goal runs
        self.beat_info = None  # dict while a goal is active
        self.stall_warning = p('stall_warning', 20.0)  # s without progress: logged as a warning
        self.create_timer(p('status_period', 2.0), self.log_status, callback_group=self.group)

    def on_pose(self, msg):
        # keep the last valid pose: single frames without a detection (motion blur, a missed ROI)
        # must not count as 'lost'; lost means no valid pose for pose_timeout
        if msg.valid:
            self.pose = msg
            self.pose_time = time.monotonic()

    def on_grid(self, msg):
        self.grid = np.array(msg.cells, dtype=np.uint8).reshape(msg.rows, msg.cols)
        self.walls = walls_from_flat(msg.walls)

    def on_goal_xy(self, msg):
        if not (0 <= msg.x < self.cols and 0 <= msg.y < self.rows):
            self.get_logger().warning(f'goal ({msg.x}, {msg.y}) outside the grid: x must be 0..{self.cols - 1}, '
                                      f'y 0..{self.rows - 1}')
            return
        self.get_logger().info(f'goal x={msg.x} y={msg.y} received on navigation/goal_xy')
        self.self_client.send_goal_async(NavigateToCell.Goal(target=GridCell(row=msg.y, col=msg.x)))

    def on_goal_position(self, msg):
        row, col = self.lattice.from_world(msg.x, msg.y)
        self.get_logger().info(f'goal position ({msg.x:.3f}, {msg.y:.3f}) m received, nearest node x={col} y={row}')
        self.self_client.send_goal_async(NavigateToCell.Goal(target=GridCell(row=row, col=col), has_target_position=True,
                                                             target_x=msg.x, target_y=msg.y))

    def on_goal_topic(self, msg):
        self.get_logger().info(f'goal cell ({msg.row}, {msg.col}) received on topic')
        self.self_client.send_goal_async(NavigateToCell.Goal(target=msg))

    def on_cancel_topic(self, _):
        self.active_id = None
        self.set_status('canceled', goal=False, message='canceled by request')
        self.publish_path([])
        self.get_logger().info('navigation canceled')

    def beat(self, **values):
        """Update the heartbeat; progress = other step/state or at least 1 cm closer to the goal."""
        info = self.beat_info
        if info is None:
            return
        now = time.monotonic()
        remaining = values.get('remaining', info.get('remaining'))
        changed = any(info.get(k) != v for k, v in values.items() if k != 'remaining')
        closer = remaining is not None and remaining < info.get('best', math.inf) - 0.01
        info.update(values)
        if closer:
            info['best'] = remaining
        if changed or closer:
            info['progress'] = now

    def log_status(self):
        info = self.beat_info
        if info is None:
            return
        now = time.monotonic()
        idle = now - info['progress']
        remaining = info.get('remaining')
        text = (f'[status] goal {info["goal"]}: {info.get("doing", "?")}'
                + (f', waypoint {info["index"] + 1}/{info["count"]}' if info.get('count') else '')
                + (f', motion: {info["motion"]}' if info.get('motion') else '')
                + (f', {remaining * 100:.1f} cm to go' if remaining is not None else '')
                + f' | running {now - info["start"]:.0f} s, last progress {idle:.0f} s ago')
        if idle > self.stall_warning:
            self.get_logger().warning(text + ' -> NO PROGRESS')
        else:
            self.get_logger().info(text)

    def localized(self):
        return self.pose is not None and time.monotonic() - self.pose_time < self.pose_timeout

    def cell_center(self, cell):
        return self.lattice.to_world(*cell)

    def set_status(self, state, goal=None, replans=None, message=''):
        with self.status_lock:
            self.status.state = state
            self.status.message = message
            if goal is not None:
                self.status.has_goal = goal is not False
                if goal is not False:
                    self.status.goal = GridCell(row=goal[0], col=goal[1])
            if replans is not None:
                self.status.replans = replans
        self.publish_status()

    def publish_status(self):
        with self.status_lock:
            self.status.header.stamp = self.get_clock().now().to_msg()
            self.status_pub.publish(self.status)

    def publish_path(self, points):
        """points: world (x, y) tuples, drawn by the visualization."""
        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'field'
        for x, y in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            msg.poses.append(pose)
        self.path_pub.publish(msg)

    def wait(self, future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > deadline:
                return None
            time.sleep(0.01)
        return future.result()

    def plan(self, goal, goal_xy=None):
        self.beat(doing='planning')
        if not self.planner.wait_for_service(timeout_sec=self.service_timeout):
            raise Abort('planner service not available')
        request = PlanPath.Request(start=GridCell(row=self.pose.cell.row, col=self.pose.cell.col),
                                   start_theta=self.pose.theta, goal=GridCell(row=goal[0], col=goal[1]),
                                   has_start_position=True, start_x=self.pose.x, start_y=self.pose.y)
        if goal_xy is not None:
            request.has_goal_position, request.goal_x, request.goal_y = True, float(goal_xy[0]), float(goal_xy[1])
        response = self.wait(self.planner.call_async(request), self.service_timeout)
        if response is None:
            raise Abort('planner did not answer')
        if not response.success:
            raise Abort(f'planning failed: {response.message}')
        position = (self.pose.x, self.pose.y)
        if response.waypoints:
            # 'outside' strategy: metric waypoints, some of them to be reached walking backwards
            flat = list(response.waypoints)
            n = len(flat) // 2
            backward = list(response.backward) or [False] * n
            allow_field = list(response.allow_field) or [False] * n
            waypoints = [((flat[2 * i], flat[2 * i + 1]), bool(backward[i]), bool(allow_field[i])) for i in range(n)]
            self.get_logger().info(f'plan: {response.message}, {len(waypoints)} waypoints')
        else:
            path = [(c.row, c.col) for c in response.path]
            waypoints = [(p, False, False) for p in self.waypoints_for(path, position)]
        self.planned_obstacles = self.obstacle_mask()
        self.publish_path([position] + [w[0] for w in waypoints])
        return waypoints

    def obstacle_mask(self):
        return None if self.grid is None else (self.grid == OBSTACLE).tobytes()

    def path_blocked(self, waypoints, index):
        if self.obstacle_mask() != self.planned_obstacles:
            return True
        points = [w[0] for w in waypoints[max(index - 1, 0):]]
        return any(crosses_any(a, b, self.walls) for a, b in zip(points, points[1:]))

    def waypoints_for(self, path, position):
        waypoints = [self.cell_center(c) for c in corner_cells(path)]
        # corner_cells drops the start node; go there first if the direct way would cross a line
        if path and waypoints and crosses_any(position, waypoints[0], self.walls):
            waypoints.insert(0, self.cell_center(path[0]))
        return waypoints

    def execute(self, goal_handle):
        goal = (goal_handle.request.target.row, goal_handle.request.target.col)
        result = NavigateToCell.Result()
        if not (0 <= goal[0] < self.rows and 0 <= goal[1] < self.cols):
            goal_handle.abort()
            result.message = f'goal {goal} outside the {self.rows}x{self.cols} grid'
            return result
        token = object()
        self.active_id = token
        time.sleep(0.2)
        motion = {'handle': None, 'result': None, 'pending': None}
        now = time.monotonic()
        self.beat_info = {'goal': f'x={goal[1]} y={goal[0]}', 'start': now, 'progress': now, 'doing': 'starting'}
        try:
            request = goal_handle.request
            exact = (request.target_x, request.target_y) if request.has_target_position else None
            result.success, result.message = self.navigate(goal_handle, goal, token, motion, exact)
        except Abort as exc:
            result.success, result.message = False, str(exc)
        finally:
            self.cancel_motion(motion)
            self.beat_info = None
        if result.success and self.gripper_at_goal and self.active_id is token \
                and not goal_handle.is_cancel_requested:
            result.message += '; ' + self.use_gripper()
        if self.active_id is token:
            self.active_id = None
            self.set_status('succeeded' if result.success else 'failed', goal=False, message=result.message)
            self.publish_path([])
        if self.pose is not None:
            result.final_pose = self.pose
        result.final_error = float(motion.get('final_error', math.nan))
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        self.get_logger().info(f'navigation to {goal}: {result.message}')
        return result

    def use_gripper(self):
        """Pick up or put down at the goal. The navigation counts as successful either way."""
        if not self.gripper.service_is_ready():
            self.get_logger().warning('gripper node not running: nothing picked up or put down')
            return 'gripper not available'
        self.set_status('gripping', message='at the goal: gripper')
        response = self.wait(self.gripper.call_async(Trigger.Request()), self.gripper_timeout)
        if response is None:
            self.get_logger().warning('gripper did not answer')
            return 'gripper did not answer'
        if response.success:
            self.get_logger().info(f'gripper: {response.message}')
        else:
            self.get_logger().warning(f'gripper: {response.message}')
        return f'gripper: {response.message}'

    def cancel_motion(self, motion):
        handle = motion['handle']
        if handle is not None and motion['result'] is None:
            self.wait(handle.cancel_goal_async(), 2.0)
        motion['handle'] = None

    def send_motion(self, motion, target, tolerance, backward=False, allow_field=False, precise=False,
                    turn_only=False):
        if not self.motion.wait_for_server(timeout_sec=self.service_timeout):
            raise Abort('motion controller not available')
        goal = MoveToWaypoint.Goal(x=target[0], y=target[1], tolerance=tolerance, backward=backward,
                                   allow_field=allow_field, precise=precise,
                                   precise_tolerance=self.precise_tolerance if precise else 0.0, turn_only=turn_only)
        motion['state'], motion['precise'], motion['turn'] = '', precise, turn_only
        handle = self.wait(self.motion.send_goal_async(
            goal, feedback_callback=lambda f: motion.__setitem__('state', f.feedback.state)), self.service_timeout)
        if handle is None or not handle.accepted:
            return False
        motion['handle'], motion['result'] = handle, None
        def done(future, handle=handle):
            if motion['handle'] is handle:  # ignore late results of canceled goals
                motion['result'] = future.result().result
        handle.get_result_async().add_done_callback(done)
        return True

    def navigate(self, goal_handle, goal, token, motion, exact=None):
        feedback = NavigateToCell.Feedback()
        goal_xy = exact if exact is not None else self.cell_center(goal)
        planned, waypoints, index, segment_start = False, [], 0, None
        replans, lost_since, steps = 0, None, 0
        self.set_status('planning', goal=goal, replans=0)
        while True:
            time.sleep(1.0 / self.rate)
            if goal_handle.is_cancel_requested:
                return False, 'canceled'
            if self.active_id is not token:
                return False, 'preempted or canceled'
            self.beat(motion=motion.get('state') if motion['handle'] is not None else None,
                      index=index, count=len(waypoints))
            if not self.localized():
                self.beat(doing='waiting for the robot to be visible (localization lost)')
                lost_since = lost_since or time.monotonic()
                self.set_status('localization_lost', message='waiting for the robot to be visible')
                if time.monotonic() - lost_since > self.lost_abort_after:
                    return False, 'localization lost'
                continue
            lost_since = None
            position = (self.pose.x, self.pose.y)
            remaining = math.dist(position, goal_xy)
            self.beat(remaining=remaining,
                      doing=('turning to the goal' if motion.get('turn') else 'driving')
                      if motion['handle'] is not None else 'deciding')
            if remaining <= self.goal_tolerance and not self.precise_final:
                return True, f'goal reached with {replans} replans'
            if not planned and remaining <= self.goal_tolerance:
                # already there: only fine positioning, no route
                waypoints, planned, index, segment_start = [(goal_xy, False, False)], True, 0, position
                self.planned_obstacles = self.obstacle_mask()
                self.publish_path([position, goal_xy])
            elif planned and remaining <= self.goal_tolerance and index < len(waypoints) - 1:
                # the gripper already got close to the goal on the way: skip to the final (fine) approach
                self.cancel_motion(motion)
                index = len(waypoints) - 1

            replan = not planned
            if motion['handle'] is not None and motion['result'] is None:
                # only while walking straight: turning on the spot swings the gripper sideways by design
                straight = motion.get('state') in ('forward', 'backward')
                if not straight:
                    # after turning on the spot the gripper walks a new line from where it is now
                    segment_start = position
                off = segment_distance(position, segment_start, waypoints[index][0]) if straight else 0.0
                if off > self.deviation_threshold and off <= self.deviation_replan \
                        and not crosses_any(position, waypoints[index][0], self.walls):
                    # drifted sideways, but the way from here is free: keep the plan, new line from here
                    self.get_logger().info(f'{off * 100:.0f} cm off the planned line, way to the waypoint is free: '
                                           f'continuing without replanning')
                    segment_start = position
                elif off > self.deviation_threshold:
                    reason = 'a line is in the way' if off <= self.deviation_replan else f'{off * 100:.0f} cm off'
                    self.get_logger().info(f'robot left the planned path ({reason}), replanning')
                    replan = True
                elif self.path_blocked(waypoints, index):
                    self.get_logger().info('path blocked by an obstacle, replanning')
                    replan = True
                else:
                    feedback.state, feedback.distance_remaining = 'driving', remaining
                    feedback.waypoint_index, feedback.waypoint_count, feedback.replans = index, len(waypoints), replans
                    goal_handle.publish_feedback(feedback)
                    continue
            elif motion['result'] is not None:
                result = motion['result']
                motion['handle'], motion['result'] = None, None
                if result.success and motion.get('precise'):
                    motion['final_error'] = result.final_error
                    return True, f'{result.message} ({replans} replans, {steps} steps)'
                if motion.get('turn'):
                    # facing the goal now (or the turn failed): plan again from the real pose
                    if not result.success:
                        self.get_logger().warning(f'turning to the goal failed: {result.message}')
                    steps += 1
                    if steps > self.max_steps:
                        return False, f'goal not reached within {self.max_steps} steps'
                    self.set_status('planning', message=f'step {steps}: planning from here')
                    waypoints = self.plan(goal, exact) or [(goal_xy, False, False)]
                    index, segment_start = 0, position
                elif result.success:
                    index += 1
                    if self.face_goal and index < len(waypoints):
                        # intermediate waypoint reached: first turn the front to the goal
                        if self.send_motion(motion, goal_xy, self.waypoint_tolerance, turn_only=True):
                            self.set_status('driving', message=f'step {steps + 1}: turning to the goal')
                            continue
                else:
                    self.get_logger().warning(f'motion failed: {result.message}')
                    replan = True
            if index >= len(waypoints) and planned:
                replan = True

            if replan:
                self.cancel_motion(motion)
                if planned:
                    replans += 1
                    if replans > self.max_replans:
                        return False, 'too many replans'
                self.set_status('planning', replans=replans)
                waypoints = self.plan(goal, exact) or [(goal_xy, False, False)]
                planned = True
                index = 0
                segment_start = position
            final = index == len(waypoints) - 1
            tolerance = self.goal_tolerance if final else self.waypoint_tolerance
            target, backward, allow_field = waypoints[index]
            if self.send_motion(motion, target, tolerance, backward, allow_field, final and self.precise_final):
                segment_start = position if index == 0 else waypoints[index - 1][0]
                self.set_status('driving', message=f'waypoint {index + 1}/{len(waypoints)}')


def main():
    run(NavigatorNode, multithreaded=True)
