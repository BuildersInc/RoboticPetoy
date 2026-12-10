import math
import threading
import time

import numpy as np
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_msgs.msg import Empty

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
        self.pose_timeout = p('pose_timeout', 0.5)
        self.lost_abort_after = p('localization_lost_abort_after', 15.0)
        self.max_replans = p('max_replans', 20)
        self.service_timeout = p('service_timeout', 3.0)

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
        self.create_subscription(Empty, 'navigation/cancel', self.on_cancel_topic, 10, callback_group=self.group)
        self.status_pub = self.create_publisher(NavigationStatus, 'navigation/status', 10)
        self.path_pub = self.create_publisher(Path, 'navigation/path', LATCHED)
        self.planner = self.create_client(PlanPath, 'planner/plan', callback_group=self.group)
        self.motion = ActionClient(self, MoveToWaypoint, 'motion/move_to_waypoint', callback_group=self.group)
        self.self_client = ActionClient(self, NavigateToCell, 'navigation/navigate_to_cell', callback_group=self.group)
        self.server = ActionServer(self, NavigateToCell, 'navigation/navigate_to_cell', self.execute,
                                   cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
        self.create_timer(0.5, self.publish_status, callback_group=self.group)

    def on_pose(self, msg):
        self.pose = msg
        if msg.valid:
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

    def on_goal_topic(self, msg):
        self.get_logger().info(f'goal cell ({msg.row}, {msg.col}) received on topic')
        self.self_client.send_goal_async(NavigateToCell.Goal(target=msg))

    def on_cancel_topic(self, _):
        self.active_id = None
        self.set_status('canceled', goal=False, message='canceled by request')
        self.publish_path([])
        self.get_logger().info('navigation canceled')

    def localized(self):
        return self.pose is not None and self.pose.valid and time.monotonic() - self.pose_time < self.pose_timeout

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

    def plan(self, goal):
        if not self.planner.wait_for_service(timeout_sec=self.service_timeout):
            raise Abort('planner service not available')
        request = PlanPath.Request(start=GridCell(row=self.pose.cell.row, col=self.pose.cell.col),
                                   start_theta=self.pose.theta, goal=GridCell(row=goal[0], col=goal[1]),
                                   has_start_position=True, start_x=self.pose.x, start_y=self.pose.y)
        response = self.wait(self.planner.call_async(request), self.service_timeout)
        if response is None:
            raise Abort('planner did not answer')
        if not response.success:
            raise Abort(f'planning failed: {response.message}')
        position = (self.pose.x, self.pose.y)
        if response.waypoints:
            # 'outside' strategy: metric waypoints, some of them to be reached walking backwards
            flat = list(response.waypoints)
            backward = list(response.backward) or [False] * (len(flat) // 2)
            waypoints = [((flat[i], flat[i + 1]), bool(backward[i // 2])) for i in range(0, len(flat) - 1, 2)]
            self.get_logger().info(f'plan: {response.message}, {len(waypoints)} waypoints')
        else:
            path = [(c.row, c.col) for c in response.path]
            waypoints = [(p, False) for p in self.waypoints_for(path, position)]
        self.planned_obstacles = self.obstacle_mask()
        self.publish_path([position] + [p for p, _ in waypoints])
        return waypoints

    def obstacle_mask(self):
        return None if self.grid is None else (self.grid == OBSTACLE).tobytes()

    def path_blocked(self, waypoints, index):
        if self.obstacle_mask() != self.planned_obstacles:
            return True
        points = [p for p, _ in waypoints[max(index - 1, 0):]]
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
        try:
            result.success, result.message = self.navigate(goal_handle, goal, token, motion)
        except Abort as exc:
            result.success, result.message = False, str(exc)
        finally:
            self.cancel_motion(motion)
        if self.active_id is token:
            self.active_id = None
            self.set_status('succeeded' if result.success else 'failed', goal=False, message=result.message)
            self.publish_path([])
        if self.pose is not None:
            result.final_pose = self.pose
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        self.get_logger().info(f'navigation to {goal}: {result.message}')
        return result

    def cancel_motion(self, motion):
        handle = motion['handle']
        if handle is not None and motion['result'] is None:
            self.wait(handle.cancel_goal_async(), 2.0)
        motion['handle'] = None

    def send_motion(self, motion, target, tolerance, backward=False):
        if not self.motion.wait_for_server(timeout_sec=self.service_timeout):
            raise Abort('motion controller not available')
        goal = MoveToWaypoint.Goal(x=target[0], y=target[1], tolerance=tolerance, backward=backward)
        motion['state'] = ''
        handle = self.wait(self.motion.send_goal_async(
            goal, feedback_callback=lambda f: motion.__setitem__('state', f.feedback.state)), self.service_timeout)
        if handle is None or not handle.accepted:
            return False
        motion['handle'], motion['result'] = handle, None
        handle.get_result_async().add_done_callback(lambda f: motion.__setitem__('result', f.result().result))
        return True

    def navigate(self, goal_handle, goal, token, motion):
        feedback = NavigateToCell.Feedback()
        goal_xy = self.cell_center(goal)
        planned, waypoints, index, segment_start = False, [], 0, None
        replans, lost_since = 0, None
        self.set_status('planning', goal=goal, replans=0)
        while True:
            time.sleep(1.0 / self.rate)
            if goal_handle.is_cancel_requested:
                return False, 'canceled'
            if self.active_id is not token:
                return False, 'preempted or canceled'
            if not self.localized():
                lost_since = lost_since or time.monotonic()
                self.set_status('localization_lost', message='waiting for the robot to be visible')
                if time.monotonic() - lost_since > self.lost_abort_after:
                    return False, 'localization lost'
                continue
            lost_since = None
            position = (self.pose.x, self.pose.y)
            remaining = math.dist(position, goal_xy)
            if remaining <= self.goal_tolerance:
                return True, f'goal reached with {replans} replans'

            replan = not planned
            if motion['handle'] is not None and motion['result'] is None:
                # only while walking straight: turning on the spot swings the gripper sideways by design
                straight = motion.get('state') in ('forward', 'backward')
                if not straight:
                    # after turning on the spot the gripper walks a new line from where it is now
                    segment_start = position
                if straight and segment_distance(position, segment_start, waypoints[index][0]) > self.deviation_threshold:
                    self.get_logger().info('robot left the planned path, replanning')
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
                if motion['result'].success:
                    index += 1
                else:
                    self.get_logger().warning(f'motion failed: {motion["result"].message}')
                    replan = True
                motion['handle'], motion['result'] = None, None
            if index >= len(waypoints) and planned:
                replan = True

            if replan:
                self.cancel_motion(motion)
                if planned:
                    replans += 1
                    if replans > self.max_replans:
                        return False, 'too many replans'
                self.set_status('planning', replans=replans)
                waypoints = self.plan(goal) or [(goal_xy, False)]
                planned = True
                index = 0
                segment_start = position
            tolerance = self.goal_tolerance if index == len(waypoints) - 1 else self.waypoint_tolerance
            target, backward = waypoints[index]
            if self.send_motion(motion, target, tolerance, backward):
                segment_start = position if index == 0 else waypoints[index - 1][0]
                self.set_status('driving', message=f'waypoint {index + 1}/{len(waypoints)}')


def main():
    run(NavigatorNode, multithreaded=True)
