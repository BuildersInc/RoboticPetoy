import math
import time

import cv2
import numpy as np
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Empty
from std_srvs.srv import Trigger

from petoi_nav.common import LATCHED, declare_grid_parameters, run
from petoi_nav.field import Lattice, has_display, model_from_msg
from petoi_nav.grid import FREE, GOAL, OBSTACLE, ROBOT, plan, wall_checker, walls_from_flat
from petoi_nav.objects import detect_objects, nodes_covered
from petoi_nav.image_conv import from_msg, to_msg
from petoi_nav_interfaces.msg import FieldCalibration, GridCell, GridState, NavigationStatus, RobotPose2D
from petoi_nav_interfaces.srv import Calibrate, SetCellState, SetFront, SetRobotPosition, SetWalls

CELL_COLORS = {OBSTACLE: (0, 0, 200), ROBOT: (200, 120, 0), GOAL: (0, 200, 0)}


class VisualizationNode(Node):
    def __init__(self):
        super().__init__('visualization')
        self.show_window = self.declare_parameter('show_window', True).value and has_display()
        self.top_scale = self.declare_parameter('top_view_px_per_m', 1500.0).value
        self.reference_offset = self.declare_parameter('reference_offset_m', 0.15).value
        self.body_radius = self.declare_parameter('body_radius_m', 0.04).value
        self.window = 'Petoi navigation'
        self.targets, self.cell_size = declare_grid_parameters(self)
        self.frame = self.model = self.lattice = self.pose = self.grid = self.status = None
        self.path = []
        self.panels = []
        self.walls = []
        self.line_mode = False      # 'l': left clicks draw lines that must not be crossed
        self.line_start = None      # first point of the line being drawn (world m)
        self.mouse_world = None     # current mouse position (world m) for the rubber band
        self.front_mode = False     # 'f': the next left click marks where the robot's front is
        self.position_mode = False  # 'p': the next left click marks where the robot is (when it was lost)
        self.notice = ('', 0.0)     # short feedback text and the time until it is shown
        self.check = None           # 'v': path check result {ok, text, blue} (blue = detected blue stones)
        self.publisher = self.create_publisher(Image, 'visualization/image', qos_profile_sensor_data)
        self.goal_pub = self.create_publisher(GridCell, 'navigation/goal', 10)
        self.cancel_pub = self.create_publisher(Empty, 'navigation/cancel', 10)
        self.calibrate_client = self.create_client(Calibrate, 'field/calibrate')
        self.cells_client = self.create_client(SetCellState, 'grid/set_cells')
        self.walls_client = self.create_client(SetWalls, 'grid/set_walls')
        self.front_client = self.create_client(SetFront, 'localization/set_front')
        self.position_client = self.create_client(SetRobotPosition, 'localization/set_position')
        self.auto_client = self.create_client(Trigger, 'auto/start')
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.create_subscription(FieldCalibration, 'field/calibration', self.on_calibration, LATCHED)
        self.create_subscription(RobotPose2D, 'robot/pose', lambda m: setattr(self, 'pose', m), 10)
        self.create_subscription(GridState, 'grid/state', self.on_grid, LATCHED)
        self.create_subscription(NavigationStatus, 'navigation/status', lambda m: setattr(self, 'status', m), 10)
        self.create_subscription(Path, 'navigation/path', self.on_path, LATCHED)
        if self.show_window:
            cv2.namedWindow(self.window, cv2.WINDOW_NORMAL)
            cv2.setMouseCallback(self.window, self.on_mouse)
        self.create_timer(1.0 / self.declare_parameter('rate', 15.0).value, self.render)

    def on_image(self, msg):
        self.frame = from_msg(msg)
        self.stamp = msg.header.stamp

    def on_calibration(self, msg):
        self.model = model_from_msg(msg)
        self.lattice = Lattice.from_model(self.model, self.targets, self.cell_size) if self.model else None

    def on_grid(self, msg):
        self.grid = np.array(msg.cells, dtype=np.uint8).reshape(msg.rows, msg.cols)
        self.walls = walls_from_flat(msg.walls)

    def on_path(self, msg):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def top_matrix(self):
        s, m = self.top_scale, 20
        return np.array([[s, 0, m], [0, -s, self.model.height_m * s + m], [0, 0, 1]])

    def draw_scene(self, canvas, to_px):
        model = self.model
        outline = to_px([(0, 0), (model.width_m, 0), (model.width_m, model.height_m), (0, model.height_m)])
        lattice = self.lattice
        if self.grid is not None and self.grid.shape == lattice.shape:
            overlay = canvas.copy()
            for (row, col), state in np.ndenumerate(self.grid):
                if state == FREE:
                    continue
                x, y = lattice.to_world(row, col)
                if lattice.at_corners:
                    # disc around the node, radius 30 % of a cell, projected as a polygon
                    r = 0.3 * min(lattice.cell_width, lattice.cell_height)
                    angles = np.linspace(0, 2 * np.pi, 24, endpoint=False)
                    polygon = to_px(np.column_stack([x + r * np.cos(angles), y + r * np.sin(angles)]))
                else:
                    w, h = lattice.cell_width / 2, lattice.cell_height / 2
                    polygon = to_px([(x - w, y - h), (x + w, y - h), (x + w, y + h), (x - w, y + h)])
                cv2.fillPoly(overlay, [polygon.astype(np.int32)], CELL_COLORS[int(state)])
            cv2.addWeighted(overlay, 0.45, canvas, 0.55, 0, canvas)
        grid_w, grid_h = lattice.field_cols * lattice.cell_width, lattice.field_rows * lattice.cell_height
        for col in range(1, lattice.field_cols + 1):
            a, b = to_px([(col * lattice.cell_width, 0), (col * lattice.cell_width, grid_h)]).astype(int)
            cv2.line(canvas, tuple(a), tuple(b), (255, 255, 0), 1, cv2.LINE_AA)
        for row in range(1, lattice.field_rows + 1):
            a, b = to_px([(0, row * lattice.cell_height), (grid_w, row * lattice.cell_height)]).astype(int)
            cv2.line(canvas, tuple(a), tuple(b), (255, 255, 0), 1, cv2.LINE_AA)
        cv2.polylines(canvas, [outline.astype(np.int32)], True, (255, 255, 0), 2, cv2.LINE_AA)
        origin = tuple(outline[0].astype(int))
        cv2.circle(canvas, origin, 6, (0, 255, 255), -1)
        for row in range(lattice.rows):
            for col in range(lattice.cols):
                u, v = to_px([lattice.to_world(row, col)])[0].astype(int)
                if lattice.at_corners:
                    cv2.circle(canvas, (u, v), 3, (200, 200, 0), -1)
                    cv2.putText(canvas, f'{col},{row}', (u + 4, v - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (200, 200, 0), 1)
                else:
                    cv2.putText(canvas, f'{col},{row}', (u - 15, v + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 0), 1)
        for a, b in self.walls:
            a, b = to_px([a, b]).astype(int)
            cv2.line(canvas, tuple(a), tuple(b), (0, 0, 255), 4, cv2.LINE_AA)
        if self.line_start is not None:
            start = to_px([self.line_start]).astype(int)[0]
            cv2.circle(canvas, tuple(start), 6, (0, 0, 255), -1)
            if self.mouse_world is not None:
                end = to_px([self.snap(*self.mouse_world)]).astype(int)[0]
                cv2.line(canvas, tuple(start), tuple(end), (0, 0, 255), 2, cv2.LINE_AA)
        if len(self.path) > 1:
            cv2.polylines(canvas, [to_px(self.path).astype(np.int32)], False, (255, 0, 255), 2, cv2.LINE_AA)
        if self.check is not None and self.check['ok'] and len(self.check['path']) > 1:
            cv2.polylines(canvas, [to_px(self.check['path']).astype(np.int32)], False, (0, 255, 0), 3, cv2.LINE_AA)
        if self.check is not None and self.check['ok'] is False:
            # path check failed: mark the blue stones that block the way
            angles = np.linspace(0, 2 * np.pi, 32, endpoint=False)
            for obj in self.check['blue']:
                ring = to_px(np.column_stack([obj.x + (obj.radius_m + 0.01) * np.cos(angles),
                                              obj.y + (obj.radius_m + 0.01) * np.sin(angles)])).astype(np.int32)
                cv2.polylines(canvas, [ring], True, (255, 0, 255), 3, cv2.LINE_AA)
        if self.status is not None and self.status.has_goal:
            u, v = to_px([lattice.to_world(self.status.goal.row, self.status.goal.col)])[0].astype(int)
            cv2.drawMarker(canvas, (u, v), (0, 255, 0), cv2.MARKER_STAR, 25, 2)
        if self.pose is not None and self.pose.valid:
            length = 0.6 * min(lattice.cell_width, lattice.cell_height)
            tip = (self.pose.x + length * math.cos(self.pose.theta), self.pose.y + length * math.sin(self.pose.theta))
            center, tip = to_px([(self.pose.x, self.pose.y), tip]).astype(int)
            cv2.circle(canvas, tuple(center), 8, (0, 140, 255), -1)
            if self.body_radius > 0:
                # zone around the marker centre that must not touch the field
                bx = self.pose.x - self.reference_offset * math.cos(self.pose.theta)
                by = self.pose.y - self.reference_offset * math.sin(self.pose.theta)
                angles = np.linspace(0, 2 * np.pi, 32, endpoint=False)
                ring = to_px(np.column_stack([bx + self.body_radius * np.cos(angles),
                                              by + self.body_radius * np.sin(angles)])).astype(np.int32)
                cv2.polylines(canvas, [ring], True, (0, 140, 255), 2, cv2.LINE_AA)
            cv2.arrowedLine(canvas, tuple(center), tuple(tip), (0, 140, 255), 3, cv2.LINE_AA, tipLength=0.3)
        elif self.pose is not None and self.pose.manual:
            center = tuple(to_px([(self.pose.x, self.pose.y)]).astype(int)[0])
            cv2.circle(canvas, center, 14, (160, 160, 160), 2, cv2.LINE_AA)
            cv2.drawMarker(canvas, center, (160, 160, 160), cv2.MARKER_CROSS, 20, 2)

    def info_lines(self):
        lines = [f'calibration: {self.model.method if self.model else "missing"}']
        if self.pose is not None and self.pose.valid:
            lines.append(f'robot: x={self.pose.x:.3f} y={self.pose.y:.3f} m  theta={math.degrees(self.pose.theta):.0f} deg'
                         f'  grid x,y=({self.pose.cell.col},{self.pose.cell.row})')
        elif self.pose is not None and self.pose.manual:
            lines.append(f'robot: searching around clicked position x={self.pose.x:.3f} y={self.pose.y:.3f} m')
        else:
            lines.append('robot: NOT LOCALIZED  (p: click where the robot is)')
        if self.status is not None:
            lines.append(f'navigation: {self.status.state} {self.status.message}'.strip())
        if self.check is not None:
            lines.append(self.check['text'])
        if self.notice[0] and time.monotonic() < self.notice[1]:
            lines.append(self.notice[0])
        if self.position_mode:
            lines.append('POSITION MODE  L-click: where the robot (its marker) is  Esc: abort')
        elif self.front_mode:
            lines.append('FRONT MODE  L-click: where the front (gripper) of the robot is  Esc: abort')
        elif self.line_mode:
            lines.append('LINE MODE  L-click: 2 points = line  R-click: delete nearest line  x: delete all'
                         '  Esc: abort point  l: leave')
        else:
            lines.append('L-click: goal  R-click: obstacle  l: draw lines  f: set front  p: robot position  a: auto (blue stone)  v: path check  m: calibrate  c: cancel')
        return lines

    def render(self):
        if self.frame is None:
            if self.show_window:
                cv2.waitKey(1)
            return
        camera = self.frame.copy()
        panels = [(camera, None)]
        if self.model is not None:
            self.draw_scene(camera, self.model.world_to_pixel)
            top_m = self.top_matrix()
            size = (int(self.model.width_m * self.top_scale) + 40, int(self.model.height_m * self.top_scale) + 40)
            top = cv2.warpPerspective(self.frame, top_m @ self.model.image_to_world, size)
            to_top = lambda pts: cv2.perspectiveTransform(np.asarray(pts, np.float64).reshape(-1, 1, 2), top_m).reshape(-1, 2)
            self.draw_scene(top, to_top)
            panels.append((top, top_m))
        height = camera.shape[0]
        resized, self.panels, offset = [], [], 0
        for image, matrix in panels:
            scale = height / image.shape[0]
            resized.append(cv2.resize(image, (int(image.shape[1] * scale), height)))
            self.panels.append((offset, scale, matrix))
            offset += resized[-1].shape[1]
        canvas = np.hstack(resized)
        for i, line in enumerate(self.info_lines()):
            cv2.putText(canvas, line, (10, 25 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 4)
            cv2.putText(canvas, line, (10, 25 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        if self.check is not None:
            self.draw_verdict(canvas)
        self.publisher.publish(to_msg(canvas, self.stamp, 'camera'))
        if self.show_window:
            cv2.imshow(self.window, canvas)
            self.on_key(cv2.waitKey(1) & 0xFF)

    def draw_verdict(self, canvas):
        """Großes farbiges Banner unten links: SOLVABLE / NOT SOLVABLE / CHECK NOT POSSIBLE"""
        colors = {True: (0, 160, 0), False: (0, 0, 200), None: (110, 110, 110)}
        text = self.check['verdict']
        font, scale, thick = cv2.FONT_HERSHEY_SIMPLEX, 1.4, 3
        (w, h), base = cv2.getTextSize(text, font, scale, thick)
        x, y = 10, canvas.shape[0] - 15
        cv2.rectangle(canvas, (x - 8, y - h - 12), (x + w + 8, y + base + 8), colors[self.check['ok']], -1)
        cv2.putText(canvas, text, (x, y), font, scale, (255, 255, 255), thick, cv2.LINE_AA)

    def click_to_world(self, x, y):
        if self.model is None:
            return None
        for offset, scale, matrix in reversed(self.panels):
            if x >= offset:
                u, v = (x - offset) / scale, y / scale
                if matrix is None:
                    return tuple(self.model.pixel_to_world([(u, v)])[0])
                return tuple(cv2.perspectiveTransform(np.array([[[u, v]]], np.float64), np.linalg.inv(matrix))[0, 0])
        return None

    def click_to_cell(self, x, y):
        world = self.click_to_world(x, y)
        if world is None:
            return None
        wx, wy = world
        # accept clicks slightly outside the field so that the border corners can be selected
        m = 0.5 * min(self.lattice.cell_width, self.lattice.cell_height) if self.lattice.at_corners else 0.0
        if -m <= wx <= self.model.width_m + m and -m <= wy <= self.model.height_m + m:
            return self.lattice.from_world(wx, wy)
        return None

    def snap(self, wx, wy):
        """Line end points snap to a grid corner when clicked close to it, otherwise they stay free."""
        node = self.lattice.to_world(*self.lattice.from_world(wx, wy))
        if math.dist(node, (wx, wy)) < 0.3 * min(self.lattice.cell_width, self.lattice.cell_height):
            return node
        return (float(wx), float(wy))

    def on_line_mouse(self, event, world):
        if event == cv2.EVENT_LBUTTONDOWN:
            point = self.snap(*world)
            if self.line_start is None:
                self.line_start = point
            elif math.dist(point, self.line_start) > 1e-3:
                walls = [*self.line_start, *point]
                self.get_logger().info('line ({:.3f}, {:.3f}) -> ({:.3f}, {:.3f})'.format(*walls))
                self.walls_client.call_async(SetWalls.Request(action='add', walls=walls))
                self.line_start = None
        elif event == cv2.EVENT_RBUTTONDOWN and self.walls:
            self.walls_client.call_async(SetWalls.Request(action='remove', walls=[float(v) for v in world]))

    def show_notice(self, text, seconds=5.0):
        self.notice = (text, time.monotonic() + seconds)
        self.get_logger().info(text)

    def set_front(self, world):
        if not self.front_client.service_is_ready():
            self.show_notice('front: localization service not available')
            return
        future = self.front_client.call_async(SetFront.Request(x=float(world[0]), y=float(world[1])))
        future.add_done_callback(lambda f: self.show_notice(
            f'front: {f.result().message}' if f.result() is not None else 'front: no answer'))

    def start_auto(self):
        if not self.auto_client.service_is_ready():
            self.show_notice('auto: service not available')
            return
        self.show_notice('auto: detecting objects ...')
        future = self.auto_client.call_async(Trigger.Request())
        future.add_done_callback(lambda f: self.show_notice(
            f'auto: {f.result().message}' if f.result() is not None else 'auto: no answer', 10.0))

    def path_check(self):
        """'v': can the robot reach the current goal over free nodes? Blue stones block like red obstacles."""
        def fail(text):
            self.check = dict(ok=None, verdict='CHECK NOT POSSIBLE', text=text, blue=[], path=[])
            self.get_logger().info(text)
        if self.frame is None or self.model is None or self.lattice is None:
            return fail('path check: no camera image / field not calibrated')
        if self.grid is None or self.grid.shape != self.lattice.shape:
            return fail('path check: grid not available')
        if self.pose is None or not self.pose.valid:
            return fail('path check: robot not localized (p: click where the robot is)')
        if self.status is None or not self.status.has_goal:
            return fail('path check: set a goal first (L-click)')
        # blue and red stones block (same as the auto detection); only objects ON the field count,
        # from_world() would clamp an object outside the field onto an edge node
        margin = 0.5 * min(self.lattice.cell_width, self.lattice.cell_height)
        blockers = [o for o in detect_objects(self.frame, self.model) if o.color in ('blue', 'red')
                    and -margin <= o.x <= self.model.width_m + margin and -margin <= o.y <= self.model.height_m + margin]
        blue = blockers
        blocked = self.grid == OBSTACLE
        for obj in blue:
            for row, col in nodes_covered(self.lattice, obj):
                blocked[row, col] = True
        start = self.lattice.from_world(self.pose.x, self.pose.y)
        goal = (self.status.goal.row, self.status.goal.col)
        if blocked[start]:
            return fail('path check: robot stands on a blocked node (stone / obstacle)')
        # drawn lines ('l') must not be crossed, same rule as the planner
        edge_blocked = wall_checker(self.walls, self.lattice.to_world, 0.02, start)
        path, message = plan(blocked, start, self.pose.theta, goal, allow_diagonal=True, turn_cost=0.5,
                             edge_blocked=edge_blocked)
        if path is not None:
            text = f'path check: SOLVABLE ({len(path)} nodes, {len(blue)} stone(s) as obstacles)'
            world = [self.lattice.to_world(r, c) for r, c in path]
            self.check = dict(ok=True, verdict='SOLVABLE', text=text, blue=blue, path=world)
        else:
            text = f'path check: NOT SOLVABLE ({message}), {len(blue)} stone(s) marked'
            self.check = dict(ok=False, verdict='NOT SOLVABLE', text=text, blue=blue, path=[])
        self.get_logger().info(text)

    def set_position(self, world):
        if not self.position_client.service_is_ready():
            self.show_notice('position: localization service not available')
            return
        future = self.position_client.call_async(SetRobotPosition.Request(x=float(world[0]), y=float(world[1])))
        future.add_done_callback(lambda f: self.show_notice(
            f'position: {f.result().message}' if f.result() is not None else 'position: no answer'))

    def on_mouse(self, event, x, y, *_):
        if self.position_mode and self.model is not None:
            if event == cv2.EVENT_LBUTTONDOWN:
                world = self.click_to_world(x, y)
                if world is not None:
                    self.position_mode = False
                    self.set_position(world)
            return
        if self.front_mode and self.model is not None:
            if event == cv2.EVENT_LBUTTONDOWN:
                world = self.click_to_world(x, y)
                if world is not None:
                    self.front_mode = False
                    self.set_front(world)
            return
        if self.line_mode and self.model is not None:
            world = self.click_to_world(x, y)
            if world is None:
                return
            if event == cv2.EVENT_MOUSEMOVE:
                self.mouse_world = world
            else:
                self.on_line_mouse(event, world)
            return
        if event not in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN):
            return
        cell = self.click_to_cell(x, y)
        if cell is None:
            return
        if event == cv2.EVENT_LBUTTONDOWN:
            self.get_logger().info(f'goal cell {cell}')
            self.goal_pub.publish(GridCell(row=cell[0], col=cell[1]))
        elif self.grid is not None:
            state = FREE if self.grid[cell] == OBSTACLE else OBSTACLE
            self.cells_client.call_async(SetCellState.Request(cells=[GridCell(row=cell[0], col=cell[1])], state=state))

    def on_key(self, key):
        if key == ord('m'):
            self.calibrate_client.call_async(Calibrate.Request(method='manual'))
        elif key == ord('c'):
            self.cancel_pub.publish(Empty())
        elif key in (ord('a'), ord('A')):
            self.start_auto()
        elif key == ord('l'):
            self.line_mode, self.line_start, self.front_mode, self.position_mode = not self.line_mode, None, False, False
        elif key == ord('f'):
            self.front_mode, self.line_mode, self.line_start, self.position_mode = not self.front_mode, False, None, False
        elif key == ord('p'):
            self.position_mode, self.line_mode, self.line_start, self.front_mode = not self.position_mode, False, None, False
        elif key == ord('v'):
            self.path_check()
        elif key == ord('x') and self.line_mode:
            self.walls_client.call_async(SetWalls.Request(action='clear'))
        elif key == 27:
            self.line_start, self.front_mode, self.position_mode = None, False, False


def main():
    run(VisualizationNode)
