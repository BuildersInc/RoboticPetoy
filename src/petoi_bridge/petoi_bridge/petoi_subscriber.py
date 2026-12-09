#!/usr/bin/env python3
"""ROS 2 Twist -> Petoi OpenCat ESP32 WebSocket bridge."""

import ipaddress
import json
import math
import time
import uuid

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


# Hier die Einstellungen für deinen Roboter anpassen, danach Skript neu starten.
ROBOT_IP = '172.30.36.211'  # Beispiel: durch die IP deines Roboters ersetzen
PORT = 81
TOPIC = '/bittle_01/cmd_vel'  # Muss zum Topic der Tastatursteuerung passen
COMMAND_TIMEOUT = 1.0  # Sekunden ohne Tasteneingabe bis zum Stehbefehl
DRY_RUN = False  # True: Befehle nur anzeigen, keine Verbindung zum Roboter
# Drehen ohne Vorwärtsanteil: auf der Stelle trippelnd drehen (vt = stepping) statt im Bogen laufen (wk).
TURN_IN_PLACE_LEFT = 'kvtL'
TURN_IN_PLACE_RIGHT = 'kvtR'


def motion_command(x, yaw):
    """Map directions to skills; magnitudes are not physical velocities."""
    if not (math.isfinite(x) and math.isfinite(yaw)):
        return 'kup'
    if x < -0.01:
        return 'kbk'  # Reverse turns are deliberately reduced to straight reverse.
    forward = x > 0.01
    if yaw > 0.01:
        return 'kwkL' if forward else TURN_IN_PLACE_LEFT
    if yaw < -0.01:
        return 'kwkR' if forward else TURN_IN_PLACE_RIGHT
    return 'kwkF' if x > 0.01 else 'kup'


class PetoiSubscriber(Node):
    def __init__(self):
        super().__init__('petoi_subscriber')
        self.timeout = COMMAND_TIMEOUT
        self.dry_run = DRY_RUN
        ip = ipaddress.ip_address(ROBOT_IP)
        if not 1 <= PORT <= 65535 or not math.isfinite(self.timeout) or self.timeout <= 0:
            raise ValueError('port must be 1..65535; command_timeout must be positive')
        host = f'[{ip}]' if ip.version == 6 else str(ip)
        self.url = f'ws://{host}:{PORT}/'
        self.socket = None
        self.desired = 'kup'
        self.last_input = 0.0
        self.last_sent = None
        self.pending = None
        self.next_connect = 0.0
        self.heartbeat = 0.0
        if not self.dry_run:
            import websocket
            self.ws_module = websocket
        self.create_subscription(Twist, TOPIC, self.receive, 1)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'{self.resolve_topic_name(TOPIC)} -> {self.url} (dry_run={self.dry_run})')

    def receive(self, msg):
        self.desired = motion_command(msg.linear.x, msg.angular.z)
        self.last_input = time.monotonic()

    def send_command(self, command):
        task = uuid.uuid4().hex
        self.socket.send(json.dumps({'type': 'command', 'taskId': task, 'commands': [command]}))
        self.pending = (task, command, time.monotonic())

    def tick(self):
        now = time.monotonic()
        desired = self.desired if now - self.last_input < self.timeout else 'kup'
        if self.dry_run:
            if desired != self.last_sent:
                self.get_logger().info(f'Command: {desired}')
                self.last_sent = desired
            return
        try:
            if self.socket is None:
                if now < self.next_connect:
                    return
                self.socket = self.ws_module.create_connection(self.url, timeout=0.5)
                self.socket.settimeout(0.001)
                # Never replay a motion received before connecting/reconnecting.
                self.last_input = 0.0
                self.last_sent = None
                self.pending = None
                desired = 'kup'
                self.get_logger().info('Connected; waiting for fresh cmd_vel')
            for _ in range(10):
                try:
                    raw = self.socket.recv()
                except self.ws_module.WebSocketTimeoutException:
                    break
                if not raw:
                    raise ConnectionError('WebSocket closed')
                reply = json.loads(raw)
                if reply.get('type') == 'error' or reply.get('status') == 'error':
                    raise RuntimeError(f'Petoi rejected command: {reply}')
                if self.pending and reply.get('taskId') == self.pending[0] and reply.get('status') == 'completed':
                    self.last_sent = self.pending[1]
                    self.pending = None
            if self.pending and now - self.pending[2] > 2.0:
                raise TimeoutError('No command completion from Petoi')
            if now - self.heartbeat > 10:
                self.socket.send(json.dumps({'type': 'heartbeat'}))
                self.heartbeat = now
            if self.pending is None and desired != self.last_sent:
                self.send_command(desired)
        except Exception as exc:
            self.get_logger().error(f'{exc}; reconnecting in 2 s. Stop delivery is not guaranteed.')
            self.close()
            self.next_connect = time.monotonic() + 2.0

    def close(self):
        if self.socket:
            try:
                self.send_command('kup')
            except Exception:
                pass
            self.socket.close()
            self.socket = None


def main():
    rclpy.init()
    node = None
    try:
        node = PetoiSubscriber()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
