#!/usr/bin/env python3
"""ROS 2 Twist -> Petoi OpenCat ESP32 WebSocket bridge."""

import ipaddress
import json
import math
import re
import subprocess
import threading
import time
import uuid

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float32, String


# Hier die Einstellungen für deinen Roboter anpassen, danach Skript neu starten.
ROBOT_IP = '172.30.36.228'  # Beispiel: durch die IP deines Roboters ersetzen
PORT = 81
TOPIC = '/bittle_01/cmd_vel'  # Muss zum Topic der Tastatursteuerung passen
COMMAND_TIMEOUT = 1.0  # Sekunden ohne Tasteneingabe bis zum Stehbefehl
DRY_RUN = False  # True: Befehle nur anzeigen, keine Verbindung zum Roboter
# Drehen ohne Vorwärtsanteil: auf der Stelle trippelnd drehen (vt = stepping) statt im Bogen laufen (wk).
TURN_IN_PLACE_LEFT = 'kvtL'
TURN_IN_PLACE_RIGHT = 'kvtR'
# Kleine Vorwärtsgeschwindigkeit (kurz vor dem Ziel): kriechen statt laufen, damit der Roboter nicht übersteuert.
SLOW_FORWARD = 'kcrF'
SLOW_LINEAR_MAX = 0.1  # linear.x zwischen 0.01 und diesem Wert = langsam
# WLAN-Latenz: Antwort auf einen Befehl darf so lange dauern, bevor neu verbunden wird. Spitzen von mehreren
# Sekunden kommen vor; ein Neuverbinden mitten in einer Spitze macht es nur schlimmer.
COMPLETION_TIMEOUT = 6.0
# Verbindungsaufbau: bei Latenzspitzen von 1-4 s dauert der Handshake länger als 0,5 s.
CONNECT_TIMEOUT = 3.0
# Ein Laufbefehl, der kommt, während der vorige Befehl noch auf Bestätigung wartet, wird vorgemerkt und danach
# gesendet (statt verworfen, wenn inzwischen schon wieder Stopp gewünscht ist). Älter als das: verworfen.
QUEUED_MOVE_MAX_AGE = 3.0
DISCONNECTED_LATENCY = 99.0  # veröffentlichte Latenz ohne Verbindung (Navigation wartet dann)
# Latenz wird zusätzlich per ping gemessen (auch wenn gerade kein Befehl läuft) und veröffentlicht.
PING_INTERVAL = 0.5
LATENCY_TOPIC = '/bittle_01/latency'    # std_msgs/Float32: aktuelle Round-Trip-Zeit in s
EXECUTED_TOPIC = '/bittle_01/executed'  # std_msgs/String: Befehl, den der Roboter bestätigt hat
# Zeitgesteuerte Pulse: der Roboter läuft die Dauer selbst ab (Firmware-Task-Queue 'q') und stoppt selbst.
# Das WLAN verzögert nur noch den Start, die Dauer bleibt exakt. Nachricht: "x yaw sekunden" (wie cmd_vel).
PULSE_TOPIC = '/bittle_01/pulse'
PULSE_SEPARATOR = '>'    # Ende eines Queue-Eintrags (ältere Firmware: '~')
PULSE_MAX_AGE = 3.0
# Einzelne Skills (z. B. Greifer: kGreifen / kAblegen) unverändert an den Roboter senden. Bestätigung auf
# EXECUTED_TOPIC mit dem Skill-Namen, Ablehnung als 'error:<skill>'. Danach wird kein automatischer Stopp gesendet.
SKILL_TOPIC = '/bittle_01/skill'
SKILL_TIMEOUT = 20.0     # s, so lange darf ein Skill bis zur Bestätigung dauern      # ein Puls, der so lange nicht gesendet werden konnte, wird verworfen (wäre veraltet)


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
    if x > 0.01:
        return SLOW_FORWARD if x < SLOW_LINEAR_MAX else 'kwkF'
    return 'kup'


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
        self.queued = None  # (command, time): move requested while another command waited for confirmation
        self.next_connect = 0.0
        self.heartbeat = 0.0
        if not self.dry_run:
            import websocket
            self.ws_module = websocket
        self.create_subscription(Twist, TOPIC, self.receive, 1)
        self.create_subscription(String, PULSE_TOPIC, self.receive_pulse, 10)
        self.pulse_request = None  # (skill, milliseconds, time requested)
        self.pulse_started = None  # (skill, robot start time, robot stop time) of the running pulse
        self.create_subscription(String, SKILL_TOPIC, self.receive_skill, 10)
        self.skill_request = None  # (command, time requested)
        self.pending_skill = False
        self.latency_pub = self.create_publisher(Float32, LATENCY_TOPIC, 10)
        self.executed_pub = self.create_publisher(String, EXECUTED_TOPIC, 10)
        self.ping_rtt = None          # last ping round trip (s)
        self.ping_reply = time.monotonic()
        self.last_latency_pub = 0.0
        if not self.dry_run:
            threading.Thread(target=self.ping_loop, args=(str(ip),), daemon=True).start()
        self.create_timer(0.05, self.tick)
        self.get_logger().info(f'{self.resolve_topic_name(TOPIC)} -> {self.url} (dry_run={self.dry_run})')

    def ping_loop(self, ip):
        pattern = re.compile(r'time=([0-9.]+) ms')
        while rclpy.ok():
            try:
                process = subprocess.Popen(['ping', '-n', '-i', str(PING_INTERVAL), ip], stdout=subprocess.PIPE,
                                           stderr=subprocess.DEVNULL, text=True)
                for line in process.stdout:
                    match = pattern.search(line)
                    if match:
                        self.ping_rtt = float(match.group(1)) / 1000.0
                        self.ping_reply = time.monotonic()
            except OSError as exc:
                self.get_logger().warning(f'ping not available, latency only from command replies: {exc}',
                                          once=True)
                return
            time.sleep(1.0)

    def latency(self, now):
        """Current round-trip estimate: the last measurement, or longer if an answer is overdue."""
        if self.socket is None:
            return DISCONNECTED_LATENCY
        # only measurements that keep updating (the round trip of the last command would stay old forever
        # while nothing is sent, and a waiting controller then never sends anything again)
        latency = self.ping_rtt or 0.0
        if self.ping_rtt is not None:
            latency = max(latency, now - self.ping_reply - PING_INTERVAL)  # pings stay unanswered
        if self.pending and not self.pending[1].startswith('q'):
            latency = max(latency, now - self.pending[2])  # command not confirmed yet
        return latency

    def receive(self, msg):
        self.desired = motion_command(msg.linear.x, msg.angular.z)
        busy_with = self.pending[1] if self.pending else self.last_sent
        if self.desired != 'kup' and self.pending and self.desired != busy_with:
            self.queued = (self.desired, time.monotonic())
        self.last_input = time.monotonic()

    def receive_pulse(self, msg):
        try:
            x, yaw, seconds = (float(v) for v in msg.data.split())
        except ValueError:
            self.get_logger().error(f'bad pulse "{msg.data}", expected "x yaw seconds"')
            return
        skill = motion_command(x, yaw)
        if skill == 'kup' or not 0.0 < seconds < 30.0:
            return
        self.pulse_request = (skill, int(round(seconds * 1000)), time.monotonic())

    def receive_skill(self, msg):
        command = msg.data.strip()
        if command:
            self.skill_request = (command, time.monotonic())

    def pulse_text(self, skill, ms):
        # 'q' + entries "<token><command>:<delay ms><separator>": move for ms, then stand up (stop)
        return f'q{skill}:{ms}{PULSE_SEPARATOR}kup:0{PULSE_SEPARATOR}'

    def pulse_running(self, now):
        """The robot runs a timed pulse: cmd_vel is ignored until its stop time."""
        if self.pulse_started is None:
            return False
        skill, _, stop = self.pulse_started
        if now < stop:
            return True
        self.pulse_started = None
        self.last_sent = 'kup'
        self.executed_pub.publish(String(data='kup'))  # the robot stopped by itself
        return False

    def pulse_start(self, now):
        """The robot began the pending pulse (first answer to it)."""
        skill, ms = self.pending[3]
        start = now - min(self.latency(now), 1.0) / 2  # the answer took about half a round trip
        self.pulse_started = (skill, start, start + ms / 1000.0)
        self.pending = (self.pending[0], self.pending[1], self.pending[2], None)
        self.last_sent = skill
        self.executed_pub.publish(String(data=skill))

    def send_command(self, command):
        task = uuid.uuid4().hex
        self.socket.send(json.dumps({'type': 'command', 'taskId': task, 'commands': [command]}))
        self.pending = (task, command, time.monotonic(), None)

    def tick(self):
        now = time.monotonic()
        desired = self.desired if now - self.last_input < self.timeout else 'kup'
        if self.dry_run:
            if self.skill_request:
                command, _ = self.skill_request
                self.skill_request = None
                self.get_logger().info(f'Skill: {command}')
                self.executed_pub.publish(String(data=command))
                self.last_sent = 'kup'
            if self.pulse_request:
                skill, ms, _ = self.pulse_request
                self.pulse_request = None
                self.get_logger().info(f'Pulse: {self.pulse_text(skill, ms)}')
                self.pulse_started = (skill, now, now + ms / 1000.0)
                self.executed_pub.publish(String(data=skill))
            if self.pulse_running(now):
                return
            if desired != self.last_sent:
                self.get_logger().info(f'Command: {desired}')
                self.last_sent = desired
                self.executed_pub.publish(String(data=desired))
            return
        if now - self.last_latency_pub >= 0.2:
            self.latency_pub.publish(Float32(data=float(self.latency(now))))
            self.last_latency_pub = now
        try:
            if self.socket is None:
                if now < self.next_connect:
                    return
                self.latency_pub.publish(Float32(data=DISCONNECTED_LATENCY))
                self.socket = self.ws_module.create_connection(self.url, timeout=CONNECT_TIMEOUT)
                self.socket.settimeout(0.001)
                # Never replay a motion received before connecting/reconnecting.
                self.last_input = 0.0
                self.last_sent = None
                self.pending = None
                self.queued = None
                self.pulse_request = None
                self.pulse_started = None
                self.skill_request = None
                self.pending_skill = False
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
                if (reply.get('type') == 'error' or reply.get('status') == 'error') and self.pending_skill and \
                        self.pending and reply.get('taskId') in (None, self.pending[0]):
                    # a rejected skill is no reason to reconnect: report it and go on
                    self.get_logger().error(f'robot rejected {self.pending[1]}: {reply}')
                    self.executed_pub.publish(String(data=f'error:{self.pending[1]}'))
                    self.pending, self.pending_skill, self.last_sent = None, False, 'kup'
                    continue
                if reply.get('type') == 'error' or reply.get('status') == 'error':
                    raise RuntimeError(f'Petoi rejected command: {reply}')
                if not self.pending or reply.get('taskId') != self.pending[0]:
                    continue
                if self.pending[3] is not None and reply.get('status') in ('running', 'completed'):
                    self.pulse_start(time.monotonic())
                if reply.get('status') == 'completed' and self.pending_skill:
                    # the skill ends in its own posture: no automatic stop afterwards
                    self.executed_pub.publish(String(data=self.pending[1]))
                    self.get_logger().info(f'robot executed {self.pending[1]}')
                    self.pending, self.pending_skill, self.last_sent = None, False, 'kup'
                    continue
                if reply.get('status') == 'completed':
                    if not self.pending[1].startswith('q'):
                        self.last_sent = self.pending[1]
                        self.executed_pub.publish(String(data=self.pending[1]))
                    self.pending = None
            limit = COMPLETION_TIMEOUT + (30.0 if self.pending and self.pending[1].startswith('q') else 0.0)
            if self.pending_skill:
                limit = SKILL_TIMEOUT
            if self.pending and now - self.pending[2] > limit:
                raise TimeoutError('No command completion from Petoi')
            if now - self.heartbeat > 10:
                self.socket.send(json.dumps({'type': 'heartbeat'}))
                self.heartbeat = now
            if self.pulse_running(now):
                return
            if self.pending is None and self.skill_request:
                command, requested = self.skill_request
                self.skill_request = None
                self.get_logger().info(f'sending skill {command}')
                self.send_command(command)
                self.pending_skill = True
                self.queued = None
                self.last_input = 0.0  # no old cmd_vel after the skill
                return
            if self.pending is None and self.pulse_request:
                skill, ms, requested = self.pulse_request
                self.pulse_request = None
                if now - requested <= PULSE_MAX_AGE:
                    self.send_command(self.pulse_text(skill, ms))
                    self.pending = self.pending[:3] + ((skill, ms),)
                    self.queued = None
                    self.last_input = 0.0  # a cmd_vel from before the pulse must not follow it
                    return
                self.get_logger().warning(f'dropped pulse {skill} {ms} ms: could not be sent for {now - requested:.1f} s')
            if self.pending is None:
                command = desired
                if self.queued and desired == 'kup' and self.queued[0] != self.last_sent \
                        and now - self.queued[1] <= QUEUED_MOVE_MAX_AGE:
                    # a short move came in while the previous command was not confirmed yet: do not drop it,
                    # the stop follows as soon as the robot confirmed the move
                    command = self.queued[0]
                    self.get_logger().info(f'sending {command} that was requested while waiting for the robot')
                self.queued = None
                if command != self.last_sent:
                    self.send_command(command)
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
