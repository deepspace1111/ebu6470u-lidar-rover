"""Serial input, replay and state for the Block 4 demonstration dashboard."""

from collections import deque
from decimal import Decimal
from pathlib import Path
from queue import Empty, Queue
import re
import struct
import sys
from threading import Event, Thread
import time

import serial


PART2_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(PART2_DIR.parents[1] / "block3-sensor-telemetry"))
from viewer import Receiver, SIZE


NAV_FRESH_SECONDS = 3
KEY_VALUE = re.compile(r"(\w+)=([^\s]+)")
COORDINATE = re.compile(r"[+-]?[0-9]{1,4}(?:\.[0-9]{1,3})?")
SECTORS = 36
BT_NAV_SIM = 0x10
BT_HEALTH = 0x20
BT_NAV_REAL = 0x30
NAV_MODES = {BT_NAV_SIM: "SIM", BT_NAV_REAL: "REAL"}
NAV_STATES = ("IDLE", "WAIT_PATH", "TRACKING", "ARRIVED", "STOPPED", "OUT_OF_RANGE",
              "DISARMED", "ARMED")


def report_fields(line):
    kind = line.partition(" ")[0]
    return kind, dict(KEY_VALUE.findall(line))


def target_command(x, y):
    values = []
    for value in (x.strip(), y.strip()):
        if not COORDINATE.fullmatch(value):
            raise ValueError("坐标须为米，最多三位小数。")
        number = Decimal(value)
        if abs(number) > Decimal("3.2"):
            raise ValueError("X、Y 各须在 −3.2 m 到 3.2 m 之间。")
        values.append(format(number, "f"))
    return f"TARGET {' '.join(values)}"


class DashboardData:
    def __init__(self):
        self.receiver = Receiver()
        self.sectors = {}
        self.heading = None
        self.telemetry_time = None
        self.reports = {}
        self.track_time = None
        self.trace = deque(maxlen=950)
        self.tracking_id = None
        self.start_pose = None
        self.pose = None
        self.goal = None
        self.ack = "—"
        self.last_radio_ack = None

    def receive_telemetry(self, raw, now, wireless=False):
        reports = []
        for heading, points in self.receiver.feed(raw):
            self.telemetry_time = now
            self.heading = heading
            for angle, distance in points:
                if angle < 23040 and distance:
                    self.sectors[angle // 640] = (now, angle / 64, distance / 4000)
            if wireless and self.receiver.auxiliary:
                tag, payload = self.receiver.auxiliary
                reports.extend(self.radio_reports(tag, payload))
        return reports

    def radio_reports(self, tag, payload):
        if tag == BT_HEALTH:
            scans, drops, samples, missed, oled = struct.unpack("<I4H", payload)
            return [f"C1 scans={scans} qdrop={drops}", f"IMU samples_s={samples} missed={missed}",
                    f"OLED ready={oled >> 15} faults={oled & 0x7fff}"]
        mode = NAV_MODES.get(tag)
        if mode is None:
            return []
        revision, x, y, target_x, target_y, summary = struct.unpack("<HhhhhH", payload)
        reached, count = summary & 63, (summary >> 6) & 63
        state_value = (summary >> 12) & 7
        if state_value >= len(NAV_STATES) or reached > count or count > 32:
            return []
        state = NAV_STATES[state_value]
        result = state if state in ("STOPPED", "OUT_OF_RANGE") else "READY"
        reports = []
        if summary & 0x8000 and self.last_radio_ack != (mode, revision, result):
            self.last_radio_ack = mode, revision, result
            reports.append(f"NAV id={revision} state={result} x_mm={target_x} "
                           f"y_mm={target_y} waypoints={count}")
        reports.append(f"TRACK mode={mode} id={revision} state={state} x_mm={x} y_mm={y} "
                       f"points={reached}/{count}")
        return reports

    def receive_report(self, line, now):
        kind, fields = report_fields(line)
        if kind not in ("C1", "IMU", "RTOS", "TRACK", "NAV", "NAV_RX", "OLED"):
            return None
        self.reports[kind] = fields
        if kind == "NAV":
            state = fields.get("state")
            if state in ("READY", "OUT_OF_RANGE"):
                self.goal = self.read_pose(fields)
                self.start_pose = self.pose if state == "READY" else None
                if state == "READY":
                    self.trace.clear()
                    if self.pose is not None:
                        self.trace.append(self.pose)
            elif state == "STOPPED":
                self.goal = None
            self.ack = {"READY": "目标已接收", "OUT_OF_RANGE": "目标超出可规划范围",
                        "STOPPED": "已确认停止"}.get(state, state or "—")
        elif kind == "TRACK" and fields.get("mode") in NAV_MODES.values():
            point = self.read_pose(fields)
            if point is not None:
                revision = fields.get("id")
                if fields.get("mode") == "REAL" and fields.get("state") == "ARMED":
                    self.trace.clear()
                    self.goal = self.start_pose = None
                if self.tracking_id != revision and fields.get("state") == "TRACKING":
                    if self.reports.get("NAV", {}).get("id") != revision:
                        self.trace.clear()
                        self.goal = None
                        self.start_pose = self.pose
                self.tracking_id = revision
                self.track_time = now
                self.pose = point
                if not self.trace or self.trace[-1] != point:
                    self.trace.append(point)
        return kind

    @staticmethod
    def read_pose(fields):
        try:
            return int(fields["x_mm"]) / 1000, int(fields["y_mm"]) / 1000
        except (KeyError, ValueError):
            return None

    def nav_available(self, now):
        return (self.reports.get("TRACK", {}).get("mode") in NAV_MODES.values()
                and self.track_time is not None and now - self.track_time < NAV_FRESH_SECONDS)


class LiveSerial:
    def __init__(self, usb_port, bt_port):
        self.events = Queue()
        self.commands = Queue()
        self.stopping = Event()
        self.thread = Thread(target=self.run, args=(usb_port, bt_port), daemon=True)
        self.thread.start()

    @staticmethod
    def open_port(name, baud):
        port = serial.Serial(baudrate=baud, timeout=0, write_timeout=0.8)
        port.port = name
        port.dtr = False
        port.rts = False
        port.open()
        return port

    def close(self):
        self.stopping.set()

    def send(self, command):
        self.commands.put((command, time.monotonic()))

    def run(self, usb_name, bt_name):
        ports = {}
        usb_buffer = bytearray()
        wireless_rx = Receiver()
        last_nav_report = None
        last_radio_mode = None
        last_radio_report = None
        try:
            for key, name, baud in (("usb", usb_name, 115200), ("bt", bt_name, 9600)):
                if not name:
                    continue
                if self.stopping.is_set():
                    return
                try:
                    ports[key] = self.open_port(name, baud)
                    self.events.put(("port", (key, True, f"{name} 已打开")))
                except (OSError, ValueError) as error:
                    self.events.put(("port", (key, False, f"{name} 无法打开 · {error}")))
            while ports and not self.stopping.is_set():
                for key, port in list(ports.items()):
                    try:
                        raw = port.read(min(port.in_waiting, 8192))
                        if key == "usb":
                            usb_buffer.extend(raw)
                            while b"\n" in usb_buffer:
                                line, _, usb_buffer = usb_buffer.partition(b"\n")
                                text = line.decode("ascii", errors="replace").strip()
                                kind, fields = report_fields(text)
                                if kind == "TRACK":
                                    if fields.get("mode") in NAV_MODES.values():
                                        last_nav_report = time.monotonic()
                                self.events.put(("line", text))
                            if len(usb_buffer) > 4096:
                                usb_buffer.clear()
                        elif raw:
                            for _ in wireless_rx.feed(raw):
                                if wireless_rx.auxiliary and wireless_rx.auxiliary[0] in NAV_MODES:
                                    last_radio_mode = NAV_MODES[wireless_rx.auxiliary[0]]
                                    last_radio_report = last_nav_report = time.monotonic()
                            self.events.put(("telemetry", raw))
                    except OSError as error:
                        ports.pop(key).close()
                        self.events.put(("port", (key, False, f"{port.port} 已断开 · {error}")))
                try:
                    command, queued_at = self.commands.get_nowait()
                except Empty:
                    pass
                else:
                    now = time.monotonic()
                    if (self.stopping.is_set() or "bt" not in ports or
                            (command != "STOP" and (last_nav_report is None or
                             now - last_nav_report >= NAV_FRESH_SECONDS or now - queued_at >= 0.5))):
                        if command != "PING":
                            self.events.put(("notice", "命令未发送。请检查蓝牙连接及主板导航状态。"))
                    elif command == "PING" and (last_radio_mode != "REAL" or
                                                 now - last_radio_report >= 0.7):
                        pass
                    else:
                        try:
                            ports["bt"].write((command + "\n").encode("ascii"))
                            if command != "PING":
                                self.events.put(("sent", f"发送 {command}"))
                        except OSError as error:
                            self.events.put(("notice", f"命令发送失败 · {error}"))
                self.stopping.wait(0.02)
        finally:
            for port in ports.values():
                port.close()
            self.events.put(("done", None))


class Replay:
    def __init__(self, usb_log, bluetooth_log):
        lines = Path(usb_log).read_text(encoding="utf-8-sig", errors="replace").splitlines()
        self.groups = []
        group = []
        for line in lines:
            if line.startswith("C1 ht=") and group:
                self.groups.append(group)
                group = []
            group.append(line)
        if group:
            self.groups.append(group)
        self.raw = Path(bluetooth_log).read_bytes()
        if not self.groups or not self.raw:
            raise ValueError("回放需要 USB 日志和蓝牙数据。")
        self.duration = len(self.groups)
        self.elapsed = 0.0
        self.group_index = 0
        self.byte_index = 0

    def advance(self, seconds):
        self.elapsed = min(self.duration, self.elapsed + seconds)
        next_group = min(int(self.elapsed) + 1, len(self.groups))
        lines = [line for group in self.groups[self.group_index:next_group] for line in group]
        self.group_index = next_group
        end = min(len(self.raw), int(len(self.raw) * self.elapsed / self.duration))
        if self.elapsed < self.duration:
            end -= end % SIZE
        raw = self.raw[self.byte_index:end]
        self.byte_index = end
        return lines, raw
