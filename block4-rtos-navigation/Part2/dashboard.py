"""Block 4 desktop dashboard for NUCLEO serial diagnostics and HC-04 telemetry."""

import argparse
import math
from queue import Empty
import re
import time
import tkinter as tk

from dashboard_data import DashboardData, LiveSerial, PART2_DIR, Replay, target_command


BG = "#0B111C"
PANEL = "#131E2E"
INSET = "#0E1725"
BORDER = "#25364B"
TEXT = "#EEF5FF"
MUTED = "#9CAEC6"
GRID = "#263B51"
CYAN = "#57E2DA"
BLUE = "#84ADFF"
GOLD = "#FFC880"
RED = "#FFACAD"
FACE = "Microsoft YaHei UI"
MONO = "Consolas"
STATE_LABELS = {
    "IDLE": "待命", "WAIT_PATH": "等待路径", "TRACKING": "跟踪中",
    "ARRIVED": "已到达", "STOPPED": "已停止", "OUT_OF_RANGE": "超出范围",
    "DISARMED": "电机锁定", "ARMED": "已解锁，待发送目标",
}


def label(parent, text="", size=10, color=TEXT, bg=PANEL, bold=False, **kwargs):
    return tk.Label(parent, text=text, font=(FACE, size, "bold" if bold else "normal"),
                    fg=color, bg=bg, **kwargs)


def panel(parent, **kwargs):
    return tk.Frame(parent, bg=PANEL, highlightthickness=1, highlightbackground=BORDER,
                    **kwargs)


def button(parent, text, action, bg=BORDER, fg=TEXT, **kwargs):
    return tk.Button(parent, text=text, command=action, relief="flat", bd=0,
                     font=(FACE, 10, "bold"), bg=bg, fg=fg, cursor="hand2",
                     activebackground=bg, activeforeground=fg, disabledforeground=MUTED,
                     padx=12, pady=6, **kwargs)


def entry(parent, value, width):
    return tk.Entry(parent, textvariable=value, width=width, font=(MONO, 11),
                    bg=INSET, fg=TEXT, insertbackground=CYAN, relief="flat", bd=0,
                    highlightthickness=1, highlightbackground=BORDER, highlightcolor=CYAN)


def pretty(value):
    return f"{int(value):,}" if value and value.isdecimal() else "—"


def xy(point):
    return f"({point[0]:.3f}, {point[1]:.3f}) m" if point is not None else "—"


class Chart(tk.Canvas):
    def __init__(self, area, radar):
        super().__init__(area, bg=INSET, height=238, width=100, highlightthickness=0)
        self.radar = radar

    def draw(self, data, now):
        width, height = self.winfo_width(), self.winfo_height()
        if min(width, height) < 40:
            return
        self.delete("all")
        cx, cy = width / 2, height / 2
        half = min(cx - 32, cy - 25)
        if self.radar:
            scale = half / 4
            self.draw_radar(data, now, cx, cy, scale)
        else:
            positions = [p for p in (*data.trace, data.goal, data.pose) if p is not None]
            bound = max((max(abs(x), abs(y)) for x, y in positions), default=1.5)
            extent = max(1.6, bound + 0.16)
            self.draw_route(data, cx, cy, half / extent, extent)

    def draw_radar(self, data, now, cx, cy, scale):
        for meters in range(1, 5):
            radius = meters * scale
            self.create_oval(cx - radius, cy - radius, cx + radius, cy + radius,
                             outline=GRID, dash=(2, 4) if meters != 4 else ())
            self.create_text(cx + 6, cy - radius - 1, text=f"{meters} m",
                             anchor="sw", font=(MONO, 8), fill=MUTED)
        radius = 4 * scale
        for rotation in range(0, 180, 45):
            angle = math.radians(rotation)
            dx, dy = radius * math.cos(angle), radius * math.sin(angle)
            self.create_line(cx - dx, cy + dy, cx + dx, cy - dy, fill=GRID)
        for timestamp, angle, distance in data.sectors.values():
            if now - timestamp >= 1.1 or distance > 4:
                continue
            theta = math.radians(angle)
            px = cx + scale * distance * math.cos(theta)
            py = cy - scale * distance * math.sin(theta)
            color = CYAN if now - timestamp < 0.4 else "#3B9D9C"
            self.create_oval(px - 3, py - 3, px + 3, py + 3, fill=color, outline="")
        self.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=TEXT, outline=INSET)
        self.create_text(cx + radius + 15, cy, text="0°", font=(MONO, 8), fill=MUTED)
        self.create_text(cx - radius - 18, cy, text="180°", font=(MONO, 8), fill=MUTED)
        if data.telemetry_time is None or now - data.telemetry_time > 2:
            self.empty("等待蓝牙遥测")

    def draw_route(self, data, cx, cy, scale, extent):
        def project(point):
            return cx + point[0] * scale, cy - point[1] * scale

        step = 0.5 if extent < 2 else 1
        for index in range(-int(extent / step), int(extent / step) + 1):
            value = index * step
            xp, yp = project((value, value))
            col = GRID if index else "#4D617C"
            self.create_line(xp, cy - extent * scale, xp, cy + extent * scale, fill=col)
            self.create_line(cx - extent * scale, yp, cx + extent * scale, yp, fill=col)
            if index:
                self.create_text(xp, cy + extent * scale + 11, text=f"{value:g}",
                                 font=(MONO, 8), fill=MUTED)
                self.create_text(cx - extent * scale - 8, yp, text=f"{value:g}",
                                 anchor="e", font=(MONO, 8), fill=MUTED)
        self.create_text(cx + extent * scale + 9, cy, text="X", font=(MONO, 9), fill=MUTED)
        self.create_text(cx, cy - extent * scale - 11, text="Y", font=(MONO, 9), fill=MUTED)

        if data.goal is not None:
            gx, gy = project(data.goal)
            if data.start_pose is not None and data.reports.get("TRACK", {}).get("mode") == "SIM":
                sx, sy = project(data.start_pose)
                self.create_line(sx, sy, gx, gy, dash=(4, 4), fill=GOLD)
            self.create_polygon(gx, gy - 7, gx + 7, gy, gx, gy + 7, gx - 7, gy,
                                fill=GOLD)
        if len(data.trace) >= 2:
            coords = [coordinate for point in data.trace for coordinate in project(point)]
            self.create_line(*coords, fill=BLUE, width=2.5)
        if data.pose is not None:
            px, py = project(data.pose)
            self.create_oval(px - 9, py - 9, px + 9, py + 9, outline=BLUE, width=1)
            self.create_oval(px - 5, py - 5, px + 5, py + 5, fill=BLUE, outline=INSET)
        else:
            self.empty("等待位姿")

    def empty(self, message):
        cx, cy = self.winfo_width() / 2, self.winfo_height() / 2
        self.create_rectangle(cx - 80, cy - 15, cx + 80, cy + 15, fill=PANEL, outline=BORDER)
        self.create_text(cx, cy, text=message, font=(FACE, 10), fill=MUTED)


class Dashboard:
    def __init__(self, root, replay=False):
        self.root = root
        self.data = DashboardData()
        self.live = None
        self.replay = None
        self.live_ports = {"usb": None, "bt": None}
        self.next_update = time.monotonic()
        self.next_ping = 0.0
        self.status_values = {}
        self.labels = {}
        self.report_count = 0
        self.follow_log = True
        self.last_nav_log = None
        self.last_tx = None
        self.usb_name = tk.StringVar(root)
        self.bt_name = tk.StringVar(root, "COM14")
        self.x = tk.StringVar(root, "0.00")
        self.y = tk.StringVar(root, "1.40")

        root.title("Block 4 · 小车运行台")
        root.geometry("1320x840")
        root.minsize(1080, 745)
        root.configure(bg=BG)
        root.protocol("WM_DELETE_WINDOW", self.close)
        shell = tk.Frame(root, bg=BG, padx=24, pady=17)
        shell.pack(fill="both", expand=True)
        self.build_header(shell)
        self.build_toolbar(shell)
        self.build_stats(shell)
        self.footer = label(shell, "COM14 · HC-04", 9,
                            color=MUTED, bg=BG, anchor="w")
        self.footer.pack(side="bottom", fill="x", pady=(7, 0))
        self.build_workspace(shell)
        if replay:
            self.start_replay()
        self.update()

    def build_header(self, shell):
        header = tk.Frame(shell, bg=BG)
        header.pack(fill="x", pady=(0, 13))
        mark = tk.Label(header, text="B4", font=("Bahnschrift", 19, "bold"),
                        fg=BG, bg=CYAN, width=3, height=1)
        mark.pack(side="left", padx=(0, 13))
        title = tk.Frame(header, bg=BG)
        title.pack(side="left")
        label(title, "小车运行台", 23, bg=BG, bold=True, anchor="w").pack(fill="x")
        label(title, "NUCLEO-F446RE   /   CMSIS-RTOS2", 9, bg=BG,
              color=MUTED, anchor="w").pack(fill="x")
        self.mode_label = label(header, "●  离线", 11, color=MUTED, bold=True,
                                padx=13, pady=6)
        self.mode_label.pack(side="right")

    def build_toolbar(self, shell):
        area = panel(shell, padx=12, pady=8)
        area.pack(fill="x", pady=(0, 11))
        for text, value in (("蓝牙", self.bt_name), ("USB 调试（可选）", self.usb_name)):
            label(area, text, 9, color=MUTED).pack(side="left", padx=(0, 7))
            entry(area, value, 8).pack(side="left", ipady=4, padx=(0, 16))
        self.connect_button = button(area, "连接蓝牙", self.toggle_live, bg=CYAN, fg=BG)
        self.connect_button.pack(side="left", padx=(0, 8))
        self.replay_button = button(area, "回放日志", self.start_replay)
        self.replay_button.pack(side="left")
        self.notice = label(area, "选择实时连接或回放已保存的上板日志", 9, color=MUTED,
                            anchor="e", justify="right")
        self.notice.pack(side="right", padx=(10, 0), fill="x", expand=True)

    def build_stats(self, shell):
        row = tk.Frame(shell, bg=BG)
        row.pack(fill="x", pady=(0, 11))
        for index, (key, name, color) in enumerate(
                (("lidar", "雷达扫描", CYAN), ("imu", "IMU 采样", BLUE),
                 ("bt", "蓝牙有效帧", CYAN), ("nav", "导航状态", GOLD))):
            box = panel(row, padx=13, pady=6)
            row.columnconfigure(index, weight=1, uniform="status")
            box.grid(row=0, column=index, sticky="nsew", padx=(0, 9 if index < 3 else 0))
            label(box, name, 10, color=MUTED, anchor="w").pack(fill="x")
            value = label(box, "—", 19, color=color, bold=True, anchor="w")
            value.pack(fill="x")
            detail = label(box, "等待数据", 9, color=MUTED, anchor="w")
            detail.pack(fill="x")
            self.status_values[key] = value, detail

    def build_workspace(self, shell):
        workspace = tk.Frame(shell, bg=BG)
        workspace.pack(fill="both", expand=True)
        workspace.columnconfigure(0, weight=1, uniform="chart")
        workspace.columnconfigure(1, weight=1, uniform="chart")
        workspace.columnconfigure(2, minsize=284)
        workspace.rowconfigure(0, weight=1)
        self.radar = self.make_chart(workspace, 0, "雷达扇区点", "COM14  ·  车体坐标", True)
        self.route = self.make_chart(workspace, 1, "导航轨迹", "坐标 / m", False)
        self.build_logs(workspace)
        self.build_controls(workspace)

    def make_chart(self, parent, column, title, subheading, radar):
        box = panel(parent, padx=11, pady=8)
        box.grid(row=0, column=column, padx=(0, 10), sticky="nsew")
        top = tk.Frame(box, bg=PANEL)
        top.pack(fill="x", pady=(0, 7))
        label(top, title, 13, bold=True).pack(side="left")
        label(top, subheading, 8, color=MUTED).pack(side="right")
        chart = Chart(box, radar)
        chart.pack(fill="both", expand=True)
        bottom = "● 雷达点     ·     显示半径 4 m" if radar else "● 位置与轨迹      ◆ 目标"
        label(box, bottom, 8, color=CYAN if radar else BLUE, anchor="w").pack(fill="x", pady=(5, 0))
        return chart

    def build_logs(self, parent):
        box = panel(parent, padx=11, pady=7)
        box.grid(row=1, column=0, columnspan=2, padx=(0, 10), pady=(10, 0), sticky="ew")
        title = tk.Frame(box, bg=PANEL)
        title.pack(fill="x", pady=(0, 4))
        label(title, "通信日志", 11, bold=True).pack(side="left")
        self.scroll_control = button(title, "暂停滚动", self.toggle_log_scroll)
        self.scroll_control.pack(side="right")
        self.log = tk.Text(box, height=5, wrap="word", bg=INSET, fg=MUTED,
                           font=(MONO, 9), borderwidth=0, padx=7, pady=5, state="disabled")
        self.log.pack(fill="x")
        self.log.tag_configure("route", foreground=BLUE)
        self.log.tag_configure("command", foreground=GOLD)
        self.log.tag_configure("notice", foreground=RED, font=(FACE, 9))

    def build_controls(self, parent):
        box = panel(parent, padx=12, pady=8)
        box.grid(row=0, column=2, rowspan=2, sticky="nsew")
        label(box, "导航控制", 14, bold=True, anchor="w").pack(fill="x")
        self.nav_mode_label = label(box, "等待导航状态", 9, color=GOLD, anchor="w")
        self.nav_mode_label.pack(fill="x", pady=(1, 7))
        label(box, "坐标预设", 9, color=MUTED, anchor="w").pack(fill="x")
        presets = tk.Frame(box, bg=PANEL)
        presets.pack(fill="x", pady=(4, 5))
        for i, (name, x, y) in enumerate((
                ("T1 · 前方", "0.00", "1.40"), ("T2 · 左侧", "-0.70", "0.70"),
                ("T3 · 右侧", "0.70", "0.70"), ("原点", "0.00", "0.00"))):
            presets.columnconfigure(i % 2, weight=1, uniform="preset")
            button(presets, name, lambda a=x, b=y: self.fill_goal(a, b)).grid(
                row=i // 2, column=i % 2, sticky="ew", padx=(0, 5 if i % 2 == 0 else 0),
                pady=(0, 4))

        coordinates = tk.Frame(box, bg=PANEL)
        coordinates.pack(fill="x")
        for name, value in (("X / m", self.x), ("Y / m", self.y)):
            field = tk.Frame(coordinates, bg=PANEL)
            field.pack(side="left", expand=True, fill="x", padx=(0, 5 if value == self.x else 0))
            label(field, name, 8, color=MUTED, anchor="w").pack(fill="x")
            entry(field, value, 7).pack(fill="x", ipady=5)
        actions = tk.Frame(box, bg=PANEL)
        actions.pack(fill="x", pady=(8, 7))
        self.send_button = button(actions, "发送目标", self.send_target, bg=CYAN, fg=BG)
        self.send_button.pack(side="left", fill="x", expand=True, padx=(0, 6))
        self.stop_button = button(actions, "STOP", lambda: self.send("STOP"), bg="#572F3A", fg=RED)
        self.stop_button.pack(side="right", fill="x", expand=True)
        self.labels["ack"] = label(box, "等待蓝牙连接", 9, color=MUTED,
                                   anchor="w", justify="left", wraplength=242)
        self.labels["ack"].pack(fill="x", pady=(1, 9))
        tk.Frame(box, bg=BORDER, height=1).pack(fill="x", pady=(0, 6))
        for name, title in (("pose", "当前位置"), ("goal", "当前目标"),
                            ("heading", "IMU 相对航向"), ("oled", "OLED / I²C")):
            item = tk.Frame(box, bg=PANEL)
            item.pack(fill="x", pady=2)
            label(item, title, 9, color=MUTED).pack(side="left")
            self.labels[name] = label(item, "—", 9, anchor="e")
            self.labels[name].pack(side="right", fill="x", expand=True)
        self.labels["ports"] = label(box, "USB 离线   ·   蓝牙离线", 8, color=MUTED, anchor="w")
        self.labels["ports"].pack(side="bottom", fill="x")

    def append_log(self, message, tag=""):
        self.log.configure(state="normal")
        self.log.insert("end", message + "\n", tag)
        if self.report_count == 210:
            self.log.delete("1.0", "2.0")
        else:
            self.report_count += 1
        if self.follow_log:
            self.log.see("end")
        self.log.configure(state="disabled")

    def toggle_log_scroll(self):
        self.follow_log = not self.follow_log
        self.scroll_control.configure(text="暂停滚动" if self.follow_log else "跟随最新")
        if self.follow_log:
            self.log.see("end")

    def reset_data(self):
        self.data = DashboardData()
        self.last_nav_log = self.last_tx = None
        self.next_ping = 0.0
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")
        self.report_count = 0

    def note(self, message, color=MUTED):
        self.notice.configure(text=message, fg=color)

    def fill_goal(self, x, y):
        self.x.set(x)
        self.y.set(y)

    def start_replay(self):
        if self.live is not None:
            return
        try:
            source = Replay(PART2_DIR / "replay" / "board.txt",
                            PART2_DIR / "replay" / "bluetooth.bin")
        except (OSError, ValueError) as error:
            self.note("无法打开回放文件", RED)
            self.append_log(str(error), "notice")
            return
        self.reset_data()
        self.replay = source
        self.next_update = time.monotonic()
        self.replay_button.configure(text="重新回放")
        self.note("正在回放 2026-11-19 上板联调记录", BLUE)

    def toggle_live(self):
        if self.live is not None:
            self.live.close()
            self.note("正在关闭串口…")
            self.connect_button.configure(state="disabled")
            return
        usb = self.usb_name.get().strip().upper()
        bt = self.bt_name.get().strip().upper()
        if (not re.fullmatch(r"COM[1-9][0-9]*", bt) or usb == bt
                or (usb and not re.fullmatch(r"COM[1-9][0-9]*", usb))):
            self.note("请输入有效的蓝牙 COM 端口，USB 调试可留空", RED)
            return
        self.reset_data()
        self.replay = None
        self.live_ports = {"usb": None, "bt": None}
        self.live = LiveSerial(usb, bt)
        self.connect_button.configure(text="断开连接")
        self.replay_button.configure(text="回放日志", state="disabled")
        self.note(f"正在连接 {bt}" + (f" / {usb}…" if usb else "…"))

    def live_ready(self, now):
        return (self.bluetooth_ready() and self.data.nav_available(now))

    def bluetooth_ready(self):
        return (self.live is not None and not self.live.stopping.is_set()
                and self.live_ports["bt"])

    def send_target(self):
        try:
            command = target_command(self.x.get(), self.y.get())
        except ValueError as error:
            self.note(str(error), RED)
        else:
            self.send(command)

    def send(self, command):
        now = time.monotonic()
        nav = self.data.reports.get("TRACK", {})
        if not self.bluetooth_ready() or (command != "STOP" and not self.live_ready(now)):
            self.note("等待蓝牙连接与主板导航状态", RED)
            return
        if command != "STOP" and nav.get("mode") == "REAL" and nav.get("state") != "ARMED":
            self.note("请先在起点按住 B1 半秒，再松开解锁", RED)
            return
        self.live.send(command)
        self.last_tx = now
        self.data.ack = "等待主板确认"

    def handle_line(self, line, now):
        kind = self.data.receive_report(line, now)
        if kind == "NAV":
            self.last_tx = None
            self.append_log(line, "route")
        elif kind == "TRACK":
            tracker = self.data.reports["TRACK"]
            state = tracker.get("id"), tracker.get("state")
            if state != self.last_nav_log:
                self.append_log(line, "route")
                self.last_nav_log = state
        elif line.startswith(">>"):
            self.append_log(line, "command")
        elif kind in ("C1", "IMU", "RTOS", "NAV_RX", "OLED"):
            self.append_log(line)

    def handle_live(self, now):
        while self.live is not None:
            try:
                kind, item = self.live.events.get_nowait()
            except Empty:
                break
            if kind == "line":
                if not (self.live_ports["bt"] and item.startswith("TRACK mode=REAL ")):
                    self.handle_line(item, now)
            elif kind == "telemetry":
                for line in self.data.receive_telemetry(item, now, wireless=True):
                    if line.startswith(("TRACK mode=REAL ", "NAV ")) or not self.live_ports["usb"]:
                        self.handle_line(line, now)
                    elif self.data.reports.get("TRACK", {}).get("mode") == "REAL":
                        self.handle_line(line, now)
            elif kind == "port":
                key, ok, message = item
                self.live_ports[key] = ok
                self.append_log(message, "" if ok else "notice")
                self.note(f"{message} · 等待主板状态" if ok and key == "bt" else message,
                          MUTED if ok else RED)
            elif kind == "sent":
                self.append_log(item, "command")
                self.note(item, BLUE)
            elif kind == "notice":
                self.note(item, RED)
                self.data.ack = "命令未确认"
                self.last_tx = None
                self.append_log(item, "notice")
            elif kind == "done":
                self.live = None
                self.live_ports = {"usb": None, "bt": None}
                self.connect_button.configure(text="连接蓝牙", state="normal")
                self.replay_button.configure(state="normal")
                self.note("未连接 · 如端口被占用，请关闭 PuTTY 或旧查看器")

    def update(self):
        now = time.monotonic()
        dt = max(0, now - self.next_update)
        self.next_update = now
        if self.live:
            self.handle_live(now)
            nav = self.data.reports.get("TRACK", {})
            if self.live_ready(now) and nav.get("mode") == "REAL" and now >= self.next_ping:
                self.live.send("PING")
                self.next_ping = now + 0.15
        if self.replay:
            lines, raw = self.replay.advance(dt)
            now = self.replay.elapsed
            for line in lines:
                self.handle_line(line, now)
            self.data.receive_telemetry(raw, now)
        self.refresh(now)
        self.root.after(95, self.update)

    def refresh(self, now):
        data = self.data
        reports = data.reports
        lidar, imu = reports.get("C1", {}), reports.get("IMU", {})
        nav, oled = reports.get("TRACK", {}), reports.get("OLED", {})
        rx = data.receiver
        live = self.live_ready(now)
        if self.replay:
            color, name = BLUE, "日志回放"
            self.footer.configure(text=f"回放  {self.replay.elapsed:04.1f} / {self.replay.duration} s"
                                       "       ·       2026-11-19 并发联调")
        else:
            color, name = ((CYAN, "蓝牙实时") if self.live_ports["bt"] else
                           (GOLD, "串口连接") if self.live else (MUTED, "离线"))
            text = f"{self.bt_name.get()} · HC-04"
            if self.usb_name.get():
                text += f"     /     {self.usb_name.get()} · USB 调试"
            if not self.live and reports:
                text += "     /     上次连接的读数"
            self.footer.configure(text=text)
        self.mode_label.configure(text=f"●  {name}", fg=color)
        if self.replay:
            ports = "回放数据   ·   指令发送已禁用"
        else:
            ports = "蓝牙在线" if self.live_ports["bt"] else "蓝牙离线"
            if self.usb_name.get():
                ports += "   ·   " + ("USB 在线" if self.live_ports["usb"] else "USB 离线")
        self.labels["ports"].configure(text=ports)
        mode = nav.get("mode")
        self.nav_mode_label.configure(text={"SIM": "模拟模式 · 电机输出禁用",
                                            "REAL": "实车模式 · B1 按住半秒再松开"}
                                       .get(mode, "等待导航状态"))
        target_ready = live and (mode == "SIM" or nav.get("state") == "ARMED")
        self.send_button.configure(state="normal" if target_ready else "disabled",
                                   bg=CYAN if target_ready else BORDER)
        stop_ready = self.bluetooth_ready()
        self.stop_button.configure(state="normal" if stop_ready else "disabled",
                                   bg="#572F3A" if stop_ready else BORDER)

        heading = data.heading
        if heading is None or data.telemetry_time is None or now - data.telemetry_time > 2:
            heading = None
            if imu.get("ready") == "1" and data.nav_available(now):
                value = imu.get("heading_cdeg", "")
                if value.lstrip("-").isdecimal():
                    heading = int(value) / 100
        angle = f"{heading:+.2f}°" if heading is not None else "—"
        self.labels["heading"].configure(text=angle)
        self.labels["pose"].configure(text=xy(data.pose))
        self.labels["goal"].configure(text=xy(data.goal))
        self.labels["oled"].configure(text=("在线 · " + pretty(oled.get("faults")) + " 故障")
                                     if oled.get("ready") == "1" else "—")
        ack = data.ack
        if self.last_tx is not None and now - self.last_tx >= 4:
            self.last_tx = None
            ack = data.ack = "主板暂未确认指令"
            self.note(ack, RED)
        if not self.replay and not live and self.last_tx is None:
            ack = ("等待主板导航状态" if self.live_ports["bt"] else "等待蓝牙连接")
        self.labels["ack"].configure(text=ack)
        stats = {
            "lidar": (f"{pretty(lidar['scans'])} 圈" if "scans" in lidar else "—",
                      f"DMA 丢块 {pretty(lidar.get('qdrop'))}"),
            "imu": (f"{pretty(imu['samples_s'])} Hz" if "samples_s" in imu else "—",
                    f"漏采 {pretty(imu.get('missed'))}   ·   航向 {angle}"),
            "bt": (f"{rx.frames:,} 帧" if rx.frames else "—",
                   f"序号缺口 {rx.missing:,}   ·   解码错误 {rx.bad:,}" if rx.frames else "等待遥测"),
            "nav": (STATE_LABELS.get(nav.get("state"), "—"),
                    f"路点 {nav.get('points', '—')}   ·   10 ms 任务"),
        }
        for key, (value, subtitle) in stats.items():
            self.status_values[key][0].configure(text=value)
            self.status_values[key][1].configure(text=subtitle)
        self.radar.draw(data, now)
        self.route.draw(data, now)

    def close(self):
        if self.live:
            self.live.close()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", action="store_true", help="start the saved log replay")
    args = parser.parse_args()
    root = tk.Tk()
    Dashboard(root, replay=args.replay)
    root.mainloop()


if __name__ == "__main__":
    main()
