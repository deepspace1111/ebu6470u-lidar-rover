"""AMR 感知可视化：读取车上的占据栅格地图并实时绘制。

用法：python amr_view.py [串口] [波特率]
默认 COM6 115200（USB 虚拟串口，出图约 0.5 s）。
蓝牙 COM7 9600 也能用，但一次出图约 5 s。
"""

import queue
import re
import sys
import threading
import tkinter as tk
from tkinter import ttk

import serial

CELL = 7
BG = "#141414"
FREE = "#d9d9d9"
WALL = "#c0392b"
ROBOT = "#2e86de"
GOAL = "#27ae60"
GRID = "#262626"

ROW_RE = re.compile(r"^([0-9a-f]{2}) (.+)$")


class Link:
    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.lines = queue.Queue()
        self.status = queue.Queue()
        self.ser = None
        self.stopped = False
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def _run(self):
        try:
            ser = serial.Serial()
            ser.port = self.port
            ser.baudrate = self.baud
            ser.dtr = False
            ser.rts = False
            ser.timeout = 0.2
            ser.write_timeout = 0.8
            ser.open()
        except Exception as exc:
            self.status.put("打开 %s 失败：%s" % (self.port, exc))
            return
        self.ser = ser
        self.status.put("%s 已连接 %d" % (self.port, self.baud))
        buf = b""
        while not self.stopped:
            try:
                chunk = ser.read(2048)
            except Exception as exc:
                self.status.put("读取失败：%s" % exc)
                break
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.lines.put(line.decode("ascii", "replace").rstrip("\r"))
        try:
            ser.close()
        except Exception:
            pass

    def send(self, text):
        if self.ser is None:
            return
        try:
            self.ser.write((text + "\r\n").encode("ascii"))
        except Exception as exc:
            self.status.put("发送失败：%s" % exc)


class App:
    def __init__(self, root, port, baud):
        self.root = root
        self.link = Link(port, baud)
        self.map = None
        self.meta = None
        self.pose = None
        self.goal = None
        self.telemetry = {}
        self.pending = None
        self.pending_rows = []
        self.show_free = tk.BooleanVar(value=True)
        self.auto = tk.BooleanVar(value=True)

        root.title("AMR 感知视图  %s" % port)
        root.configure(bg=BG)

        bar = tk.Frame(root, bg=BG)
        bar.pack(side=tk.TOP, fill=tk.X, padx=6, pady=4)

        ttk.Button(bar, text="刷新地图 (D)", command=lambda: self.link.send("D")).pack(side=tk.LEFT)
        ttk.Button(bar, text="GO (G)", command=lambda: self.link.send("G")).pack(side=tk.LEFT, padx=4)
        ttk.Button(bar, text="停止 (X)", command=lambda: self.link.send("X")).pack(side=tk.LEFT)
        ttk.Button(bar, text="复位 (R)", command=lambda: self.link.send("R")).pack(side=tk.LEFT, padx=4)
        ttk.Checkbutton(bar, text="每 3 秒自动取图", variable=self.auto).pack(side=tk.LEFT, padx=8)
        ttk.Checkbutton(bar, text="显示自由格", variable=self.show_free,
                        command=self.redraw).pack(side=tk.LEFT)

        self.status = tk.StringVar(value="未连接")
        tk.Label(root, textvariable=self.status, bg=BG, fg="#9e9e9e", anchor="w",
                 font=("Consolas", 9)).pack(side=tk.TOP, fill=tk.X, padx=6)

        self.canvas = tk.Canvas(root, width=72 * CELL, height=72 * CELL, bg=BG,
                                highlightthickness=0)
        self.canvas.pack(side=tk.TOP, padx=6, pady=4)

        self.info = tk.StringVar(value="")
        tk.Label(root, textvariable=self.info, bg=BG, fg="#e0e0e0", anchor="w", justify="left",
                 font=("Consolas", 9)).pack(side=tk.TOP, fill=tk.X, padx=6, pady=(0, 6))

        self.link.start()
        root.after(120, self.pump)
        root.after(3000, self.tick)

    def tick(self):
        if self.auto.get():
            self.link.send("D")
        self.root.after(3000, self.tick)

    def pump(self):
        while True:
            try:
                status = self.link.status.get_nowait()
            except queue.Empty:
                break
            self.status.set(status)

        consumed = 0
        while consumed < 4000:
            try:
                line = self.link.lines.get_nowait()
            except queue.Empty:
                break
            consumed += 1
            self.feed(line)

        if self.pending is not None and self.map is not None:
            self.redraw()
            self.pending = None
        self.root.after(120, self.pump)

    def feed(self, line):
        if line.startswith("MAP "):
            parts = line.split()
            try:
                self.meta = {
                    "w": int(parts[1]),
                    "h": int(parts[2]),
                    "ox": float(parts[3]),
                    "oy": float(parts[4]),
                    "res": float(parts[5]),
                    "gx": float(parts[6]),
                    "gy": float(parts[7]),
                    "px": float(parts[8]),
                    "py": float(parts[9]),
                    "pth": float(parts[10]),
                }
            except (IndexError, ValueError):
                self.meta = None
                return
            self.pending_rows = []
            return

        if self.meta is not None and len(self.pending_rows) < self.meta["h"]:
            m = ROW_RE.match(line)
            if m and len(m.group(2)) == self.meta["w"]:
                self.pending_rows.append(m.group(2))
                if len(self.pending_rows) == self.meta["h"]:
                    self.map = list(self.pending_rows)
                    self.pose = (self.meta["px"], self.meta["py"], self.meta["pth"])
                    self.goal = (self.meta["gx"], self.meta["gy"])
                    self.pending_rows = []
                    self.pending = True
                return

        if line.startswith("AMR "):
            for token in line.split()[1:]:
                if "=" in token:
                    key, value = token.split("=", 1)
                    self.telemetry[key] = value
            return

        if line:
            self.status.set(line)

    def to_px(self, x, y):
        if self.meta is None:
            return 0.0, 0.0
        cx = (x - self.meta["ox"]) / self.meta["res"]
        cy = (y - self.meta["oy"]) / self.meta["res"]
        return cx * CELL, (self.meta["h"] - cy) * CELL

    def redraw(self):
        if self.map is None or self.meta is None:
            return
        c = self.canvas
        c.delete("all")
        h = self.meta["h"]
        w = self.meta["w"]

        for gy in range(0, h + 1, 10):
            y = (h - gy) * CELL
            c.create_line(0, y, w * CELL, y, fill=GRID)
        for gx in range(0, w + 1, 10):
            x = gx * CELL
            c.create_line(x, 0, x, h * CELL, fill=GRID)

        show_free = self.show_free.get()
        for row_idx, row in enumerate(self.map):
            y0 = (h - row_idx - 1) * CELL
            y1 = y0 + CELL
            for col in range(min(w, len(row))):
                ch = row[col]
                if ch == "#":
                    c.create_rectangle(col * CELL, y0, col * CELL + CELL, y1,
                                       fill=WALL, outline="")
                elif ch == "." and show_free:
                    c.create_rectangle(col * CELL, y0, col * CELL + CELL, y1,
                                       fill=FREE, outline="")

        if self.goal:
            gx, gy = self.to_px(self.goal[0], self.goal[1])
            c.create_line(gx - 7, gy, gx + 7, gy, fill=GOAL, width=2)
            c.create_line(gx, gy - 7, gx, gy + 7, fill=GOAL, width=2)
            c.create_oval(gx - 9, gy - 9, gx + 9, gy + 9, outline=GOAL)

        if self.pose:
            px, py, pth = self.pose
            x, y = self.to_px(px, py)
            import math
            size = 9.0
            pts = []
            for ang, dist in ((0.0, size), (2.5, size * 0.62), (-2.5, size * 0.62)):
                a = pth + ang
                pts.extend([x + dist * math.cos(a), y - dist * math.sin(a)])
            c.create_polygon(pts, fill=ROBOT, outline="white")

        t = self.telemetry
        lines = []
        if t:
            lines.append("st=%s run=%s  pose=%s  cmd=%s  path=%s  np=%s diag=%s" % (
                t.get("st", "?"), t.get("run", "?"), t.get("pose", "?"), t.get("cmd", "?"),
                t.get("path", "?"), t.get("np", "?"), t.get("diag", "?")))
            lines.append("front=%s left=%s right=%s  glo=%s gd=%s  fs=%s  map=%s scan=%s" % (
                t.get("front", "?"), t.get("left", "?"), t.get("right", "?"),
                t.get("glo", "?"), t.get("gd", "?"), t.get("fs", "?"),
                t.get("map", "?"), t.get("scan", "?")))
        if self.meta:
            lines.append("地图 %dx%d  %.2f m/格  原点(%.2f,%.2f)  目标(%.2f,%.2f)" % (
                self.meta["w"], self.meta["h"], self.meta["res"],
                self.meta["ox"], self.meta["oy"], self.meta["gx"], self.meta["gy"]))
        self.info.set("\n".join(lines))


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM6"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200
    root = tk.Tk()
    root.geometry("600x720+30+20")
    App(root, port, baud)
    root.mainloop()


if __name__ == "__main__":
    main()
