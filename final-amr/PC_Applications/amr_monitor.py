import csv
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk, messagebox

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None

ARENA_M = 3.60
CELLS = 5


def parse_line(text):
    if not text.startswith("AMR "):
        return None
    data = {}
    for token in text.split()[1:]:
        if "=" not in token:
            continue
        key, value = token.split("=", 1)
        data[key] = value
    if "pose" not in data:
        return None
    try:
        x, y, th = (float(v) for v in data["pose"].split(","))
    except ValueError:
        return None
    return {
        "x": x,
        "y": y,
        "theta": th,
        "state": data.get("st", "?"),
        "run": data.get("run", "0") == "1",
        "icp": data.get("icp", "0") == "1",
        "map": int(data.get("map", "0")),
        "path": int(data.get("path", "0")),
        "scan": int(data.get("scan", "0")),
        "lidar": data.get("lid", "0/0/0"),
        "imu": data.get("imu", "0/0"),
        "cmd": data.get("cmd", "0,0"),
    }


class Monitor:
    def __init__(self, root):
        self.root = root
        self.port = None
        self.reader = None
        self.running = False
        self.lines = queue.Queue()
        self.last = None
        self.csv_file = None
        self.csv_writer = None

        root.title("EBU6470U AMR monitor")
        root.geometry("980x560")

        left = ttk.Frame(root, padding=8)
        left.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

        self.canvas = tk.Canvas(left, width=520, height=520, bg="#101418")
        self.canvas.pack()

        right = ttk.Frame(root, padding=8)
        right.pack(side=tk.RIGHT, fill=tk.Y)

        ttk.Label(right, text="Port").pack(anchor="w")
        self.port_box = ttk.Combobox(right, width=28, values=self.ports())
        self.port_box.pack(anchor="w", pady=2)
        if self.port_box["values"]:
            self.port_box.current(0)
        ttk.Button(right, text="Connect", command=self.connect).pack(anchor="w", pady=2)
        ttk.Button(right, text="Disconnect", command=self.disconnect).pack(anchor="w", pady=2)

        self.status = tk.StringVar(value="idle")
        ttk.Label(right, textvariable=self.status, justify="left", wraplength=280).pack(
            anchor="w", pady=8
        )

        ttk.Separator(right).pack(fill=tk.X, pady=6)

        ttk.Button(right, text="GO", command=lambda: self.send("GO")).pack(anchor="w", pady=2)
        ttk.Button(right, text="STOP", command=lambda: self.send("X")).pack(anchor="w", pady=2)
        ttk.Button(right, text="RESET", command=lambda: self.send("R")).pack(anchor="w", pady=2)

        ttk.Label(right, text="Start cell (x y, metres)").pack(anchor="w", pady=(10, 0))
        self.start_entry = ttk.Entry(right, width=18)
        self.start_entry.insert(0, "0.35 1.05")
        self.start_entry.pack(anchor="w")
        ttk.Button(right, text="Send start", command=self.send_start).pack(anchor="w", pady=2)

        ttk.Label(right, text="Exit cell (x y, metres)").pack(anchor="w", pady=(10, 0))
        self.goal_entry = ttk.Entry(right, width=18)
        self.goal_entry.insert(0, "1.75 3.15")
        self.goal_entry.pack(anchor="w")
        ttk.Button(right, text="Send exit", command=self.send_goal).pack(anchor="w", pady=2)

        ttk.Button(right, text="Toggle CSV log", command=self.toggle_csv).pack(anchor="w", pady=(14, 2))

        self.draw_arena()
        self.root.after(60, self.poll)

    def ports(self):
        if serial is None:
            return []
        return [p.device for p in list_ports.comports()]

    def connect(self):
        if serial is None:
            messagebox.showerror("pyserial missing", "pip install pyserial")
            return
        name = self.port_box.get()
        if not name:
            return
        try:
            self.port = serial.Serial(name, 115200, timeout=0.2)
        except Exception as exc:
            messagebox.showerror("open failed", str(exc))
            return
        self.running = True
        self.reader = threading.Thread(target=self.read_loop, daemon=True)
        self.reader.start()
        self.status.set(f"connected {name}")

    def disconnect(self):
        self.running = False
        time.sleep(0.25)
        if self.port:
            try:
                self.port.close()
            except Exception:
                pass
        self.port = None
        self.status.set("disconnected")

    def read_loop(self):
        while self.running and self.port:
            try:
                raw = self.port.readline()
            except Exception:
                break
            if not raw:
                continue
            text = raw.decode("ascii", "ignore").strip()
            if text:
                self.lines.put(text)

    def send(self, text):
        if not self.port:
            self.status.set("not connected")
            return
        try:
            self.port.write((text + "\r\n").encode("ascii"))
        except Exception as exc:
            self.status.set(f"write failed: {exc}")

    def send_start(self):
        self.send("S " + self.start_entry.get().strip())

    def send_goal(self):
        self.send("E " + self.goal_entry.get().strip())

    def toggle_csv(self):
        if self.csv_file:
            self.csv_file.close()
            self.csv_file = None
            self.csv_writer = None
            self.status.set("csv closed")
            return
        name = time.strftime("amr_log_%Y%m%d_%H%M%S.csv")
        self.csv_file = open(name, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(["t", "x", "y", "theta", "state", "path", "map", "scan"])
        self.status.set(f"logging {name}")

    def poll(self):
        while not self.lines.empty():
            text = self.lines.get()
            parsed = parse_line(text)
            if parsed:
                self.last = parsed
                if self.csv_writer:
                    self.csv_writer.writerow(
                        [
                            round(time.time(), 3),
                            round(parsed["x"], 3),
                            round(parsed["y"], 3),
                            round(parsed["theta"], 3),
                            parsed["state"],
                            parsed["path"],
                            parsed["map"],
                            parsed["scan"],
                        ]
                    )
            elif text.startswith("BT:") or text.startswith("READY"):
                self.status.set(text)
        if self.last:
            self.draw_pose()
            d = self.last
            self.status.set(
                f"{d['state']} run={int(d['run'])} icp={int(d['icp'])}\n"
                f"pose {d['x']:.2f} {d['y']:.2f} {d['theta']:.2f}\n"
                f"path {d['path']} cells, map {d['map']}\n"
                f"lidar {d['lidar']} imu {d['imu']}\ncmd {d['cmd']}"
            )
        self.root.after(80, self.poll)

    def draw_arena(self):
        c = self.canvas
        c.delete("all")
        size = 520
        margin = 30
        self.scale = (size - 2 * margin) / ARENA_M
        c.create_rectangle(margin, margin, size - margin, size - margin, outline="#4a5568")
        step = ARENA_M / CELLS
        for i in range(1, CELLS):
            p = margin + i * step * self.scale
            c.create_line(p, margin, p, size - margin, fill="#1f2933")
            c.create_line(margin, p, size - margin, p, fill="#1f2933")
        for i in range(CELLS):
            for j in range(CELLS):
                cx = margin + (i + 0.5) * step * self.scale
                cy = size - margin - (j + 0.5) * step * self.scale
                c.create_text(cx, cy, text=f"{i},{j}", fill="#2f3b47", font=("Segoe UI", 8))

    def to_canvas(self, x, y):
        margin = 30
        size = 520
        return margin + x * self.scale, size - margin - y * self.scale

    def draw_pose(self):
        c = self.canvas
        c.delete("robot")
        d = self.last
        px, py = self.to_canvas(d["x"], d["y"])
        length = 16
        hx = px + length * __import__("math").cos(d["theta"])
        hy = py - length * __import__("math").sin(d["theta"])
        c.create_oval(px - 8, py - 8, px + 8, py + 8, fill="#38b2ac", outline="", tags="robot")
        c.create_line(px, py, hx, hy, fill="#f6e05e", width=3, tags="robot")


def main():
    root = tk.Tk()
    Monitor(root)
    root.mainloop()


if __name__ == "__main__":
    main()
