"""Receive Block 3 telemetry from an HC-04 virtual serial port."""
import argparse
import binascii
import math
import struct
import time

SYNC = b"\xb3\x5a"
SIZE = 30


class Receiver:
    def __init__(self):
        self.buffer = bytearray()
        self.last_seq = None
        self.auxiliary = None
        self.frames = self.missing = self.bad = self.bytes = 0

    def feed(self, data):
        self.bytes += len(data)
        self.buffer.extend(data)
        while True:
            pos = self.buffer.find(SYNC)
            if pos < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer[-1:] == SYNC[:1] else b""
                return
            del self.buffer[:pos]
            if len(self.buffer) < SIZE:
                return
            frame = self.buffer[:SIZE]
            seq, angle, flags, count = struct.unpack_from("<HhBB", frame, 2)
            crc = struct.unpack_from("<H", frame, SIZE - 2)[0]
            if count > 5 or binascii.crc_hqx(frame[:-2], 0xffff) != crc:
                self.bad += 1
                del self.buffer[0]
                continue
            del self.buffer[:SIZE]
            if self.last_seq is not None:
                delta = (seq - self.last_seq) & 0xffff
                if 1 <= delta < 0x8000:
                    self.missing += delta - 1
            self.last_seq = seq
            self.frames += 1
            tag = flags & 0x30
            self.auxiliary = (tag, frame[16:28]) if tag and count <= 2 else None
            points = [struct.unpack_from("<HH", frame, 8 + i * 4) for i in range(count)]
            yield angle / 100 if flags & 1 else None, points


def read_commands(commands):
    import re
    import sys

    coordinate = r"[+-]?\d+(?:\.\d{1,3})?"
    target = re.compile(rf"TARGET[ \t]+{coordinate}[ \t]+{coordinate}", re.ASCII)
    print("Type TARGET x y (meters) or STOP. Press Enter to send.", flush=True)
    for line in sys.stdin:
        command = line.strip().upper()
        if command == "STOP" or (len(command) < 40 and target.fullmatch(command)):
            commands.put((command + "\n").encode("ascii"))
        elif command:
            print("Enter TARGET x y with up to three decimal places, or STOP.", flush=True)


def run(port, baud, limit, stats_only, accept_commands=False):
    import queue
    import serial
    import threading

    if not stats_only:
        import matplotlib.pyplot as plt

        plt.ion()
        fig, (ax, heading_ax) = plt.subplots(1, 2, figsize=(10, 5))
        ax.set(xlim=(-limit, limit), ylim=(-limit, limit), xlabel="x (m)",
               ylabel="y (m)", title="LiDAR sectors")
        ax.set_aspect("equal")
        ax.grid(True)
        cloud, = ax.plot([], [], ".")
        heading_ax.set(xlim=(-1, 1), ylim=(-1, 1), title="Relative heading")
        heading_ax.set_aspect("equal")
        heading_line, = heading_ax.plot([], [], marker="o", markevery=[-1])

    receiver = Receiver()
    sectors = {}
    heading = None
    last_frame = last_plot = 0.0
    last_report = time.monotonic()
    last_bytes = 0
    with serial.Serial(port, baud, timeout=0.03, write_timeout=1) as link:
        commands = queue.SimpleQueue() if accept_commands else None
        if commands is not None:
            threading.Thread(target=read_commands, args=(commands,), daemon=True).start()
        while stats_only or plt.fignum_exists(fig.number):
            if commands is not None:
                try:
                    command = commands.get_nowait()
                except queue.Empty:
                    pass
                else:
                    link.write(command)
                    print(f"Sent {command.decode('ascii').strip()}", flush=True)

            data = link.read(min(link.in_waiting or 1, 4096))
            now = time.monotonic()
            for heading, points in receiver.feed(data):
                last_frame = now
                for angle, distance in points:
                    if angle < 23040 and distance:
                        theta = math.radians(angle / 64)
                        radius = distance / 4000
                        sectors[angle // 640] = (now, radius * math.cos(theta),
                                                  radius * math.sin(theta))
            if now - last_report >= 1:
                bps = (receiver.bytes - last_bytes) / (now - last_report)
                print(f"rx_Bps={bps:.0f} uart_util={bps * 1000 / baud:.1f}% "
                      f"frames={receiver.frames} missing={receiver.missing} bad={receiver.bad}",
                      flush=True)
                last_report, last_bytes = now, receiver.bytes
            if not stats_only and now - last_plot >= 0.05:
                last_plot = now
                visible = [(x, y) for t, x, y in sectors.values() if now - t < 0.8]
                cloud.set_data(*zip(*visible) if visible else ([], []))
                if heading is None or now - last_frame > 0.5:
                    heading_line.set_data([], [])
                    heading_ax.set_title("Relative heading unavailable")
                else:
                    angle = math.radians(heading)
                    heading_line.set_data([0, math.cos(angle)], [0, math.sin(angle)])
                    heading_ax.set_title(f"Relative heading {heading:.1f}°")
                fig.canvas.draw_idle()
                plt.pause(0.001)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port", help="HC-04 outgoing virtual COM port")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--range", type=float, default=4)
    parser.add_argument("--stats-only", action="store_true")
    parser.add_argument("--commands", action="store_true",
                        help="send TARGET and STOP from the terminal while receiving telemetry")
    args = parser.parse_args()
    if args.baud <= 0 or args.range <= 0:
        parser.error("baud and plot range must be positive")
    try:
        run(args.port, args.baud, args.range, args.stats_only, args.commands)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
