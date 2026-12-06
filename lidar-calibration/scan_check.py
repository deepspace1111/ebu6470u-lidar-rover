"""Inspect stationary LiDAR returns from the existing Block 4 telemetry."""

import argparse
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "block3-sensor-telemetry"))
from viewer import Receiver, SIZE


REPLAY = ROOT / "block4-rtos-navigation" / "Part2" / "replay" / "bluetooth.bin"
FRAME_SECONDS = 0.05
FRESH_SECONDS = 1.0
CONE_HALF_ANGLE = 18.0
MARKER_TOLERANCE_MM = 60


def angle_delta(angle, reference):
    return (angle - reference + 180.0) % 360.0 - 180.0


class ScanCheck:
    def __init__(self):
        self.receiver = Receiver()
        self.sectors = {}

    def receive(self, data, now):
        for _, points in self.receiver.feed(data):
            for angle_q6, distance_q2 in points:
                if 0 <= angle_q6 < 360 * 64 and distance_q2:
                    sector = angle_q6 // (10 * 64)
                    self.sectors[sector] = (now, angle_q6 / 64, distance_q2 / 4)

    def report(self, now, front_angle, clockwise, marker_mm=None):
        points = [(angle, distance) for tick, angle, distance in self.sectors.values()
                  if now - tick <= FRESH_SECONDS]
        left = front_angle - 90 if clockwise else front_angle + 90
        labels = (("front", front_angle), ("left", left),
                  ("right", 2 * front_angle - left))
        fields = []
        for label, direction in labels:
            distances = [distance for angle, distance in points
                         if abs(angle_delta(angle, direction)) <= CONE_HALF_ANGLE]
            if distances:
                fields.append(f"{label}={min(distances):.0f}mm[{len(distances)}]")
            else:
                fields.append(f"{label}=?")
        nearest = min(points, key=lambda point: point[1], default=None)
        if nearest:
            angle, distance = nearest
            fields.append(f"nearest_raw_angle={angle:.1f}deg@{distance:.0f}mm")
        if marker_mm is not None:
            candidates = [(angle, distance) for angle, distance in points
                          if abs(distance - marker_mm) <= MARKER_TOLERANCE_MM]
            marker = min(candidates, key=lambda point: abs(point[1] - marker_mm),
                         default=None)
            if marker:
                angle, distance = marker
                fields.append(f"marker_candidate={angle:.1f}deg@{distance:.0f}mm[{len(candidates)}]")
            else:
                fields.append("marker_candidate=?")
        fields.append(f"coverage={len(points)}/36")
        return " ".join(fields)


def read_replay(path, check, front_angle, clockwise, marker_mm):
    with path.open("rb") as capture:
        index = 0
        while chunk := capture.read(SIZE):
            index += 1
            now = index * FRAME_SECONDS
            check.receive(chunk, now)
            if index % 20 == 0:
                print(f"{now:5.1f}s {check.report(now, front_angle, clockwise, marker_mm)}")


def read_port(port, seconds, check, front_angle, clockwise, marker_mm):
    import serial

    with serial.Serial(port, 9600, timeout=0.1) as link:
        start = time.monotonic()
        next_report = start + 1
        while time.monotonic() - start < seconds:
            chunk = link.read(128)
            now = time.monotonic()
            check.receive(chunk, now)
            if now >= next_report:
                report = check.report(now, front_angle, clockwise, marker_mm)
                print(f"{now - start:5.1f}s {report}", flush=True)
                next_report += 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sources = parser.add_mutually_exclusive_group(required=True)
    sources.add_argument("--port", help="Paired Bluetooth serial port, e.g. COM14")
    sources.add_argument("--replay", nargs="?", const=REPLAY, type=Path,
                         help="Read a saved binary telemetry capture")
    parser.add_argument("--front-angle", type=float, default=0,
                        help="Raw LiDAR angle facing the car's nose, pending calibration")
    parser.add_argument("--counterclockwise", action="store_true",
                        help="Use this if raw angles increase counterclockwise from above")
    parser.add_argument("--seconds", type=float, default=8,
                        help="Duration of a live capture, in seconds")
    parser.add_argument("--marker-mm", type=int,
                        help="Distance from the LiDAR to a test board")
    args = parser.parse_args()
    if not math.isfinite(args.front_angle) or not 0 <= args.front_angle < 360:
        parser.error("--front-angle must be in [0, 360)")
    if not math.isfinite(args.seconds) or args.seconds < 1:
        parser.error("--seconds must be at least 1")
    if args.marker_mm is not None and args.marker_mm <= 0:
        parser.error("--marker-mm must be positive")

    check = ScanCheck()
    clockwise = not args.counterclockwise
    try:
        if args.port:
            read_port(args.port, args.seconds, check, args.front_angle, clockwise, args.marker_mm)
        else:
            read_replay(args.replay, check, args.front_angle, clockwise, args.marker_mm)
    except OSError as error:
        parser.exit(1, f"{error}\n")
    receiver = check.receiver
    print(f"frames={receiver.frames} missing={receiver.missing} crc_errors={receiver.bad}")
    return 0 if receiver.frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
