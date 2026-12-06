import sys
import threading
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM7"
DURATION = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0

result = {"lines": []}


def run():
    try:
        ser = serial.Serial()
        ser.port = PORT
        ser.baudrate = 9600
        ser.dtr = False
        ser.rts = False
        ser.timeout = 0.2
        ser.write_timeout = 0.8
        ser.open()
    except Exception as exc:
        result["err"] = repr(exc)
        return

    t0 = time.time()
    buf = b""

    try:
        end = t0 + 0.5
        while time.time() < end:
            ser.read(512)

        for cmd in (b"S 0.35 1.05\r\n", b"E 0.95 1.05\r\n", b"G\r\n"):
            ser.write(cmd)
            time.sleep(0.5)
            chunk = ser.read(1024)
            if chunk:
                buf += chunk

        end = time.time() + DURATION
        while time.time() < end:
            chunk = ser.read(512)
            if chunk:
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode("ascii", "replace").strip()
                    if text:
                        result["lines"].append((time.time() - t0, text))
        ser.write(b"X\r\n")
        time.sleep(0.3)
    except Exception as exc:
        result["err"] = repr(exc)
    finally:
        try:
            ser.close()
        except Exception:
            pass


thread = threading.Thread(target=run, daemon=True)
thread.start()
thread.join(DURATION + 20)

if thread.is_alive():
    print("TIMEOUT")
elif "err" in result:
    print("ERR " + result["err"])

for stamp, text in result.get("lines", []):
    print("%6.2f %s" % (stamp, text))
