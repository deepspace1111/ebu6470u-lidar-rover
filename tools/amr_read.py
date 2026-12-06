import threading
import time
import sys

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM7"
SECONDS = float(sys.argv[2]) if len(sys.argv) > 2 else 4.0
BAUD = int(sys.argv[3]) if len(sys.argv) > 3 else 9600

result = {}


def run():
    try:
        ser = serial.Serial()
        ser.port = PORT
        ser.baudrate = BAUD
        ser.dtr = False
        ser.rts = False
        ser.timeout = 0.2
        ser.write_timeout = 0.8
        ser.open()
    except Exception as exc:
        result["err"] = repr(exc)
        return

    try:
        end = time.time() + SECONDS
        buf = b""
        while time.time() < end:
            chunk = ser.read(512)
            if chunk:
                buf += chunk
        result["data"] = buf
    except Exception as exc:
        result["err"] = repr(exc)
    finally:
        try:
            ser.close()
        except Exception:
            pass


thread = threading.Thread(target=run, daemon=True)
thread.start()
thread.join(SECONDS + 14)

if thread.is_alive():
    print("TIMEOUT")
elif "err" in result:
    print("ERR " + result["err"])
else:
    sys.stdout.write(result.get("data", b"").decode("ascii", "replace"))
