import sys
import threading
import time

import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "COM6"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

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
        time.sleep(0.2)
        ser.write(b"D\r\n")
        end = time.time() + 3.0
        buf = b""
        rows = []
        header = None
        while time.time() < end:
            chunk = ser.read(4096)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("ascii", "replace").rstrip("\r")
                if text.startswith("MAP "):
                    header = text
                    rows = []
                elif header and len(text) > 3 and text[2] == " ":
                    rows.append(text)
                    if len(rows) == 72:
                        end = 0
                        break
        result["header"] = header
        result["rows"] = rows
    except Exception as exc:
        result["err"] = repr(exc)
    finally:
        try:
            ser.close()
        except Exception:
            pass


thread = threading.Thread(target=run, daemon=True)
thread.start()
thread.join(12)

if "err" in result:
    print("ERR " + result["err"])
else:
    print(result.get("header"))
    rows = result.get("rows", [])
    print("rows=%d" % len(rows))
    for row in rows:
        body = row[3:]
        print(body)
    occ = sum(body.count("#") for body in (r[3:] for r in rows))
    free = sum(body.count(".") for body in (r[3:] for r in rows))
    print("occupied=%d free=%d" % (occ, free))
