import sys, time, serial, threading

port = sys.argv[1] if len(sys.argv) > 1 else "COM7"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600
sx, sy = float(sys.argv[3]), float(sys.argv[4])
gx, gy = float(sys.argv[5]), float(sys.argv[6])
run_s = float(sys.argv[7]) if len(sys.argv) > 7 else 14.0

s = serial.Serial()
s.port = port
s.baudrate = baud
s.timeout = 0.05


def opener():
    try:
        s.open()
    except Exception as exc:
        print("OPEN FAIL", exc)


t = threading.Thread(target=opener, daemon=True)
t.start()
t.join(8)
if not s.is_open:
    print("PORT NOT OPEN")
    sys.exit(1)

time.sleep(0.3)
s.reset_input_buffer()
s.write(("S %.2f %.2f\n" % (sx, sy)).encode())
time.sleep(0.2)
s.write(("E %.2f %.2f\n" % (gx, gy)).encode())
time.sleep(2.2)
t0 = time.time()
s.write(b"G\n")

buf = ""
while time.time() - t0 < run_s:
    chunk = s.read(4096)
    if not chunk:
        continue
    buf += chunk.decode("ascii", "replace")
    while "\n" in buf:
        line, buf = buf.split("\n", 1)
        line = line.strip()
        if not line:
            continue
        print("%6.2f %s" % (time.time() - t0, line))
        if "fs=0x08" in line or "fs=0x04" in line:
            s.write(b"X\n")
            print("SENT X (fault)")
s.write(b"X\n")
time.sleep(0.4)
s.close()
print("DONE")
