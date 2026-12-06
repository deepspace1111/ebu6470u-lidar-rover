import sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM6"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

s = serial.Serial()
s.port = port
s.baudrate = baud
s.timeout = 0.2
s.dtr = True
s.rts = True
s.open()
time.sleep(0.3)
s.reset_input_buffer()
t0 = time.time()
s.write(b"D\n")
rows = 0
head = None
deadline = time.time() + 15.0
while time.time() < deadline:
    line = s.readline()
    if not line:
        continue
    txt = line.decode("ascii", "replace").strip()
    if txt.startswith("MAP "):
        head = txt
    elif txt[:2].isalnum() and len(txt) >= 10 and (set(txt[3:]) <= set("#. ") or True):
        rows += 1
        if rows >= 72:
            break
dt = time.time() - t0
print("HEAD", head)
print("ROWS", rows, "SECONDS %.2f" % dt, "PERROW_MS %.1f" % (dt * 1000.0 / max(rows, 1)))
s.close()
