import sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM7"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600
l = int(sys.argv[3]) if len(sys.argv) > 3 else 300
r = int(sys.argv[4]) if len(sys.argv) > 4 else -300
secs = float(sys.argv[5]) if len(sys.argv) > 5 else 4.0

s = serial.Serial()
s.port = port
s.baudrate = baud
s.timeout = 0.2
s.open()
time.sleep(0.3)
s.reset_input_buffer()
s.write(("P %d %d\n" % (l, r)).encode())
t0 = time.time()
buf = ""
while time.time() - t0 < secs:
    chunk = s.read(512)
    if not chunk:
        continue
    buf += chunk.decode("ascii", "replace")
    while "\n" in buf:
        line, buf = buf.split("\n", 1)
        line = line.strip()
        if line.startswith("PULSE"):
            print(line)
s.close()
