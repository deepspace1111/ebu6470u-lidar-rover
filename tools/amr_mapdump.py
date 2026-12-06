import sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM7"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 9600

s = serial.Serial()
s.port = port
s.baudrate = baud
s.timeout = 0.2
s.open()
time.sleep(0.3)
s.reset_input_buffer()
s.write(b"D\n")
buf = ""
head = None
rows = {}
t0 = time.time()
while time.time() - t0 < 20.0:
    chunk = s.read(1024)
    if not chunk:
        continue
    buf += chunk.decode("ascii", "replace")
    while "\n" in buf:
        line, buf = buf.split("\n", 1)
        line = line.rstrip("\r")
        if line.startswith("MAP "):
            head = line
        elif len(line) >= 4 and line[0] in "0123456789abcdef" and line[1] in "0123456789abcdef" and line[2] == " ":
            rows[int(line[:2], 16)] = line[3:]
    if len(rows) >= 72:
        break
print(head)
for i in range(72):
    print(rows.get(i, "?" * 72))
print("ROWS", len(rows))
s.close()
