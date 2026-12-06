import sys, time, serial

port = sys.argv[1] if len(sys.argv) > 1 else "COM6"
baud = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

s = serial.Serial()
s.port = port
s.baudrate = baud
s.timeout = 0.05
s.open()
time.sleep(0.2)
s.reset_input_buffer()

t0 = time.time()
s.write(b"D\n")
buf = b""
rows = 0
first_row = None
last_row = None
done = False
while time.time() - t0 < 20.0:
    chunk = s.read(4096)
    if chunk:
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            txt = line.decode("ascii", "replace").rstrip("\r")
            if len(txt) >= 3 and txt[0] in "0123456789abcdef" and txt[1] in "0123456789abcdef" and txt[2] == " ":
                rows += 1
                if first_row is None:
                    first_row = time.time() - t0
                last_row = time.time() - t0
                if txt[:2] == "47":
                    done = True
        if done:
            break
dt = time.time() - t0
print("ROWS %d FIRST %.2fs LAST %.2fs TOTAL %.2fs DONE %s" % (rows, first_row or -1, last_row or -1, dt, done))
s.close()
