"""Validate the PC parser using a frame emitted by the firmware encoder."""
import struct
import sys
from binascii import crc_hqx
from viewer import Receiver

frame = bytes.fromhex(sys.argv[1])
for offset in range(len(frame) + 1):
    rx = Receiver()
    results = list(rx.feed(b"junk" + frame[:offset]))
    results += list(rx.feed(frame[offset:]))
    assert results == [(-12.34, [(2880, 1200)])]

later = bytearray(frame)
struct.pack_into("<H", later, 2, 1)
struct.pack_into("<H", later, len(later) - 2, crc_hqx(later[:-2], 0xffff))
broken = bytearray(frame)
broken[9] ^= 0x80
rx = Receiver()
assert len(list(rx.feed(frame + broken + later))) == 2
assert (rx.missing, rx.bad, rx.frames) == (1, 1, 2)
print("PASS: IMU decoding, bias and integration; C/Python telemetry, every split, CRC recovery, sequence wrap")
