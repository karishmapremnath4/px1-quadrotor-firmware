"""Host side of the hardware-in-the-loop link.

Speaks the protocol in hil/PROTOCOL.md to either a real serial port or, for
validation, a subprocess running the same target code over pipes.
"""
import struct, subprocess, sys

SYNC = b"\xA5\x5A"
REQ, RSP = 0x01, 0x02
REQ_N, RSP_N = 77, 24

def crc16(b: bytes) -> int:
    crc = 0xFFFF
    for x in b:
        crc ^= x << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def encode(f):
    """19 little-endian floats then one byte of pos_valid."""
    payload = struct.pack("<19f",
        *f["gyro"], *f["accel"], *f["mag"], f["agl"],
        *f["pos"], *f["vel"], f["lag_ms"], f["sigma_m"], f["sigma_v"])
    payload += bytes([1 if f["pos_valid"] else 0])
    assert len(payload) == REQ_N, len(payload)
    head = bytes([REQ, REQ_N])
    return SYNC + head + payload + struct.pack(">H", crc16(head + payload))

def decode(buf):
    assert buf[:2] == SYNC, "bad sync"
    typ, n = buf[2], buf[3]
    assert typ == RSP and n == RSP_N, (typ, n)
    payload = buf[4:4+n]
    want = struct.unpack(">H", buf[4+n:6+n])[0]
    assert crc16(bytes([typ, n]) + payload) == want, "bad CRC"
    thrust = struct.unpack("<4f", payload[0:16])
    cycles = struct.unpack("<I", payload[16:20])[0]
    mode, faults, sat, _ = struct.unpack("<BBBB", payload[20:24])
    return dict(thrust=thrust, cycles=cycles, mode=mode, faults=faults, sat=sat)

class Link:
    """Either a serial port or a subprocess speaking the same protocol."""
    def __init__(self, port=None, exe=None, baud=921600):
        if exe:
            self.p = subprocess.Popen([exe], stdin=subprocess.PIPE,
                                      stdout=subprocess.PIPE)
            self.w, self.r = self.p.stdin, self.p.stdout
        else:
            import serial                       # pyserial, only needed for real HW
            self.s = serial.Serial(port, baud, timeout=2)
            self.w = self.r = self.s
            self.p = None

    def exchange(self, frame):
        self.w.write(encode(frame)); self.w.flush()
        head = self.r.read(4)
        if len(head) < 4: raise IOError("link closed")
        rest = self.r.read(head[3] + 2)
        return decode(head + rest)

    def close(self):
        if self.p: self.p.stdin.close(); self.p.terminate()
        else: self.s.close()
