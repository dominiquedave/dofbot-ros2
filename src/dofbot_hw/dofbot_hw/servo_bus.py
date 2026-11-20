"""I2C access to the Yahboom DOFBOT servo board (0x15), plus unit conversions.

Register map and timing come from the Pi's ~/robot/dofbot-tracker/nodes/dofbot_lib.py,
which was checked against the hardware:
  write one servo : block write to 0x10+id  -> [pos_H, pos_L, time_H, time_L]
  read one servo  : write byte 0x30+id, wait READ_SETTLE_S, read word (byte-swapped)
Section 24 of TODO.txt (own driver) only changes this file.
"""
import math
import time

SERVO_IDS = (1, 2, 3, 4, 5, 6)
REVERSED = (2, 3, 4)          # mechanically reversed; hidden from callers
JOINT_NAMES = {1: "joint1", 2: "joint2", 3: "joint3", 4: "joint4", 5: "joint5", 6: "gripper"}
NAME_TO_ID = {v: k for k, v in JOINT_NAMES.items()}

RAW_MIN, RAW_MAX, SPAN = 900, 3100, 180.0            # servos 1-4, 6
RAW5_MIN, RAW5_MAX, SPAN5 = 380, 3700, 270.0         # servo 5 (wrist roll)
READ_SETTLE_S = 0.03       # below this the board returns 0 (not yet latched)
READ_RETRIES = 3
# The board silently drops a servo write that follows another too closely: a joint1+joint4 command
# moved joint1 only (2026-09-30, colour follower). Yahboom avoids it with one write6 transaction or
# 1-3 ms sleeps. Every write waits until this long after the previous one.
WRITE_GAP_S = 0.01
RANGE_TOLERANCE_DEG = 5    # gripper parks ~3 deg past 180; that reading is real


def span(servo_id):
    return (RAW5_MIN, RAW5_MAX, SPAN5) if servo_id == 5 else (RAW_MIN, RAW_MAX, SPAN)


def deg_to_raw(servo_id, deg):
    lo, hi, sp = span(servo_id)
    if servo_id in REVERSED:
        deg = sp - deg
    return int(round(lo + (hi - lo) * deg / sp))


def raw_to_deg(servo_id, raw):
    """Raw board count -> servo degrees, or None for an implausible sample."""
    lo, hi, sp = span(servo_id)
    deg = sp * (raw - lo) / (hi - lo)
    if not -RANGE_TOLERANCE_DEG <= deg <= sp + RANGE_TOLERANCE_DEG:
        return None
    deg = min(max(deg, 0.0), sp)
    return sp - deg if servo_id in REVERSED else deg


# Yahboom's convention (dofbot_info/src/dofbot_server.cpp): URDF angle = servo deg - 90.
def deg_to_rad(deg):
    return math.radians(deg - 90.0)


def rad_to_deg(rad):
    return math.degrees(rad) + 90.0


class ServoBus:
    """Real board. Only the arm_driver hardware thread may call this."""

    def __init__(self, bus_number=1, address=0x15):
        import smbus  # imported here so the rest of the module works off-Pi
        self.bus = smbus.SMBus(bus_number)
        self.addr = address
        self.last_write = 0.0

    def write(self, servo_id, deg, time_ms):
        raw = deg_to_raw(servo_id, deg)
        t = max(0, min(int(time_ms), 0xFFFF))
        wait = self.last_write + WRITE_GAP_S - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        self.bus.write_i2c_block_data(
            self.addr, 0x10 + servo_id, [(raw >> 8) & 0xFF, raw & 0xFF, (t >> 8) & 0xFF, t & 0xFF])
        self.last_write = time.monotonic()

    def write6(self, degs, time_ms):
        """All six servos in ONE board transaction (Yahboom Arm_serial_servo_write6: time to 0x1E, then
        12 position bytes to 0x1D). Six separate writes per command at 10 Hz is 6x the traffic on the
        servo bus, the suspect for servos 3-6 dropping off mid-move (2026-11-19). degs: {id: deg} for 1..6."""
        t = max(0, min(int(time_ms), 0xFFFF))
        data = []
        for sid in SERVO_IDS:
            raw = deg_to_raw(sid, degs[sid])
            data += [(raw >> 8) & 0xFF, raw & 0xFF]
        wait = self.last_write + WRITE_GAP_S - time.monotonic()
        if wait > 0:
            time.sleep(wait)
        self.bus.write_i2c_block_data(self.addr, 0x1E, [(t >> 8) & 0xFF, t & 0xFF])
        self.bus.write_i2c_block_data(self.addr, 0x1D, data)
        self.last_write = time.monotonic()

    def read(self, servo_id):
        for _ in range(READ_RETRIES):
            self.bus.write_byte_data(self.addr, 0x30 + servo_id, 0x00)
            time.sleep(READ_SETTLE_S)
            word = self.bus.read_word_data(self.addr, 0x30 + servo_id)
            if word:
                return raw_to_deg(servo_id, ((word >> 8) & 0xFF) | ((word << 8) & 0xFF00))
        return None
