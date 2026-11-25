"""Serial link to the Mega: three leg pulse widths out, nothing streamed back.

Protocol (ASCII lines, 115200 baud):
    Pi  -> Mega   L                 enter link mode, arming the 200 ms watchdog
                  S,<a>,<b>,<c>     pulse widths in us for legs A, B, C
                  O                 leave link mode and level all legs
                  U                 ask what was actually applied, after the firmware's clamps
                  I                 ask for the levels and clamp limits
    Mega -> Pi    L,ok  /  O,ok
                  U,<a>,<b>,<c>
                  I,<lvlA>,<lvlB>,<lvlC>,<minA>,<maxA>,<minB>,<maxB>,<minC>,<maxC>
                  W,timeout,levelled    unsolicited, whenever no S arrived for 200 ms

Unlike BeamLink there is no position stream to parse, because the camera is the only sensor and it
lives on this side. So no RX thread: plain request/reply, with the asynchronous W lines counted and
skipped as they turn up.

The Pi owns the calibration model and the inverse kinematics and sends finished microseconds. The
Mega only clamps. Those clamps are read back with I so this side can tell when it is saturating
instead of silently losing authority.
"""
import time

import serial

BAUD = 115200
WATCHDOG_S = 0.200       # the Mega levels if no S arrives within this
FEED_HZ = 50             # comfortably inside the watchdog, and above camera rate


class StewartLink:
    def __init__(self, port, timeout=0.2):
        self.ser = serial.Serial(port, BAUD, timeout=timeout)
        time.sleep(2.0)                  # opening the port resets the Mega
        self.ser.reset_input_buffer()    # drop the boot banner
        self.timeouts = 0                # W lines seen: times we fed the watchdog too slowly
        try:
            self.levels, self.limits = self._read_calibration()
        except Exception:
            self.ser.close()
            raise

    # ---------------------------------------------------------------- plumbing

    def _reply(self, prefix, tries=40):
        """Read until a line with this prefix arrives. W lines are counted and skipped."""
        for _ in range(tries):
            raw = self.ser.readline()
            if not raw:
                continue
            line = raw.decode("ascii", "ignore").strip()
            if line.startswith("W,"):
                self.timeouts += 1
                continue
            if line.startswith(prefix):
                return line
        return None

    def _read_calibration(self):
        self.ser.write(b"I\n")
        line = self._reply("I,")
        if line is None:
            raise RuntimeError(
                "no I reply from the Mega. Wrong port, the PlatformIO serial monitor still has it "
                "open, or it is not running this firmware."
            )
        f = [int(x) for x in line.split(",")[1:]]
        levels = tuple(f[0:3])
        limits = tuple((f[3 + 2 * i], f[4 + 2 * i]) for i in range(3))
        return levels, limits

    # ---------------------------------------------------------------- commands

    def link(self):
        """Enter link mode. From here on, send at least one S every WATCHDOG_S or it levels."""
        self.ser.write(b"L\n")
        return self._reply("L,") is not None

    def send_us(self, a, b, c):
        self.ser.write(b"S,%d,%d,%d\n" % (int(a), int(b), int(c)))

    def applied(self):
        """What the firmware actually drove, after clamping. None if it did not answer."""
        self.ser.write(b"U\n")
        line = self._reply("U,")
        return None if line is None else tuple(int(x) for x in line.split(",")[1:])

    def level(self):
        self.ser.write(b"O\n")
        return self._reply("O,") == "O,ok"

    def close(self):
        try:
            levelled = self.level()
            self.ser.flush()
            return levelled
        finally:
            self.ser.close()

    # ---------------------------------------------------------------- helpers

    def clamp(self, leg, us):
        """Mirror the firmware's clamp, so this side can tell when it is asking for the impossible."""
        lo, hi = self.limits[leg]
        return max(lo, min(hi, int(us)))

    def saturated(self, us_triple):
        """Which legs would be clamped if these were sent. Empty tuple means full authority."""
        return tuple(i for i, us in enumerate(us_triple) if self.clamp(i, us) != int(us))

    def drain(self):
        """Count any W lines that piled up without blocking. Call it in a control loop."""
        while self.ser.in_waiting:
            raw = self.ser.readline()
            if raw.startswith(b"W,"):
                self.timeouts += 1

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()
