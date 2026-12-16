"""A small stand-in for the controller's `$` shell, for `a465-mcp --arm mock` and its tests. Real time, thread safe.

It speaks the same bytes the real controller does as far as a465/home.py and a465/console.py read them (echo, `$ `
prompt, `w2`, `axst`, `speed`, `joint`, `/diag/xzero`, `cksum`, the homing program, Ctrl-Z, Ctrl-E), so the MCP server
runs exactly the code it runs on the real arm. It is a model of what the docs say, not a measurement.

Knobs (all plain attributes, so a test can change them while it runs): arm_power, fail_joint (a joint whose moves
end in "Collision error on axis N" without moving), rate (degrees per second per percent of speed).
"""
import os
import threading
import time

from . import home

CPD = home.COUNTS_PER_DEGREE
TURN = home.COUNTS_PER_TURN
RESET_S = 0.4                       # the real controller answers "device is being reset" for about 2 s after Ctrl-Z


STAND_IN = b"stand-in for the homing program"
CAL = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), home.DEFAULT_CAL)


class MockShell:
    def __init__(self, files=None, rate=0.5, reset_s=RESET_S, arm_power=True, fail_joint=None, homes=None, clock=time.monotonic):
        self.clock, self.rate, self.reset_s = clock, rate, reset_s
        self.w2_delay = 0.1             # the real controller's w2 is said to take about 1.5 s
        self.arm_power, self.fail_joint = arm_power, fail_joint
        self.files = {home.DEFAULT_REMOTE: STAND_IN}
        if os.path.isfile(CAL):
            with open(CAL, "rb") as f:
                self.files[home.CAL_REMOTE] = f.read()
        self.files.update(files or {})
        self.homes = list(homes or (47145, 676, 16701, -24395, -3106, 25133))
        self.counts = [0] * 6
        self.homed = [False] * 6
        self.speed = 10
        self.sent = []                  # every line and control byte received, in order
        self.closed = False
        self._lock = threading.RLock()
        self._events = []               # [due time, bytes]
        self._line = b""
        self._move = None               # dict(joint, start, delta, t0, dur, done_at)
        self._streaming = False
        self._next_stream = 0.0
        self._reset_until = 0.0
        self._homing = None

    # ---- the port interface -------------------------------------------------------------------------------

    def close(self):
        self.closed = True

    def flush(self):
        pass

    def write(self, data):
        with self._lock:
            for b in data:
                if b == 0x1a:
                    self.sent.append("^Z")
                    self._freeze()
                    self._streaming = False
                    self._reset_until = self.clock() + self.reset_s
                    self._put(b"^C equivalent - halting robot...\r\n$ ")
                elif b == 0x05:
                    self.sent.append("^E")
                    self._streaming = False
                    self._freeze()
                    self._put(b"$ ")
                elif b == 0x0d:
                    self._put(b"\r\n")
                    line, self._line = self._line.decode("latin-1"), b""
                    self.sent.append(line)
                    self._run(line.strip())
                else:
                    self._line += bytes([b])
                    self._put(bytes([b]))
        return len(data)

    def read(self, count=1):
        with self._lock:
            now = self.clock()
            self._advance(now)
            if self._streaming:
                while self._next_stream <= now:
                    self._events.append([self._next_stream, (" ".join(f"{w:08x}" for w in self._words()) + "\r\n").encode()])
                    self._next_stream += 0.2
            self._events.sort(key=lambda e: e[0])
            out = b""
            while self._events and self._events[0][0] <= now and len(out) < count:
                out += self._events.pop(0)[1]
            return out

    # ---- the model ----------------------------------------------------------------------------------------

    def _put(self, data, delay=0.0):
        self._events.append([self.clock() + delay, data])

    def _words(self):
        words = []
        for i in range(6):
            w = 0x8407 | (0x0800 if self.homed[i] else 0)
            if not self.arm_power:
                w |= 0x08
            words.append(w)
        return words + [0x8808, 0x8808]

    def _position(self, now):
        """Counts now, with a move in progress interpolated."""
        counts = list(self.counts)
        m = self._move
        if m:
            frac = min(max((now - m["t0"]) / m["dur"], 0.0), 1.0) if m["dur"] > 0 else 1.0
            counts[m["joint"] - 1] = m["start"] + round(m["delta"] * frac)
        return counts

    def _advance(self, now):
        m = self._move
        if m and now >= m["t0"] + m["dur"]:
            self.counts[m["joint"] - 1] = m["start"] + m["delta"]
            self._move = None

    def _freeze(self):
        now = self.clock()
        self._events = [e for e in self._events if e[0] <= now]     # what was still to come (a move's prompt) never comes
        m = self._move
        if m:
            self.counts = self._position(self.clock())
            self._move = None
        self._homing = None

    def _run(self, line):
        w = line.split()
        now = self.clock()
        self._advance(now)
        if not w:
            self._put(b"$ ")
        elif w[0] == "w2":
            if now < self._reset_until:
                self._put(b"ash: device is being reset\r\n$ ")
                return
            c = self._position(now)
            deg = [c[i] / CPD[i + 1] + 0.0 for i in range(6)]
            self._put((f"\r\nActual Position :\r\nPULSES  {' '.join(f'{x:+10d}' for x in c)}\r\n          +0 +0\r\n"
                       f"JOINTS  {' '.join(f'{x:10.3f}' for x in deg)}\r\n             0.000      0.000\r\n\r\nWORLD ...\r\n$ ").encode(), self.w2_delay)
        elif w[0] == "axst":
            self._streaming, self._next_stream = True, now + 0.1
        elif w[0] == "speed":
            if now < self._reset_until:
                self._put(b"ash: device is being reset\r\n$ ")
            elif len(w) == 1:
                self._put(b"Current Speed: %d%% of max.\r\n$ " % self.speed)
            else:
                self.speed = int(w[1])
                self._put(b"$ ")
        elif w[0] == "cksum":
            body = self.files.get(w[1])
            self._put((f"0x{sum(body):08x} {len(body)} {w[1]}\r\n" if body is not None else f"cksum: {w[1]}: file not found\r\n").encode() + b"$ ", 0.1)
        elif w[0] == "joint":
            self._joint(int(w[1]), float(w[2]))
        elif w[0] == "/diag/xzero":
            j = int(w[1])
            self.counts[j - 1] = 0
            self.homed[j - 1] = True
            self._put(b"$ ", 0.2)
        elif w[0] == "/tmp/homezo":
            j = int(w[1])
            k = TURN[j] // 2
            self.counts[j - 1] = self.homes[j - 1] + 15
            self.homed[j - 1] = True
            self._put(f"Homing axis {j}...Ok.\r\nzero-cross offset: {k}\r\n$ ".encode(), 0.5)
        else:
            self._put(f"{w[0]}: not found\r\n$ ".encode())

    def _joint(self, j, degrees):
        now = self.clock()
        if self.fail_joint == j:
            self._put(f"Collision error on axis {j}\r\n$ ".encode(), 0.5)
            return
        delta = round(degrees * CPD[j])
        dur = abs(degrees) / max(self.rate * self.speed, 1e-6)
        self._move = dict(joint=j, start=self.counts[j - 1], delta=delta, t0=now, dur=dur)
        self._put(b"$ ", dur)
