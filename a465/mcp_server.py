"""An MCP (Model Context Protocol) stdio server that owns the controller's serial port and keeps state between calls.

    scripts/a465-mcp [--arm mock|real] [--port /dev/ttyUSB0] [--camera-url URL] [--max-speed 20] [--max-move 45]

One long-running process: the port is opened on the first hardware tool call and kept open until `disconnect`. Every
hardware tool runs the SAME functions the command line tools run (a465/home.py: move_joint = scripts/a465-joint,
xzero_joint = scripts/a465-xzero, home_one/home_j6 = scripts/a465-home; a465/console.py for readings), over one
a465.aci.Link. Nothing new speaks to the controller. Every line that goes to the port passes GuardPort first, which
only lets through the commands those tools use and refuses anything on the never-do list of docs/WORKFLOW.md.

Protocol: newline-delimited JSON-RPC 2.0 on stdin/stdout (initialize, notifications/initialized, ping, tools/list,
tools/call). Logs go to stderr. Requests are handled in worker threads, so `stop` is heard while a move runs.
"""
import argparse
import base64
import json
import os
import re
import sys
import threading
import time
import types
import urllib.request
from concurrent.futures import ThreadPoolExecutor

from . import aci, console, home, homezc

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_PORT = os.environ.get("A465_PORT", "/dev/ttyUSB0")
DEFAULT_CAMERA = "http://192.168.1.96:8080/snapshot.jpg"
SERVER_NAME, SERVER_VERSION = "a465-mcp", "0.1"
PROTOCOLS = ("2025-06-18", "2025-03-26", "2024-11-05")
MAX_IMAGE_SIDE = 1000
HARD_SPEED_TOP = homezc.MAX_SPEED       # 25: the ceiling while the arm is not known to be homed (a465/crs.py MAX_SPEED_PCT)


class ToolError(Exception):
    """A tool refused or failed; the text is what the caller sees (isError)."""


# ---------------------------------------------------------------------------------------------- the guard

NEVER = [
    (r"calzc|/diag/cal\b|/diag/calseek|calseek", "rewrites /conf/robot.cal or drives joints into the hard stops"),
    (r"(^|/)home\b", "the controller's own home drives joints into the hard stops"),
    (r"/diag/zero\b", "/diag/zero is only for the true zero pose; use zero_joint (xzero)"),
    (r"online\s+1", "`online 1` hangs the shell when online is already on"),
]
ALLOWED = [
    r"", r"w2", r"axst", r"speed", r"speed [1-9]\d?", r"cksum (/tmp/homezo|/conf/robot\.cal)",
    r"joint [1-6] [+-]?\d+(\.\d+)?", r"/diag/xzero [1-6]", r"/tmp/homezo [1-6]",
]
CONTROL_BYTES = (console.CTRL_Z, console.CTRL_E)
MAX_LINE_MOVE = 185.0           # the largest single `joint` any tool here can send (the homing parking moves)


def check_line(line, max_speed=HARD_SPEED_TOP):
    """Raise ToolError unless this one command line is on the list of what the tools here send."""
    for pattern, why in NEVER:
        if re.search(pattern, line):
            raise ToolError(f"refused (never-do list): {line!r}: {why}")
    if not any(re.fullmatch(p, line) for p in ALLOWED):
        raise ToolError(f"refused: {line!r} is not a command this server sends")
    words = line.split()
    if words[:1] == ["speed"] and len(words) == 2 and int(words[1]) > max_speed:
        raise ToolError(f"refused: speed {words[1]} is above the cap of {max_speed}")
    if words[:1] == ["joint"] and abs(float(words[2])) > MAX_LINE_MOVE:
        raise ToolError(f"refused: {line!r} is a move of more than {MAX_LINE_MOVE:g} degrees")


class GuardPort:
    """The serial port as the Link sees it. Checks every command line before one byte of it is written; serialises writes
    so that `stop` (another thread) can put a Ctrl-Z between the bytes of nothing."""

    def __init__(self, port, max_speed=HARD_SPEED_TOP):
        self.port, self.max_speed = port, max_speed
        self.lock = threading.Lock()

    def write(self, data):
        if data not in CONTROL_BYTES:
            try:
                text = data.decode("ascii")
            except UnicodeDecodeError:
                raise ToolError("refused: binary data to the controller (no file transfers from this server)")
            for line in text.split("\r"):
                check_line(line.strip(), self.max_speed)
        with self.lock:
            return self.port.write(data)

    def read(self, count=1):
        return self.port.read(count)

    def flush(self):
        if hasattr(self.port, "flush"):
            self.port.flush()

    def close(self):
        if hasattr(self.port, "close"):
            self.port.close()

    def halt(self):
        """Ctrl-Z, at once, from any thread."""
        with self.lock:
            self.port.write(console.CTRL_Z)


# ---------------------------------------------------------------------------------------------- the arm

def fmt(values, places=3):
    return " ".join(f"J{i + 1} {v:.{places}f}" for i, v in enumerate(values))


class Arm:
    """The state the server keeps: the port, the link, what it knows. Every hardware method returns one or two lines of text
    or raises ToolError. At most one of them touches the link at a time (self.busy)."""

    def __init__(self, args, open_port=None):
        self.args = args
        self.open_port = open_port or self._open
        self.guard = None
        self.link = None
        self.busy = threading.Lock()            # held for the whole of any command that uses the link
        self.what = ""                          # what the holder is doing, for refusals
        self.stop_flag = threading.Event()
        self.state_lock = threading.Lock()
        self.last_joints = None
        self.last_counts = None
        self.last_read_at = None
        self.last_words = None
        self.last_error = None
        self.homed_by_server = set()            # joints that scripts-equivalent home finished clean in THIS process
        self.zeroed_by_server = set()
        self.log = None
        self.mock_dir = None
        self.speed_set = None                   # the speed this process last set on the controller (None: unknown)
        self.words_at = None                    # monotonic time of last_words
        self.fresh_until_error = False          # True while the readings below were taken by this process with no error/stop since

    # -- logging
    def say(self, text):
        line = f"{time.strftime('%H:%M:%S')} {text}"
        print(line, file=sys.stderr, flush=True)
        if self.log:
            self.log.write(line + "\n")
            self.log.flush()

    # -- the port
    def _open(self):
        if self.args.arm == "mock":
            from .mcp_mock import MockShell
            return MockShell()
        running = [p for p in os.popen("pgrep -f 'python3 scripts/a465-padjog'").read().split() if p.isdigit()]
        if running:
            raise ToolError(f"the pad program is running (process {' '.join(running)}) and owns the port. Stop it first; this server never kills it.")
        try:
            import serial
            return serial.Serial(self.args.port, 38400, timeout=0, exclusive=True)
        except Exception as err:        # noqa: BLE001
            raise ToolError(f"could not open {self.args.port}: {err}")

    def connected(self):
        return self.link is not None

    def connect(self):
        """Open the port if it is not open (caller holds self.busy). Finds the `$` prompt once."""
        if self.link is not None:
            return
        port = self.open_port()
        if self.args.log_dir:
            os.makedirs(self.args.log_dir, exist_ok=True)
            self.log = open(os.path.join(self.args.log_dir, time.strftime("%Y-%m-%d_%H%M%S") + "-mcp.log"), "a")
        guard = GuardPort(port, self.args.max_speed)
        link = homezc.make_link(guard, self.say)
        try:
            ok = aci.at_system_prompt(link)
        except Exception:
            guard.close()
            raise
        if not ok:
            guard.close()
            raise ToolError("the controller did not show its `$` prompt (is it on? is the console on the front-door COMMUNICATION port?)")
        self.guard, self.link = guard, link
        self.say(f"connected: {self.args.arm} {self.args.port if self.args.arm == 'real' else ''}")

    def disconnect(self):
        if not self.busy.acquire(blocking=False):
            raise ToolError(f"a command is running ({self.what}); call stop first")
        try:
            if self.link is None:
                return "not connected; nothing to release"
            self.guard.close()
            self.guard = self.link = None
            self.drop_cache("disconnect")
            if self.log:
                self.log.close()
                self.log = None
            return "port released; scripts/a465-* tools can be used now. The next hardware tool call reconnects."
        finally:
            self.busy.release()

    def close(self):
        try:
            if self.link is not None:
                self.guard.close()
        except Exception:       # noqa: BLE001
            pass

    # -- running one hardware command at a time
    def exclusive(self, what):
        arm = self

        class Ctx:
            def __enter__(self):
                if not arm.busy.acquire(blocking=False):
                    raise ToolError(f"busy: {arm.what or 'another command'} is running. Wait for it, or call stop.")
                arm.what = what
                arm.stop_flag.clear()
                try:
                    arm.connect()
                except BaseException:
                    arm.busy.release()
                    raise

            def __exit__(self, *exc):
                arm.what = ""
                arm.busy.release()
        return Ctx()

    # -- readings
    def read_all(self):
        """One `w2`: (joints, counts) or (None, None)."""
        for _ in range(4):
            self.link.drain(quiet=0.1, limit=1.0)
            answer = self.link.shell("w2", lambda g: g.endswith(b"$ ") and b"\n" in g, 10.0).decode("latin-1")
            joints, counts = console.parse_joints(answer), console.parse_pulses(answer)
            if joints is not None:
                with self.state_lock:
                    self.last_joints, self.last_counts, self.last_read_at = joints, counts, time.monotonic()
                return joints, counts
            self.link.sleep(1.0)
        return None, None

    def read_words(self):
        words = console.read_status(self.link)
        if words:
            with self.state_lock:
                self.last_words = words
        return words

    @staticmethod
    def power_off(words):
        """Bit 3 ("limp": no servo) set on every joint. On this arm 8c2f is power off (docs/WORKFLOW.md, Status words)."""
        return bool(words) and all(console.bit(w, 3) for w in words[:6])

    def require_power(self):
        words = self.read_words()
        if words is None:
            raise ToolError("could not read the axis status words (axst), so arm power is unknown; nothing was moved")
        if self.power_off(words):
            raise ToolError("arm power is OFF (every joint's status word has the limp bit set: "
                            + " ".join(f"{w:04x}" for w in words[:6]) + "). Press ARM POWER on the controller's front panel. Nothing was moved.")
        return words

    # -- the tools
    def status(self):
        if not self.busy.acquire(blocking=False):       # a move is running: do not touch the link, report the last reading
            with self.state_lock:
                j, age = self.last_joints, None if self.last_read_at is None else time.monotonic() - self.last_read_at
            return (f"BUSY ({self.what}); last reading {'' if age is None else f'{age:.0f} s ago: '}"
                    + (fmt(j) if j else "none") + f"\nlast error: {self.last_error or 'none'}")
        try:
            self.connect()
            self.what = "status"
            joints, counts = self.read_all()
            words = self.read_words()
            if joints is not None:
                self.fresh_until_error = True
                self.words_at = time.monotonic()
            if joints is None:
                raise ToolError("the controller did not answer `w2`")
            power = "unknown" if not words else ("OFF" if self.power_off(words) else "on")
            ctrl_homed = "".join("1" if console.bit(w, 11) else "0" for w in words[:6]) if words else "?"
            switches = "".join("1" if console.bit(w, 0) else "0" for w in words[:6]) if words else "?"
            return (f"joints deg: {fmt(joints)}\ncounts: {' '.join(str(c) for c in counts) if counts else '?'} | arm power: {power}"
                    f" | controller homed bit (J1-6): {ctrl_homed} | server homed: {self._homed_text()}"
                    f" | home-switch bits: {switches} (J1-6; 1 = not triggered) | last error: {self.last_error or 'none'}")
        finally:
            self.what = ""
            self.busy.release()

    def _homed_text(self):
        if self.homed_by_server:
            return "J" + ",J".join(map(str, sorted(self.homed_by_server))) + " homed this session"
        if self.zeroed_by_server:
            return "none homed; J" + ",J".join(map(str, sorted(self.zeroed_by_server))) + " zeroed this session"
        return "no (nothing homed or zeroed by this server)"

    def check_move(self, joint, degrees, speed):
        if not isinstance(joint, int) or isinstance(joint, bool) or not 1 <= joint <= 6:
            raise ToolError(f"joint must be an integer 1 to 6, not {joint!r}")
        if not isinstance(degrees, (int, float)) or isinstance(degrees, bool) or degrees != degrees:
            raise ToolError(f"degrees must be a number, not {degrees!r}")
        if abs(degrees) > self.args.max_move:
            raise ToolError(f"refused: {degrees:+g} degrees on joint {joint} is more than the per-call cap of {self.args.max_move:g} (server flag --max-move)")
        if not isinstance(speed, (int, float)) or isinstance(speed, bool) or speed != int(speed) or speed < 1:
            raise ToolError(f"speed must be a whole percent from 1, not {speed!r}")
        if speed > self.args.max_speed:
            raise ToolError(f"refused: speed {speed:g}% is above the cap of {self.args.max_speed}% (server flag --max-speed)")

    # -- the cache (dropped on error, stop, disconnect, and by anything that moves joints or sets the speed behind its back)
    def drop_cache(self, why=""):
        with self.state_lock:
            self.fresh_until_error = False
            self.speed_set = None
            self.words_at = None
        if why:
            self.say(f"cache dropped: {why}")

    def _fresh(self, at):
        return bool(self.fresh_until_error and at is not None and time.monotonic() - at <= self.args.cache_age)

    def cached_joints(self):
        with self.state_lock:
            return self.last_joints if self._fresh(self.last_read_at) else None

    def _w2(self, drain=0.05):
        """One `w2`, returning as soon as the `$` prompt ends the answer (link.shell does that; only the drain before it waits,
        `drain` seconds of quiet). Retries (1 s apart) while the controller says it is resetting."""
        link = self.link
        for _ in range(4):
            link.drain(quiet=drain, limit=1.0)
            answer = link.shell("w2", lambda g: g.endswith(b"$ ") and b"\n" in g, 10.0).decode("latin-1")
            joints, counts = console.parse_joints(answer), console.parse_pulses(answer)
            if joints is not None:
                with self.state_lock:
                    self.last_joints, self.last_counts, self.last_read_at = joints, counts, time.monotonic()
                return joints
            link.sleep(1.0)
        return None

    def power_ok(self):
        """Arm power from a fresh cached status word set, else one axst."""
        with self.state_lock:
            words, at = self.last_words, self.words_at
        if words is not None and self._fresh(at):
            if self.power_off(words):
                self.drop_cache("power was off")
            else:
                return words
        words = self.read_words()
        if words is not None:
            with self.state_lock:
                self.words_at = time.monotonic()
        return self.require_power_words(words)

    def require_power_words(self, words):
        if words is None:
            raise ToolError("could not read the axis status words (axst), so arm power is unknown; nothing was moved")
        if self.power_off(words):
            raise ToolError("arm power is OFF (every joint's status word has the limp bit set: "
                            + " ".join(f"{w:04x}" for w in words[:6]) + "). Press ARM POWER on the controller's front panel. Nothing was moved.")
        return words

    def fast_move(self, joint, degrees, speed, said):
        """home.move_joint's job (same checks of the result) with the waits taken out: the cached reading as `before`, `speed` only
        when it changed, and ONE `w2` after the program returns. Returns a home.MoveResult."""
        res = home.MoveResult()
        link = self.link
        before = res.before = self.cached_joints()
        if before is None:
            before = res.before = self._w2()
            if before is None:
                said("could not read the joints. Nothing was started.")
                res.code = 2
                return res
        if self.speed_set != speed:
            ok, reply = homezc.set_speed(link, speed, said)
            if not ok:
                said(f"the controller did not accept `speed {speed}`: {reply!r}. Nothing was started.")
                self.speed_set = None
                return res
            self.speed_set = speed
        want = before[joint - 1] + degrees
        limit = home.move_time_limit(degrees, speed)
        out = res.out = homezc.Outcome()
        res.started = True
        self.fresh_until_error = False          # the readings are stale from the moment the command is sent
        command = f"joint {joint} {degrees:.3f}"
        try:
            homezc.run_program(link, command, limit, said, out=out, on_button="abort")
        except KeyboardInterrupt:
            said("interrupted")
        if self.stop_flag.is_set() or out.halted:
            homezc.recover(link, said)
        after = None
        if out.returned or self.stop_flag.is_set():
            after = self._w2()
            start = link.clock()
            last = None
            while after is not None and out.returned and abs(after[joint - 1] - want) > home.ARRIVED_DEGREES and not self.stop_flag.is_set():
                # the program has returned, so the joint should be there; one more look only if it is not (still settling)
                if last is not None and abs(after[joint - 1] - last[joint - 1]) < 0.005:
                    break
                if link.clock() - start > 3.0:
                    break
                last = after
                link.sleep(0.3)
                after = self._w2()
        res.after = after
        if not after:
            return res
        res.moved = after[joint - 1] - before[joint - 1]
        res.code = 0 if (out.returned and not out.halted and abs(res.moved - degrees) < 0.1) else 1
        return res

    def move_joints(self, moves, speed):
        """moves: list of (joint, degrees). Returns the result text; raises ToolError (with the facts) on the first failure."""
        if not moves:
            raise ToolError("no moves given")
        for joint, degrees in moves:
            self.check_move(joint, degrees, speed)
        speed = int(speed)
        with self.exclusive(f"move {moves}"):
            try:
                self.power_ok()
            except ToolError:
                self.drop_cache()
                raise
            lines, failed = [], None
            for n, (joint, degrees) in enumerate(moves):
                if self.stop_flag.is_set():
                    lines.append(f"stopped before move {n + 1} of {len(moves)}: the remaining moves were not sent")
                    failed = failed or "stopped"
                    break
                said = []
                try:
                    res = self.fast_move(joint, float(degrees), speed, said.append)
                except BaseException:
                    self.drop_cache("exception during a move")
                    raise
                lines.append(self._move_line(joint, degrees, speed, res))
                if res.code != 0 or self.stop_flag.is_set():
                    failed = self._why(res)
                    self.drop_cache("move failed or was stopped")
                    break
                self.fresh_until_error = True
            text = "\n".join(lines)
            if failed:
                self.last_error = failed
                raise ToolError(text)
            return text

    def _why(self, res):
        controller = res.out.text if res.out else ""
        controller = controller.strip().replace("\n", " | ")
        if self.stop_flag.is_set():
            return "stopped by the stop tool" + (f"; controller said: {controller}" if controller else "")
        if res.code == 2:
            return "could not read the joints; nothing was started"
        if controller:
            return f"controller said: {controller}"
        if res.out and res.out.asked_button and not res.out.returned:
            return "the controller wanted the PAUSE/CONTINUE button at the motion step; nothing moved. Press it and try again"
        if not res.started:
            return "the controller did not accept the speed or the move; nothing moved"
        if res.out and res.out.halted:
            return "the move did not finish in its time limit and was halted"
        return "the joint did not end where it was sent"

    def _move_line(self, joint, degrees, speed, res):
        if res.before and res.after:
            b, a = res.before[joint - 1], res.after[joint - 1]
            text = f"J{joint} {b:.3f} -> {a:.3f} deg (asked {degrees:+g}, moved {a - b:+.3f}) at {speed}%"
        else:
            text = f"J{joint} asked {degrees:+g} at {speed}%: no reading"
        if res.code != 0:
            text += f" FAILED: {self._why(res)}"
        return text

    def stop(self, force=False):
        """Ctrl-Z now, if something of ours is running (or `force`). An idle Ctrl-Z only costs the controller's 2 s reset."""
        running = self.busy.locked()
        if not running and not force:
            return "nothing running: no Ctrl-Z sent (pass force=true to send it anyway)"
        self.stop_flag.set()
        self.drop_cache("stop")
        if self.guard is None:
            return "no port open: nothing of ours is moving. (If the pad or a script has the port, use its own stop / E-stop.)"
        try:
            self.guard.halt()
        except Exception as err:        # noqa: BLE001
            raise ToolError(f"COULD NOT SEND THE STOP: {err}. Use the E-stop.")
        moving = self.what
        self.say("STOP: Ctrl-Z sent")
        return "Ctrl-Z sent: robot halted" + (f" ({moving} was running; it will report and end)" if moving else " (nothing was running; forced)")

    def zero_joint(self, joint, confirm):
        if not isinstance(joint, int) or isinstance(joint, bool) or not 1 <= joint <= 6:
            raise ToolError(f"joint must be an integer 1 to 6, not {joint!r}")
        if confirm is not True:
            raise ToolError("refused: zero_joint sets the counter to 0 and the controller then says HOMED at whatever pose the joint is in. "
                            "Pass confirm_on_zero_mark=true only when the joint is physically on its zero mark.")
        with self.exclusive(f"zero_joint {joint}"):
            said = []
            self.drop_cache()
            code = home.xzero_joint(self.link, joint, said.append)
            summary = next((s for s in said if s.startswith("SUMMARY")), "")
            if code == 0:
                self.zeroed_by_server.add(joint)
                return summary.replace("SUMMARY: ", "") or f"joint {joint} zeroed"
            self.last_error = f"zero_joint {joint} failed (code {code})"
            raise ToolError(f"zero_joint {joint} failed (code {code}). " + (summary or "; ".join(said[-2:])))

    def home(self, joints, confirm):
        if confirm is not True:
            raise ToolError("refused: homing parks each joint half a motor turn from its home point and takes the NEXT index pulse. "
                            "Every joint must already read within 1.8 degrees of the truth (WORKFLOW.md 'How the arm knows where it is', step 5). "
                            "Pass confirm_readings_within_1_8_degrees=true only when that is so, and keep a hand on the E-stop.")
        joints = list(joints) if joints else list(home.ORDER)
        if any(not isinstance(j, int) or isinstance(j, bool) or not 1 <= j <= 6 for j in joints) or len(set(joints)) != len(joints):
            raise ToolError(f"joints must be distinct integers 1 to 6, not {joints!r}")
        with self.exclusive(f"home {joints}"):
            self.require_power()
            args = self._home_args(joints)
            said, rows = [], []
            self.drop_cache()
            try:
                homes = home.check_calibration(self.link, args.cal, said.append)
                counts, now = console.read_pulses(self.link), console.read_joints(self.link)
                if counts is None or now is None:
                    raise home.Stop("could not read the counts and joints with `w2`. Nothing was started.", 2)
                said.append("\n".join(home.plan_lines(counts, now, homes, joints, args.max_move)))
                try:
                    homezc.ensure_program(self.link, args.remote, args.local, self._no_upload, said.append)
                except homezc.HomeError as err:
                    raise home.Stop(str(err), 2)
                for joint in joints:
                    if self.stop_flag.is_set():
                        raise home.Stop("stopped by the stop tool", 1)
                    rows.append(home.home_j6(self.link, homes[5], args, said.append) if joint == 6
                                else home.home_one(self.link, joint, homes[joint - 1], args, said.append))
                    self.homed_by_server.add(joint)
            except home.Stop as stop:
                self.last_error = f"home: {stop}"
                done = (" Homed before the stop: " + ", ".join(f"J{r[0]} ({r[4]})" for r in rows) + ".") if rows else ""
                raise ToolError(f"home STOPPED: {stop}.{done}")
            except ToolError as err:
                self.last_error = f"home: {err}"
                raise
            edge = [r[0] for r in rows if r[4] != "centred"]
            text = "homed " + ", ".join(f"J{r[0]} offset {r[1]} (ideal {r[2]}, start error {r[3]:+.2f} deg, {r[4]})" for r in rows)
            if edge:
                text += f"\nNEAR THE EDGE on J{',J'.join(map(str, edge))}: check by eye, it may be one motor turn (3.6 deg) out"
            return text

    def _no_upload(self):
        raise homezc.HomeError("the homing program is not on the controller (or differs): run scripts/a465-home once to upload it "
                               "(this server sends no files). Disconnect first")

    def _home_args(self, joints):
        args = self.args
        local = args.local or os.path.join(REPO, home.DEFAULT_LOCAL)
        if args.arm == "mock" and not args.local:           # a file of the stand-in's bytes: the mock's cksum answers for it
            import tempfile
            from .mcp_mock import STAND_IN
            args.local = local = os.path.join(tempfile.mkdtemp(prefix="a465-mcp-mock-"), "homezo")
            with open(local, "wb") as f:
                f.write(STAND_IN)
        cal = os.path.join(REPO, home.DEFAULT_CAL)
        for path in (cal, local):
            if not os.path.isfile(path):
                raise ToolError(f"{path} does not exist (homing needs the local calibration file and the homing program)")
        return types.SimpleNamespace(joints=joints, plan=False, stay=False, move_speed=min(10, args.max_speed), index_speed=min(5, args.max_speed),
                                     max_move=185.0, time_limit=30.0, cal=cal, remote=home.DEFAULT_REMOTE, local=local)

    def gripper(self, action):
        if action not in ("open", "close"):
            raise ToolError("action must be 'open' or 'close'")
        if self.args.arm == "mock":
            self.mock_gripper = action
            return f"gripper {action} (mock only: nothing is connected)"
        raise ToolError("the gripper is not connected: no proven code path (a465/jogd.py and a465/crs.py both refuse set_gripper; the air is not plumbed, docs/PNEUMATICS.md). Nothing was sent.")

    def snapshot(self):
        try:
            with urllib.request.urlopen(self.args.camera_url, timeout=8) as r:
                data = r.read()
        except Exception as err:        # noqa: BLE001
            raise ToolError(f"camera fetch failed ({self.args.camera_url}): {err}")
        return downscale(data, MAX_IMAGE_SIDE)


def downscale(data, side):
    """(jpeg bytes, width, height) with the long side at most `side` pixels."""
    try:
        import cv2
        import numpy as np
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            raise ValueError("not a readable picture")
        h, w = img.shape[:2]
        if max(h, w) > side:
            scale = side / max(h, w)
            img = cv2.resize(img, (round(w * scale), round(h * scale)), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if not ok:
            raise ValueError("could not encode the picture")
        return buf.tobytes(), img.shape[1], img.shape[0]
    except ImportError:
        import io
        from PIL import Image
        img = Image.open(io.BytesIO(data)).convert("RGB")
        img.thumbnail((side, side))
        out = io.BytesIO()
        img.save(out, "JPEG", quality=80)
        return out.getvalue(), img.width, img.height


# ---------------------------------------------------------------------------------------------- tools

JOINT = {"type": "integer", "minimum": 1, "maximum": 6, "description": "Joint number: 1 waist, 2 shoulder, 3 elbow, 4 wrist rotate, 5 wrist pitch, 6 tool roll."}
DEGREES = {"type": "number", "description": "RELATIVE move in degrees of joint angle (positive or negative), from where the joint is now."}
SPEED = {"type": "integer", "minimum": 1, "description": "Speed in percent of maximum (default 5). Refused above the server's cap (default 20)."}


def tool_defs(args):
    return [
        {"name": "status", "description": "Read the arm: joint angles (degrees), encoder counts, arm power (on/OFF), the controller's homed bit per joint, "
         "whether this server has homed or zeroed anything, home-switch bits and the last error. Opens the port on first use. While a move is running it "
         "does not touch the port and returns the last reading marked BUSY.",
         "inputSchema": {"type": "object", "properties": {}}},
        {"name": "move_joint", "description": "Move ONE joint by a RELATIVE number of degrees with the controller's own `joint` program (as scripts/a465-joint). "
         f"Blocks until the move ends (a few seconds for small moves), returns before and after readings in degrees and any controller message "
         f"(e.g. 'Collision error on axis N'). Refused if arm power is off, |degrees| > {args.max_move:g}, or speed > {args.max_speed}%. "
         "One motion at a time: a second call while one runs is refused. Use stop to halt.",
         "inputSchema": {"type": "object", "properties": {"joint": JOINT, "degrees": DEGREES, "speed": SPEED}, "required": ["joint", "degrees"]}},
        {"name": "move_joints", "description": "Several RELATIVE joint moves, run one after the other in the given order, as one call (one motion). "
         "Stops at the first failure and says which. Same caps as move_joint, per move.",
         "inputSchema": {"type": "object", "properties": {"moves": {"type": "array", "minItems": 1, "items": {"type": "object", "properties": {"joint": JOINT, "degrees": DEGREES}, "required": ["joint", "degrees"]}},
                                                          "speed": SPEED}, "required": ["moves"]}},
        {"name": "stop", "description": "Halt the robot NOW (Ctrl-Z to the controller). Works while a move or homing is running; the running call then returns with what it reached. "
         "The controller resets for about 2 s afterwards. This is not an E-stop: use the E-stop for anything dangerous.",
         "inputSchema": {"type": "object", "properties": {"force": {"type": "boolean", "description": "Send Ctrl-Z even when nothing of ours is running (costs the controller a 2 s reset). Default false."}}}},
        {"name": "zero_joint", "description": "Set one joint's counter to zero IN PLACE (the controller's /diag/xzero N, as scripts/a465-xzero). Nothing moves. "
         "The controller then reports HOMED at whatever pose the joint is in, so only do this with the joint physically on its zero mark.",
         "inputSchema": {"type": "object", "properties": {"joint": JOINT, "confirm_on_zero_mark": {"type": "boolean", "description": "Must be true: the joint is physically on its zero mark."}}, "required": ["joint", "confirm_on_zero_mark"]}},
        {"name": "home", "description": "Index-pulse homing, joint by joint, as scripts/a465-home (parks, runs the homing program, returns each joint to 0). Default order 2 4 5 3 1 6. "
         "Takes about 10-30 s per joint and blocks until done. Every joint must already read within 1.8 degrees of the truth. Needs the homing program already on the controller. "
         "Arm moves up to tens of degrees: operator at the E-stop.",
         "inputSchema": {"type": "object", "properties": {"joints": {"type": "array", "items": JOINT, "description": "Joints to home, in order (default all six: 2 4 5 3 1 6)."},
                                                          "confirm_readings_within_1_8_degrees": {"type": "boolean", "description": "Must be true."}}, "required": ["confirm_readings_within_1_8_degrees"]}},
        {"name": "gripper", "description": "Open or close the gripper. NOT AVAILABLE on the real arm (no proven code, air not plumbed): returns an error there. The mock just remembers the state.",
         "inputSchema": {"type": "object", "properties": {"action": {"type": "string", "enum": ["open", "close"]}}, "required": ["action"]}},
        {"name": "snapshot", "description": "Fetch the camera picture (JPEG, long side at most 1000 px). Needs no arm connection. Look at it before moving after anyone has been near the arm.",
         "inputSchema": {"type": "object", "properties": {}}},
        {"name": "disconnect", "description": "Release the serial port so scripts/a465-* tools can be used. Refused while a move runs (call stop first). The next hardware tool reconnects.",
         "inputSchema": {"type": "object", "properties": {}}},
    ]


def call_tool(arm, name, a):
    """-> list of MCP content items. Raises ToolError."""
    text = lambda t: [{"type": "text", "text": t}]
    if name == "status":
        return text(arm.status())
    if name == "move_joint":
        speed = a.get("speed", 5)
        return text(arm.move_joints([(a.get("joint"), a.get("degrees"))], speed))
    if name == "move_joints":
        moves = a.get("moves")
        if not isinstance(moves, list) or not all(isinstance(m, dict) for m in moves):
            raise ToolError("moves must be a list of {joint, degrees}")
        return text(arm.move_joints([(m.get("joint"), m.get("degrees")) for m in moves], a.get("speed", 5)))
    if name == "stop":
        return text(arm.stop(a.get("force") is True))
    if name == "zero_joint":
        return text(arm.zero_joint(a.get("joint"), a.get("confirm_on_zero_mark")))
    if name == "home":
        return text(arm.home(a.get("joints"), a.get("confirm_readings_within_1_8_degrees")))
    if name == "gripper":
        return text(arm.gripper(a.get("action")))
    if name == "snapshot":
        data, w, h = arm.snapshot()
        return [{"type": "image", "data": base64.b64encode(data).decode(), "mimeType": "image/jpeg"},
                {"type": "text", "text": f"camera snapshot {w}x{h} JPEG, {len(data)} bytes"}]
    if name == "disconnect":
        return text(arm.disconnect())
    raise ToolError(f"unknown tool {name!r}")


# ---------------------------------------------------------------------------------------------- JSON-RPC

class Server:
    def __init__(self, arm, args, out=None):
        self.arm, self.args = arm, args
        self.out = out or sys.stdout
        self.out_lock = threading.Lock()
        self.pool = ThreadPoolExecutor(max_workers=6)
        self.tools = tool_defs(args)

    def send(self, message):
        with self.out_lock:
            self.out.write(json.dumps(message, separators=(",", ":")) + "\n")
            self.out.flush()

    def reply(self, rid, result=None, error=None):
        msg = {"jsonrpc": "2.0", "id": rid}
        msg.update({"error": error} if error else {"result": result})
        self.send(msg)

    def handle(self, msg):
        method, rid, params = msg.get("method"), msg.get("id"), msg.get("params") or {}
        if method is None:              # a response to something we never asked
            return
        if rid is None:                 # notification: no answer
            return
        try:
            if method == "initialize":
                want = params.get("protocolVersion")
                self.reply(rid, {"protocolVersion": want if want in PROTOCOLS else PROTOCOLS[0], "capabilities": {"tools": {"listChanged": False}},
                                 "serverInfo": {"name": SERVER_NAME, "version": SERVER_VERSION},
                                 "instructions": "CRS A465 arm. Moves are RELATIVE degrees. Take a snapshot before the first move and after anyone has been near the arm. "
                                                 "Call stop to halt; disconnect to free the serial port."})
            elif method == "ping":
                self.reply(rid, {})
            elif method == "tools/list":
                self.reply(rid, {"tools": self.tools})
            elif method == "tools/call":
                name, a = params.get("name"), params.get("arguments") or {}
                if name not in {t["name"] for t in self.tools}:
                    self.reply(rid, error={"code": -32602, "message": f"unknown tool {name!r}"})
                    return
                try:
                    self.reply(rid, {"content": call_tool(self.arm, name, a), "isError": False})
                except ToolError as err:
                    self.arm.say(f"{name}: {err}")
                    self.reply(rid, {"content": [{"type": "text", "text": str(err)}], "isError": True})
                except Exception as err:        # noqa: BLE001
                    self.arm.say(f"{name}: unexpected {type(err).__name__}: {err}")
                    self.arm.last_error = f"{name}: {type(err).__name__}: {err}"
                    self.reply(rid, {"content": [{"type": "text", "text": f"internal error: {type(err).__name__}: {err}"}], "isError": True})
            else:
                self.reply(rid, error={"code": -32601, "message": f"method not found: {method}"})
        except Exception as err:                # noqa: BLE001
            self.reply(rid, error={"code": -32603, "message": str(err)})

    def serve(self, lines):
        for line in lines:
            line = line.strip()
            if not line:
                continue
            try:
                msg = json.loads(line)
            except ValueError:
                self.send({"jsonrpc": "2.0", "id": None, "error": {"code": -32700, "message": "parse error"}})
                continue
            if isinstance(msg, dict):
                self.pool.submit(self.handle, msg)
        self.pool.shutdown(wait=True)       # stdin closed: let running calls end, then leave


def parse_args(argv=None):
    ap = argparse.ArgumentParser(prog="a465-mcp", description=__doc__.split("\n\n")[0])
    ap.add_argument("--arm", choices=("mock", "real"), default="mock", help="mock: a built-in fake controller (default); real: the serial port")
    ap.add_argument("--port", default=DEFAULT_PORT, help="serial port of the controller (real only; default %(default)s)")
    ap.add_argument("--camera-url", default=DEFAULT_CAMERA)
    ap.add_argument("--max-speed", type=int, default=20, help=f"highest speed percent any tool may use (default 20, at most {HARD_SPEED_TOP})")
    ap.add_argument("--max-move", type=float, default=45.0, help="largest single joint move, degrees (default %(default)s)")
    ap.add_argument("--cache-age", type=float, default=60.0, help="seconds a reading or power check taken by this process may be reused for the next move (default %(default)s; 0 = never)")
    ap.add_argument("--log-dir", default=None, help="session log folder (default sessions/ for real, none for mock)")
    args = ap.parse_args(argv)
    if not 1 <= args.max_speed <= HARD_SPEED_TOP:
        ap.error(f"--max-speed must be 1 to {HARD_SPEED_TOP}")
    if not 0 < args.max_move <= home.WARN_DEGREES:
        ap.error(f"--max-move must be above 0 and at most {home.WARN_DEGREES:g}")
    if args.log_dir is None and args.arm == "real":
        args.log_dir = os.path.join(REPO, "sessions")
    args.local = None
    return args


def main(argv=None, stdin=None, stdout=None, open_port=None):
    args = parse_args(argv)
    arm = Arm(args, open_port)
    server = Server(arm, args, stdout)
    arm.say(f"a465-mcp {args.arm}: waiting for requests (port is opened on the first hardware call)")
    try:
        server.serve(stdin or sys.stdin)
    except KeyboardInterrupt:
        pass
    finally:
        arm.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
