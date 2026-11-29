"""Bench run of `linetest` (a465/lineprog.py) on the real controller: one straight move (s) or one continuous
path (c) in Cartesian space, measured from the program's `P` lines. Stand at the E-stop.

    scripts/a465-linetest <s|c> <dx> <dy> <dz> [--count N] [--speed 2] [--linspd MM_S] [--max-off 10]
                          [--max-joint 40] [--time-limit S] [--csv PATH]
    scripts/a465-linetest s 100 0 0 --speed 2
    scripts/a465-linetest c 100 0 0 --count 4 --speed 2

What it does: makes sure controller/programs/linetest is /tmp/linetest on the controller (cksum, upload if
not), reads the joints (`w2`), starts the program with limit_ms computed from the vector length and speed,
collects its lines with arrival times, and stops it with Ctrl-Z at once when, on a `P` sample,
  * the tool point (a465/model.py forward kinematics, flange point) is more than --max-off mm from the segment
    that starts at the first sample's tool point and runs along (dx, dy, dz), or more than 10 mm beyond its end;
  * any joint is more than --max-joint degrees from its first sample;
  * or --time-limit seconds pass (default limit_ms / 1000 + 5).
Then `w2` again and the report (numbers only): the M table; the two `W` lines against the requested vector; a
per-sample table (also written to the CSV); the cruise fit; the time from the move call to first movement; the
largest sideways and vertical deviation; the change of tilt; for kind c the cpath call time and the speed through
each knot. Exit 0 if `done` came, no `E`, and nothing had to be stopped.

What is assumed (nothing else)
- counts to joint angles: counts / COUNTS_PER_DEGREE, and joint 3 plus one hundredth of joint 2 (joints_from_counts).
- the P times are the controller's (the middle of each pos_get), so speeds do not depend on the serial line.
- sideways = the component of (point - start) along the horizontal unit vector perpendicular to the line (to its
  left looking along it; for a vertical line, perpendicular to world X), vertical = along the third axis of that
  frame, signed so that it points up. The deviation the guard uses is the distance to the segment, all directions.
- the knot speed: the distance between the last sample before and the first sample after the path passes the
  knot, over their time difference, as a percentage of the cruise speed. Knot k (1..count-1) is the point k/count
  of the way along the vector; the end of the path is not a knot.
"""
import argparse
import csv
import glob
import math
import os
import re

import numpy as np

from . import aci, calfile, console, home, homezc, model, segtest

MM_S_PER_PERCENT = 10.16        # 1 percent of the default 1016 mm/s linear speed (measured 2026-11-28)
MAX_MM, MAX_COUNT, MAX_SPEED = 200, 64, 10
LINSPD_RANGE = (10, 1016)
LIMIT_MS_RANGE = (1000, 60000)
BEYOND_END_MM = 10.0
CRUISE_FROM, CRUISE_TO = 0.2, 0.8
MOVED_MM = 0.5
CTRL_Z = console.CTRL_Z
COUNTS_PER_DEGREE = tuple(calfile.COUNTS_PER_DEGREE)

LINE_PATTERNS = (
    ("E", re.compile(r"E (-?\d+) (.*)$")),
    ("M", re.compile(r"M (\d+) (\w+) (-?\d+) (-?\d+) (-?\d+)$")),
    ("P", re.compile(r"P (-?\d+)((?: -?\d+){6})$")),
    ("W", re.compile(r"W (-?\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+)$")),
    ("L", re.compile(r"(?<!\S)L (-?\d+)$")),
    ("I", re.compile(r"I ([sc]) (-?\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+)$")),
    ("done", re.compile(r"(?<!\S)done$")),
)


def classify(text):
    text = text.strip()
    for kind, pattern in LINE_PATTERNS:
        found = pattern.search(text)
        if found:
            return kind, found
    return "other", text


class Lines(segtest.Lines):
    """segtest's collector with this program's line patterns."""

    def pump(self):
        chunk = self.link.port.read(4096)
        if not chunk:
            return False
        t = self.link.clock()
        self.raw += chunk
        self.partial += chunk
        while b"\n" in self.partial:
            raw, self.partial = self.partial.split(b"\n", 1)
            kind, got = classify(raw.decode("latin-1").replace("\r", ""))
            if kind == "other" and not got:
                continue
            self.lines.append((t, kind, got))
            if kind not in ("P", "M"):
                self.say(f"  linetest line ({kind}): {got if kind == 'other' else got.group(0)}")
        return True


# ---------------------------------------------------------------------------------- geometry

def joints_from_counts(counts):
    """Joint angles in degrees from the six encoder counts of a P line (pos_get type 1, as `w2` shows them): calfile's
    counts_to_degrees, which gives joint 3 plus one hundredth of joint 2 (the elbow's coupling to the shoulder).
    Measured 2026-11-28: at counts (-3255, -11170, +21072, -1452, +4786, +2627) the controller reported joints
    (-11.718, -40.212, -76.261, 10.351, -34.459, -18.727) and world X 520.228 Y -99.993 Z 349.792; the model's flange
    point from these joints is within 0.3 mm of that world reading."""
    return calfile.counts_to_degrees(counts)


def counts_from_joints(joints):
    """The inverse of joints_from_counts (rounded), for fakes in tests."""
    return calfile.degrees_to_counts(joints)


def pose(counts):
    """(tool point mm, tool rotation matrix, joints) of a P line's counts."""
    joints = joints_from_counts(counts)
    p, rot = model.forward(joints)[:2]
    return np.array(p, float), np.array(rot, float), joints


def tilt_deg(rot):
    """Angle of the tool axis (column 0 of the rotation matrix) from straight down."""
    return math.degrees(math.acos(max(-1.0, min(1.0, -rot[2, 0]))))


def frame(vec):
    """(length, unit direction d, unit sideways, unit up) for the vector (dx, dy, dz)."""
    v = np.array(vec, float)
    length = float(np.linalg.norm(v))
    d = v / length
    side = np.cross([0.0, 0.0, 1.0], d)
    if np.linalg.norm(side) < 1e-9:
        side = np.cross([1.0, 0.0, 0.0], d)
    side /= np.linalg.norm(side)
    up = np.cross(d, side)
    if up[2] < 0:
        up = -up
    return length, d, side, up


def segment_distance(p, origin, vec):
    """Distance from p to the segment origin .. origin + vec, and how far past its end p's projection lies (mm)."""
    v = np.array(vec, float)
    length = float(np.linalg.norm(v))
    t = float((p - origin) @ v) / length
    q = origin + v * (min(max(t, 0.0), length) / length)
    return float(np.linalg.norm(p - q)), t - length


# ---------------------------------------------------------------------------------- the analysis

def m_rows(lines):
    return segtest.m_rows(lines)


def track(samples, vec):
    """Rows for the P samples [(controller ms, counts)]: ms (since the first), t (controller ms), p (x y z), along,
    side, vert (mm from the first sample's tool point), speed (mm/s from the previous sample, None for the first),
    tilt (degrees), off (distance to the segment), joints."""
    length, d, side, up = frame(vec)
    rows, origin, prev, first_t = [], None, None, None
    for t, counts in samples:
        p, rot, joints = pose(counts)
        if origin is None:
            origin, first_t = p, t
        r = p - origin
        speed = float(np.linalg.norm(p - prev[1]) * 1000.0 / (t - prev[0])) if prev and t > prev[0] else None
        rows.append(dict(ms=t - first_t, t=t, p=p, along=float(r @ d), side=float(r @ side), vert=float(r @ up),
                         speed=speed, tilt=tilt_deg(rot), off=segment_distance(p, origin, vec)[0], joints=joints))
        prev = (t, p)
    return rows


def cruise_fit(rows, length):
    """Least-squares line of `along` against controller time over the samples between 20 and 80 percent of the
    travel: (speed mm/s, largest departure mm, rms departure mm, samples used), or None below three samples."""
    use = [r for r in rows if CRUISE_FROM * length <= r["along"] <= CRUISE_TO * length]
    if len(use) < 3:
        return None
    t = np.array([r["t"] for r in use], float) / 1000.0
    a = np.array([r["along"] for r in use], float)
    slope, icpt = np.polyfit(t, a, 1)
    dev = a - (slope * t + icpt)
    return float(slope), float(np.abs(dev).max()), float(np.sqrt((dev ** 2).mean())), len(use)


def first_movement(rows, call_ms):
    """Controller ms from the move call to the tool point first being more than 0.5 mm from where the first sample
    had it (interpolated between the two samples), or None."""
    prev = None
    for r in rows:
        dist = float(np.linalg.norm(r["p"] - rows[0]["p"]))
        if dist > MOVED_MM:
            if prev is None or dist == prev[1]:
                t = r["t"]
            else:
                t = prev[0] + (r["t"] - prev[0]) * (MOVED_MM - prev[1]) / (dist - prev[1])
            return t - call_ms
        prev = (r["t"], dist)
    return None


def knots(rows, length, count, cruise):
    """[(k, along mm, time ms, speed mm/s, percent of cruise)] for the knots k = 1..count-1: the speed between the
    last sample before the path passes the knot and the first one after."""
    out = []
    for k in range(1, count):
        at = length * k / count
        for a, b in zip(rows, rows[1:]):
            if a["along"] < at <= b["along"] and b["t"] > a["t"]:
                v = float(np.linalg.norm(b["p"] - a["p"]) * 1000.0 / (b["t"] - a["t"]))
                t = a["t"] + (b["t"] - a["t"]) * (at - a["along"]) / (b["along"] - a["along"])
                out.append((k, at, t, v, 100.0 * v / cruise if cruise else None))
                break
        else:
            out.append((k, at, None, None, None))
    return out


def limit_ms(length, speed, linspd):
    """polling limit: length / (speed percent x 10.16 mm/s, or x linspd / 100) x 2 + 3000 ms, within 1000..60000."""
    rate = speed * (linspd / 100.0 if linspd else MM_S_PER_PERCENT)
    ms = length / rate * 2000.0 + 3000.0
    return int(min(max(round(ms), LIMIT_MS_RANGE[0]), LIMIT_MS_RANGE[1]))


def p_samples(lines):
    return [(int(g.group(1)), [int(n) for n in g.group(2).split()]) for g in lines.of("P")]


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ms_since_first_P", "controller_ms", "along_mm", "side_mm", "vert_mm", "speed_mm_s", "tilt_deg",
                    "x_mm", "y_mm", "z_mm"])
        for r in rows:
            w.writerow([r["ms"], r["t"], f"{r['along']:.3f}", f"{r['side']:.3f}", f"{r['vert']:.3f}",
                        "" if r["speed"] is None else f"{r['speed']:.2f}", f"{r['tilt']:.3f}",
                        f"{r['p'][0]:.3f}", f"{r['p'][1]:.3f}", f"{r['p'][2]:.3f}"])


def report(lines, kind, vec, count, csv_path=None):
    out = ["", "SUMMARY"]
    ms = m_rows(lines)
    out.append("library calls (controller ms since the program started):")
    out.append("    index  call              at ms   returned   blocked ms   result")
    for i, name, a, b, r in ms:
        out.append(f"    {i:5d}  {name:15s} {a:8d} {b:10d} {b - a:12d} {r:8d}")
    lv = [int(g.group(1)) / 100.0 for g in lines.of("L")]
    if lv:
        out.append(f"linspd_get returned {lv[0]:.2f} mm/s")
    ws = [[int(x) / 100.0 for x in g.groups()] for g in lines.of("W")]
    want = [float(v) for v in vec]
    if len(ws) >= 2:
        out.append("W before: " + " ".join(f"{x:.2f}" for x in ws[0]) + "   (x y z mm, yaw pitch roll degrees)")
        out.append("W after:  " + " ".join(f"{x:.2f}" for x in ws[1]))
        diff = [b - a for a, b in zip(ws[0], ws[1])]
        out.append("W difference: " + " ".join(f"{x:+.2f}" for x in diff))
        out.append("requested:    " + " ".join(f"{x:+.2f}" for x in want) + " 0 0 0")
        out.append("difference minus requested: " + " ".join(f"{a - b:+.2f}" for a, b in zip(diff, want + [0, 0, 0])))
        out.append(f"|moved| {np.linalg.norm(diff[:3]):.2f} mm against {np.linalg.norm(want):.2f} mm requested")
    else:
        out.append(f"W lines: {len(ws)} of 2")
    samples = p_samples(lines)
    if len(samples) < 2:
        out.append("positions: fewer than two P lines, no speeds")
        return out
    rows = track(samples, vec)
    length = frame(vec)[0]
    if csv_path:
        write_csv(csv_path, rows)
        out.append(f"per-sample table written to {csv_path}")
    out.append("per-sample table (ms since the first P; mm from the first sample's tool point; speed since the previous sample):")
    out.append("        ms   along mm    side mm    vert mm     mm/s   tilt deg")
    for r in rows:
        sp = f"{r['speed']:8.1f}" if r["speed"] is not None else "       -"
        out.append(f"    {r['ms']:6d} {r['along']:10.2f} {r['side']:10.2f} {r['vert']:10.2f} {sp} {r['tilt']:10.2f}")
    fit = cruise_fit(rows, length)
    cruise = fit[0] if fit else None
    if fit:
        out.append(f"cruise fit over {fit[3]} samples between 20 and 80 percent of {length:.1f} mm: "
                   f"{fit[0]:.2f} mm/s, largest departure {fit[1]:.3f} mm, rms departure {fit[2]:.3f} mm")
    else:
        out.append("cruise fit: fewer than 3 samples between 20 and 80 percent of the travel")
    call = [(a, b) for _, name, a, b, _ in ms if name in ("moves", "cpath")]
    if call:
        first = first_movement(rows, call[0][0])
        out.append("time from the move call to the tool point first more than 0.5 mm from the first sample: "
                   + (f"{first:.0f} ms" if first is not None else "not reached"))
        if kind == "c":
            out.append(f"cpath call took {call[0][1] - call[0][0]} ms (the load time)")
    out.append(f"largest sideways deviation {max(abs(r['side']) for r in rows):.2f} mm, "
               f"largest vertical deviation {max(abs(r['vert']) for r in rows):.2f} mm, "
               f"largest distance to the segment {max(r['off'] for r in rows):.2f} mm")
    out.append(f"tilt of the tool axis from straight down: first {rows[0]['tilt']:.2f}, last {rows[-1]['tilt']:.2f}, "
               f"change {rows[-1]['tilt'] - rows[0]['tilt']:+.2f}, largest departure from the first "
               f"{max(abs(r['tilt'] - rows[0]['tilt']) for r in rows):.2f} degrees")
    out.append(f"final distance along the line {rows[-1]['along']:.2f} mm of {length:.2f} mm")
    if kind == "c" and count > 1:
        if cruise:
            out.append(f"speed through each knot (last sample before to first sample after, percent of the cruise speed {cruise:.2f} mm/s):")
        else:
            out.append("speed through each knot (no cruise speed to compare with):")
        found = knots(rows, length, count, cruise)
        for k, at, t, v, pct in found:
            if v is None:
                out.append(f"    knot {k} ({at:.1f} mm along): not passed")
            else:
                out.append(f"    knot {k} ({at:.1f} mm along) at {t:.0f} ms: {v:.2f} mm/s"
                           + (f" = {pct:.0f} percent" if pct is not None else ""))
        known = [f for f in found if f[4] is not None]
        if known:
            low = min(known, key=lambda f: f[4])
            out.append(f"lowest: knot {low[0]} at {low[4]:.0f} percent of the cruise speed")
    return out


# ---------------------------------------------------------------------------------- the run

class Run(segtest.Run):
    def __init__(self, link, say, args):
        super().__init__(link, say, args)
        self.lines = Lines(link, say)
        self.seen = 0                      # P lines already checked
        self.origin = None
        self.first_joints = None

    def travel(self):
        a = self.args
        samples = p_samples(self.lines)
        for t, counts in samples[self.seen:]:
            self.seen += 1
            p, _, joints = pose(counts)
            if self.origin is None:
                self.origin, self.first_joints = p, joints
                self.say(f"tool point starts at {p[0]:.1f} {p[1]:.1f} {p[2]:.1f} mm; limits: {a.max_off:g} mm off the line, "
                         f"{a.max_joint:g} degrees on any joint")
            dist, past = segment_distance(p, self.origin, (a.dx, a.dy, a.dz))
            if dist > a.max_off:
                self.halt(f"OFF THE LINE: the tool point is {dist:.1f} mm from the segment (limit {a.max_off:g})")
                return True
            if past > BEYOND_END_MM:
                self.halt(f"PAST THE END: the tool point is {past:.1f} mm beyond the end of the segment (limit {BEYOND_END_MM:g})")
                return True
            for n, (j, j0) in enumerate(zip(joints, self.first_joints), 1):
                if abs(j - j0) > a.max_joint:
                    self.halt(f"JOINT TRAVEL: joint {n} is {j - j0:+.1f} degrees from its first sample (limit {a.max_joint:g})")
                    return True
        return False

    def run(self):
        a = self.args
        command = f"{a.remote} {a.kind} {a.dx} {a.dy} {a.dz} {a.count} {a.speed} {a.linspd} {a.limit_ms}"
        self.link.drain(quiet=0.1, limit=1.0)
        self.say(f"THE TOOL IS ABOUT TO MOVE {a.length:.0f} mm along ({a.dx}, {a.dy}, {a.dz}). Keep a hand on the E-stop.")
        self.say(f"starting: {command}")
        self.write(command.encode() + b"\r")
        self.started = True
        end = self.now() + a.time_limit
        while True:
            if self.lines.pump() and self.travel():
                break
            if homezc.BUTTON.encode() in self.lines.raw and not self.button:
                self.button = True
                end = self.now() + homezc.BUTTON_WAIT_S + a.time_limit
                self.say("WAITING: PRESS THE PAUSE/CONTINUE BUTTON ON THE CONTROLLER'S FRONT PANEL NOW "
                         f"(up to {homezc.BUTTON_WAIT_S:.0f} s). The run starts when it is pressed.")
            if self.lines.prompt():
                self.prompt_back = True
                return
            if self.lines.of("done") or self.lines.of("E"):
                if self.wait_prompt(segtest.PROMPT_WAIT_S):
                    return
                self.say(f"NO `$` PROMPT within {segtest.PROMPT_WAIT_S:.0f} s of the program's last line")
                self.halt("no prompt after the program's end")
                break
            if self.now() >= end:
                self.halt(f"TIME LIMIT: {a.time_limit:g} s since the program was started")
                break
            self.link.sleep(segtest.POLL_S)
        self.recover()


def parse_args(argv, repo):
    ap = argparse.ArgumentParser(prog="a465-linetest", description=__doc__.split("\n")[0])
    ap.add_argument("kind", choices=("s", "c"))
    ap.add_argument("dx", type=int)
    ap.add_argument("dy", type=int)
    ap.add_argument("dz", type=int)
    ap.add_argument("--count", type=int, default=None, help="locations on the path (c: 2..64, default 4; s: 1)")
    ap.add_argument("--speed", type=int, default=2, help="percent 1..10 (default %(default)s)")
    ap.add_argument("--linspd", type=int, default=0, metavar="MM_S", help="linear speed to set before the move, 10..1016 (default: leave alone)")
    ap.add_argument("--max-off", type=float, default=10.0, help="mm from the segment (default %(default)s)")
    ap.add_argument("--max-joint", type=float, default=40.0, help="degrees from the first sample (default %(default)s)")
    ap.add_argument("--time-limit", type=float, default=None, help="seconds (default limit_ms / 1000 + 5)")
    ap.add_argument("--csv", default=None, help="per-sample table (default: next to the session log)")
    ap.add_argument("--remote", default="/tmp/linetest")
    ap.add_argument("--local", default=os.path.join(repo, "controller", "programs", "linetest"))
    ap.add_argument("--port", default=os.environ.get("A465_PORT", "/dev/ttyUSB0"))
    a = ap.parse_args(argv)
    if a.count is None:
        a.count = 1 if a.kind == "s" else 4
    if any(abs(v) > MAX_MM for v in (a.dx, a.dy, a.dz)):
        ap.error(f"each of dx, dy, dz must be within {MAX_MM} mm")
    a.length = math.sqrt(a.dx ** 2 + a.dy ** 2 + a.dz ** 2)
    if not 0 < a.length <= MAX_MM:
        ap.error(f"the vector's length must be above 0 and at most {MAX_MM} mm")
    if (a.kind == "s" and a.count != 1) or (a.kind == "c" and not 2 <= a.count <= MAX_COUNT):
        ap.error(f"--count must be 1 for s, 2 to {MAX_COUNT} for c")
    if not 1 <= a.speed <= MAX_SPEED:
        ap.error(f"--speed must be 1 to {MAX_SPEED}")
    if a.linspd != 0 and not LINSPD_RANGE[0] <= a.linspd <= LINSPD_RANGE[1]:
        ap.error(f"--linspd must be {LINSPD_RANGE[0]} to {LINSPD_RANGE[1]}")
    if not 0 < a.max_off <= 50 or not 0 < a.max_joint <= 90:
        ap.error("--max-off must be above 0 and at most 50, --max-joint above 0 and at most 90")
    a.limit_ms = limit_ms(a.length, a.speed, a.linspd)
    if a.time_limit is None:
        a.time_limit = a.limit_ms / 1000.0 + 5
    if not 0 < a.time_limit <= 120:
        ap.error("--time-limit must be above 0 and at most 120")
    if re.search(r"\s", a.remote):
        ap.error("--remote must not contain spaces")
    if not os.path.isfile(a.local):
        ap.error(f"{a.local} does not exist")
    return a


def newest_log(log_dir, since):
    logs = [p for p in glob.glob(os.path.join(log_dir, "*-linetest.log")) if os.path.getmtime(p) >= since - 2]
    return max(logs, key=os.path.getmtime) if logs else None


def main(argv=None, repo=None, open_port=None, clock=None, sleep=None, upload=None, log_dir=None):
    """Returns the exit code. `open_port(args)` and `upload(link, args, say)` are replaced in tests."""
    import time
    repo = repo or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    args = parse_args(argv, repo)                       # every limit is checked before the port is touched
    started = time.time()
    with home.session("linetest", args, repo, open_port, clock, sleep, log_dir) as (link, say):
        if not aci.at_system_prompt(link):
            say("the controller is not at its `$` prompt")
            return 2
        do_upload = (lambda: upload(link, args, say)) if upload else (
            lambda: aci.send_file(link, args.local, args.remote, report=say))
        try:
            homezc.ensure_program(link, args.remote, args.local, do_upload, say)
        except (homezc.HomeError, aci.TransferError) as err:
            say(f"STOPPED: {err}")
            return 2
        before = segtest.read_position(link)
        if before[0] is None:
            say("could not read the joints. Nothing was started.")
            return 2
        say("before: joints " + " ".join(f"{j:.3f}" for j in before[0]))
        run = Run(link, say, args)
        try:
            run.run()
        except KeyboardInterrupt:
            run.halt("interrupted by the operator")
            run.recover()
        except Exception as err:        # noqa: BLE001 -- the arm must be stopped whatever happened
            run.halt(f"UNEXPECTED ERROR {type(err).__name__}: {err}")
            run.recover()
        after = segtest.read_position(link) if run.prompt_back else (None, None)
        if after[0] is not None:
            say("after:  joints " + " ".join(f"{j:.3f}" for j in after[0]))
            say("moved by `w2`: " + " ".join(f"{b - a:+.3f}" for a, b in zip(before[0], after[0])) + " degrees")
        csv_path = args.csv
        if csv_path is None:
            log = newest_log(log_dir or os.path.join(repo, "sessions"), started)
            csv_path = os.path.splitext(log)[0] + ".csv" if log else None
        for line in report(run.lines, args.kind, (args.dx, args.dy, args.dz), args.count, csv_path):
            say(line)
        errs = run.lines.of("E")
        say("E lines: " + (", ".join(g.group(0) for g in errs) if errs else "none"))
        say(f"`done` seen: {'yes' if run.lines.of('done') else 'NO'}; prompt back: {'yes' if run.prompt_back else 'NO'}; "
            f"Ctrl-Z sent: {'YES (' + run.stopped + ')' if run.ctrlz else 'no'}; Ctrl-E sent: {'YES' if run.ctrle else 'no'}")
        return 0 if run.ok() else 1
