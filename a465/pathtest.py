"""Bench run of `pathtest` (a465/pathprog.py) on the real controller: one continuous path (cpath) through a list
of absolute world poses that this tool sends over the console, measured from the program's `P` lines. Stand at
the E-stop.

    scripts/a465-pathtest line DX DY DZ [options]
    scripts/a465-pathtest poly "dx,dy,dz;dx,dy,dz;..." [options]     legs in mm, one after another
    scripts/a465-pathtest arc CX CY SWEEP_DEG [options]              centre offset in the XY plane, sweep counter-clockwise from above
    scripts/a465-pathtest text "ANGLE0" --pen-z Z [--height 25] [--lift 6] [--along +y] [--up -x] [--at DX,DY]
                          [--rotate DEG] [--max-step 30] [--preview PATH.png] [options]     write text with a marker on the tool
    scripts/a465-pathtest line 100 0 0 --speed 2
    scripts/a465-pathtest poly "50,0,0;0,50,0;-50,0,0;0,-50,0" --spacing 5 --dry

What it does: makes sure controller/programs/pathtest is /tmp/pathtest on the controller (cksum, upload if not),
reads the position (`w2`: counts, joints and the WORLD row), takes the start pose from the controller's own WORLD
row, plans the path from it (a465/pathplan.py), checks the plan with pathplan.preflight and against the program's
own limits (count, 300 mm reach, 60 mm step, value ranges), and with --dry stops there. Otherwise it starts the
program, sends the locations one line at a time (each only after the program's `K n` for the one before), waits
for `R`, and sends `g`. Up to `g` the arm has not moved. If anything in that exchange is wrong it does not send
`g`: it sends one other byte if the program is waiting at `R` (the program prints `Q` and exits), otherwise
Ctrl-Z.
While the program runs it stops it with Ctrl-Z at once when, on a `P` sample,
  * the tool point (a465/model.py forward kinematics) is more than --max-off mm from the planned path;
  * any joint is more than --max-joint degrees from its first sample;
  * or --time-limit seconds have passed since `g` (default limit_ms / 1000 + 5).
Then `w2` again and the report: the M table; the W lines against the last planned location; how long the cpath
call blocked and the approach move took; pathplan.format_report of the samples against the plan; the E and A lines.
Exit 0 if `done` came, no `E` or `A` line came and nothing had to be stopped; 1 otherwise; 2 for a refusal before
the program was started.

The text shape writes the text (a465/strokefont.py, capital letters, digits and . , - + / : ! ?) as one continuous
path that lifts the pen between strokes (pathplan.pen_strokes). The tool keeps its start orientation and must start at
or above travel height (pen-z + lift). --pen-z is the world z of the tool point when the pen touches. --along and
--up are the world directions of the writing direction and of the letters' up, one of +x -x +y -y, perpendicular, and
such that the text reads correctly seen from above (along x up points along +z): +x with +y, -x with -y, +y with -x,
-y with +x. --at DX,DY puts the left end of the baseline at that offset from the tool point; without it the text block
(width by height) is centred on the tool point. --max-step divides long segments so the locations are at most that far
apart (program limit 60). --preview writes a picture of the path seen from above (also with --dry). --spacing, --tilt,
--rotate DEG (-45 to 45, default 0) turns all the text counter-clockwise seen from above about the baseline origin,
after --along/--up; without --at the unrotated block is centred on the tool point first.
--turn-over, --corner-radius and --z-wave do not apply to text.

What is assumed (nothing else)
- the controller's frame and the model's frame differ by a fraction of a millimetre (0.2 to 0.4 mm measured). The
  commanded locations are in the controller's frame (the start is the WORLD row). The guard and the analysis
  compare the samples with the plan moved by the vector from the plan's start to the model's tool point at the
  first `P` sample (a pure translation), so the difference does not count as deviation.
- the guard distance is the distance from the tool point to the nearest point of the whole planned polyline.
- counts to joint angles: calfile.counts_to_degrees. The P times are the controller's.
- the tip speed is linspd (1016 mm/s when it is not given) times speed percent / 100.
- the WORLD row of `w2` is the line that starts with WORLD: x y z yaw pitch roll (the numbers that follow it, or
  failing that the numbers on the line after it).
"""
import argparse
import csv
import dataclasses
import glob
import math
import os
import re
import sys

import numpy as np

from . import aci, calfile, console, home, homezc, model, pathplan, pathprog, segtest, strokefont

MAX_SPEED = pathprog.MAX_SPEED
LINSPD_RANGE = (pathprog.LINSPD_MIN, pathprog.LINSPD_MAX)
LIMIT_MS_RANGE = (pathprog.LIMIT_MS_MIN, pathprog.LIMIT_MS_MAX)
DEFAULT_LINSPD = 1016
START_WAIT_S = 10.0              # from the command to the program's `I` line, and from `I` to `N`
LINE_WAIT_S = 5.0                # from sending a location line to its `K n`
R_WAIT_S = 5.0                   # from the last `K` to `R`
QUIT_WAIT_S = 5.0                # from the byte that is not `g` to the prompt
PROMPT_WAIT_S = segtest.PROMPT_WAIT_S
STOP_WAIT_S = homezc.RESET_WAIT_S + 2.0      # after Ctrl-Z: how long the lines are collected for the `A` line and the prompt
POLL_S = segtest.POLL_S
MAX_TIME_LIMIT_S = 300.0
CTRL_Z = console.CTRL_Z
WORLD_NAMES = ("x", "y", "z", "yaw", "pitch", "roll")

LINE_PATTERNS = (
    ("E", re.compile(r"(?<!\S)E (-?\d+) (.*)$")),
    ("A", re.compile(r"(?<!\S)A (?:(-?\d+) (.*)|abort)$")),
    ("M", re.compile(r"(?<!\S)M (\d+) (\w+) (-?\d+) (-?\d+) (-?\d+)$")),
    ("P", re.compile(r"(?<!\S)P (-?\d+)((?: -?\d+){6})$")),
    ("W", re.compile(r"(?<!\S)W (-?\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+)$")),
    ("L", re.compile(r"(?<!\S)L (-?\d+)$")),
    ("I", re.compile(r"(?<!\S)I (-?\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+)$")),
    ("K", re.compile(r"(?<!\S)K (\d+)$")),
    ("N", re.compile(r"(?<!\S)N$")),
    ("R", re.compile(r"(?<!\S)R$")),
    ("Q", re.compile(r"(?<!\S)Q$")),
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
                self.say(f"  pathtest line ({kind}): {got if kind == 'other' else got.group(0)}")
        return True


# ---------------------------------------------------------------------------------- reading the position

def parse_world(text):
    """The six numbers x y z yaw pitch roll of the WORLD row in a `w2` answer, or None. The row is the line that
    starts with WORLD; its numbers follow on it, or on the next line when the line itself holds none."""
    lines = text.replace("\r", "").split("\n")
    for i, line in enumerate(lines):
        if line.startswith("WORLD"):
            values = [float(n) for n in console.NUMBER.findall(line[5:])]
            if len(values) < 6 and i + 1 < len(lines):
                values += [float(n) for n in console.NUMBER.findall(lines[i + 1])]
            return values[:6] if len(values) >= 6 else None
    return None


def read_position(link, tries=4):
    """(joint angles, encoder counts, world row) from one `w2`; (None, None, None) if never answered. As
    segtest.read_position, plus the WORLD row."""
    for _ in range(tries):
        link.drain(quiet=0.1, limit=1.0)
        answer = link.shell("w2", lambda g: g.endswith(b"$ ") and b"\n" in g, 10.0).decode("latin-1")
        joints, pulses, world = console.parse_joints(answer), console.parse_pulses(answer), parse_world(answer)
        if joints is not None and pulses is not None and world is not None:
            return joints, pulses, world
        link.sleep(1.0)
    return None, None, None


# ---------------------------------------------------------------------------------- the plan

def tip_speed(speed, linspd):
    """mm/s of the tool point: linspd (1016 when 0) times speed percent / 100."""
    return (linspd or DEFAULT_LINSPD) * speed / 100.0


def limit_ms(length, speed, linspd):
    """Unclamped polling limit: length / tip speed x 2 + 3000 ms (the program accepts 1000 to 120000)."""
    return int(round(length / tip_speed(speed, linspd) * 2000.0 + 3000.0))


def parse_legs(text):
    """[(dx, dy, dz)] from "dx,dy,dz;dx,dy,dz;..."; ValueError if it does not fit."""
    legs = []
    for part in text.strip().split(";"):
        if not part.strip():
            continue
        nums = part.split(",")
        if len(nums) != 3:
            raise ValueError(f"leg {part.strip()!r} is not dx,dy,dz")
        legs.append(tuple(float(n) for n in nums))
    if not legs:
        raise ValueError("no legs")
    return legs


DIRECTIONS = {"+x": (1.0, 0.0), "-x": (-1.0, 0.0), "+y": (0.0, 1.0), "-y": (0.0, -1.0)}
TEXT_NOT_USED = (("--spacing", "spacing", 5.0), ("--tilt", "tilt", "fixed"), ("--turn-over", "turn_over", 0.0),
                 ("--corner-radius", "corner_radius", 0.0), ("--z-wave", "z_wave", None))
ROTATE_MAX_DEG = 45.0
ROTATE_HELP = ("text only, -45 to 45 (default 0): turn all the text by DEG degrees counter-clockwise seen from above "
               "(+x toward +y) about the baseline origin, after --along/--up; without --at the unrotated block is centred "
               "on the tool point first")
TRAVEL_MARGIN_MM = 0.5           # the tool may start this far below pen-z + lift


def direction_problem(along, up):
    """None if `along` and `up` (each one of +x -x +y -y) are perpendicular and the text reads correctly seen from
    above (along x up points along +z), else the reason."""
    a, u = DIRECTIONS[along], DIRECTIONS[up]
    if a[0] * u[0] + a[1] * u[1] != 0:
        return f"--along {along} and --up {up} are not perpendicular"
    if a[0] * u[1] - a[1] * u[0] < 0:
        good = next(k for k, v in DIRECTIONS.items() if a[0] * v[1] - a[1] * v[0] > 0)
        return (f"--along {along} with --up {up} writes mirrored text seen from above; with --along {along} the "
                f"perpendicular choices are --up {good} (reads correctly) and --up {up} (mirrored)")
    return None


def text_strokes(args, start):
    """(world strokes, text width, baseline origin) for the text shape: the strokes as (n, 2) arrays of world x, y in mm."""
    strokes, width = strokefont.layout(args.text, args.height)
    along, up = np.array(DIRECTIONS[args.along]), np.array(DIRECTIONS[args.up])
    xy = np.array(start.pos[:2], float)
    origin = xy + np.array(args.at) if args.at else xy - along * width / 2.0 - up * args.height / 2.0
    world = [np.array([origin + x * along + y * up for x, y in s]) for s in strokes]
    rotate = getattr(args, "rotate", 0.0)
    if rotate:
        c, s_ = math.cos(math.radians(rotate)), math.sin(math.radians(rotate))
        world = [origin + (w - origin) @ np.array([[c, s_], [-s_, c]]) for w in world]
    return world, width, origin


def build_plan(args, start):
    """The PlannedPath for the shape and options, from the start Pose (the start itself is not a location)."""
    if args.shape == "text":
        args.world_strokes, args.text_width, args.origin = text_strokes(args, start)
        return pathplan.pen_strokes(start, args.world_strokes, args.pen_z, args.lift, max_step=args.max_step)
    kw = dict(tilt=args.tilt, include_start=False, z_wave=args.z_wave)
    if args.shape == "line":
        return pathplan.line(start, (args.dx, args.dy, args.dz), args.spacing, **kw)
    if args.shape == "poly":
        return pathplan.polyline(start, args.legs, args.spacing, corner_radius=args.corner_radius,
                                 turn_over=args.turn_over, **kw)
    return pathplan.arc(start, (args.cx, args.cy, 0.0), args.sweep, args.spacing, **kw)


def program_limits(start_h, locs_h):
    """Reasons (strings) why pathprog's own checks would refuse these locations, from integer hundredths: the
    count, the value ranges, the reach from the start and the step between consecutive locations."""
    reasons = []
    if not 2 <= len(locs_h) <= pathprog.MAXPTS:
        reasons.append(f"{len(locs_h)} locations; the program takes 2 to {pathprog.MAXPTS}")
    reach2, step2 = (pathprog.REACH_MM * 100) ** 2, (pathprog.STEP_MM * 100) ** 2
    prev, bad_range, far, long_step = start_h, None, None, None
    for n, loc in enumerate(locs_h, 1):
        for name, v, lo, hi in zip(WORLD_NAMES, loc, pathprog.LOW, pathprog.HIGH):
            if not lo <= v <= hi and bad_range is None:
                bad_range = f"location {n}: {name} {v / 100.0:g} is outside {lo / 100.0:g} to {hi / 100.0:g}"
        d_start = sum((a - b) ** 2 for a, b in zip(loc[:3], start_h[:3]))
        d_step = sum((a - b) ** 2 for a, b in zip(loc[:3], prev[:3]))
        if d_start > reach2 and far is None:
            far = f"location {n} is {math.sqrt(d_start) / 100.0:.1f} mm from the start (the program refuses more than {pathprog.REACH_MM} mm)"
        if d_step > step2 and long_step is None:
            long_step = (f"the step into location {n} is {math.sqrt(d_step) / 100.0:.1f} mm "
                         f"(the program refuses more than {pathprog.STEP_MM} mm)")
        prev = loc
    return reasons + [r for r in (bad_range, far, long_step) if r]


def shifted_plan(plan, shift):
    """The plan with its dense polyline moved by `shift` (a vector, mm); everything else is shared."""
    return dataclasses.replace(plan, dense_pos=plan.dense_pos + np.array(shift, float))


class Distance:
    """Distance from a point to the nearest point of a polyline (all segments)."""

    def __init__(self, pos):
        self.a = np.array(pos, float)[:-1]
        self.d = np.array(pos, float)[1:] - self.a
        self.sq = np.einsum("ij,ij->i", self.d, self.d)

    def __call__(self, p):
        t = np.einsum("ij,ij->i", p - self.a, self.d) / np.where(self.sq > 0, self.sq, 1.0)
        t = np.where(self.sq > 0, np.clip(t, 0.0, 1.0), 0.0)
        return float(np.linalg.norm(p - (self.a + t[:, None] * self.d), axis=1).min())


def location_line(h):
    return " ".join(str(int(v)) for v in h)


# ---------------------------------------------------------------------------------- the report

def p_samples(lines):
    return [(int(g.group(1)), [int(n) for n in g.group(2).split()]) for g in lines.of("P")]


def wrap_hundredths(d):
    return (d + 18000) % 36000 - 18000


def write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ms_since_first_P", "controller_ms", "s_mm", "off_mm", "vert_mm", "horiz_mm", "speed_mm_s", "tilt_deg",
                    "orient_err_deg", "x_mm", "y_mm", "z_mm"])
        for r in rows:
            w.writerow([r["ms"], r["t_ms"], f"{r['s']:.3f}", f"{r['off']:.3f}", f"{r['vert']:.3f}", f"{r['horiz']:.3f}",
                        "" if r["speed"] is None else f"{r['speed']:.2f}", f"{r['tilt']:.3f}", f"{r['orient_err']:.3f}",
                        f"{r['p'][0]:.3f}", f"{r['p'][1]:.3f}", f"{r['p'][2]:.3f}"])


def report(lines, plan, approach, csv_path=None):
    """Report lines. `plan` is the plan in the model's frame (shifted), or the original when there was no P line."""
    out = ["", "SUMMARY"]
    ms = segtest.m_rows(lines)
    shown = [m for m in ms if not (m[1] == "robotisfinished" and m[4] == 0)]
    out.append("library calls (controller ms since the program started):")
    out.append("    index  call              at ms   returned   blocked ms   result")
    for i, name, a, b, r in shown:
        out.append(f"    {i:5d}  {name:15s} {a:8d} {b:10d} {b - a:12d} {r:8d}")
    out.append(f"({len(ms) - len(shown)} robotisfinished rows with result 0 left out)")
    lv = [int(g.group(1)) / 100.0 for g in lines.of("L")]
    if lv:
        out.append(f"linspd_get returned {lv[0]:.2f} mm/s")
    ws = [[int(x) for x in g.groups()] for g in lines.of("W")]
    for n, w in enumerate(ws, 1):
        out.append(f"W {n}: " + " ".join(f"{x / 100.0:.2f}" for x in w) + "   (x y z mm, yaw pitch roll degrees)")
    want = pathplan.pose_to_hundredths(plan.poses[-1])
    if len(ws) >= 2:
        diff = [wrap_hundredths(a - b) if k >= 3 else a - b for k, (a, b) in enumerate(zip(ws[-1], want))]
        out.append("last planned location:        " + " ".join(f"{x / 100.0:.2f}" for x in want))
        out.append("last W minus last planned:    " + " ".join(f"{x / 100.0:+.2f}" for x in diff)
                   + f"   (position error {math.sqrt(sum(x * x for x in diff[:3])) / 100.0:.2f} mm)")
    else:
        out.append(f"W lines: {len(ws)}; too few to compare with the last planned location")
    cp = [(a, b) for _, name, a, b, _ in ms if name == "cpath"]
    if cp:
        out.append(f"cpath call blocked {cp[0][1] - cp[0][0]} ms")
    if approach:
        mv = [(i, a) for i, name, a, _, _ in ms if name == "moves"]
        fin = [b for i, name, _, b, _ in ms if name == "finish" and mv and i > mv[0][0]]
        if mv and fin:
            out.append(f"approach move took {fin[0] - mv[0][1]} ms (from the moves call to the return of finish)")
        else:
            out.append("approach move: not seen to end")
    samples = p_samples(lines)
    if len(samples) < 2:
        out.append("positions: fewer than two P lines, no analysis")
        return out
    analysis = pathplan.analyse(samples, plan)
    if csv_path:
        write_csv(csv_path, analysis.rows)
        out.append(f"per-sample table written to {csv_path}")
    pen = plan.pen_down if isinstance(plan, pathplan.PenPath) else None
    out += pathplan.format_report(analysis, "pathtest", corner_summary=pen is not None, pen_down=pen).split("\n")
    return out


# ---------------------------------------------------------------------------------- the run

class Run(segtest.Run):
    def __init__(self, link, say, args, plan, locs_h, command):
        super().__init__(link, say, args)
        self.lines = Lines(link, say)
        self.plan, self.locs_h, self.command = plan, locs_h, command
        self.model_plan = None              # the plan moved into the model's frame, from the first P sample
        self.guard = None
        self.first_joints = None
        self.seen = 0                       # P lines already checked
        self.pos = 0                        # lines already looked at by the exchange
        self.at_r = False                   # the program printed R and is waiting for its byte
        self.go_sent = False
        self.failed = None                  # why the exchange stopped before `g`
        self.end = None

    # ---- the exchange up to `g`

    def wait(self, kinds, timeout):
        """(kind, match) of the next line whose kind is in `kinds`, or an E or A line, whichever comes first;
        ("prompt", None) if the shell prompt came back; (None, None) after `timeout` seconds."""
        end = self.now() + timeout
        while True:
            self.lines.pump()
            while self.pos < len(self.lines.lines):
                _, kind, got = self.lines.lines[self.pos]
                self.pos += 1
                if kind in kinds or kind in ("E", "A"):
                    return kind, got
            if self.lines.prompt():
                return "prompt", None
            if self.now() >= end:
                return None, None
            self.link.sleep(POLL_S)

    def fail(self, why, kind):
        """Stop before `g`. The arm has not moved."""
        self.failed = self.stopped = why
        self.say(f"STOPPED BEFORE `g`: {why}. The arm has not moved.")
        if self.at_r:
            self.write(b"\r")              # CR, not a letter: if the program has already gone, the shell only sees an empty line
            self.say("sent one byte that is not `g`: the program prints Q and exits without moving")
            if self.wait_prompt(QUIT_WAIT_S):
                return
        elif kind in ("E", "A", "prompt"):
            if kind == "prompt" or self.wait_prompt(PROMPT_WAIT_S):
                self.prompt_back = True
                return
        else:
            self.halt(why)
            self.stop_recover()
            return
        self.recover()

    def exchange(self):
        """Start the program and send the locations. True once `g` has been sent."""
        a, n_loc = self.args, len(self.locs_h)
        kind, got = self.wait({"I"}, START_WAIT_S)
        if kind != "I":
            self.fail(self.describe(kind, got, "the program's `I` line"), kind)
            return False
        want = [n_loc, a.speed, a.linspd, a.approach, a.limit_ms]
        echoed = [int(x) for x in got.groups()]
        if echoed != want:
            self.fail(f"the program's `I` line has {echoed}, not {want}", kind)
            return False
        kind, got = self.wait({"N"}, START_WAIT_S)
        if kind != "N":
            self.fail(self.describe(kind, got, "`N`"), kind)
            return False
        for n, h in enumerate(self.locs_h, 1):
            self.write(location_line(h).encode() + b"\r")
            kind, got = self.wait({"K"}, LINE_WAIT_S)
            if kind != "K":
                self.fail(self.describe(kind, got, f"`K {n}` after location {n}"), kind)
                return False
            if int(got.group(1)) != n:
                self.fail(f"after location {n} the program answered K {got.group(1)}", kind)
                return False
        kind, got = self.wait({"R"}, R_WAIT_S)
        if kind != "R":
            self.fail(self.describe(kind, got, "`R` after the last `K`"), kind)
            return False
        self.at_r = True
        self.lines.pump()
        late = [(k, g) for _, k, g in self.lines.lines[self.pos:] if k in ("E", "A")]
        if late:
            self.fail(f"the program printed {late[0][1].group(0)} after `R`", "E")
            return False
        self.write(b"g")
        self.go_sent = True
        self.at_r = False
        return True

    @staticmethod
    def describe(kind, got, wanted):
        if kind is None:
            return f"timeout waiting for {wanted}"
        if kind == "prompt":
            return f"the shell prompt came back while waiting for {wanted}"
        if kind in ("E", "A"):
            return f"{got.group(0)} while waiting for {wanted}"
        return f"{kind} line while waiting for {wanted}"

    # ---- the guards

    def travel(self):
        a = self.args
        samples = p_samples(self.lines)
        for t, counts in samples[self.seen:]:
            self.seen += 1
            joints = calfile.counts_to_degrees(counts)
            p = np.array(model.forward(joints)[0], float)
            if self.model_plan is None:
                shift = p - self.plan.dense_pos[0]
                self.model_plan = shifted_plan(self.plan, shift)
                self.guard = Distance(self.model_plan.dense_pos)
                self.first_joints = joints
                self.say(f"tool point starts at {p[0]:.1f} {p[1]:.1f} {p[2]:.1f} mm; the plan is moved by "
                         f"{shift[0]:+.2f} {shift[1]:+.2f} {shift[2]:+.2f} mm into the model's frame; limits: "
                         f"{a.max_off:g} mm off the path, {a.max_joint:g} degrees on any joint")
            dist = self.guard(p)
            if dist > a.max_off:
                self.halt(f"OFF THE PATH: the tool point is {dist:.1f} mm from the planned path (limit {a.max_off:g})")
                return True
            for n, (j, j0) in enumerate(zip(joints, self.first_joints), 1):
                if abs(j - j0) > a.max_joint:
                    self.halt(f"JOINT TRAVEL: joint {n} is {j - j0:+.1f} degrees from its first sample (limit {a.max_joint:g})")
                    return True
        return False

    def stop_recover(self):
        """After Ctrl-Z: collect the lines (the program's `A` line) until the prompt, else homezc.recover."""
        end = self.now() + STOP_WAIT_S
        while self.now() < end:
            self.lines.pump()
            if self.lines.prompt():
                self.prompt_back = True
                self.say("the controller is back at its `$` prompt")
                return
            self.link.sleep(POLL_S)
        self.recover()

    def run(self):
        a = self.args
        self.link.drain(quiet=0.1, limit=1.0)
        self.say(f"THE TOOL IS ABOUT TO MOVE: a {a.shape} of {self.plan.length:.0f} mm in {len(self.locs_h)} locations, "
                 f"at most {a.reach:.0f} mm from where it is now, at about {a.tip:.1f} mm/s. Keep a hand on the E-stop.")
        self.say(f"starting: {self.command}")
        self.write(self.command.encode() + b"\r")
        self.started = True
        if not self.exchange():
            return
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
            if self.lines.of("done") or self.lines.of("E") or self.lines.of("A"):
                if self.wait_prompt(PROMPT_WAIT_S):
                    return
                self.say(f"NO `$` PROMPT within {PROMPT_WAIT_S:.0f} s of the program's last line")
                self.halt("no prompt after the program's end")
                break
            if self.now() >= end:
                self.halt(f"TIME LIMIT: {a.time_limit:g} s since `g` was sent")
                break
            self.link.sleep(POLL_S)
        self.stop_recover()

    def ok(self):
        return (bool(self.lines.of("done")) and not self.lines.of("E") and not self.lines.of("A") and not self.stopped
                and bool(self.prompt_back))


# ---------------------------------------------------------------------------------- the command line

def _axis(text):
    text = text.strip()
    if text not in DIRECTIONS:
        raise argparse.ArgumentTypeError(f"{text!r} is not one of +x -x +y -y")
    return text


def parse_args(argv, repo):
    # a value such as -50,0,0;0,50,0 or --z-wave -1,10 starts with a dash; argparse would take it for an option
    argv = [(" " + t) if (re.match(r"-[\d.]", t) and re.search(r"[,;]", t)) or t in ("-x", "-y") else t
            for t in (sys.argv[1:] if argv is None else argv)]
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--spacing", type=float, default=5.0, metavar="MM", help="distance between locations (default %(default)s)")
    common.add_argument("--speed", type=int, default=2, help="percent 1..10 (default %(default)s)")
    common.add_argument("--linspd", type=int, default=0, metavar="MM_S", help="linear speed to set, 10..1016 (default: leave alone)")
    common.add_argument("--approach", type=int, default=1, choices=(0, 1), help="1: move to location 1 first (default %(default)s)")
    common.add_argument("--tilt", choices=("fixed", "follow"), default="fixed")
    common.add_argument("--turn-over", type=float, default=0.0, metavar="MM", help="poly with --tilt follow: distance over which a sharp corner turns the tool")
    common.add_argument("--corner-radius", type=float, default=0.0, metavar="MM", help="poly: round the corners with this radius")
    common.add_argument("--z-wave", default=None, metavar="AMP,WAVELEN", help="add a sine in Z (mm)")
    common.add_argument("--max-off", type=float, default=8.0, help="mm from the planned path (default %(default)s)")
    common.add_argument("--max-joint", type=float, default=60.0, help="degrees from the first sample (default %(default)s)")
    common.add_argument("--time-limit", type=float, default=None, help="seconds since `g` (default limit_ms / 1000 + 5)")
    common.add_argument("--csv", default=None, help="per-sample table (default: next to the session log)")
    common.add_argument("--dry", action="store_true", help="read the position, plan and check, start nothing")
    common.add_argument("--remote", default="/tmp/pathtest")
    common.add_argument("--local", default=os.path.join(repo, "controller", "programs", "pathtest"))
    common.add_argument("--port", default=os.environ.get("A465_PORT", "/dev/ttyUSB0"))
    ap = argparse.ArgumentParser(prog="a465-pathtest", description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="shape", required=True)
    p = sub.add_parser("line", parents=[common], help="a straight line by DX DY DZ mm")
    for name in ("dx", "dy", "dz"):
        p.add_argument(name, type=float)
    p = sub.add_parser("poly", parents=[common], help='legs "dx,dy,dz;dx,dy,dz;..." in mm')
    p.add_argument("legs")
    p = sub.add_parser("arc", parents=[common], help="centre offset CX CY (mm, XY plane) and SWEEP_DEG")
    p.add_argument("cx", type=float)
    p.add_argument("cy", type=float)
    p.add_argument("sweep", type=float)
    p = sub.add_parser("text", parents=[common], help="write text with the marker (needs --pen-z)")
    p.add_argument("text")
    p.add_argument("--pen-z", type=float, default=None, metavar="Z", help="world z (mm) of the tool point when the pen touches")
    p.add_argument("--height", type=float, default=25.0, metavar="MM", help="cap height (default %(default)s)")
    p.add_argument("--lift", type=float, default=6.0, metavar="MM", help="travel height above pen-z (default %(default)s)")
    p.add_argument("--along", type=_axis, default="+y", help="world direction of the writing (default %(default)s)")
    p.add_argument("--up", type=_axis, default="-x", help="world direction of the letters' up (default %(default)s)")
    p.add_argument("--rotate", type=float, default=0.0, metavar="DEG", help=ROTATE_HELP)
    p.add_argument("--at", default=None, metavar="DX,DY", help="baseline origin as an offset from the tool point (default: centred)")
    p.add_argument("--max-step", type=float, default=30.0, metavar="MM", help="longest distance between locations (default %(default)s)")
    p.add_argument("--preview", default=None, metavar="PATH.png", help="write a picture of the path seen from above")
    a = ap.parse_args(argv)
    if a.shape != "text" and getattr(a, "rotate", 0.0):
        ap.error("--rotate applies to text only")
    if a.shape == "text":
        if not -ROTATE_MAX_DEG <= a.rotate <= ROTATE_MAX_DEG:
            ap.error(f"--rotate must be from -{ROTATE_MAX_DEG:g} to {ROTATE_MAX_DEG:g} degrees")
        if a.pen_z is None:
            ap.error("text needs --pen-z (the world z of the tool point when the pen touches)")
        for flag, name, default in TEXT_NOT_USED:
            if getattr(a, name) != default:
                ap.error(f"{flag} does not apply to text")
        problem = direction_problem(a.along, a.up)
        if problem:
            ap.error(problem)
        if not a.height > 0 or not a.lift > 0:
            ap.error("--height and --lift must be above 0")
        if not 0 < a.max_step <= pathprog.STEP_MM:
            ap.error(f"--max-step must be above 0 and at most {pathprog.STEP_MM}")
        if a.at is not None:
            try:
                dx, dy = (float(v) for v in a.at.split(","))
            except ValueError:
                ap.error("--at must be DX,DY (two numbers in mm)")
            a.at = (dx, dy)
        try:
            strokes, _ = strokefont.layout(a.text, a.height)
        except ValueError as err:
            ap.error(f"text: {err}")
        if not strokes or not any(len(s) > 1 for s in strokes):
            ap.error("text: nothing to write")
    if a.shape == "line" and not any((a.dx, a.dy, a.dz)):
        ap.error("the line's vector must not be zero")
    if a.shape == "poly":
        try:
            a.legs = parse_legs(a.legs)
        except ValueError as err:
            ap.error(f"legs: {err}")
        if any(not any(leg) for leg in a.legs):
            ap.error("a leg must not be zero")
    if a.shape == "arc":
        if a.cx == 0 and a.cy == 0:
            ap.error("the arc's centre must not be the start")
        if a.sweep == 0 or abs(a.sweep) > 360:
            ap.error("SWEEP_DEG must not be 0 and at most 360 in size")
    if a.shape not in ("poly", "text") and (a.corner_radius or a.turn_over):
        ap.error("--corner-radius and --turn-over are for poly only")
    if a.corner_radius < 0 or a.turn_over < 0:
        ap.error("--corner-radius and --turn-over must not be negative")
    if a.z_wave is not None:
        try:
            amp, wave = (float(v) for v in a.z_wave.split(","))
        except ValueError:
            ap.error("--z-wave must be AMP,WAVELEN (two numbers in mm)")
        if wave <= 0:
            ap.error("--z-wave: the wavelength must be above 0")
        a.z_wave = (amp, wave)
    if not a.spacing > 0:
        ap.error("--spacing must be above 0")
    if not 1 <= a.speed <= MAX_SPEED:
        ap.error(f"--speed must be 1 to {MAX_SPEED}")
    if a.linspd != 0 and not LINSPD_RANGE[0] <= a.linspd <= LINSPD_RANGE[1]:
        ap.error(f"--linspd must be {LINSPD_RANGE[0]} to {LINSPD_RANGE[1]}")
    if not 0 < a.max_off <= 50 or not 0 < a.max_joint <= 90:
        ap.error("--max-off must be above 0 and at most 50, --max-joint above 0 and at most 90")
    if a.time_limit is not None and not 0 < a.time_limit <= MAX_TIME_LIMIT_S:
        ap.error(f"--time-limit must be above 0 and at most {MAX_TIME_LIMIT_S:g}")
    if re.search(r"\s", a.remote):
        ap.error("--remote must not contain spaces")
    if not os.path.isfile(a.local):
        ap.error(f"{a.local} does not exist")
    return a


def newest_log(log_dir, since):
    logs = [p for p in glob.glob(os.path.join(log_dir, "*-pathtest.log")) if os.path.getmtime(p) >= since - 2]
    return max(logs, key=os.path.getmtime) if logs else None


def describe_plan(say, plan, start_world):
    say(f"plan: {len(plan.poses)} locations, length {plan.length:.1f} mm, {len(plan.corners)} corners")
    say("start (the controller's WORLD row): " + " ".join(f"{v:.3f}" for v in start_world))
    say("first location: " + " ".join(f"{v / 100.0:.2f}" for v in pathplan.pose_to_hundredths(plan.poses[0])))
    say("last location:  " + " ".join(f"{v / 100.0:.2f}" for v in pathplan.pose_to_hundredths(plan.poses[-1])))
    if plan.corners and not isinstance(plan, pathplan.PenPath):
        say("corners at s = " + ", ".join(f"{c:.1f}" for c in plan.corners) + " mm")


def describe_text(say, args, plan, tip):
    """The text's size, where the pen goes, and the counts."""
    pts = np.vstack(args.world_strokes)
    say(f"text {args.text!r}: {args.text_width:.1f} mm wide and {args.height:g} mm high on the table "
        f"(along {args.along}, letters up {args.up})"
        + (f", rotated {args.rotate:g} deg counter-clockwise about the baseline origin" if args.rotate else ""))
    say(f"baseline origin (left end of the baseline) at world x {args.origin[0]:.2f} y {args.origin[1]:.2f} mm")
    say(f"the pen covers world x {pts[:, 0].min():.2f} to {pts[:, 0].max():.2f} mm and y {pts[:, 1].min():.2f} to "
        f"{pts[:, 1].max():.2f} mm; pen down at z {args.pen_z:g}, travel at z {args.pen_z + args.lift:g}")
    say(f"{len(args.world_strokes)} strokes, {len(plan.pen_down) - 1} pen lifts between pen-down runs ({len(plan.pen_down)} "
        f"runs); pen-down length {plan.pen_down_length:.1f} mm, travel length {plan.travel_length:.1f} mm; "
        f"{len(plan.poses)} locations")
    say(f"expected time at the tip speed of {tip:.1f} mm/s: {plan.length / tip:.0f} s")


def write_preview(path, args, plan, start):
    """A picture of the plan seen from above in world coordinates: +x to the right, +y up, 10 mm grid, pen-down
    runs dark and solid, travel light and thin, the start marked, the axes labelled."""
    from PIL import Image, ImageDraw, ImageFont
    pos = plan.dense_pos
    x0, x1 = float(pos[:, 0].min()) - 10.0, float(pos[:, 0].max()) + 10.0
    y0, y1 = float(pos[:, 1].min()) - 10.0, float(pos[:, 1].max()) + 10.0
    scale = min(1600.0 / (x1 - x0), 900.0 / (y1 - y0), 12.0)
    top, bottom = 40, 70
    w, h = max(int((x1 - x0) * scale) + 1, 760), int((y1 - y0) * scale) + 1 + top + bottom      # wide enough for the title and legend
    img = Image.new("RGB", (w, h), "white")
    d = ImageDraw.Draw(img)
    try:
        font = ImageFont.load_default(size=14)
    except TypeError:
        font = ImageFont.load_default()

    def px(p):
        return ((p[0] - x0) * scale, top + (y1 - p[1]) * scale)

    g = math.ceil(x0 / 10.0) * 10.0
    while g <= x1:
        major = round(g) % 50 == 0
        d.line([px((g, y0)), px((g, y1))], fill=(200, 200, 200) if major else (230, 230, 230))
        if major:
            d.text((px((g, y0))[0] + 2, top + (y1 - y0) * scale + 2), f"x {g:g}", fill=(90, 90, 90), font=font)
        g += 10.0
    g = math.ceil(y0 / 10.0) * 10.0
    while g <= y1:
        major = round(g) % 50 == 0
        d.line([px((x0, g)), px((x1, g))], fill=(200, 200, 200) if major else (230, 230, 230))
        if major:
            d.text((2, px((x0, g))[1] - 16), f"y {g:g}", fill=(90, 90, 90), font=font)
        g += 10.0
    s = plan.dense_s
    mid = (s[:-1] + s[1:]) / 2.0
    isdown = np.array([any(a <= m <= b for a, b in plan.pen_down) for m in mid])
    for i in range(len(pos) - 1):
        if not isdown[i]:
            d.line([px(pos[i]), px(pos[i + 1])], fill=(150, 170, 220), width=1)
    r = max(1.0, 1.2 * scale / 2.0)
    for i in range(len(pos) - 1):
        if isdown[i]:
            a, b = px(pos[i]), px(pos[i + 1])
            d.line([a, b], fill=(20, 20, 40), width=max(2, int(round(2 * r))))
            d.ellipse([b[0] - r, b[1] - r, b[0] + r, b[1] + r], fill=(20, 20, 40))
    sx, sy = px(start.pos)
    d.ellipse([sx - 7, sy - 7, sx + 7, sy + 7], outline=(210, 40, 40), width=3)
    d.line([sx - 11, sy, sx + 11, sy], fill=(210, 40, 40), width=2)
    d.line([sx, sy - 11, sx, sy + 11], fill=(210, 40, 40), width=2)
    d.text((sx + 10, sy + 8), "start", fill=(210, 40, 40), font=font)
    d.text((6, 4), f"text {args.text!r}, {args.text_width:.1f} x {args.height:g} mm (along {args.along}, up {args.up}"
                   f"{f', rotated {args.rotate:g} deg' if args.rotate else ''}); "
                   f"seen from above, +x to the right, +y up, 10 mm grid", fill=(0, 0, 0), font=font)
    by = h - bottom + 22
    d.line([(20, by), (80, by)], fill=(0, 0, 0), width=2)
    d.polygon([(80, by), (70, by - 5), (70, by + 5)], fill=(0, 0, 0))
    d.text((86, by - 8), "+x world", fill=(0, 0, 0), font=font)
    d.line([(180, by + 16), (180, by - 30)], fill=(0, 0, 0), width=2)
    d.polygon([(180, by - 30), (175, by - 20), (185, by - 20)], fill=(0, 0, 0))
    d.text((190, by - 30), "+y world", fill=(0, 0, 0), font=font)
    d.text((300, by - 8), "dark: pen down   light: pen up   red: tool start", fill=(0, 0, 0), font=font)
    img.save(path)


def describe_preflight(say, pre, n):
    say(f"preflight: smallest joint limit margin {pre.min_margin_deg:.1f} deg (joint {pre.margin_joint + 1}, location {pre.margin_location + 1} of {n})")
    say(f"           largest joint step {pre.max_step_deg:.2f} deg (joint {pre.step_joint + 1}, into location {pre.step_location + 1})")
    frac = pre.speed_fraction[pre.speed_joint]
    say(f"           fastest joint: joint {pre.speed_joint + 1} at {100 * frac:.1f} percent of its maximum "
        f"({pre.peak_speed_deg_s[pre.speed_joint]:.1f} deg/s, location {pre.speed_location + 1})")
    say(f"           singularity measure {pre.min_singular_value:.4f} at location {pre.singular_location + 1} "
        f"(smallest singular value of the Jacobian, linear rows divided by {pre.scale_mm:g} mm)")


def main(argv=None, repo=None, open_port=None, clock=None, sleep=None, upload=None, log_dir=None):
    """Returns the exit code. `open_port(args)` and `upload(link, args, say)` are replaced in tests."""
    import time
    repo = repo or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    args = parse_args(argv, repo)                       # every limit is checked before the port is touched
    started = time.time()
    with home.session("pathtest", args, repo, open_port, clock, sleep, log_dir) as (link, say):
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
        joints, counts, world = read_position(link)
        if joints is None:
            say("could not read the joints and the WORLD row. Nothing was started.")
            return 2
        say("before: joints " + " ".join(f"{j:.3f}" for j in joints))
        say("before: world  " + " ".join(f"{v:.3f}" for v in world))
        start = pathplan.world_to_pose(world)
        try:
            plan = build_plan(args, start)
        except ValueError as err:
            say(f"REFUSED: the path cannot be planned: {err}")
            return 2
        describe_plan(say, plan, world)
        args.tip = tip_speed(args.speed, args.linspd)
        if args.shape == "text":
            describe_text(say, args, plan, args.tip)
            if args.preview:
                write_preview(args.preview, args, plan, start)
                say(f"preview written to {args.preview}")
            if world[2] < args.pen_z + args.lift - TRAVEL_MARGIN_MM:
                say(f"REFUSED: the tool point is at z {world[2]:.2f} mm, lower than pen-z + lift - {TRAVEL_MARGIN_MM:g} = "
                    f"{args.pen_z + args.lift - TRAVEL_MARGIN_MM:.2f} mm; it must start at or above travel height. "
                    "Nothing was started.")
                return 2
        say(f"tip speed {args.tip:.2f} mm/s ({args.linspd or DEFAULT_LINSPD} mm/s x {args.speed} percent)")
        pre = pathplan.preflight(calfile.counts_to_degrees(counts), plan, args.tip)
        describe_preflight(say, pre, len(plan.poses))
        locs_h = [pathplan.pose_to_hundredths(p) for p in plan.poses]
        start_h = tuple(pathplan.round_half_away(v * 100.0) for v in world)
        refusals = list(pre.reasons) + program_limits(start_h, locs_h)
        args.limit_ms = limit_ms(plan.length, args.speed, args.linspd)
        if args.limit_ms > LIMIT_MS_RANGE[1]:
            refusals.append(f"the path would take about {plan.length / args.tip:.0f} s; the program's polling limit allows "
                            f"{LIMIT_MS_RANGE[1] / 1000:.0f} s (limit_ms {args.limit_ms})")
        args.limit_ms = max(args.limit_ms, LIMIT_MS_RANGE[0])
        if refusals:
            for r in refusals:
                say(f"REFUSED: {r}")
            say("Nothing was started.")
            return 2
        args.reach = max(float(np.linalg.norm(np.array(h[:3]) - np.array(start_h[:3]))) / 100.0 for h in locs_h)
        if args.time_limit is None:
            args.time_limit = args.limit_ms / 1000.0 + 5
        if args.dry:
            say(f"dry run: the program would be started as {args.remote} {len(locs_h)} {args.speed} {args.linspd} "
                f"{args.approach} {args.limit_ms}. Nothing was started.")
            return 0
        command = f"{args.remote} {len(locs_h)} {args.speed} {args.linspd} {args.approach} {args.limit_ms}"
        run = Run(link, say, args, plan, locs_h, command)
        try:
            run.run()
        except KeyboardInterrupt:
            run.halt("interrupted by the operator")
            run.recover()
        except Exception as err:        # noqa: BLE001 -- the arm must be stopped whatever happened
            run.halt(f"UNEXPECTED ERROR {type(err).__name__}: {err}")
            run.recover()
        after = read_position(link) if run.prompt_back else (None, None, None)
        if after[0] is not None:
            say("after:  joints " + " ".join(f"{j:.3f}" for j in after[0]))
            say("moved by `w2`: " + " ".join(f"{b - a:+.3f}" for a, b in zip(joints, after[0])) + " degrees")
        csv_path = args.csv
        if csv_path is None:
            log = newest_log(log_dir or os.path.join(repo, "sessions"), started)
            csv_path = os.path.splitext(log)[0] + ".csv" if log else None
        for line in report(run.lines, run.model_plan or plan, args.approach, csv_path):
            say(line)
        errs, aborts = run.lines.of("E"), run.lines.of("A")
        say("E lines: " + (", ".join(g.group(0) for g in errs) if errs else "none"))
        say("A lines: " + (", ".join(g.group(0) for g in aborts) if aborts else "none"))
        say(f"`done` seen: {'yes' if run.lines.of('done') else 'NO'}; prompt back: {'yes' if run.prompt_back else 'NO'}; "
            f"g sent: {'yes' if run.go_sent else 'NO'}; "
            f"Ctrl-Z sent: {'YES (' + run.stopped + ')' if run.ctrlz else 'no'}; Ctrl-E sent: {'YES' if run.ctrle else 'no'}")
        return 0 if run.ok() else 1
