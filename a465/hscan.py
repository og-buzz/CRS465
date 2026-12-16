"""Sweep one joint toward a target in chunks and stop where its home (proximity / Hall) sensor changes state, using the
controller firmware's own stop: each chunk is one motor() move with a stop condition, made by our controller program
`hscan` (a465/hscanprog.py, controller/programs/hscan).

    scripts/a465-hscan 2 --to 40 --from 0 --plan     # no port at all: the chunks and commands from that reading
    scripts/a465-hscan 2 --to 40 --plan              # reads the joint and its status word; moves nothing
    scripts/a465-hscan 2 --to 40                     # speed 3%, chunks of at most 20 degrees
    scripts/a465-hscan 2 --to 40 --continue          # record each change and carry on to --to

Stand at the E-stop. Joints 1 to 6. --to is the joint's reading in degrees (as `w2` shows it).

Limits. Every target must lie within --min/--max, which default to the tighter of the controller's limits (read from
its servo board, a465/jogd.py GUARD_LIMITS_DEG) and the data sheet's (a465/model.py LIMITS_DEG), less 5 degrees:
J1 +/-166.887, J2 +/-85, J3 +/-105, J4 +/-175, J5 +/-99.995, J6 +/-175 (J6 has a hard stop near -180 that it has
been run into twice: docs/CONTROLLER.md, homing J6). --min/--max may be narrowed, or widened
up to those limits but never past them. A --to outside the range is refused before the port is opened; a joint
whose present reading is outside it is not moved (exit 2). Every chunk ends between the present reading and --to.

Which stop condition. motor(axis, pulses, cond) takes MSTOP_ONHOME = 32000 "stops when homing switch goes on" and
MSTOP_OFFHOME = -32000 "stops when homing switch goes off", and "motion terminates when the input transitions to
(or is in) this state" (RAPL-3 reference, motor). So a condition naming the state the input is already in ends the
move at once; to stop on a CHANGE the condition must name the other state. Which bit 0 level the firmware calls "on"
the manual does not say (axis_status: bit 0 "home switch state"). The factory's own seek (robotlib 0x0ab8) settles
it: it reads axis_status and only if bit 0 != 0 calls motor(axis, +d, -32000) (OFFHOME), then motor(axis, -d, 32000)
(ONHOME), then at speed 1 motor(axis, +d, -32000) again. Each of the three starts in the state opposite to the one
it names (the first is issued exactly when bit 0 is 1 and skipped when it is 0; under the other reading it would end
at once every time it is issued and the slow approach would be missing). So for the firmware bit 0 = 1 is "on":

    bit 0 reads 1  ->  cond -32000 (MSTOP_OFFHOME): the firmware ends the move when bit 0 goes to 0
    bit 0 reads 0  ->  cond  32000 (MSTOP_ONHOME):  the firmware ends the move when bit 0 goes to 1

On this arm bit 0 reads 1 with the input line pulled up (sensor not conducting) and 0 with it grounded, so the first
chunk normally uses -32000. Before every chunk the status word is read again (`axst`) and the condition chosen from
it. --cond forces one (32000, -32000, or 0 = no stop condition, when a change is only seen between chunks); with
--continue a forced condition is flipped after each change of bit 0. NOT PROVEN on this arm: that the stop condition
watches the same signal, with the same polarity, as bit 0. If not, the move ends at once: the tool reports STOPPED AT
ONCE and sends nothing more (try --cond with the other constant).

Each chunk, at the `$` prompt: `speed N` and `speed` (read back; a PAUSE/CONTINUE request is waited for there, where
nothing can move), then `/tmp/hscan <joint> <pulses> <cond>`, watched with a time limit (twice the expected time at
the speed, plus margins), after which Ctrl-Z; if the controller asks for PAUSE/CONTINUE at that step the program is
killed (Ctrl-E) before it can move, as a465-joint does. Ctrl-C sends Ctrl-Z. Then `w2` and `axst` again (these are
also the next chunk's before-readings). After each chunk: the reading, the counts, bit 0 (from the program's `after`
line and from `axst`), and how far it moved of what was asked. If it stopped short (by more than 0.1 degree, from the
settled `w2` counts) or bit 0 changed:

    SENSOR CHANGED: joint J bit0 a->b at COUNTS counts (DEG degrees)

COUNTS and DEG are where the joint came to rest: the change itself is slightly before that, by the stopping distance.
Then it stops, or with --continue records it and carries on (a short stop with bit 0 unchanged, "bit0 1->1", is
recorded but always ends the sweep: there is no other condition to go on with). At the end a table of every change.

Stops everything (exit 1): the program printed an E or A line or anything unexpected, did not return by itself, the
move ended at once with bit 0 unchanged, the joint moved more than asked (by 0.5 degree) or the wrong way, another
joint moved more than 0.5 degree. A move of another joint by more than 0.05 degree is reported.

Exit code: 0 a change was found and the run ended clean; 3 the joint reached --to cleanly and no change was found;
1 something failed and everything was stopped; 2 nothing was started (refused, no `$` prompt, the program could not
be put on the controller, the joint could not be read, or its reading is outside --min/--max).
Every byte goes to sessions/<time>-hscan.log.
"""
import argparse
import math
import os
import re
from dataclasses import dataclass, field

from . import aci, console, home, homezc, hscanprog, jogd, model

COUNTS_PER_DEGREE = home.COUNTS_PER_DEGREE
CONTROLLER_LIMITS = dict(zip(range(1, 7), jogd.GUARD_LIMITS_DEG))
SHEET_LIMITS = dict(zip(range(1, 7), model.LIMITS_DEG))
MARGIN_DEG = 5.0
DEFAULT_SPEED, MAX_SPEED = 3, 10
DEFAULT_CHUNK_DEG, MAX_CHUNK_DEG = 20.0, 30.0
ARRIVE_DEG = 0.05            # within this of --to: arrived
SHORT_DEG = 0.1              # settled shortfall that counts as stopped short (a465-joint's tolerance)
AT_ONCE_DEG = 0.25           # a short stop that moved less than this, with bit 0 unchanged: the move ended at once
OVERRUN_DEG = 0.5            # moved more than asked by this (or the wrong way by this): stop
OTHER_WARN_DEG, OTHER_STOP_DEG = 0.05, 0.5
PROGRAM_EXTRA_S = 3.0        # the program's own calls before and after the move
MAX_CHUNKS = 200
ONHOME, OFFHOME, NONE = hscanprog.MSTOP_ONHOME, hscanprog.MSTOP_OFFHOME, hscanprog.MSTOP_NONE
COND_NAMES = {ONHOME: "MSTOP_ONHOME", OFFHOME: "MSTOP_OFFHOME", NONE: "MSTOP_NONE"}
DEFAULT_REMOTE = "/tmp/hscan"
DEFAULT_LOCAL = os.path.join("controller", "programs", "hscan")

BEFORE = re.compile(r"before axis (\d) status ([0-9a-fA-F]+) pulses (-?\d+) commanded (-?\d+)")
AFTER = re.compile(r"after status ([0-9a-fA-F]+) pulses (-?\d+) commanded (-?\d+) moved (-?\d+) r (-?\d+) short ([01]) ms (-?\d+)")
ALLOWED = (BEFORE.pattern, AFTER.pattern, r"done")

Stop = home.Stop


# ------------------------------------------------------------------------------------------------ pure parts

def hard_limits(joint):
    """(low, high) degrees: the tighter of the controller's and the data sheet's limits."""
    (clo, chi), (slo, shi) = CONTROLLER_LIMITS[joint], SHEET_LIMITS[joint]
    return max(clo, slo), min(chi, shi)


def default_range(joint):
    lo, hi = hard_limits(joint)
    return lo + MARGIN_DEG, hi - MARGIN_DEG


def choose_cond(bit0, forced=None):
    """The stop condition that ends a move when bit 0 CHANGES from `bit0` (see the module docstring), or `forced`."""
    if forced is not None:
        return forced
    return OFFHOME if bit0 else ONHOME


def cond_text(cond, bit0=None):
    if cond == NONE:
        return f"{cond} ({COND_NAMES[cond]}: no stop condition)"
    goes = 0 if cond == OFFHOME else 1
    note = "" if bit0 is None else ("" if bit0 != goes else f"; NOTE bit 0 already reads {bit0}: it will end at once")
    return f"{cond} ({COND_NAMES[cond]}: the firmware ends the move when bit 0 goes to {goes}{note})"


def counts_of(joint, degrees):
    return round(degrees * COUNTS_PER_DEGREE[joint])


def degrees_of(joint, counts):
    return counts / COUNTS_PER_DEGREE[joint]


def chunk_counts(joint, chunk_deg):
    return max(1, round(chunk_deg * abs(COUNTS_PER_DEGREE[joint])))


def arrive_counts(joint):
    return max(1, round(ARRIVE_DEG * abs(COUNTS_PER_DEGREE[joint])))


def next_pulses(joint, now_counts, target_counts, chunk_deg):
    """The next chunk's pulses (signed counts), or 0 when the joint is within ARRIVE_DEG of the target."""
    left = target_counts - now_counts
    if abs(left) <= arrive_counts(joint):
        return 0
    return int(math.copysign(min(abs(left), chunk_counts(joint, chunk_deg)), left))


def plan_chunks(joint, start_deg, to_deg, chunk_deg):
    """[(from degrees, to degrees, pulses)] if every chunk runs its full length."""
    now, target, out = 0, counts_of(joint, to_deg - start_deg), []      # counts from the start, as sweep() counts
    while len(out) < MAX_CHUNKS:
        p = next_pulses(joint, now, target, chunk_deg)
        if not p:
            break
        out.append((start_deg + degrees_of(joint, now), start_deg + degrees_of(joint, now + p), p))
        now += p
    return out


def time_limit(joint, pulses, speed):
    return home.move_time_limit(degrees_of(joint, pulses), speed) + PROGRAM_EXTRA_S


def command(remote, joint, pulses, cond):
    return f"{remote} {joint} {pulses} {cond}"


def parse_output(text):
    """(before match or None, after match or None, done seen) from the program's output."""
    return BEFORE.search(text), AFTER.search(text), bool(re.search(r"(?m)^\s*done\s*$", text))


# ------------------------------------------------------------------------------------------------ readings

@dataclass
class State:
    joints: list
    counts: list
    words: list

    def reading(self, joint):
        return self.joints[joint - 1]

    def count(self, joint):
        return self.counts[joint - 1]

    def bit0(self, joint):
        return self.words[joint - 1] & 1

    def word(self, joint):
        return self.words[joint - 1]


def read_state(link):
    """Joint angles and counts from one `w2`, and the status words from `axst`. None if either is missing."""
    joints = counts = None
    for _ in range(4):
        link.drain(quiet=0.1, limit=1.0)
        answer = link.shell("w2", lambda g: g.endswith(b"$ ") and b"\n" in g, 10.0).decode("latin-1")
        joints, counts = console.parse_joints(answer), console.parse_pulses(answer)
        if joints is not None and counts is not None:
            break
        link.sleep(1.0)
    if joints is None or counts is None:
        return None
    words = console.read_status(link)
    if words is None:
        return None
    return State(joints, counts, words)


def describe(state, joint):
    return (f"joint {joint} reads {state.reading(joint):.3f} degrees, {state.count(joint)} counts; "
            f"status {state.word(joint):08x}, bit 0 = {state.bit0(joint)}")


# ------------------------------------------------------------------------------------------------ one chunk

@dataclass
class Change:
    number: int
    joint: int
    before: int
    after: int
    counts: int
    degrees: float
    cond: int
    pulses: int
    moved: int
    short: bool


@dataclass
class ChunkResult:
    pulses: int
    cond: int
    command: str
    out: homezc.Outcome = field(default_factory=homezc.Outcome)
    before_line: object = None
    after_line: object = None
    done: bool = False
    interrupted: bool = False


def run_chunk(link, args, pulses, cond, say):
    """`speed N`, `speed`, then the program, watched. Returns a ChunkResult. Raises Stop if the speed is not taken."""
    joint = args.joint
    line = command(args.remote, joint, pulses, cond)
    limit = time_limit(joint, pulses, args.speed)
    ok, reply = homezc.set_speed(link, args.speed, say)
    if not ok:
        raise Stop(f"the controller did not accept `speed {args.speed}`: {reply!r}. The chunk was not started.", 1)
    say(f"JOINT {joint} IS ABOUT TO MOVE {degrees_of(joint, pulses):+.3f} degrees ({pulses:+d} counts), stop condition "
        f"{cond}. Speed {args.speed}%, time limit {limit:.0f} s, then Ctrl-Z.")
    res = ChunkResult(pulses, cond, line)
    try:
        homezc.run_program(link, line, limit, say, out=res.out, on_button="abort")
    except KeyboardInterrupt:
        res.interrupted = True
        say("interrupted by the operator (Ctrl-Z was sent)")
    res.before_line, res.after_line, res.done = parse_output(res.out.text)
    text = res.out.text.strip()
    if text:
        say("the program said:\n" + "\n".join("    " + ln.strip() for ln in text.split("\n") if ln.strip()))
    return res


def chunk_problems(res):
    """Reasons the chunk did not end cleanly (empty if it did)."""
    out = res.out
    problems = []
    if res.interrupted:
        problems.append("interrupted by the operator")
    if out.asked_button and not out.returned:
        problems.append("the controller asked for PAUSE/CONTINUE at the motion step; the program was killed before it "
                        "could move. Run again: the button is waited for at the speed step")
    elif out.halted:
        problems.append(f"halted by this tool ({out.reason})")
    elif out.killed:
        problems.append(f"killed by this tool ({out.reason})")
    elif not out.returned:
        problems.append(out.reason or "the program did not return to the prompt")
    errors = out.error_lines(ALLOWED)
    if errors:
        problems.append("the program printed: " + " | ".join(errors))
    if out.returned and not out.halted and (res.after_line is None or not res.done):
        problems.append("no `after` line and `done` from the program")
    if res.after_line is not None and int(res.after_line.group(5)) < 0:
        problems.append(f"motor() returned {res.after_line.group(5)}")
    return problems


# ------------------------------------------------------------------------------------------------ the sweep

def changes_table(changes, joint):
    if not changes:
        return f"no change of joint {joint}'s bit 0 was found"
    lines = [f"CHANGES FOUND (joint {joint}): where the joint came to rest; the change is just before that, by the stopping distance",
             f"{'n':>3} {'bit 0':>6} {'counts':>9} {'degrees':>10} {'cond':>7} {'moved/asked (counts)':>21} {'stopped short':>14}"]
    for c in changes:
        lines.append(f"{c.number:>3} {f'{c.before}->{c.after}':>6} {c.counts:>9} {c.degrees:>10.3f} {c.cond:>7} "
                     f"{f'{c.moved:+d}/{c.pulses:+d}':>21} {'yes' if c.short else 'no':>14}")
    return "\n".join(lines)


def check_range(args, reading):
    if not args.min <= reading <= args.max:
        raise Stop(f"joint {args.joint} reads {reading:.3f} degrees, outside --min {args.min:g} / --max {args.max:g}. "
                   "Nothing was moved. Bring it inside first (scripts/a465-joint).", 2)


def sweep(link, args, say, state, changes):
    """The chunks, from `state`; each change found is appended to `changes`. Returns the exit code. Raises Stop."""
    joint = args.joint
    check_range(args, state.reading(joint))
    target = state.count(joint) + counts_of(joint, args.to - state.reading(joint))
    forced = args.cond
    say(f"target: {args.to:.3f} degrees = {target} counts ({target - state.count(joint):+d} counts from here); "
        f"range {args.min:g}..{args.max:g}; speed {args.speed}%; chunks of at most {args.chunk:g} degrees "
        f"({chunk_counts(joint, args.chunk)} counts)")
    for number in range(1, MAX_CHUNKS + 1):
        pulses = next_pulses(joint, state.count(joint), target, args.chunk)
        if not pulses:
            say(f"joint {joint} is at {state.reading(joint):.3f} degrees, within {ARRIVE_DEG:g} of --to {args.to:g}: the sweep is over")
            return 0 if changes else 3
        end = state.reading(joint) + degrees_of(joint, pulses)
        if not args.min - 0.01 <= end <= args.max + 0.01:
            raise Stop(f"chunk {number} would end at {end:.3f} degrees, outside --min/--max. Nothing more is sent.", 1)
        bit = state.bit0(joint)
        cond = choose_cond(bit, forced)
        say(f"CHUNK {number}: {describe(state, joint)}; move {pulses:+d} counts to about {end:.3f} degrees; "
            f"cond {cond_text(cond, bit)}")
        res = run_chunk(link, args, pulses, cond, say)
        problems = chunk_problems(res)
        clean = not problems
        try:
            after = read_state(link)
        except KeyboardInterrupt:
            after = None
            problems.append("interrupted by the operator while reading")
        if after is None:
            raise Stop(f"chunk {number}: the joint and status words could not be read afterwards"
                       + (" (" + "; ".join(problems) + ")" if problems else "") + ". Stopping everything.", 1)
        moved = after.count(joint) - state.count(joint)
        prog_bit = int(res.after_line.group(1), 16) & 1 if res.after_line else None
        # a change seen by either reading counts: the program's (right after the stop) or `axst` (settled, a moment later)
        bit_after = after.bit0(joint) if (after.bit0(joint) != bit or prog_bit is None) else prog_bit
        prog_before = int(res.before_line.group(2), 16) & 1 if res.before_line else None
        others = max(abs(a - b) for i, (a, b) in enumerate(zip(after.joints, state.joints)) if i != joint - 1)
        shortfall = abs(pulses) - math.copysign(1, pulses) * moved
        short = shortfall > SHORT_DEG * abs(COUNTS_PER_DEGREE[joint])
        say(f"AFTER CHUNK {number}: {describe(after, joint)}; moved {moved:+d} of {pulses:+d} counts "
            f"({degrees_of(joint, moved):+.3f} of {degrees_of(joint, pulses):+.3f} degrees); bit 0 {bit} -> {bit_after} "
            f"(program's after line: {'not printed' if prog_bit is None else prog_bit}, axst: {after.bit0(joint)}); "
            f"the program says short {res.after_line.group(6) if res.after_line else '?'}, "
            f"{res.after_line.group(7) + ' ms' if res.after_line else 'no time'}; other joints changed by at most {others:.3f}")
        if prog_before is not None and prog_before != bit:
            say(f"NOTE: bit 0 read {bit} before the chunk but {prog_before} in the program's `before` line: it changed while the joint stood")
        if prog_bit is not None and prog_bit != after.bit0(joint):
            say(f"NOTE: bit 0 is {prog_bit} in the program's `after` line but {after.bit0(joint)} by `axst` a moment later")
        if others > OTHER_WARN_DEG:
            say(f"WARNING: another joint moved by {others:.3f} degrees during chunk {number}")
        if others > OTHER_STOP_DEG:
            problems.append(f"another joint moved by {others:.3f} degrees")
        if math.copysign(1, pulses) * moved > abs(pulses) + OVERRUN_DEG * abs(COUNTS_PER_DEGREE[joint]):
            problems.append(f"the joint moved {moved:+d} counts, more than the {pulses:+d} asked")
        if math.copysign(1, pulses) * moved < -OVERRUN_DEG * abs(COUNTS_PER_DEGREE[joint]):
            problems.append(f"the joint moved {moved:+d} counts, the wrong way")
        changed = bit_after != bit
        short = short and clean             # a halted or killed chunk is short for its own reasons
        if short and not changed and abs(moved) < AT_ONCE_DEG * abs(COUNTS_PER_DEGREE[joint]):
            say(f"STOPPED AT ONCE: chunk {number} moved {moved:+d} of {pulses:+d} counts and bit 0 still reads {bit}. The stop "
                f"condition {cond} may name the state bit 0 is already in (the polarity in the docstring is not proven on this "
                f"arm), or the controller refused the move. Nothing more is sent. To try the other one: --cond {-cond if cond else OFFHOME}")
            raise Stop(f"chunk {number} ended at once", 1)
        if changed or short:
            change = Change(len(changes) + 1, joint, bit, bit_after, after.count(joint), after.reading(joint), cond, pulses,
                            moved, short)
            changes.append(change)
            say(f"SENSOR CHANGED: joint {joint} bit0 {bit}->{bit_after} at {after.count(joint)} counts ({after.reading(joint):.3f} degrees)")
            if changed and not short and cond != NONE:
                say(f"WARNING: bit 0 changed but the move was not stopped short: the stop condition {cond} did not end it")
            if short and not changed:
                say("NOTE: stopped short, but bit 0 reads the same as before the chunk: the input changed and changed back, "
                    "or the move was ended for another reason")
        if problems:
            raise Stop(f"chunk {number}: " + "; ".join(problems) + ". Stopping everything.", 1)
        if (changed or short) and not args.go_on:
            say("stopping at the change (--continue would carry on)")
            return 0
        if short and not changed:
            say("not carried on in spite of --continue: bit 0 did not change, so there is no other condition to go on with")
            return 0
        if changed and forced not in (None, NONE):
            forced = -forced
            say(f"--continue: the forced stop condition is flipped to {forced}")
        state = after
    raise Stop(f"more than {MAX_CHUNKS} chunks: stopping", 1)


# ------------------------------------------------------------------------------------------------ the tool

def plan_lines(args, start_deg, bit0=None):
    joint = args.joint
    lo, hi = hard_limits(joint)
    lines = [f"joint {joint}: from {start_deg:.3f} to {args.to:.3f} degrees; allowed {args.min:g}..{args.max:g} "
             f"(limits {lo:g}..{hi:g}, controller and data sheet; default range {MARGIN_DEG:g} degrees inside them)",
             f"speed {args.speed}%; chunks of at most {args.chunk:g} degrees ({chunk_counts(joint, args.chunk)} counts); "
             f"{COUNTS_PER_DEGREE[joint]:+.2f} counts per degree"]
    if not args.min <= start_deg <= args.max:
        lines.append(f"REFUSED: the joint reads {start_deg:.3f}, outside --min/--max: a run would not move it")
        return lines, False
    if args.cond is not None:
        lines.append(f"stop condition forced: {cond_text(args.cond)}" + ("; flipped after each change with --continue" if args.go_on else ""))
    elif bit0 is None:
        lines.append(f"stop condition: from bit 0 before each chunk: 1 -> {cond_text(OFFHOME)}; 0 -> {cond_text(ONHOME)}")
    else:
        lines.append(f"bit 0 reads {bit0} now, so the first chunk's stop condition is {cond_text(choose_cond(bit0), bit0)}; "
                     "later chunks: chosen again from bit 0 before each")
    first = choose_cond(bit0, args.cond) if (bit0 is not None or args.cond is not None) else None
    lines.append(f"{'chunk':>5} {'from (deg)':>11} {'to (deg)':>10} {'pulses':>8} {'time limit (s)':>15}  command")
    for n, (a, b, p) in enumerate(plan_chunks(joint, start_deg, args.to, args.chunk), 1):
        c = first if (n == 1 and first is not None) else ("<cond>" if args.cond is None else args.cond)
        lines.append(f"{n:>5} {a:>11.3f} {b:>10.3f} {p:>+8d} {time_limit(joint, p, args.speed):>15.0f}  {command(args.remote, joint, p, c)}")
    lines.append(f"each chunk: `speed {args.speed}`, `speed`, the command above, then `w2` and `axst`. The chunks stop at "
                 "the first change of bit 0" + (" (with --continue: recorded, and the sweep goes on)" if args.go_on else ""))
    lines.append(f"program: {args.local} ({hscanprog.SIZE} bytes, byte sum {hscanprog.BYTE_SUM:#x}) as {args.remote}, "
                 "checked by cksum before the first chunk and uploaded if different")
    return lines, True


def parse_args(argv, repo):
    ap = argparse.ArgumentParser(prog="a465-hscan", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("joint", type=int, choices=range(1, 7), metavar="JOINT", help="1 to 6")
    ap.add_argument("--to", type=float, required=True, metavar="DEG", help="the reading to sweep toward, degrees")
    ap.add_argument("--speed", type=int, default=DEFAULT_SPEED, choices=range(1, MAX_SPEED + 1), metavar=f"1-{MAX_SPEED}",
                    help="percent (default %(default)s)")
    ap.add_argument("--chunk", type=float, default=DEFAULT_CHUNK_DEG, metavar="DEG",
                    help=f"largest single move, degrees, at most {MAX_CHUNK_DEG:g} (default %(default)s)")
    ap.add_argument("--min", type=float, default=None, metavar="DEG", help="lowest reading allowed (default: limit + 5)")
    ap.add_argument("--max", type=float, default=None, metavar="DEG", help="highest reading allowed (default: limit - 5)")
    ap.add_argument("--cond", type=int, default=None, choices=(ONHOME, OFFHOME, NONE),
                    help="force the stop condition (default: from bit 0 before each chunk)")
    ap.add_argument("--continue", dest="go_on", action="store_true", help="record each change and carry on to --to")
    ap.add_argument("--plan", action="store_true", help="print what would be done; nothing moves")
    ap.add_argument("--from", dest="start", type=float, default=None, metavar="DEG",
                    help="with --plan: plan from this reading without opening the port")
    ap.add_argument("--remote", default=DEFAULT_REMOTE, help="the program on the controller (default %(default)s)")
    ap.add_argument("--local", default=os.path.join(repo, DEFAULT_LOCAL), help="the local copy it must equal (default %(default)s)")
    ap.add_argument("--port", default=os.environ.get("A465_PORT", "/dev/ttyUSB0"))
    args = ap.parse_args(argv)
    lo, hi = hard_limits(args.joint)
    dlo, dhi = default_range(args.joint)
    args.min = dlo if args.min is None else args.min
    args.max = dhi if args.max is None else args.max
    if not lo <= args.min < args.max <= hi:
        ap.error(f"refused: --min {args.min:g} / --max {args.max:g} must lie within joint {args.joint}'s limits {lo:g}..{hi:g} "
                 "(controller and data sheet), with --min below --max")
    if not args.min <= args.to <= args.max:
        ap.error(f"refused: --to {args.to:g} is outside --min {args.min:g} / --max {args.max:g} for joint {args.joint}")
    if not 0 < args.chunk <= MAX_CHUNK_DEG:
        ap.error(f"--chunk must be above 0 and at most {MAX_CHUNK_DEG:g} degrees")
    if args.start is not None and not args.plan:
        ap.error("--from is for --plan only (a run reads the joint itself)")
    if re.search(r"\s", args.remote):
        ap.error("--remote must not contain spaces")
    if not args.plan and not os.path.isfile(args.local):
        ap.error(f"{args.local} does not exist (build it with python3 -m a465.hscanprog)")
    return args


def main(argv=None, repo=None, open_port=None, clock=None, sleep=None, upload=None, log_dir=None):
    """Returns the exit code. `open_port(args)` and `upload(link, args, say)` are replaced in tests."""
    repo = repo or os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    args = parse_args(argv, repo)                       # every limit is checked before the port is touched
    if args.plan and args.start is not None:
        lines, ok = plan_lines(args, args.start)
        print("\n".join(lines))
        print("--plan --from: the port was not opened and nothing was moved.")
        return 0 if ok else 2
    first = (f"a465-hscan: joint {args.joint} toward {args.to:g} degrees, range {args.min:g}..{args.max:g}, speed {args.speed}%, "
             f"chunks of {args.chunk:g} degrees, cond {'from bit 0' if args.cond is None else args.cond}"
             f"{', --continue' if args.go_on else ''}{', --plan' if args.plan else ''}")
    with home.session("hscan", args, repo, open_port, clock, sleep, log_dir, first_line=first) as (link, say):
        changes, started = [], False
        try:
            if not aci.at_system_prompt(link):
                raise Stop("the controller is not at its `$` prompt", 2)
            state = read_state(link)
            if state is None:
                raise Stop("could not read the joints (`w2`) and status words (`axst`). Nothing was started.", 2)
            say(describe(state, args.joint))
            lines, ok = plan_lines(args, state.reading(args.joint), state.bit0(args.joint))
            say("\n".join(lines))
            if args.plan:
                say("--plan: nothing was moved.")
                return 0 if ok else 2
            check_range(args, state.reading(args.joint))
            do_upload = (lambda: upload(link, args, say)) if upload else (lambda: aci.send_file(link, args.local, args.remote, report=say))
            try:
                homezc.ensure_program(link, args.remote, args.local, do_upload, say)
            except (homezc.HomeError, aci.TransferError) as err:
                raise Stop(str(err), 2)
            started = True
            code = sweep(link, args, say, state, changes)
        except Stop as stop:
            say(f"STOPPED: {stop}")
            if started:
                say(changes_table(changes, args.joint))
            return stop.code
        except KeyboardInterrupt:
            say("STOPPED: interrupted by the operator")
            if started:
                say(changes_table(changes, args.joint))
            return 1
        say(changes_table(changes, args.joint))
        return code
