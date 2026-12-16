"""hscan: a program that runs ON the controller and makes ONE motor() move of one axis, which the firmware itself
ends early if that axis's home switch input changes state (motor()'s third argument, the stop condition).

    python3 -m a465.hscanprog          build controller/programs/hscan (+ .r3s source, .lst listing)

The PC side is scripts/a465-hscan (a465/hscan.py): it puts this program at /tmp/hscan (checked by cksum), types
`speed N` at the `$` prompt and then, for each chunk of its sweep:

    /tmp/hscan <axis> <pulses> <cond>

    axis    1..6
    pulses  encoder counts (motor pulses, as `w2` shows them), relative, not 0, |pulses| <= MAX_PULSES (9000)
    cond    0 (MSTOP_NONE), 32000 (MSTOP_ONHOME) or -32000 (MSTOP_OFFHOME); nothing else is accepted

It does NOT set the speed (the PC does, at the shell, where a PAUSE/CONTINUE request can be waited for with nothing
moving), reads nothing from the console and writes no file. A wrong argument prints the usage and exits 1 before
any library call.

Sequence: the arguments; signal(6, handler, 0) so that a SIGABRT (Ctrl-Z from the PC, a board error, arm power off)
ends the program cleanly instead of killing it with control held; ctl_get; axis_status, pos_get(1 actual),
pos_get(2 commanded); the `before` line; online(ON); motor(axis, pulses, cond); unless motor returned < 0:
robotisfinished every CHECK_MS until it says finished (> 0) or POLL_LIMIT_MS have passed, then finish() (waits for
the end of the motion), the wait segtest and linetest use; online(OFF); axis_status and pos_get again; the `after`
line; if motor returned < 0 an E line and the E path; else ctl_rel, `done`, exit 0.

Output lines:
    before axis <axis> status <hex> pulses <actual> commanded <commanded>
    after status <hex> pulses <actual> commanded <commanded> moved <actual - actual before> r <motor's result> short <0|1> ms <ms>
    E <r> <text>        a library call returned r < 0 (for motor, after the `after` line): halt, online(OFF) if it
                        was on, ctl_rel, exit 1
    A <code> <text>     a SIGABRT, with the board's last error and its text as pathtest and jogd-c print it
    A abort             (`A abort` when the error is not known): online(OFF), ctl_rel, exit 1, no halt
    done
  status   the axis's word from axis_status() in lowercase hex (printf "{x}", as this unit's bin/ash prints its
           "DSP code version {x}"); bit 0 is the home switch state (manual, axis_status)
  pulses / commanded   that axis's word of pos_get type 1 (POSITION_ACTUAL, `w2`'s PULSES) / type 2 (commanded)
  short    1 when the actual counts moved less than |pulses| - SHORT_COUNTS (20) in the direction of the move, read
           right after finish(); the PC decides from its own settled `w2` readings and prints both
  ms       from the motor() call to the end of finish()

Where each piece comes from (robotlib numbers: controller/robotlib-functions.txt; addresses from
`python3 -m a465.r3dis sessions/controller-files/lib/robotlib.r`, whose first words are a jump table by number)
- motor 0x1b -> 0x0537: request 11 [axis, pulses, cond] sent with flag 1 (motion: takes control); the library checks
  nothing. segtest's kind m called it (cond 0) on the arm on 2026-11-25. Constants: MSTOP_NONE 0, MSTOP_ONHOME 32000
  "stops when homing switch goes on", MSTOP_OFFHOME -32000 "stops when homing switch goes off"; "Motion terminates
  when the input transitions to (or is in) this state or after the specified number of pulses" (RAPL-3 reference,
  motor). Which constant ends a move from which bit 0 level: see a465/hscan.py's docstring.
- axis_status 0x4b -> 0x0d61: request 30 with flag 0 (no control needed); it copies eight words of the reply into
  the array it is given (a pointer to 8 words).
- ctl_get 0x02, ctl_rel 0x04, pos_get 0x0e, halt 0x21, finish 0x3a, robotisfinished 0x3e, online 0x3f,
  robot_error_get 0x7a: as a465/segprog.py, a465/lineprog.py and a465/pathprog.py use them (all ran on the arm).
- The SIGABRT handler, robot_error_get after it and the -42 lock-out wait are pathtest's (a465/pathprog.py), which
  copied jogd-c's.
- The factory's own seek (robotlib 0x0ab8) also calls robot_flag_enable(1 = EFLAG_TRAPEZOID, 1) before and (1, 0)
  after, and sets its own speeds (6, then 1, then 10). hscan does neither.

The committed build, controller/programs/hscan: 2204 bytes, byte sum 0x2c6e9 (SIZE and BYTE_SUM below; checked by
tests/test_hscanprog.py, and by the controller's own cksum each time scripts/a465-hscan runs).
"""
import argparse
from pathlib import Path

from a465 import r3asm, r3dis

REPO = Path(__file__).resolve().parent.parent
OUT = REPO / "controller" / "programs"
BUILD_TIME = 0x6B0C0360          # 2026-11-29; the firmware is not known to check it

ROUTINES = {"ctl_get": 0x02, "ctl_rel": 0x04, "pos_get": 0x0E, "motor": 0x1B, "halt": 0x21, "finish": 0x3A,
            "robotisfinished": 0x3E, "online": 0x3F, "axis_status": 0x4B, "robot_error_get": 0x7A}
ONLINE_OFF, ONLINE_ON = 0, 1
POSITION_ACTUAL, POSITION_COMMANDED = 1, 2
MSTOP_NONE, MSTOP_ONHOME, MSTOP_OFFHOME = 0, 32000, -32000
CONDS = (MSTOP_NONE, MSTOP_ONHOME, MSTOP_OFFHOME)
MAX_PULSES = 9000                # 32 degrees on J1..J3, 64 on J4..J6
SHORT_COUNTS = 20
CHECK_MS = 200                   # robotisfinished this often
POLL_LIMIT_MS = 60000            # then finish() alone waits; the PC's time limit is the guard
ABORT_WAIT_MS = 1100             # pathtest's: the server's 1000 ms lock-out after an abort, and a little
SIGABRT = 6

SIZE = 2204                      # bytes of controller/programs/hscan as built by this module
BYTE_SUM = 0x2C6E9               # its byte sum, as the controller's cksum prints it


class _Code:
    """Source lines with a counter for the labels of generated call sites (as pathprog's)."""

    def __init__(self):
        self.lines, self.n = [], 0

    def __call__(self, text):
        self.lines += text.strip("\n").split("\n")

    def lib(self, name, pushes=(), count=None, check=True):
        """One library call: the pushes (last argument first), the call, and (check) fail(r) if r < 0 or a SIGABRT
        has been seen. Leaves r in L5."""
        self.n += 1
        words = count if count is not None else sum(1 + (1 if " tag " in p else 0) for p in pushes if p.startswith("push"))
        for p in pushes:
            self("    " + p)
        self(f"    pushi {words}\n    libcall robotlib:{ROUTINES[name]:#04x}      ; {name}\n    pop L5")
        if check:
            self(f"    ltc L4, L5, 0\n    if L4, bad{self.n}\n    getg L4, aborted\n    ifnot L4, ok{self.n}\n"
                 f"bad{self.n}:\n    push L5\n    pushi 1\n    call fail\nok{self.n}:")


DATA = r"""
.data
s_bad:      string "{}: invalid command line arguments.\n"
s_usage:    string "Usage: {} axis pulses cond   (axis 1..6, pulses not 0, cond 0, 32000 or -32000)\n"
f_before:   string "before axis {} status {x} pulses {} commanded {}\n"
f_after:    string "after status {x} pulses {} commanded {} moved {} r {} short {} ms {}\n"
f_e:        string "E {} {}\n"
f_a:        string "A {} {}\n"
s_abort:    string "A abort\n"
s_done:     string "done\n"
axis:       word 0
pulses:     word 0
cond:       word 0
tmpint:     word 0
t0:         word 0, 0           ; mtime() at the start
tm:         word 0, 0
tmotor:     word 0              ; ms at the motor() call
tpoll:      word 0
rmotor:     word 0              ; motor()'s result
havectl:    word 0
haveonline: word 0
aborted:    word 0              ; set by the SIGABRT handler
errw:       zeros 2             ; robot_error_get's word
st:         zeros 8             ; axis_status()
loc:        zeros 9             ; pos_get()
ints:       zeros 8             ; its eight words
sw:         word 0              ; readax(): the axis's status word, actual and commanded counts
act:        word 0
cmd:        word 0
sw0:        word 0              ; the same before the move
act0:       word 0
cmd0:       word 0
"""


def source(build_time=BUILD_TIME):
    """The hscan program as r3asm source."""
    k = _Code()
    k(f"""; hscan: one motor() move that the firmware ends on a home switch change. Built by a465/hscanprog.py; see its docstring.
.build {build_time:#010x}
.entry main
.lib syslib {r3asm.SYSLIB.slot} {r3asm.SYSLIB.build_time:#010x} {r3asm.SYSLIB.signature:#010x} {r3asm.SYSLIB.word1}
.lib robotlib {r3asm.ROBOTLIB.slot} {r3asm.ROBOTLIB.build_time:#010x} {r3asm.ROBOTLIB.signature:#010x} {r3asm.ROBOTLIB.word1}
.equ MAX_PULSES {MAX_PULSES}
.equ SHORT_COUNTS {SHORT_COUNTS}
.equ CHECK_MS {CHECK_MS}
.equ POLL_LIMIT_MS {POLL_LIMIT_MS}
.equ ABORT_WAIT_MS {ABORT_WAIT_MS}
.equ SIGABRT {SIGABRT}
.equ ONHOME {MSTOP_ONHOME}
.equ OFFHOME {MSTOP_OFFHOME}""")
    k(DATA)
    k("""
.code
main:
    enter 12
    pushleag t0
    pushi 1
    builtinx mtime
    pushi 0                         ; ---- hscan axis pulses cond
    builtin argc
    pop L6
    eqc L5, L6, 4
    if L5, a_args
    pushi 0
    call usage
a_args:""")
    for n, var in ((1, "axis"), (2, "pulses"), (3, "cond")):
        k(f"""    pushi {n}
    pushi 1
    call iarg
    pop L6
    putg L6, {var}""")
    k("""    getg L6, axis                   ; ---- limits, before anything is called
    ltc L5, L6, 1
    gtc L4, L6, 6
    lor L5, L5, L4
    getg L6, pulses
    eqc L4, L6, 0
    lor L5, L5, L4
    ltc L4, L6, 0
    ifnot L4, a_pabs
    neg L6, L6
a_pabs:
    ldi L4, MAX_PULSES
    gt L4, L6, L4
    lor L5, L5, L4
    if L5, a_bad
    getg L6, cond                   ; cond: 0, ONHOME or OFFHOME
    eqc L4, L6, 0
    if L4, a_ok
    ldi L3, ONHOME
    eq L4, L6, L3
    if L4, a_ok
    ldi L3, OFFHOME
    eq L4, L6, L3
    if L4, a_ok
a_bad:
    pushi 0
    call usage
a_ok:
    pushi 0                         ; ---- survive SIGABRT, as pathtest and jogd-c do
    pushaddr text:on_sigabrt
    pushi SIGABRT
    pushi 3
    builtinx signal""")
    k.lib("ctl_get")
    k("""    ldi L6, 1
    putg L6, havectl
    pushi 0
    call readax
    getg L6, sw
    putg L6, sw0
    getg L6, act
    putg L6, act0
    getg L6, cmd
    putg L6, cmd0
    push L6 tag 1                   ; before axis status pulses commanded
    getg L6, act0
    push L6 tag 1
    getg L6, sw0
    push L6 tag 1
    getg L6, axis
    push L6 tag 1
    pushi 4
    pushleag f_before
    pushi 10
    builtinx printf""")
    k.lib("online", [f"pushi {ONLINE_ON}"])
    k("""    ldi L6, 1
    putg L6, haveonline
    pushi 0
    call now
    pop L6
    putg L6, tmotor""")
    k.lib("motor", ["getg L6, cond", "push L6", "getg L6, pulses", "push L6", "getg L6, axis", "push L6"], check=False)
    k("""    putg L5, rmotor
    getg L4, aborted
    ifnot L4, m_ret
    push L5
    pushi 1
    call fail
m_ret:
    ltc L4, L5, 0
    if L4, m_after
    pushi 0                         ; ---- until robotisfinished says done, or the limit
    call now
    pop L6
    putg L6, tpoll
poll:""")
    k.lib("robotisfinished")
    k("""    gtc L4, L5, 0
    if L4, poll_done
    pushi 0
    call now
    pop L6
    getg L5, tpoll
    sub L4, L6, L5
    ldlit L5, POLL_LIMIT_MS
    ge L3, L4, L5
    if L3, poll_done
    pushi CHECK_MS
    pushi 1
    libcall syslib:delay
    chkpop
    getg L4, aborted
    ifnot L4, poll
    pushi -4
    pushi 1
    call fail
poll_done:""")
    k.lib("finish")
    k("m_after:")
    k.lib("online", [f"pushi {ONLINE_OFF}"])
    k("""    ldi L6, 0
    putg L6, haveonline
    pushi 0
    call now
    pop L6
    getg L5, tmotor
    sub L8, L6, L5                  ; L8 ms
    pushi 0
    call readax
    getg L6, act                    ; ---- moved, and short: |moved| < |pulses| - SHORT_COUNTS that way
    getg L5, act0
    sub L7, L6, L5                  ; L7 moved
    get L6, L7
    getg L5, pulses
    ltc L4, L5, 0
    ifnot L4, s_pos
    neg L6, L6
    neg L5, L5
s_pos:
    subc L5, L5, SHORT_COUNTS
    lt L3, L6, L5                   ; L3 short
    push L8 tag 1                   ; after status pulses commanded moved r short ms
    push L3 tag 1
    getg L6, rmotor
    push L6 tag 1
    push L7 tag 1
    getg L6, cmd
    push L6 tag 1
    getg L6, act
    push L6 tag 1
    getg L6, sw
    push L6 tag 1
    pushi 7
    pushleag f_after
    pushi 16
    builtinx printf
    getg L5, rmotor
    ltc L4, L5, 0
    ifnot L4, end_ok
    push L5
    pushi 1
    call fail
end_ok:""")
    k.lib("ctl_rel")
    k("""    ldi L6, 0
    putg L6, havectl
    pushi 0
    pushleag s_done
    pushi 2
    builtinx printf
    pushi 0
    pushi 1
    builtinx exit
    retv 0

readax:                             ; readax(): sw, act, cmd of the axis: axis_status, pos_get(1), pos_get(2)
    enter 10""")
    k.lib("axis_status", ["pushleag st"])
    k("""    getg L6, axis
    subc L6, L6, 1
    leag L7, st
    ldx L8, L7, L6
    putg L8, sw""")
    k.lib("pos_get", ["pushleag loc", f"pushi {POSITION_ACTUAL}"])
    k("""    pushleag ints
    pushleag loc
    pushi 2
    builtin loc_pdata_get
    getg L6, axis
    subc L6, L6, 1
    leag L7, ints
    ldx L8, L7, L6
    putg L8, act""")
    k.lib("pos_get", ["pushleag loc", f"pushi {POSITION_COMMANDED}"])
    k("""    pushleag ints
    pushleag loc
    pushi 2
    builtin loc_pdata_get
    getg L6, axis
    subc L6, L6, 1
    leag L7, ints
    ldx L8, L7, L6
    putg L8, cmd
    ret

usage:                              ; usage(): print it, exit 1
    enter 6
    pushi 0
    pushi 1
    builtin argv
    pop L6
    push L6 tag 19
    pushi 1
    pushleag s_bad
    pushi 2
    pushi 5
    builtinx fprintf
    pushi 0
    pushi 1
    builtin argv
    pop L6
    push L6 tag 19
    pushi 1
    pushleag s_usage
    pushi 2
    pushi 5
    builtinx fprintf
    pushi 1
    pushi 1
    builtinx exit
    ret

iarg:                               ; iarg(n): argv(n) as an int, or usage()
    enter 8
    push A3
    pushi 1
    builtin argv
    pop L6
    push L6
    pushleag tmpint
    pushi 2
    builtin str_to_int
    pop L5
    ltc L4, L5, 0
    ifnot L4, i_ok
    pushi 0
    call usage
i_ok:
    getg L6, tmpint
    retv L6
    retv 0

now:                                ; now(): ms since the start
    enter 6
    pushleag tm
    pushi 1
    builtinx mtime
    getg L6, tm
    getg L5, t0
    sub L4, L6, L5
    retv L4
    retv 0

on_sigabrt:                         ; on_sigabrt(sig): the handler; it only notes the abort (as jogd-c's)
    enter 5
    ldi L4, 1
    putg L4, aborted
    ret

fail:                               ; fail(r): E line (or, after a SIGABRT, A line); then cleanup
    enter 10
    getg L6, aborted
    if L6, f_abort
    neg L5, A3
    push L5
    pushi 1
    libcall syslib:str_error
    pop L6
    push L6 tag 19
    push A3 tag 1
    pushi 2
    pushleag f_e
    pushi 6
    builtinx printf
    pushi 0
    pushi 1
    call cleanup
    ret
f_abort:                            ; as pathtest's: robot_error_get, and again after the -42 lock-out
    getg L6, havectl
    ifnot L6, f_aplain              ; no control yet: no robot call""")
    k.lib("robot_error_get", ["pushleag errw"], check=False)
    k("""    eqc L4, L5, -42
    ifnot L4, f_asaid
    pushi ABORT_WAIT_MS
    pushi 1
    libcall syslib:delay
    chkpop""")
    k.lib("robot_error_get", ["pushleag errw"], check=False)
    k("""f_asaid:
    ltc L4, L5, 0
    if L4, f_aplain
    getg L6, errw
    ifnot L6, f_aplain
    neg L5, L6
    push L5
    pushi 1
    libcall syslib:str_error
    pop L5
    push L5 tag 19
    push L6 tag 1
    pushi 2
    pushleag f_a
    pushi 6
    builtinx printf
    goto f_clean
f_aplain:
    pushi 0
    pushleag s_abort
    pushi 2
    builtinx printf
f_clean:
    pushi 0
    pushi 1
    call cleanup
    ret

cleanup:                            ; cleanup(): halt (not after an abort), online(OFF) if on, ctl_rel; exit 1
    enter 10
    getg L6, havectl
    ifnot L6, c_exit
    ldi L6, 0
    putg L6, havectl
    getg L6, aborted
    if L6, c_nohalt""")
    k.lib("halt", check=False)
    k("""c_nohalt:
    getg L6, haveonline
    ifnot L6, c_rel
    ldi L6, 0
    putg L6, haveonline""")
    k.lib("online", [f"pushi {ONLINE_OFF}"], check=False)
    k("c_rel:")
    k.lib("ctl_rel", check=False)
    k("""c_exit:
    pushi 1
    pushi 1
    builtinx exit
    ret""")
    return "\n".join(k.lines) + "\n"


def build(build_time=BUILD_TIME):
    return r3asm.assemble(source(build_time), "hscan.r3s")


def listing(image, name="hscan"):
    robot = {n: name for name, n in r3asm.robotlib_names().items()}
    robot.update({v: k for k, v in ROUTINES.items()})
    mod = r3dis.Module(image, name)
    lines = r3dis.listing(mod, {"syslib": dict(r3dis.SYSLIB), "robotlib": robot})
    return "\n".join(lines + ["; data segment"] + r3dis.data_listing(mod)) + "\n"


def write(out_dir=OUT):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    image = build()
    (out_dir / "hscan").write_bytes(image)
    (out_dir / "hscan.r3s").write_text(source())
    (out_dir / "hscan.lst").write_text(listing(image))
    return image


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default=str(OUT), help="directory for the build (with .r3s and .lst)")
    args = ap.parse_args(argv)
    image = write(args.out)
    print(f"{args.out}/hscan: {len(image)} bytes, byte sum {sum(image):#x}")


if __name__ == "__main__":
    main()
