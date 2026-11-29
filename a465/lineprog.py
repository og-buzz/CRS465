"""linetest: a bench program that runs ON the controller and makes ONE straight move (or one continuous
path) in Cartesian space, timed, so the PC can measure the tool point's speed and how straight it runs.

    python3 -m a465.lineprog            build controller/programs/linetest (+ .r3s source, .lst listing)

On the controller (after `scripts/a465-putfile controller/programs/linetest /tmp/linetest`):

    /tmp/linetest <kind> <dx> <dy> <dz> <count> <speed> <linspd> <limit_ms>

    kind    s  one straight move: moves() to here() shifted by (dx, dy, dz) mm; count must be 1
            c  one continuous path: cpath() through `count` Cartesian locations, location k (1..count)
               being the start here() shifted by k/count of (dx, dy, dz); count 2..64
    dx dy dz  integer millimetres, |each| <= 200, length 1..200 mm (checked on the squares)
    speed   percent 1..10, speed_set before the move; the noted value is put back at the end
    linspd  0 = leave alone, else 10..1016: linspd_get (noted), linspd_set(linspd) before the move, the
            noted value put back at the normal end and on the E path
    limit_ms  1000..60000: how long the polling for the end of the move may last (segprog's POLL_LIMIT_MS)

Sequence: ctl_get; speed_get (noted); speed_set(speed); [linspd: linspd_get (noted, `L` line),
linspd_set]; here() -> the start (`W` line); the targets; online(ON); P line; the move (moves, or cpath);
polling with robotisfinished until it says finished or limit_ms have passed; finish() (waits for the end
of the motion); P line; here() (`W` line); online(OFF); the noted speed (and linear speed) back; ctl_rel;
`done`; exit 0. Nothing is read from the console and there is no dead-man: the PC stops it with Ctrl-Z.

Output lines (times are ms since the program started, from syslib's mtime clock):
    I <kind> <dx> <dy> <dz> <count> <speed> <linspd> <limit_ms>     the arguments as read
    M <index> <name> <ms at call> <ms at return> <result>           every library call but pos_get for P
    P <ms> c1 c2 c3 c4 c5 c6     at most every P_MS (50); ms is the middle of the pos_get call; counts are
                                 pos_get type 1 (POSITION_ACTUAL) as `w2` shows them
    W x y z yaw pitch roll       here() as a cloc, hundredths of mm / degree, rounded half away from zero
                                 (as jogd-c's `w`); once before the move, once after finish()
    L <hundredths>               linspd_get's value x 100 as an integer, rounded (1016.00 mm/s -> 101600);
                                 only when linspd is not 0, right after linspd_get returned
    E <result> <text>            a library call returned < 0: halt, online(OFF) if it was on, the speed and
                                 the linear speed back, ctl_rel, exit 1
    done
Limits are checked before any library call; a violation prints the usage message and exits 1.

Where each library call comes from (robotlib numbers: controller/robotlib-functions.txt; routine
addresses from `python3 -m a465.r3dis sessions/controller-files/lib/robotlib.r`, whose first words are a
jump table indexed by the number)
- ctl_get 0x02, ctl_rel 0x04, pos_get 0x0e, halt 0x21, cpath 0x39, finish 0x3a, robotisfinished 0x3e,
  online 0x3f, speed_get 0x43, speed_set 0x44: as a465/segprog.py (it ran on the arm), see its docstring.
- moves 0x2d (0x0714) and here 0x62: as a465/jogprog.py jogd-c (ran on the arm 2026-11-28): the target is a
  class 1 location passed by value (9 words), here() takes a pointer to a location whose class was set to 1
  with loc_class_set. moves() refuses a precision location.
- linspd_get 0x26: jump table entry 0x0026 -> 0x0698: a function with one argument that it uses as a
  pointer (`A3@[0] = L9`), the result of the common routine 0x0623 (request 0, four words) stored there;
  ash's `linspd` command (bin/ash 0x1d88) calls it with the address of a local word and prints that word
  as a float (push L6 tag 2, 'Current Linear Speed is {}').
- linspd_set 0x27: entry 0x0027 -> 0x06a5: its argument too is a POINTER to the value (`L10 = A3@[0]`), it
  returns -22 unless that float is > 0 (fgt against 0.0), and it sends [value, -1.0, -1.0, -1.0] through
  0x0623 (request 1); the three -1.0 are the routine's initialiser words (0x06a6..0x06a8), the same
  "leave this one alone" pattern as its neighbours. ash (0x1da0-0x1da2) calls it with the address of a
  local float word. So both take the address of a float word; this program does the same.
- loc_cdata_get / loc_cdata_set / loc_re_check / loc_class_set: builtins, used as jogd-c uses them.
- Whether cpath() accepts Cartesian locations is NOT shown by any file here (segtest's kind c passed
  precision locations); the first run of kind c on the arm answers it: an E line says no.
"""
import argparse
import re
import struct
from pathlib import Path

from a465 import r3asm, r3dis

REPO = Path(__file__).resolve().parent.parent
OUT = REPO / "controller" / "programs"
BUILD_TIME = 0x6B0AB1E0          # 2026-11-28 12:00 UTC; the firmware is not known to check it

KINDS = {"s": 1, "c": 2}
ROUTINES = {"ctl_get": 0x02, "ctl_rel": 0x04, "pos_get": 0x0E, "halt": 0x21, "linspd_get": 0x26, "linspd_set": 0x27,
            "moves": 0x2D, "cpath": 0x39, "finish": 0x3A, "robotisfinished": 0x3E, "online": 0x3F,
            "speed_get": 0x43, "speed_set": 0x44, "here": 0x62}
ONLINE_OFF, ONLINE_ON = 0, 1

MAX_COUNT = 64
MAX_MM = 200
MAX_SPEED = 10
LINSPD_MIN, LINSPD_MAX = 10, 1016
LIMIT_MS_MIN, LIMIT_MS_MAX = 1000, 60000
P_MS = 50
CHECK_MS = 200
POLL_WAIT_MS = 10


def _float_word(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


class _Code:
    """Source lines with a counter for the labels of generated call sites (as segprog's)."""

    def __init__(self):
        self.lines, self.n = [], 0

    def __call__(self, text):
        self.lines += text.strip("\n").split("\n")

    def lib(self, name, pushes=(), count=None, check=True):
        """One library call: pre(), the pushes (last argument first), the call, the M line, and (check)
        fail(r) if r < 0. Leaves r in L5."""
        self.n += 1
        words = count if count is not None else sum(
            (9 if p.startswith("push9") else 1) + (1 if " tag " in p else 0) for p in pushes if p.startswith("push"))
        self("    pushi 0\n    call pre")
        for p in pushes:
            self("    " + p)
        self(f"    pushi {words}\n    libcall robotlib:{ROUTINES[name]:#04x}      ; {name}\n    pop L5")
        self(f"    push L5\n    pushleag n_{name}\n    pushi 2\n    call mline\n    pop L5")
        if check:
            self(f"    ltc L4, L5, 0\n    ifnot L4, ok{self.n}\n    push L5\n    pushi 1\n    call fail\nok{self.n}:")


def source(build_time=BUILD_TIME):
    """The linetest program as r3asm source."""
    k = _Code()
    names = "\n".join(f'n_{n}:{" " * (16 - len(n))}string "{n}"' for n in ROUTINES)
    k(f"""; linetest: one straight move or one continuous path, timed. Built by a465/lineprog.py; see its docstring.
.build {build_time:#010x}
.entry main
.lib syslib {r3asm.SYSLIB.slot} {r3asm.SYSLIB.build_time:#010x} {r3asm.SYSLIB.signature:#010x} {r3asm.SYSLIB.word1}
.lib robotlib {r3asm.ROBOTLIB.slot} {r3asm.ROBOTLIB.build_time:#010x} {r3asm.ROBOTLIB.signature:#010x} {r3asm.ROBOTLIB.word1}
.equ P_MS {P_MS}
.equ CHECK_MS {CHECK_MS}
.equ POLL_WAIT_MS {POLL_WAIT_MS}

.data
s_bad:      string "{{}}: invalid command line arguments.\\n"
s_usage:    string "Usage: {{}} s|c dx dy dz count speed linspd limit_ms\\n"
s_s:        string "s"
s_c:        string "c"
f_m:        string "M {{}} {{}} {{}} {{}} {{}}\\n"
f_p:        string "P {{}} {{}} {{}} {{}} {{}} {{}} {{}}\\n"
f_e:        string "E {{}} {{}}\\n"
f_i:        string "I {{}} {{}} {{}} {{}} {{}} {{}} {{}} {{}}\\n"
f_w:        string "W {{}} {{}} {{}} {{}} {{}} {{}}\\n"
f_l:        string "L {{}}\\n"
s_done:     string "done\\n"
{names}
kind:       word 0              ; 1 s, 2 c
dx:         word 0
dy:         word 0
dz:         word 0
count:      word 0
speed:      word 0
linspd:     word 0
limit:      word 0
fdv:        zeros 3             ; dx, dy, dz as floats
saved:      word 0              ; speed_get()
savedlin:   word 0              ; linspd_get(): a float word
linf:       word 0              ; linspd as a float word, for linspd_set
tmpint:     word 0
t0:         word 0, 0           ; mtime() at the start
tm:         word 0, 0
tcall:      word 0
tlastp:     word -100000
tlastc:     word -100000
tpoll:      word 0
mindex:     word 0
havectl:    word 0
haveonline: word 0
havespeed:  word 0
havelin:    word 0
sloc:       zeros 9             ; the start: here()
sf:         zeros 8             ; its eight floats
tf:         zeros 8             ; the floats of the target being made
wloc:       zeros 9             ; here() for W lines
wf:         zeros 8
locs:       zeros {9 * MAX_COUNT}            ; the targets, 9 words each
trig:       zeros 32            ; cpath's trigger table: 16 rows of {{index, setting}}, all 0
ploc:       zeros 9             ; pos_get(1) for P lines
pint1:      word 0
pint2:      word 0
pint3:      word 0
pint4:      word 0
pint5:      word 0
pint6:      word 0
            zeros 2

.code
main:
    enter 24
    pushleag t0
    pushi 1
    builtinx mtime
    pushi 0                         ; ---- linetest kind dx dy dz count speed linspd limit_ms
    builtin argc
    pop L6
    eqc L5, L6, 9
    if L5, a_kind
    pushi 0
    call usage
a_kind:
    pushi 1
    pushi 1
    builtin argv
    pop L7
    ldi L8, 0""")
    for letter, code in KINDS.items():
        k(f"""    leag L5, s_{letter}
    streq L4, L7, L5
    ifnot L4, a_not_{letter}
    ldi L8, {code}
a_not_{letter}:""")
    k("""    if L8, a_kind_ok
    pushi 0
    call usage
a_kind_ok:
    putg L8, kind""")
    for n, var in ((2, "dx"), (3, "dy"), (4, "dz"), (5, "count"), (6, "speed"), (7, "linspd"), (8, "limit")):
        k(f"""    pushi {n}
    pushi 1
    call iarg
    pop L6
    putg L6, {var}""")
    k(f"""    getg L6, dx                     ; ---- limits, before anything is called
    ltc L4, L6, -{MAX_MM}
    if L4, a_bad
    gtc L4, L6, {MAX_MM}
    if L4, a_bad
    getg L6, dy
    ltc L4, L6, -{MAX_MM}
    if L4, a_bad
    gtc L4, L6, {MAX_MM}
    if L4, a_bad
    getg L6, dz
    ltc L4, L6, -{MAX_MM}
    if L4, a_bad
    gtc L4, L6, {MAX_MM}
    if L4, a_bad
    getg L6, dx                     ; the length: 0 < dx^2 + dy^2 + dz^2 <= {MAX_MM}^2
    mul L5, L6, L6
    getg L6, dy
    mul L6, L6, L6
    add L5, L5, L6
    getg L6, dz
    mul L6, L6, L6
    add L5, L5, L6
    ifnot L5, a_bad
    gtc L4, L5, {MAX_MM * MAX_MM}
    if L4, a_bad
    getg L6, count
    getg L5, kind
    eqc L4, L5, 1
    ifnot L4, a_count_c
    eqc L4, L6, 1                   ; s: exactly one move
    ifnot L4, a_bad
    goto a_count_ok
a_count_c:
    ltc L4, L6, 2
    if L4, a_bad
    gtc L4, L6, {MAX_COUNT}
    if L4, a_bad
a_count_ok:
    getg L6, speed
    ltc L4, L6, 1
    if L4, a_bad
    gtc L4, L6, {MAX_SPEED}
    if L4, a_bad
    getg L6, linspd
    ifnot L6, a_lin_ok              ; 0: leave alone
    ltc L4, L6, {LINSPD_MIN}
    if L4, a_bad
    gtc L4, L6, {LINSPD_MAX}
    if L4, a_bad
a_lin_ok:
    getg L6, limit
    ltc L4, L6, {LIMIT_MS_MIN}
    if L4, a_bad
    gtc L4, L6, {LIMIT_MS_MAX}
    if L4, a_bad
    goto a_info
a_bad:
    pushi 0
    call usage
a_info:
    getg L6, limit
    push L6 tag 1
    getg L6, linspd
    push L6 tag 1
    getg L6, speed
    push L6 tag 1
    getg L6, count
    push L6 tag 1
    getg L6, dz
    push L6 tag 1
    getg L6, dy
    push L6 tag 1
    getg L6, dx
    push L6 tag 1
    push L7 tag 19
    pushi 8
    pushleag f_i
    pushi 18
    builtinx printf
    ldi L9, 0                       ; the vector as floats
fv_loop:
    leag L7, dx
    ldx L6, L7, L9
    itof L6, L6
    leag L7, fdv
    stx L6, L7, L9
    addc L9, L9, 1
    ltc L5, L9, 3
    if L5, fv_loop""")
    k.lib("ctl_get")                                                   # ---- control, speeds
    k("""    ldi L6, 1
    putg L6, havectl""")
    k.lib("speed_get", ["pushleag saved"])
    k("""    ldi L6, 1
    putg L6, havespeed""")
    k.lib("speed_set", ["getg L6, speed", "push L6"])
    k("""    getg L6, linspd
    ifnot L6, no_lin""")
    k.lib("linspd_get", ["pushleag savedlin"])
    k("""    ldi L6, 1
    putg L6, havelin
    pushi 0
    call lprint
    getg L6, linspd
    itof L6, L6
    putg L6, linf""")
    k.lib("linspd_set", ["pushleag linf"])
    k("""no_lin:
    pushi 0                         ; ---- the start (W line), the targets
    call wpose
    leag L7, sloc
    leag L6, wloc
    ldi L5, 9
    memcopy L7, L6, L5
    pushleag sf
    pushleag sloc
    pushi 2
    builtin loc_cdata_get
    ldi L8, 1
bl_loop:
    getg L6, count
    gt L5, L8, L6
    if L5, bl_done
    leag L7, tf
    leag L6, sf
    ldi L5, 8
    memcopy L7, L6, L5
    itof L9, L8                     ; k
    getg L6, count
    itof L10, L6
    ldi L3, 0
bl_ax:                              ; x, y, z: start + d x k / count
    leag L4, fdv
    ldx L6, L4, L3
    fmul L6, L6, L9
    fdiv L6, L6, L10
    leag L4, sf
    ldx L5, L4, L3
    fadd L6, L6, L5
    leag L4, tf
    stx L6, L4, L3
    addc L3, L3, 1
    ltc L5, L3, 3
    if L5, bl_ax
    leag L7, locs                   ; &locs[k - 1]
    subc L5, L8, 1
    mulc L5, L5, 9
    add L7, L7, L5
    leag L6, sloc
    ldi L5, 9
    memcopy L7, L6, L5              ; the start, header and all ...
    pushleag tf
    push L7
    pushi 2
    builtin loc_cdata_set           ; ... with x, y, z changed (words 4..8 as here() gave them) ...
    push L7
    pushi 1
    builtin loc_re_check            ; ... and its check byte made good
    addc L8, L8, 1
    goto bl_loop
bl_done:""")
    k.lib("online", [f"pushi {ONLINE_ON}"])
    k("""    ldi L6, 1
    putg L6, haveonline
    pushi 1
    pushi 1
    call psample
    pop L5
    ltc L4, L5, 0
    ifnot L4, mv_begin
    push L5
    pushi 1
    call fail
mv_begin:
    getg L6, kind
    eqc L5, L6, 2
    if L5, mv_path
    getg9 L20, locs                 ; s: moves(locs[0]), by value""")
    k.lib("moves", ["push9 L20"], count=9)
    k("""    goto mv_after
mv_path:                            ; c: one continuous path""")
    k.lib("cpath", ["pushleag trig", "getg L6, count", "subc L6, L6, 1", "push L6", "pushi 0", "pushleag locs"])
    k("""mv_after:
    pushi 0
    pushi 1
    call psample
    pop L5
    ltc L4, L5, 0
    ifnot L4, poll_begin
    push L5
    pushi 1
    call fail
poll_begin:                         ; ---- until robotisfinished says done, or limit_ms
    pushi 0
    call now
    pop L6
    putg L6, tpoll
poll:
    pushi 0
    pushi 1
    call psample
    pop L5
    ltc L4, L5, 0
    ifnot L4, poll_check
    push L5
    pushi 1
    call fail
poll_check:
    pushi 0
    call now
    pop L6
    getg L5, tlastc
    sub L4, L6, L5
    ldi L5, CHECK_MS
    lt L3, L4, L5
    if L3, poll_time
    putg L6, tlastc""")
    k.lib("robotisfinished")
    k("""    gtc L4, L5, 0
    if L4, poll_done
poll_time:
    pushi 0
    call now
    pop L6
    getg L5, tpoll
    sub L4, L6, L5
    getg L5, limit
    ge L3, L4, L5
    if L3, poll_done
    pushi POLL_WAIT_MS
    pushi 1
    libcall syslib:delay
    chkpop
    goto poll
poll_done:""")
    k.lib("finish")
    k("""    pushi 1
    pushi 1
    call psample
    pop L5
    ltc L4, L5, 0
    ifnot L4, end_seq
    push L5
    pushi 1
    call fail
end_seq:
    pushi 0
    call wpose""")
    k.lib("online", [f"pushi {ONLINE_OFF}"])
    k("""    ldi L6, 0
    putg L6, haveonline""")
    k.lib("speed_set", ["getg L6, saved", "push L6"])
    k("""    getg L6, havelin
    ifnot L6, end_rel
    ldi L6, 0
    putg L6, havelin""")
    k.lib("linspd_set", ["pushleag savedlin"])
    k("end_rel:")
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
    builtin str_to_int              ; as homezc reads its argument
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

pre:                                ; pre(): the time at a call
    enter 6
    pushi 0
    call now
    pop L6
    putg L6, tcall
    ret

mline:                              ; mline(name, r): "M index name call return r"; returns r
    enter 8
    pushi 0
    call now
    pop L7
    getg L6, mindex
    push A4 tag 1
    push L7 tag 1
    getg L5, tcall
    push L5 tag 1
    push A3 tag 19
    push L6 tag 1
    pushi 5
    pushleag f_m
    pushi 12
    builtinx printf
    addc L6, L6, 1
    putg L6, mindex
    get L5, A4
    retv L5
    retv 0

psample:                            ; psample(force): a P line unless one was printed less than P_MS ago
    enter 10
    pushi 0
    call now
    pop L7
    if A3, ps_go
    getg L6, tlastp
    sub L5, L7, L6
    ldi L4, P_MS
    lt L3, L5, L4
    if L3, ps_skip
ps_go:
    putg L7, tlastp
    pushleag ploc
    pushi 1                         ; POSITION_ACTUAL
    pushi 2
    libcall robotlib:0x0e           ; pos_get
    pop L5
    pushi 0
    call now
    pop L6
    ltc L4, L5, 0
    ifnot L4, ps_ok
    putg L7, tcall                  ; an error: its M line, and the caller fails
    push L5
    pushleag n_pos_get
    pushi 2
    call mline
    pop L5
    retv L5
ps_ok:
    add L4, L7, L6
    divc L4, L4, 2                  ; the middle of the call
    pushleag pint1
    pushleag ploc
    pushi 2
    builtin loc_pdata_get
    getg L3, pint6
    push L3 tag 1
    getg L3, pint5
    push L3 tag 1
    getg L3, pint4
    push L3 tag 1
    getg L3, pint3
    push L3 tag 1
    getg L3, pint2
    push L3 tag 1
    getg L3, pint1
    push L3 tag 1
    push L4 tag 1
    pushi 7
    pushleag f_p
    pushi 16
    builtinx printf
ps_skip:
    ldi L5, 0
    retv L5
    retv 0

wpose:                              ; wpose(): here() as a cloc (wloc), and the W line, as jogd-c's `w`
    enter 20
    pushi 1
    pushleag wloc
    pushi 2
    builtin loc_class_set           ; loc_cartesian: here() converts the machine position to world""")
    k.lib("here", ["pushleag wloc"])
    k(f"""    pushleag wf
    pushleag wloc
    pushi 2
    builtin loc_cdata_get
    ldi L8, 100
    itof L8, L8
    ldlit L7, {_float_word(0.5)}
    ldi L9, 5
w_value:
    leag L6, wf
    ldx L5, L6, L9
    fmul L5, L5, L8
    ltc L3, L5, 0                   ; the float's sign bit
    if L3, w_neg
    fadd L5, L5, L7
    goto w_round
w_neg:
    fsub L5, L5, L7
w_round:
    ftoi L5, L5                     ; rounded half away from zero
    push L5 tag 1
    subc L9, L9, 1
    gec L6, L9, 0
    if L6, w_value
    pushi 6
    pushleag f_w
    pushi 14
    builtinx printf
    ret

lprint:                             ; lprint(): the L line: savedlin x 100 as an integer, rounded
    enter 12
    getg L5, savedlin
    ldi L8, 100
    itof L8, L8
    fmul L5, L5, L8
    ldlit L7, {_float_word(0.5)}
    fadd L5, L5, L7
    ftoi L5, L5
    push L5 tag 1
    pushi 1
    pushleag f_l
    pushi 4
    builtinx printf
    ret

fail:                               ; fail(r): E line; halt, online(OFF), the speeds back, ctl_rel; exit 1
    enter 10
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
    getg L6, havectl
    ifnot L6, f_exit
    ldi L6, 0
    putg L6, havectl""")
    k.lib("halt", check=False)
    k("""    getg L6, haveonline
    ifnot L6, f_speed""")
    k.lib("online", [f"pushi {ONLINE_OFF}"], check=False)
    k("""f_speed:
    getg L6, havespeed
    ifnot L6, f_lin""")
    k.lib("speed_set", ["getg L6, saved", "push L6"], check=False)
    k("""f_lin:
    getg L6, havelin
    ifnot L6, f_rel
    ldi L6, 0
    putg L6, havelin""")
    k.lib("linspd_set", ["pushleag savedlin"], check=False)
    k("f_rel:")
    k.lib("ctl_rel", check=False)
    k("""f_exit:
    pushi 1
    pushi 1
    builtinx exit
    ret""")
    return "\n".join(_wide(k.lines)) + "\n"


def _wide(lines):
    """ltc / gtc take a signed byte: compare with a larger constant through ldi (L3 is free there)."""
    out = []
    for ln in lines:
        m = re.match(r"(\s*)(ltc|gtc) (L\d+), (L\d+), (-?\d+)$", ln)
        if m and not -128 <= int(m.group(5)) <= 127:
            out += [f"{m.group(1)}{'ldi' if -32768 <= int(m.group(5)) < 32768 else 'ldlit'} L3, {m.group(5)}", f"{m.group(1)}{m.group(2)[:2]} {m.group(3)}, {m.group(4)}, L3"]
        else:
            out.append(ln)
    return out


def build(build_time=BUILD_TIME):
    return r3asm.assemble(source(build_time), "linetest.r3s")


def listing(image, name="linetest"):
    robot = {n: name for name, n in r3asm.robotlib_names().items()}
    robot.update({v: k for k, v in ROUTINES.items()})
    mod = r3dis.Module(image, name)
    lines = r3dis.listing(mod, {"syslib": dict(r3dis.SYSLIB), "robotlib": robot})
    return "\n".join(lines + ["; data segment"] + r3dis.data_listing(mod)) + "\n"


def write(out_dir=OUT):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    image = build()
    (out_dir / "linetest").write_bytes(image)
    (out_dir / "linetest.r3s").write_text(source())
    (out_dir / "linetest.lst").write_text(listing(image))
    return image


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default=str(OUT))
    args = ap.parse_args(argv)
    image = write(args.out)
    print(f"{args.out}/linetest: {len(image)} bytes")


if __name__ == "__main__":
    main()
