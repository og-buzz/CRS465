"""pathtest: a bench program that runs ON the controller, reads a list of absolute world poses from the
console, and runs ONE continuous path (cpath) through them, timed, so the PC can measure the tool point's
speed and its deviation along corners and arcs. It is linetest's kind c with the locations sent from the PC.

    python3 -m a465.pathprog            build controller/programs/pathtest (+ .r3s source, .lst listing)

On the controller (after `scripts/a465-putfile controller/programs/pathtest /tmp/pathtest`):

    /tmp/pathtest <count> <speed> <linspd> <approach> <limit_ms>

    count     2..MAXPTS locations (MAXPTS, see below)
    speed     percent 1..10, speed_set before the path; the noted value is put back at the end
    linspd    0 = leave alone, else 10..1016: linspd_get (noted, `L` line), linspd_set before the path, the
              noted value put back at the normal end and on every error path (as linetest)
    approach  0: cpath is called from wherever the arm is.
              1: first one moves() to location 1 and finish(), a P line and a W line; then cpath through
              locations 1..count
    limit_ms  1000..120000: how long the polling for the end of a move may last (each of the two moves)

All limits are checked before any library call (and before anything is read); a violation prints the usage
message on stderr and exits 1, as linetest does.

Console protocol after a valid command line (nothing has been asked of the robot yet):
    1. `I <count> <speed> <linspd> <approach> <limit_ms>`, then `N` (the PC sends the locations).
    2. count lines, each six signed decimal integers separated by single spaces and ended by CR:
       `x y z yaw pitch roll` in hundredths of a mm and of a degree (the units and order of the W line and
       of jogd-c's L command). Each accepted line is answered `K <n>` (n = 1..count). A LF at the start of a
       line is ignored (so CR LF line ends work). Each number is an optional '-' and 1..9 digits. Limits:
       |x| and |y| <= 90000, z 0..115000, each angle within +/-18000. A malformed line, a value out of range,
       or READ_LIMIT_MS (20000) from the end of the previous line (or from `N`) without a complete line:
       an `E` line and exit 1. No robot call has been made at that point.
    3. `R`, then one byte: `g` goes on; any other byte, or GO_LIMIT_MS (15000) without one, prints `Q` and
       exits 0 with no motion. A LF byte before it is ignored (the end of a CR LF line end).
    4. ctl_get; speed_get (noted); speed_set(speed); [linspd: linspd_get (noted, `L` line), linspd_set];
       here() as a cloc (the start; `W` line).
    5. Safety check against the start, before any move call (E line, the normal E path, no motion): every
       location's x, y, z must be within REACH_MM (300) mm of the start's x, y, z, and each consecutive pair
       (start to location 1 included) no more than STEP_MM (60) mm apart. The distances are compared on the
       squares in hundredths of a mm (the start is here() rounded to hundredths as the W line shows it); a
       per-axis test first and a running sum that is compared after each addition keep the squares inside
       32 bits.
    6. The locations: the start cloc with words 1..6 replaced by the numbers / 100 (words 7 and 8 as here()
       gave them) and loc_re_check, exactly as jogd-c's go_cart makes one.
    7. online(ON); P line; [approach 1: moves(location 1), poll, finish, P, W]; cpath through the locations
       (linetest kind c's arguments); polling with robotisfinished until it says finished or limit_ms have
       passed; finish() (waits for the end of the motion); P line; here() W line; online(OFF); the noted
       speed (and linear speed) back; ctl_rel; `done`; exit 0.

Output lines (times are ms since the program started, from syslib's mtime clock). I, M, P, W, L, done as
linetest (I has the five arguments of this program), plus:
    N, R, Q                 the protocol words above
    K <n>                   location n was accepted
    E <result> <text>       a library call returned < 0 (text from str_error), or one of these, whose codes and
                            texts are this program's own (no library call returns them):
        E -22 bad location line         a byte that does not fit the line grammar
        E -34 location out of range     a value outside the limits above
        E -62 timeout reading locations READ_LIMIT_MS without a complete line
        E -7 location out of reach      a location more than REACH_MM from the start
        E -8 step too long              two consecutive locations more than STEP_MM apart
      then (when control was taken) halt, online(OFF) if it was on, the speeds back, ctl_rel; exit 1.
    A <code> <text>         a controller abort (see below), as jogd-c prints it; `A abort` when the code is
                            not known; then online(OFF), the speeds back, ctl_rel, exit 1.

Aborts. robotsrv sends SIGABRT (6) to its controlling process on a board error (path error, out of reach,
collision), on arm power off and on Ctrl-Z at the console; the default action ends the program, and the
program would die holding control. Like jogd-c, pathtest installs a handler (signal(6, on_sigabrt, 0), as ash
does at 0x27fb-0x2800) that only sets a flag. A library call that the signal interrupts returns -4, and the
flag is looked at after every library call, in the polling loop and in the console loops, so the one `A` line
comes whatever call the signal hit. fail() then reads robot_error_get (as jogd-c's errget; after -42, the
server's 1000 ms lock-out, it waits ABORT_WAIT_MS (1100) and asks again), prints `A <code> <text>` (jogd-c's
format and its str_error use) or `A abort`, and cleans up as for an E: no halt (the server has stopped the
move), online(OFF), the speeds back, ctl_rel, exit 1. Without control no robot call is made (`A abort`).
linetest has no such handler.

Memory. r3asm stores the data segment as a run-length stream (r3asm.encode_stream), so `zeros N` costs a few
bytes in the file, not N words: linetest's 64 locations (2304 bytes of zeros) and this program's 256 do not
make the file larger (built here: 5804 bytes for MAXPTS 64 and 5808 for 256; the file size depends on MAXPTS
only through the length of one run count). The data segment is limited to 65535 words by the file format. At
run time the table is 36 bytes per location, 9216 bytes for 256, which the controller's 77 K of free RAM holds
easily. The raw numbers of a line are kept in the first six words of their location's slot until the start is
known, then the slot is overwritten with the real location, so no second table is needed. MAXPTS is 256.

Where each library call comes from (robotlib numbers: controller/robotlib-functions.txt)
- ctl_get 0x02, ctl_rel 0x04, pos_get 0x0e, halt 0x21, linspd_get 0x26, linspd_set 0x27, moves 0x2d, cpath 0x39,
  finish 0x3a, robotisfinished 0x3e, online 0x3f, speed_get 0x43, speed_set 0x44, here 0x62: the same numbers
  and calling conventions as a465/lineprog.py linetest (kind c ran on the arm 2026-11-28: moves() and
  cpath() through Cartesian locations, linspd_get / linspd_set, the M / P / W / L / E / done lines), whose
  docstring gives each one's origin. This program makes the calls exactly as lineprog's generator does (same
  push order, argument words and result checks).
- robot_error_get 0x7a: as a465/jogprog.py jogd-c's errget (ran on the arm): one argument, a pointer to a
  word that receives the server's last board error (robotsrv G654).
- The builtins signal, open, reads, str_to_int, loc_cdata_get, loc_cdata_set, loc_re_check, loc_class_set are
  used as jogd-c and linetest use them; the console is opened as jogd-c opens it (/dev/cin, flags 5 =
  O_RDONLY | O_NONBLOCK) and read one byte at a time with reads(), -35 meaning nothing has arrived, then
  syslib delay(10) (jogd's idle wait).
"""
import argparse
import re
import struct
from pathlib import Path

from a465 import r3asm, r3dis

REPO = Path(__file__).resolve().parent.parent
OUT = REPO / "controller" / "programs"
BUILD_TIME = 0x6B0AC4A0          # 2026-11-28 13:30 UTC; the firmware is not known to check it

ROUTINES = {"ctl_get": 0x02, "ctl_rel": 0x04, "pos_get": 0x0E, "halt": 0x21, "linspd_get": 0x26, "linspd_set": 0x27,
            "moves": 0x2D, "cpath": 0x39, "finish": 0x3A, "robotisfinished": 0x3E, "online": 0x3F,
            "speed_get": 0x43, "speed_set": 0x44, "here": 0x62, "robot_error_get": 0x7A}
ONLINE_OFF, ONLINE_ON = 0, 1

MAXPTS = 256
MAX_SPEED = 10
LINSPD_MIN, LINSPD_MAX = 10, 1016
LIMIT_MS_MIN, LIMIT_MS_MAX = 1000, 120000
READ_LIMIT_MS = 20000
GO_LIMIT_MS = 15000
REACH_MM = 300
STEP_MM = 60
ABORT_WAIT_MS = 1100
P_MS = 50
CHECK_MS = 200
POLL_WAIT_MS = 10
IDLE_MS = 10
LOW = (-90000, -90000, 0, -18000, -18000, -18000)       # x y z yaw pitch roll, hundredths
HIGH = (90000, 90000, 115000, 18000, 18000, 18000)


def _float_word(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


class _Code:
    """Source lines with a counter for the labels of generated call sites (as lineprog's)."""

    def __init__(self):
        self.lines, self.n = [], 0

    def __call__(self, text):
        self.lines += text.strip("\n").split("\n")

    def lib(self, name, pushes=(), count=None, check=True):
        """One library call: pre(), the pushes (last argument first), the call, the M line, and (check)
        fail(r) if r < 0 or a SIGABRT has been seen. Leaves r in L5."""
        self.n += 1
        words = count if count is not None else sum(
            (9 if p.startswith("push9") else 1) + (1 if " tag " in p else 0) for p in pushes if p.startswith("push"))
        self("    pushi 0\n    call pre")
        for p in pushes:
            self("    " + p)
        self(f"    pushi {words}\n    libcall robotlib:{ROUTINES[name]:#04x}      ; {name}\n    pop L5")
        self(f"    push L5\n    pushleag n_{name}\n    pushi 2\n    call mline\n    pop L5")
        if check:
            self(f"    ltc L4, L5, 0\n    if L4, bad{self.n}\n    getg L4, aborted\n    ifnot L4, ok{self.n}\n"
                 f"bad{self.n}:\n    push L5\n    pushi 1\n    call fail\nok{self.n}:")


def source(build_time=BUILD_TIME, maxpts=MAXPTS):
    """The pathtest program as r3asm source."""
    k = _Code()
    names = "\n".join(f'n_{n}:{" " * (16 - len(n))}string "{n}"' for n in ROUTINES)
    k(f"""; pathtest: one continuous path through locations read from the console, timed. Built by a465/pathprog.py.
.build {build_time:#010x}
.entry main
.lib syslib {r3asm.SYSLIB.slot} {r3asm.SYSLIB.build_time:#010x} {r3asm.SYSLIB.signature:#010x} {r3asm.SYSLIB.word1}
.lib robotlib {r3asm.ROBOTLIB.slot} {r3asm.ROBOTLIB.build_time:#010x} {r3asm.ROBOTLIB.signature:#010x} {r3asm.ROBOTLIB.word1}
.equ P_MS {P_MS}
.equ CHECK_MS {CHECK_MS}
.equ POLL_WAIT_MS {POLL_WAIT_MS}
.equ IDLE_MS {IDLE_MS}
.equ READ_LIMIT_MS {READ_LIMIT_MS}
.equ GO_LIMIT_MS {GO_LIMIT_MS}
.equ ABORT_WAIT_MS {ABORT_WAIT_MS}
.equ REACH_HU {REACH_MM * 100}
.equ STEP_HU {STEP_MM * 100}
.equ SIGABRT 6
.equ NO_DATA -35

.data
s_bad:      string "{{}}: invalid command line arguments.\\n"
s_usage:    string "Usage: {{}} count speed linspd approach limit_ms\\n"
s_cin:      string "/dev/cin"
f_m:        string "M {{}} {{}} {{}} {{}} {{}}\\n"
f_p:        string "P {{}} {{}} {{}} {{}} {{}} {{}} {{}}\\n"
f_e:        string "E {{}} {{}}\\n"
f_i:        string "I {{}} {{}} {{}} {{}} {{}}\\n"
f_w:        string "W {{}} {{}} {{}} {{}} {{}} {{}}\\n"
f_l:        string "L {{}}\\n"
f_k:        string "K {{}}\\n"
f_a:        string "A {{}} {{}}\\n"
s_abort:    string "A abort\\n"
s_n:        string "N\\n"
s_r:        string "R\\n"
s_q:        string "Q\\n"
s_done:     string "done\\n"
e_bad:      string "bad location line"
e_range:    string "location out of range"
e_time:     string "timeout reading locations"
e_reach:    string "location out of reach"
e_step:     string "step too long"
{names}
lo:         word {", ".join(str(v) for v in LOW)}
hi:         word {", ".join(str(v) for v in HIGH)}
count:      word 0
speed:      word 0
linspd:     word 0
approach:   word 0
limit:      word 0
fd:         word 0
inbuf:      string 4 ""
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
aborted:    word 0              ; set by the SIGABRT handler
errw:       zeros 2             ; robot_error_get's word
lk:         word 0              ; locations accepted so far
lsub:       word 0              ; line parser: 0 start of a number, 1 after '-', 2 in the digits
lfield:     word 0              ; the number being read (0..5) ...
lneg:       word 0
ldig:       word 0
lval:       word 0
lfresh:     word 0              ; no byte of this line yet (a LF is then ignored)
lnums:      zeros 6             ; the numbers of the line
wint:       zeros 6             ; the last W line's numbers (here() in hundredths)
dr:         zeros 3             ; location - start
ds:         zeros 3             ; location - the one before
sloc:       zeros 9             ; the start: here()
sf:         zeros 8             ; its eight floats
tf:         zeros 8             ; the floats of the location being made
wloc:       zeros 9             ; here() for W lines
wf:         zeros 8
trig:       zeros 32            ; cpath's trigger table: 16 rows of {{index, setting}}, all 0
ploc:       zeros 9             ; pos_get(1) for P lines
pint1:      word 0
pint2:      word 0
pint3:      word 0
pint4:      word 0
pint5:      word 0
pint6:      word 0
            zeros 2
locs:       zeros {9 * maxpts}            ; the locations, 9 words each (raw numbers first)

.code
main:
    enter 32
    pushleag t0
    pushi 1
    builtinx mtime
    pushi 0                         ; ---- pathtest count speed linspd approach limit_ms
    builtin argc
    pop L6
    eqc L5, L6, 6
    if L5, a_argc
    pushi 0
    call usage
a_argc:""")
    for n, var in ((1, "count"), (2, "speed"), (3, "linspd"), (4, "approach"), (5, "limit")):
        k(f"""    pushi {n}
    pushi 1
    call iarg
    pop L6
    putg L6, {var}""")
    k(f"""    getg L6, count                  ; ---- limits, before anything is called
    ltc L4, L6, 2
    if L4, a_bad
    gtc L4, L6, {maxpts}
    if L4, a_bad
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
    getg L6, approach
    ltc L4, L6, 0
    if L4, a_bad
    gtc L4, L6, 1
    if L4, a_bad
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
    getg L6, approach
    push L6 tag 1
    getg L6, linspd
    push L6 tag 1
    getg L6, speed
    push L6 tag 1
    getg L6, count
    push L6 tag 1
    pushi 5
    pushleag f_i
    pushi 12
    builtinx printf
    pushi 0                         ; ---- survive SIGABRT, as jogd-c and ash do
    pushaddr text:on_sigabrt
    pushi SIGABRT
    pushi 3
    builtinx signal
    pushi 0                         ; ---- the console, as jogd-c opens it
    pushi 5
    pushleag s_cin
    pushleag fd
    pushi 4
    builtin open
    pop L5
    ltc L4, L5, 0
    ifnot L4, a_opened
    push L5
    pushi 1
    call fail
a_opened:
    pushi 0
    pushleag s_n
    pushi 2
    builtinx printf
    pushi 0
    call readlocs                   ; ---- the locations, then g
    pushi 0
    pushleag s_r
    pushi 2
    builtinx printf
    pushi 0
    call waitgo
    pop L5
    if L5, a_go
    pushi 0
    pushleag s_q
    pushi 2
    builtinx printf
    pushi 0
    pushi 1
    builtinx exit
a_go:""")
    k.lib("ctl_get")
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
    pushi 0                         ; ---- the start (W line), the safety check, the locations
    call wpose
    leag L7, sloc
    leag L6, wloc
    ldi L5, 9
    memcopy L7, L6, L5
    pushleag sf
    pushleag sloc
    pushi 2
    builtin loc_cdata_get
    pushi 0
    call safety
    ldi L8, 0
bl_loop:
    getg L6, count
    ge L5, L8, L6
    if L5, bl_done
    leag L7, tf
    leag L6, sf
    ldi L5, 8
    memcopy L7, L6, L5              ; words 7 and 8 as here() gave them
    leag L7, locs                   ; &locs[k]
    mulc L5, L8, 9
    add L7, L7, L5
    ldi L9, 100
    itof L9, L9
    ldi L3, 0
bl_conv:                            ; the six numbers / 100 (as jogd-c's go_cart)
    ldx L6, L7, L3
    itof L6, L6
    fdiv L6, L6, L9
    leag L4, tf
    stx L6, L4, L3
    addc L3, L3, 1
    ltc L5, L3, 6
    if L5, bl_conv
    leag L6, sloc
    ldi L5, 9
    memcopy L7, L6, L5              ; the start, header and all ...
    pushleag tf
    push L7
    pushi 2
    builtin loc_cdata_set           ; ... with words 1..6 replaced ...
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
    call pcheck
    getg L6, approach
    ifnot L6, mv_path
    getg9 L20, locs                 ; approach 1: moves(locations[0]), by value""")
    k.lib("moves", ["push9 L20"], count=9)
    k("""    pushi 0
    call waitend""")
    k.lib("finish")
    k("""    pushi 1
    pushi 1
    call pcheck
    pushi 0
    call wpose
mv_path:                            ; the continuous path""")
    k.lib("cpath", ["pushleag trig", "getg L6, count", "subc L6, L6, 1", "push L6", "pushi 0", "pushleag locs"])
    k("""    pushi 0
    pushi 1
    call pcheck
    pushi 0
    call waitend""")
    k.lib("finish")
    k("""    pushi 1
    pushi 1
    call pcheck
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

on_sigabrt:                         ; on_sigabrt(sig): the handler; it only notes the abort (as jogd-c's)
    enter 5
    ldi L4, 1
    putg L4, aborted
    ret

chkab:                              ; chkab(): the abort path if a SIGABRT has been seen
    enter 6
    getg L6, aborted
    ifnot L6, ca_ret
    pushi 0
    pushi 1
    call fail
ca_ret:
    ret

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

pcheck:                             ; pcheck(force): psample, and fail(r) if it returned r < 0 or an abort came
    enter 8
    push A3
    pushi 1
    call psample
    pop L5
    ltc L4, L5, 0
    if L4, pc_bad
    getg L4, aborted
    ifnot L4, pc_ok
pc_bad:
    push L5
    pushi 1
    call fail
pc_ok:
    ret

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
    leag L4, wint
    stx L5, L4, L9                  ; kept for the safety check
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

waitend:                            ; waitend(): poll robotisfinished until it says finished, or limit_ms
    enter 14
    pushi 0
    call now
    pop L6
    putg L6, tpoll
we_poll:
    pushi 0
    call chkab
    pushi 0
    pushi 1
    call pcheck
    pushi 0
    call now
    pop L6
    getg L5, tlastc
    sub L4, L6, L5
    ldi L5, CHECK_MS
    lt L3, L4, L5
    if L3, we_time
    putg L6, tlastc""")
    k.lib("robotisfinished")
    k("""    gtc L4, L5, 0
    if L4, we_done
we_time:
    pushi 0
    call now
    pop L6
    getg L5, tpoll
    sub L4, L6, L5
    getg L5, limit
    ge L3, L4, L5
    if L3, we_done
    pushi POLL_WAIT_MS
    pushi 1
    libcall syslib:delay
    chkpop
    goto we_poll
we_done:
    ret

readlocs:                           ; readlocs(): count lines from the console, each answered K n
    enter 14
    ldi L6, 0
    putg L6, lk
    putg L6, lsub
    putg L6, lfield
    ldi L6, 1
    putg L6, lfresh
    pushi 0
    call now
    pop L9                          ; the time the line began
rl_loop:
    getg L6, lk
    getg L5, count
    ge L4, L6, L5
    if L4, rl_done
    pushi 0
    call chkab
    pushi 0
    call now
    pop L6
    sub L5, L6, L9
    gtc L4, L5, READ_LIMIT_MS
    if L4, rl_time
    pushi 1
    pushleag inbuf
    getg L6, fd
    push L6
    pushi 3
    builtin reads
    pop L5
    gtc L4, L5, 0
    ifnot L4, rl_none
    pushi 0
    pushleag inbuf
    pushi 2
    builtin str_chr_get
    pop L6
    push L6
    pushi 1
    call lbyte
    pop L5
    ifnot L5, rl_loop
    pushi 0
    call now
    pop L9                          ; a line was completed: the next one's clock
    goto rl_loop
rl_none:
    eqc L4, L5, NO_DATA
    if L4, rl_idle
    eqc L4, L5, 0
    if L4, rl_idle
    eqc L4, L5, -4
    if L4, rl_loop                  ; interrupted: chkab says whether it was the abort
    push L5
    pushi 1
    call fail
rl_idle:
    pushi IDLE_MS
    pushi 1
    libcall syslib:delay
    chkpop
    goto rl_loop
rl_time:
    pushleag e_time
    pushi -62
    pushi 2
    call dtext
rl_done:
    ret

waitgo:                             ; waitgo(): one byte: 1 for `g`, 0 for another byte or GO_LIMIT_MS of silence
    enter 12
    pushi 0
    call now
    pop L9
wg_loop:
    pushi 0
    call chkab
    pushi 1
    pushleag inbuf
    getg L6, fd
    push L6
    pushi 3
    builtin reads
    pop L5
    gtc L4, L5, 0
    ifnot L4, wg_none
    pushi 0
    pushleag inbuf
    pushi 2
    builtin str_chr_get
    pop L6
    eqc L4, L6, 10
    if L4, wg_loop                  ; the LF of a CR LF line end
    eqc L4, L6, 'g'
    retv L4
wg_none:
    eqc L4, L5, NO_DATA
    if L4, wg_idle
    eqc L4, L5, 0
    if L4, wg_idle
    eqc L4, L5, -4
    if L4, wg_loop
    push L5
    pushi 1
    call fail
wg_idle:
    pushi 0
    call now
    pop L6
    sub L5, L6, L9
    gtc L4, L5, GO_LIMIT_MS
    if L4, wg_quit
    pushi IDLE_MS
    pushi 1
    libcall syslib:delay
    chkpop
    goto wg_loop
wg_quit:
    ldi L5, 0
    retv L5
    retv 0

lbyte:                              ; lbyte(c): one byte of a location line; returns 1 when a line has been completed
    enter 12
    getg L6, lsub
    ifnot L6, lb_first
    eqc L5, L6, 1
    if L5, lb_digit1
    goto lb_digits
lb_first:                           ; a number's first character: '-' or a digit
    getg L6, lfresh
    ifnot L6, lb_nf
    eqc L5, A3, 10
    if L5, lb_skip                  ; a LF before the first byte of a line is ignored
lb_nf:
    ldi L6, 0
    putg L6, lfresh
    putg L6, lneg
    eqc L5, A3, '-'
    ifnot L5, lb_digit1
    ldi L5, 1
    putg L5, lneg
    putg L5, lsub
    goto lb_skip
lb_digit1:                          ; its first digit
    gec L5, A3, '0'
    lec L4, A3, '9'
    land L5, L5, L4
    ifnot L5, lb_bad
    subc L4, A3, '0'
    putg L4, lval
    ldi L5, 1
    putg L5, ldig
    ldi L5, 2
    putg L5, lsub
lb_skip:
    ldi L5, 0
    retv L5
lb_digits:                          ; more digits (9 at most), or the space or CR that ends the number
    gec L5, A3, '0'
    lec L4, A3, '9'
    land L5, L5, L4
    ifnot L5, lb_term
    getg L6, ldig
    gtc L5, L6, 8
    if L5, lb_bad
    addc L6, L6, 1
    putg L6, ldig
    getg L6, lval
    mulc L6, L6, 10
    subc L4, A3, '0'
    add L6, L6, L4
    putg L6, lval
    goto lb_skip
lb_term:
    eqc L5, A3, 32
    if L5, lb_space
    eqc L5, A3, 13
    ifnot L5, lb_bad
    getg L6, lfield
    eqc L5, L6, 5
    ifnot L5, lb_bad                ; CR before the sixth number
    pushi 0
    call lstore
    pushi 0
    call lend
    pop L5
    retv L5
lb_space:
    getg L6, lfield
    gtc L5, L6, 4
    if L5, lb_bad                   ; a seventh number
    pushi 0
    call lstore
    getg L6, lfield
    addc L6, L6, 1
    putg L6, lfield
    ldi L5, 0
    putg L5, lsub
    goto lb_skip
lb_bad:
    pushleag e_bad
    pushi -22
    pushi 2
    call dtext
    retv 0

lstore:                             ; lstore(): the number just read into lnums[lfield]
    enter 8
    getg L6, lval
    getg L5, lneg
    ifnot L5, ls_pos
    neg L6, L6
ls_pos:
    getg L5, lfield
    leag L4, lnums
    stx L6, L4, L5
    ret

lend:                               ; lend(): the line is complete: range check, into its slot, K n; returns 1
    enter 14
    ldi L9, 0
le_chk:
    leag L7, lnums
    ldx L6, L7, L9
    leag L7, lo
    ldx L5, L7, L9
    lt L4, L6, L5
    if L4, le_range
    leag L7, hi
    ldx L5, L7, L9
    gt L4, L6, L5
    if L4, le_range
    addc L9, L9, 1
    ltc L4, L9, 6
    if L4, le_chk
    leag L7, locs                   ; &locs[lk]: the raw numbers go to its first six words
    getg L6, lk
    mulc L6, L6, 9
    add L7, L7, L6
    ldi L9, 0
le_copy:
    leag L8, lnums
    ldx L6, L8, L9
    stx L6, L7, L9
    addc L9, L9, 1
    ltc L4, L9, 6
    if L4, le_copy
    getg L6, lk
    addc L6, L6, 1
    putg L6, lk
    push L6 tag 1
    pushi 1
    pushleag f_k
    pushi 4
    builtinx printf
    ldi L6, 0
    putg L6, lsub
    putg L6, lfield
    ldi L6, 1
    putg L6, lfresh
    retv L6
le_range:
    pushleag e_range
    pushi -34
    pushi 2
    call dtext
    retv 0

safety:                             ; safety(): reach and step limits against the start, before any move call
    enter 20
    ldi L9, 0
sf_loop:
    getg L6, count
    ge L5, L9, L6
    if L5, sf_done
    leag L7, locs
    mulc L6, L9, 9
    add L7, L7, L6                  ; this location's slot (raw numbers)
    leag L10, wint                  ; the one before: the start for the first
    ifnot L9, sf_first
    subc L10, L7, 9
sf_first:
    ldi L8, 0
sf_ax:
    ldx L6, L7, L8
    leag L5, wint
    ldx L5, L5, L8
    sub L6, L6, L5
    leag L5, dr
    stx L6, L5, L8
    ldx L6, L7, L8
    ldx L5, L10, L8
    sub L6, L6, L5
    leag L5, ds
    stx L6, L5, L8
    addc L8, L8, 1
    ltc L5, L8, 3
    if L5, sf_ax
    pushi REACH_HU
    pushleag dr
    pushi 2
    call near
    pop L5
    ifnot L5, sf_reach
    pushi STEP_HU
    pushleag ds
    pushi 2
    call near
    pop L5
    ifnot L5, sf_step
    addc L9, L9, 1
    goto sf_loop
sf_reach:
    pushleag e_reach
    pushi -7
    pushi 2
    call dtext
sf_step:
    pushleag e_step
    pushi -8
    pushi 2
    call dtext
sf_done:
    ret

near:                               ; near(v, lim): 1 if v[0]^2 + v[1]^2 + v[2]^2 <= lim^2, else 0 (no overflow)
    enter 16
    addc L10, A3, 0
    neg L8, A4
    mul L11, A4, A4
    ldi L9, 0
    ldi L7, 0
nr_loop:
    ldx L6, L10, L9
    gt L5, L6, A4
    if L5, nr_no
    lt L5, L6, L8
    if L5, nr_no
    mul L6, L6, L6
    add L7, L7, L6
    gt L5, L7, L11
    if L5, nr_no
    addc L9, L9, 1
    ltc L5, L9, 3
    if L5, nr_loop
    ldi L5, 1
    retv L5
nr_no:
    ldi L5, 0
    retv L5

dtext:                              ; dtext(code, text): E line with this program's own code and text, then the E path
    enter 10
    push A4 tag 19
    push A3 tag 1
    pushi 2
    pushleag f_e
    pushi 6
    builtinx printf
    pushi 0
    pushi 1
    call cleanup
    ret

fail:                               ; fail(r): E line (or, after a SIGABRT, A line); the E path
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
f_abort:                            ; as jogd-c's onabort: robot_error_get, and again after the -42 lock-out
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
    builtinx printf                 ; A <the board's error> <its text>, as jogd-c prints it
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

cleanup:                            ; cleanup(): halt (not after an abort), online(OFF), the speeds back, ctl_rel; exit 1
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
    ifnot L6, c_speed""")
    k.lib("online", [f"pushi {ONLINE_OFF}"], check=False)
    k("""c_speed:
    getg L6, havespeed
    ifnot L6, c_lin""")
    k.lib("speed_set", ["getg L6, saved", "push L6"], check=False)
    k("""c_lin:
    getg L6, havelin
    ifnot L6, c_rel
    ldi L6, 0
    putg L6, havelin""")
    k.lib("linspd_set", ["pushleag savedlin"], check=False)
    k("c_rel:")
    k.lib("ctl_rel", check=False)
    k("""c_exit:
    pushi 1
    pushi 1
    builtinx exit
    ret""")
    return "\n".join(_wide(k.lines)) + "\n"


def _wide(lines):
    """ltc / gtc take a signed byte: compare with a larger constant through ldi (L3 is free there)."""
    out = []
    for ln in lines:
        m = re.match(r"(\s*)(ltc|gtc) (L\d+), (L\d+), (-?\w+)$", ln)
        if m and m.group(5).lstrip("-").isdigit() and not -128 <= int(m.group(5)) <= 127:
            out += [f"{m.group(1)}{'ldi' if -32768 <= int(m.group(5)) < 32768 else 'ldlit'} L3, {m.group(5)}",
                    f"{m.group(1)}{m.group(2)[:2]} {m.group(3)}, {m.group(4)}, L3"]
        elif m and not m.group(5).lstrip("-").isdigit():
            out += [f"{m.group(1)}ldlit L3, {m.group(5)}", f"{m.group(1)}{m.group(2)[:2]} {m.group(3)}, {m.group(4)}, L3"]
        else:
            out.append(ln)
    return out


def build(build_time=BUILD_TIME, maxpts=MAXPTS):
    return r3asm.assemble(source(build_time, maxpts), "pathtest.r3s")


def listing(image, name="pathtest"):
    robot = {n: name for name, n in r3asm.robotlib_names().items()}
    robot.update({v: k for k, v in ROUTINES.items()})
    mod = r3dis.Module(image, name)
    lines = r3dis.listing(mod, {"syslib": dict(r3dis.SYSLIB), "robotlib": robot})
    return "\n".join(lines + ["; data segment"] + r3dis.data_listing(mod)) + "\n"


def write(out_dir=OUT):
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    image = build()
    (out_dir / "pathtest").write_bytes(image)
    (out_dir / "pathtest.r3s").write_text(source())
    (out_dir / "pathtest.lst").write_text(listing(image))
    return image


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--out", default=str(OUT))
    args = ap.parse_args(argv)
    image = write(args.out)
    print(f"{args.out}/pathtest: {len(image)} bytes, byte sum {sum(image)}")


if __name__ == "__main__":
    main()
