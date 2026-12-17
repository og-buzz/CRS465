# Working with this controller's files

Measured on this unit (C500, serial RC6044, CROS 1.16.471) on 2026-11-23.

## Copying files off, byte for byte

The shell cannot send files anywhere, and proper file transfer needs Robcomm3. But

    cp <file> /dev/console

prints a file's raw bytes on the console line, and `cksum <file>` prints its size and a plain sum
of its bytes. `scripts/a465-getfile` does both and saves a file only when size and sum match:

    scripts/a465-getfile /conf/robot.cal /conf/robot.cfg
    scripts/a465-getfile --out controller/backup-2026-11-23 /app/caco/caco2.v3

- Nothing is altered on the way: about 30 files, from 8 bytes to 43 KB, all matched.
- About 3800 bytes a second. `cksum` on a 30 KB file takes several seconds before it answers.
- It must be run at the `$` prompt with nothing else on the port (stop `scripts/a465-padjog`).
- It is read-only. Putting files on is a separate tool, `scripts/a465-putfile` (below).
- Command lines longer than about 80 characters are cut off by the shell.
- `more <binary>` shows only a binary's readable text; useful for a quick look.

`controller/backup-2026-11-23/` holds verified copies of everything in `/conf`, the application
data in `/app`, the logs' odometer file and a full dated listing. The firmware's own programs
that were copied for study are under `sessions/controller-files/` and are not meant for the repo.

## The calibration file, `/conf/robot.cal`

72 bytes: two 36-byte records, each a four-byte header and eight little-endian 32-bit signed
values, one per axis. `a465/calfile.py` reads it; `scripts/a465-calinfo` prints it.

| Header byte | Value here | Meaning |
|---|---|---|
| 0 | 02 | not known |
| 1 | 09 | machine type (the code this arm's stored locations also carry) |
| 2 | 02 or 04 | record type: 2 = home points, 4 = seek-to-index distances |
| 3 | 3d, 1f | a check byte; how it is computed is not known |

This arm's values:

| Joint | Home point (counts) | Home point (degrees) | Counts per motor turn | Second record (counts) |
|---|---|---|---|---|
| 1 waist | 47145 | +169.72 | 1000 | 700 |
| 2 shoulder | 676 | +2.43 | 1000 | 422 |
| 3 elbow | 16701 | -60.12 | 1000 | 530 |
| 4 wrist rotate | -24395 | +173.90 | 500 | 411 |
| 5 wrist pitch | -3106 | +22.36 | 500 | 500 |
| 6 tool roll | 25133 | -179.16 | 500 | 455 |
| 7, 8 | 0 | | | 0 |

Degrees use the counts per degree the controller itself shows in `w2` (waist and shoulder 277.78,
elbow -277.78, wrist rotate -140.28, wrist pitch -138.89, tool roll -140.28). The home point is the
value the index step writes into the joint's counter at the index pulse (measured on all six joints
on 2026-11-24). The second record is used only by the built-in `home`: after its seek step it moves
the joint by this number minus half a motor turn, and then runs the index step (read from
`robotlib.r`). The half turn it uses comes from the robot server at run time; the 500 counts per
turn on joints 4 to 6 was measured (joint 6), the 1000 on joints 1 to 3 follows from joint 2's
offset of 502 from a 503-count park.

What this says about homing: the built-in `home` cannot be used on this arm, because its seek step
never ends (it moves until status bit 0 changes, and that bit reads 1 on every joint at every
position; both attempts on 2026-11-23 ran into the hard stops). The index step on its own works:
see "Homing that works". The owner's position is that this arm has no home switches and is homed by
its encoder index pulse. The file is intact and was not changed by the homing on 2026-11-24.

The vendor reference describes `homezc(int axis, var int offset)` as "Homes the axis specified, and
returns the offset in pulses" (its example prints 519) and `calzc(int axis, var int offset)` as
"Calibrates at the next zero pulse of the encoder". Measured: the offset `homezc` returns is the
distance the joint travelled to reach the index pulse. `calzc` rewrites this file when it succeeds.
The controller's own help says `/diag/cal` "will overwrite the existing calibration file
(/conf/robot.cal)" and that `/diag/zero` and `/diag/xzero` are "used in preparation for calibrating
the robot".

The file was last written on a Dec 13 (controller clock, year not recorded), in the same minute
as three startup files. See [TIMELINE.md](../notes/TIMELINE.md).

## Times stored inside files

- **Compiled programs** (first four bytes `1f ab ad 10`): bytes 8 to 11 are the build time,
  seconds since 1970, little-endian. This firmware: 1999-06-30 21:18.
- **Variable files `.v3`** (first four bytes `ae 10 1a da`): bytes 8 to 11 are a time from the
  controller's clock, apparently when the file was created; it survives later saves. The name
  of the application follows a little further on.

## The controller's clock

On 2026-11-23 it read Apr 22 2022: 1676 days 11 h 47 min behind, at the right rate. `date` with
arguments sets it (`date yyyy mo dd hh mi ss` per the manual). It has been left alone so far so
that old file dates stay comparable; set it only after noting the error at that moment.

## Other things worth knowing

- Opening an application's variable file in `ash` and leaving re-saves it, which changes its
  date. Copy files with `a465-getfile` first if their dates matter.
- `/diag/zero` changes no file, but it does more than clear the counters: it marks every joint
  homed and calibrated at the pose the arm is in (status bit 11 set, `arm_status` says "Robot is
  calibrated and homed", joint limits enforced). Run it only at the true zero pose. A power cycle
  undoes it. `/diag/cal` overwrites `robot.cal` if it completes (it is the same 732-byte program as `/bin/home`, apart from the routine it calls);
  `/conf/robot.cal.bak` is a copy made on 2026-11-23.
- `odometer` counts seconds of running, kept in `/log/robot.odo` as the same 32-bit number twice.

## Putting files on the controller

`/sbin/fastacid` sits between the serial line and the shell (it opens `/dev/console` and the pipes
`/dev/cin` and `/dev/cout`) and carries the vendor's file-transfer protocol. The protocol is in the
docstring of `a465/aci.py`; `scripts/a465-putfile local /tmp/name` uses it and then checks the copy
with the controller's `cksum`.

- First live transfers, 2026-11-24: a 5-byte text file and two 640-byte programs, each acknowledged
  packet by packet and verified with `cksum`; the programs were also read back byte for byte.
- Typing a file in with `cp /dev/console <file>` does not work: fastacid takes about three quarters
  of the typed bytes, and `cp` writes nothing when it is stopped.
- Not known: how larger files behave; only files up to 640 bytes have been sent.

## Homing that works

Measured on the real arm on 2026-11-24, with the owner at the cell. All six joints were homed with
the index step alone (the `homezc` program, below), one at a time, and each was then returned to
zero. The owner checked the marks and said "looks spot on". Joint 6, whose mark the owner calls
spot on, came in at an offset of 251 against an ideal of 250.

**What the built-in `home` does.** Two steps per joint. The first prints "Seeking axis N": a move
that stops when status bit 0 changes. The library's table of seek distances for this arm is +100000,
+50000, +75000, -50000, +30000 and +2000000 counts (joints 1 to 6). The second step is the index
step. On this arm bit 0 reads 1 on all six joints at every position tried, so the seek step runs
its whole distance into the hard stops. Whether the seek step runs at all is decided by the product
code the robot server reads from the hardware at start-up, not by any file. The owner's position is
that this arm has no home switches; the code and the measurements are described here without arguing
that point.

**The index step alone** is the library call 0x4a (`homezc`), robot server message 29 with mode 1.
It moves the joint in the + counts direction to the NEXT encoder index pulse and sets the joint's
counter to that joint's home point from record 1 of `/conf/robot.cal`. It writes no file. On success
the controller prints `Homing axis N...Ok.`; the offset-printing version of the program then prints
`zero-cross offset: K`, where K is the number of encoder counts the joint travelled to reach the
index pulse. (`a465/crosprog.py` `homezc_offset_program` makes that version from the plain
re-stamped program; it is the 10-word, 22-byte in-place patch first made by hand that day.)

Because it takes the NEXT index pulse, the joint has to be parked half a motor turn (in counts)
before its home point first. Facts per joint:

| Joint | Home point (counts) | Counts per degree (signed) | Counts per motor turn | Parking point = home - half a turn (counts) | Offset measured 2026-11-24 |
|---|---|---|---|---|---|
| 1 | 47145 | +277.78 | 1000 | 46645 | 381 |
| 2 | 676 | +277.78 | 1000 | 176 | 502 |
| 3 | 16701 | -277.78 | 1000 | 16201 | 258 |
| 4 | -24395 | -140.28 | 500 | -24645 | 132 |
| 5 | -3106 | -138.89 | 500 | -3356 | 437 |
| 6 | 25133 | -140.28 | 500 | 24883 | 251 |

Joint 2's 502 is from its second run, when it was already homed and parked 503 counts before its
index; its first run was made before the offset was printed. Degrees = counts / counts per degree,
so joint 6's home point is -179.16 degrees and joint 3's is -60.12. The ideal offset is half a turn (500 or 250); the difference from the ideal is how far the
joint's reading was from the truth before homing (derived from what the offset is, not measured
separately). After the index step the joint coasts 12 to 25 counts past the home point.

Counts per motor turn are 1000 on joints 1 to 3 and 500 on joints 4 to 6 (measured: a second index
step on joint 6 started 18 counts past an index and reported 482).

**After a power cycle (measured 2026-11-24, evening).** The arm was left at zero, the controller was
switched off and on, and `scripts/a465-home --time-limit 30` homed all six joints in one run:

| Joint | Offset after the power cycle | Ideal | Reading was off by |
|---|---|---|---|
| 1 | 511 | 500 | 0.04 degrees |
| 2 | 499 | 500 | 0.00 |
| 3 | 505 | 500 | 0.02 |
| 4 | 253 | 250 | 0.02 |
| 5 | 230 | 250 | 0.14 |
| 6 | 222 | 250 | 0.20 |

What the power cycle showed:

- The counters restart at zero where the arm is when the controller boots, and the arm held its
  position with the power off to within 0.2 degrees. Joint 5 read +3.78 degrees and joint 6 +0.20 by
  the time arm power was on; that movement happened after the controller had started counting and
  was counted correctly (joint 5's offset came back at 230).
- The boot messages report 6 axes, "Robot calibration data read" and "Robot is not homed"; the
  status words read 8407 (bit 11 clear). `/tmp` keeps its files through a power cycle. The boot also
  prints "WARNING: system was not properly shut down -- repairing." and checks its file system.
- The teach pendant's program starts at boot and holds control of the arm: `speed 10` answered
  "speed: resource busy" until the owner released control on the pendant.
- In the "not homed" state the index step is about six times slower: 7 to 10 s per joint, against
  about 1.5 s when the controller already counted the arm as homed (after `/diag/zero`). The first
  attempt was cut off by the 8 s time limit with joint 2 at 534 of the 676 counts; hence 30 s.

So the routine after switching on is: release the pendant, then `scripts/a465-home`. Leave the arm
at zero before switching off.

**Procedure.** The precondition is that each joint's present reading is already within less than
half a motor turn (1.8 degrees) of the truth: the arm was put on its zero marks and zeroed
(`scripts/a465-xzero N` runs `/diag/xzero N`), or it is already homed. Nothing can check this; the
offsets tell afterwards.

```sh
scripts/a465-home --plan     # no motion: checks /conf/robot.cal against the local copy, reads w2, prints the moves
scripts/a465-home            # joints 2 4 5 3 1 6, each returned to zero before the next starts
scripts/a465-home 6 --stay   # one joint, left where the index step put it
```

Done by hand it is, per joint: `scripts/a465-joint N <degrees>` to the parking point (the controller's
`joint <n> <degrees>` program, relative move), then `scripts/a465-homezc N --remote /tmp/homezo
--local sessions/controller-files/patched/homezc-offset`, then `scripts/a465-joint N <degrees>` back
to 0.000. `scripts/a465-home` does exactly that and stops everything if the joint is not within 40
counts of the parking point, if the homing program does not print `Ok.` and an offset, or if a
button request shows up at a motion step. An offset within a quarter turn of the ideal is
"centred"; otherwise it is "near the edge": the starting reading was off by (offset - ideal) counts
and the neighbouring index is one motor turn (3.6 degrees) away, so that joint should be checked by
eye. Exit codes: 0 all centred, 3 all ran but one or more near the edge, 1 a failure, 2 nothing started.

J6 (2026-11-29): J6's search has only 367 counts of room to the -180 stop from the usual parking point, and
a reading off by more than about 0.7 degrees ran it into the stop on 2026-11-26 and 2026-11-29 (breaker
popped). `scripts/a465-home` therefore never parks or homes J6 near -180. J6 must be on its arrows and
zeroed there (printed, not checked). The index step runs from the parking point minus one motor turn
(24383 counts, reading -173.816), requiring `Ok.` and an offset (ideal 250; else everything stops); the
counter is then one turn out, so J6 moves to reading -3.564 (500 counts) and `/diag/xzero 6` zeroes it
there. J6 ends at the arrows, 0.000, with one table row. J6 is still last. Measured by hand 2026-11-29:
offset 252. Not built: taking the pulse at the home point minus 50 turns (133 counts) with the same
program, then moving 133 counts back and xzero, would keep the search within 1 degree of the arrows; it
is untested.

**Joint 5.** Its offset was 437 against an ideal of 250, near the edge: its hand-set zero was either
1.3 degrees off (the right index) or 2.3 degrees off the other way (one index out). The owner's look
at the arm afterwards found nothing wrong.

**The calibration file was not changed.** `/conf/robot.cal` is intact: `cksum` printed
`0x00000e00 72 /conf/robot.cal` before and after. Record 1 holds the home points. `calzc N` (mode 0)
overwrites joint N's home point in `/conf/robot.cal` immediately when it succeeds; `/tmp/calzc` is on
the controller and must not be run unless the owner decides to recalibrate. `homezc` writes no file.

**Other programs at the `$` prompt.** `/diag/xzero N` zeros one joint's counter (no motion);
`joint <n> <deg>`, `motor`, `ready`, `speed` and `w2` exist as programs. `w2` prints a PULSES row
(counts), a second line for axes 7 and 8, then a JOINTS row in degrees. `robotsrv` and `robotlib.r`
are RAPL-3 bytecode; `python3 -m a465.r3dis` lists them.

Both questions once open here (re-homing after a power cycle without the marks; whether `/tmp` survives)
were answered by the power-cycle run above. The day-to-day routine, recovery after a restart away from
zero, and why joint 6 has little room for its search are in [WORKFLOW.md](WORKFLOW.md).

## `a465-hscan`: sweep one joint until the home sensor changes

`scripts/a465-hscan` (code `a465/hscan.py`, `a465/hscanprog.py`; controller program `controller/programs/hscan`
with `hscan.r3s` and `hscan.lst`) sweeps one joint toward a target in chunks and stops where bit 0 of the joint's
status word (`axst`, the home switch state) changes. Each chunk is one `motor(axis, pulses, cond)` call made by the
program `hscan` on the controller, so the firmware itself ends the move early; the PC puts the program at
`/tmp/hscan` (checked by `cksum`), sets the speed at the `$` prompt and reads `w2` and `axst` between chunks.
**It moves the real arm. Stand at the E-stop.**

    scripts/a465-hscan 2 --to 40 --from 0 --plan   # no port opened: the chunks and commands from that reading
    scripts/a465-hscan 2 --to 40 --plan            # reads the joint and its status word; moves nothing
    scripts/a465-hscan 2 --to 40                   # speed 3%, chunks of at most 20 degrees
    scripts/a465-hscan 2 --to 40 --continue        # record each change and carry on to --to

- `JOINT` 1 to 6; `--to DEG` is the joint's reading as `w2` shows it; `--speed 1-10` (default 3);
  `--chunk DEG` (default 20, at most 30); `--min`/`--max`; `--cond`; `--continue`; `--plan`; `--from DEG` (with
  `--plan`).
- Stop condition: bit 0 reading 1 gives `-32000` (MSTOP_OFFHOME), reading 0 gives `32000` (MSTOP_ONHOME), chosen
  again from `axst` before every chunk. `--cond 32000|-32000|0` forces one; with `--continue` a forced condition is
  flipped after each change. The polarity comes from the factory's own seek routine (robotlib 0x0ab8), read from
  its code, not from a run.
- Limits: every target must lie within `--min`/`--max`, which default to the tighter of the controller's servo
  board limits and the data sheet's, less 5 degrees (J1 +/-166.887, J2 +/-85, J3 +/-105, J4 +/-175,
  J5 +/-99.995, J6 +/-175; J6 has a hard stop near -180 that it has been run into twice, see "Homing that
  works"). They can be narrowed, or widened up to those limits but not past. A `--to` outside the range is refused
  before the port is opened; a joint already outside it is not moved (exit 2). The program accepts at most 9000
  pulses per call. At most 200 chunks.
- Stops everything (exit 1): an unexpected line from the program, the program not returning, a move that ends at
  once with bit 0 unchanged (reported as STOPPED AT ONCE), a move of more than 0.5 degree beyond what was asked or
  the wrong way, or another joint moving more than 0.5 degree. Ctrl-C sends Ctrl-Z.
- Result: `SENSOR CHANGED: joint J bit0 a->b at COUNTS counts (DEG degrees)`. That is where the joint came to rest;
  the change itself is slightly earlier, by the stopping distance. Exit codes: 0 a change was found; 3 the joint
  reached `--to` and no change was found; 1 something failed; 2 nothing was started.
- Every byte goes to `sessions/<time>-hscan.log`.

Not proven on this arm: that the firmware's stop condition watches the same signal, with the same polarity, as
bit 0. If it does not, the move ends at once and the tool stops (try `--cond` with the other constant). The docs
elsewhere record that bit 0 reads 1 on all six joints at every position tried (see "Homing that works"). This
section records no run of `a465-hscan` on the arm.

## Compiled programs and the homing programs

The program file format (header, check value, library stamps) is in the docstring of
`a465/crosprog.py`; `python3 -m a465.r3dis` disassembles a program.

- The library on this controller has `homezc` (call 0x4a) and `calzc` (0x49) but no program that
  calls them.
- The 2001 firmware's `home`, re-stamped with this controller's library stamps and build time, is
  byte-identical to this controller's `home`. Its `homezc` and `calzc`, re-stamped the same way, were
  uploaded to `/tmp/homezc` and `/tmp/calzc` and read back identical. `homezc` has been run since
  (see "Homing that works"); `calzc` has not and must not be, as it overwrites the calibration file.
  Local copies are in `sessions/controller-files/patched/` (git-ignored).
- `homezc <axis>` is run with `scripts/a465-homezc` (`--check` first: no motion; then one joint
  with a time limit, the operator at the E-stop). With anything other than one argument it prints
  `<name>: invalid command line arguments.` and `Usage: <name> [newspeed]` (the usage text is a
  leftover); with an axis outside 1 to 8, `<name>: invalid axis '<arg>'`; otherwise it calls the
  library's `homezc(axis, offset)`, prints `<name>: <error text>` on failure, and prints nothing
  itself on success (not even the offset); the controller prints `Homing axis N...Ok.`. The patched
  `homezc-offset` also prints `zero-cross offset: K`.
- Answered by the runs of 2026-11-24: the robot server does act on `homezc`; the joint moves in the
  + counts direction to the next index pulse; see "Homing that works". Not recorded here: whether it
  honours `speed` beyond the speed it was run at.
- This firmware refuses gzip-compressed programs ("not an executable"): `/app/test/fib` and `sieve`
  on the controller are gzip files of 2001 builds and do not run.

On 2026-11-26 two programs built on the PC with `scripts/a465-r3c` against this controller's libraries
ran on the controller: `controller/programs/r3c-hello` (152 bytes) printed `hello from rc1`, and
`r3c-fib` (376 bytes, the vendor's sample) printed its table correctly through fib(23) before it was
stopped with Ctrl-E (the last line is slow). So CROS 1.16.471 loads the compiler's output.

## Motion: what was measured

Measured on this arm (CRS A465, C500, CROS 1.16.471).

### Jogging with the manual-move calls

Measured 2026-11-24. These are the calls the teach pendant's routine uses.

| Library call | Number | Meaning |
|---|---|---|
| `man_mode_set(mode)` | robotlib 0x52 | 0 off, 1 joint, 2 cylindrical, 3 world, 4 tool |
| `man_move_start(joint, speed)` | 0x53 | signed joint number, speed in percent |
| `man_move_stop(joint)` | 0x54 | |
| `halt` | 0x21 | |
| `speed_set` | 0x44 | |

- Each library call takes about 0.1 s.
- The speed is fixed when a jog starts. A second `man_move_start` or a `speed_set` on a joint that is
  already moving returns no error and changes nothing (3% then 8% stayed at 2.2 deg/s on J6). "No error"
  is not evidence that a call did anything; only a position measurement is.
- Manual mode must be armed before every start, as the pendant does: [`speed_set` if the speed changed]
  -> `man_mode_set(mode)` -> `man_move_start`. Stop: `man_move_stop` -> `halt` if that failed ->
  `man_mode_set(0)`. With manual mode armed only once, reversing direction swept the joint fast through
  its starting point to the mirror-image angle (J6 at 5%: peaks of 24 and 47 deg/s). With the per-jog
  sequence, all four moves of the reversal test peaked at 3.65 to 4.19 deg/s.
- A start is acknowledged 250-300 ms after the command; a stop takes about 200 ms. J6 runs about
  0.73 deg/s per percent in manual mode.
- Ctrl-Z (0x1a) on the console stops the arm and also kills the program that holds control: the
  controller prints `^C equivalent - halting robot...` and `[NNN killed by SIGABRT.]`. Control stays
  held; the next program that takes control prints "Press the PAUSE/CONTINUE button to gain robot point
  of control." So a PC-side driver must not use Ctrl-Z as its normal stop.
- From reading the controller's own programs (`robotsrv`, `robotlib`): no message to the servo board
  updates the speed or target of a move that is already running. Each call costs one servo-board reply
  plus the server's polling (a 20 ms delay and a 21 ms poll).
- `controller/programs/jogd` is our own jog program for the controller; its console protocol is
  described in `a465/jogprog.py`.

### Back-to-back moves and paths

Measured 2026-11-25 on J6 with `scripts/a465-segtest`, online mode on.

| What was run | Result |
|---|---|
| One joint move, 12 deg at 5% | cruises at 8.6 deg/s, about 0.1 s ramps, 1.5 s in all |
| One joint move, 6 deg at 15% | reached at least 23 deg/s |
| Six joint moves of 2 deg (5% then 15%) | 2.6 s for the 12 deg, mean 4.4 deg/s, half of cruise: the joint slows or stops at every join. The first call returns in 65 ms; each later call blocks 277-353 ms, until the move before it has ended |
| Six `move()` calls to locations 2 deg apart | the same: mean 4.4 deg/s, calls block 260-352 ms |
| Six motor moves of 281 pulses (2 deg) | stop and go; each call blocks about 1.75 s at 5% and 0.53 s at 15%; a `speed_set` between moves applies to the next move issued |
| `cpath` through six points 2 deg apart at 5% | runs through the points without slowing (steady 2.8 deg/s across four joins, sampled every 0.1-0.2 s) |
| The same with `speed_set(15)` sent right after `cpath` returned | no change: still 2.8 deg/s to the end |
| `cpath` at 15% | 8.7 deg/s: the path takes its speed from the speed setting when it is sent |
| `cpath` through points 1 deg apart at 5% | 2.8 deg/s again: spacing of the points does not change the speed |
| How long `cpath` holds the program | 2343 ms (5%, 2 deg spacing), 1802 ms (5%, 1 deg), 1113 ms (15%, 2 deg); the joint was about at the first point when it returned |

What follows from these measurements: moves issued one after another by a program do not run through;
each ends before the next begins. Only `cpath` runs through its points, and it holds one speed, set
before it starts, and needs 1-2 s to load six points. So none of the controller's motion calls gives a
speed that changes while the joint keeps moving. In no run did any joint other than J6 move.

Those runs were on J6 alone, and the 1-2 s hold was read as load time. The 2026-11-28 runs below
(six joints, Cartesian locations, up to 60 points) show that `cpath` does accept Cartesian locations,
and that the arm gets to the first location during the hold, as the last row above also found. How
much of the hold is travel and how much is loading has not been separated. See "Straight lines and
continuous paths with the tool tilted (2026-11-28)".

### Straight lines and continuous paths with the tool tilted (2026-11-28)

The question was whether the controller can carry all six joints along a straight line with the tool
tilted, at a steady tip speed, first as one straight move and then as a continuous path through many
points. Measured on the real arm (CROS 1.16.471).

**The line.** X 520 mm, Z 350 mm, along Y from about -97.7 mm to +52.3 mm (150 mm), with the tool axis
tilted 30 degrees from straight down. The controller's world pose at the start was 520.36, -97.72,
350.06, yaw -0.03, pitch 59.91, roll -0.02. No tool offset is set on the controller, so the "tip" below
is the flange centre. All six joints move along this line; over the 150 mm they turn 17.6, 1.2, 2.0,
15.9, 1.4 and 28.5 degrees (J1 to J6).

**How it was measured.** Deviations are computed from encoder counts through the PC's kinematic model.
They were not measured at the tip with an outside instrument, so they are only as good as the model and
the counts (see the J3 coupling below).

- Step 1 (02:55 to 02:59) used the existing jog program `jogd-c` through
  `scripts/a465-jogtest --mode 3 --vector +0+1+0`: one straight move out and one back. Logs
  `notes/sessions/2026-11-28_0255*-jogtest.log` to `2026-11-28_025911-jogtest.log`. Samples were timed on the
  PC. The departure from a constant-speed fit (0.15 to 1.8 mm) matched 20 to 35 ms of PC-side timing
  scatter at every speed, so it is a limit of that measurement, not a finding about the arm.
- Step 2 (13:05 to 13:11) used a new controller program `linetest` (generator `a465/lineprog.py`,
  binary `controller/programs/linetest`, 3872 bytes, byte sum 0x523b1), run by `scripts/a465-linetest`
  (`a465/linetest.py`). Kind `s` is one `moves()` to `here()` shifted by a vector. Kind `c` is one
  `cpath()` through N Cartesian locations spaced evenly along the vector: location k is k/N of the
  vector, k = 1 to N, so the first location is one spacing away from the start pose and the last is the
  end. The program timestamps positions on the controller's clock about every 200 ms (each
  `robotisfinished` poll takes about 75 ms). Logs and per-sample CSVs:
  `notes/sessions/2026-11-28_13*-linetest.log` and `.csv`. Every run exited 0 with no `E` line, `done` seen
  and no Ctrl-Z.

**Step 1: `jogd-c`, one straight move, 150 mm out and back.** All runs exit 0, with no error line and no
abort.

| Speed setting | Tip speed out / back (mm/s) | Sideways max (mm) | Vertical max (mm) | Tilt change |
|---|---|---|---|---|
| 1% | 10.16 / 10.15 | 0.10 | 0.12 | 0.01 deg |
| 2% | 20.42 / 20.48 | 0.10 | 0.21 | 0.02 deg |
| 3% | 30.73 / 30.66 | 0.10 | 0.12 | 0.03 deg |
| 5% | 50.67 / 51.17 | 0.09 | 0.15 | 0.05 deg |
| 8% | 81.88 / 80.70 | 0.13 | 0.18 | 0.11 deg |
| 10% | 101.29 / 101.71 | 0.16 | 0.27 | 0.07 deg |

**Step 2, straight moves (`moves()`, kind `s`).** The linear speed setting is the controller's `linspd`.

| Log (2026-11-28) | Move | Speed % | Linear speed setting (mm/s) | Cruise (mm/s) | RMS departure from constant speed (mm) | Sideways max (mm) | Vertical max (mm) | Largest tilt departure | Controller-reported move |
|---|---|---|---|---|---|---|---|---|---|
| 130536 | +40 mm | 1 | 1016 (default) | 10.15 | 0.046 | 0.05 | 0.08 | 0.04 deg | 40.02 of 40.00 |
| 130601 | +110 mm | 2 | 1016 | 20.32 | 0.088 | 0.13 | 0.33 | 0.12 deg | 110.00 of 110.00 |
| 130625 | -150 mm | 2 | 1016 | 20.31 | 0.072 | 0.11 | 0.17 | 0.11 deg | 149.99 of 150.00 |
| 131000 | -150 mm | 10 | 250 | 25.01 | 0.080 | 0.13 | 0.32 | 0.12 deg | 149.99 of 150.00 |

`moves()` returns in about 0.1 s. The tip is moving (more than 0.5 mm from the start) 120 to 190 ms after
the call, and reaches cruise speed within about 0.3 s.

**Step 2, continuous paths (`cpath()`, kind `c`), 150 mm each.**

| Log (2026-11-28) | Points | Spacing (mm) | Speed % | Linear speed setting (mm/s) | Cruise (mm/s) | RMS departure (mm) | Sideways max (mm) | Vertical max (mm) | Largest tilt departure | `cpath` call blocked (ms) |
|---|---|---|---|---|---|---|---|---|---|---|
| 130651 | 4 | 37.5 | 2 | 1016 | about 20 between samples in mid path (see note) | n/a | 0.15 | 0.21 | 0.12 deg | 9940 |
| 130740 | 15 | 10 | 2 | 1016 | 20.30 | 0.054 | 0.11 | 0.13 | 0.11 deg | 5745 |
| 130819 | 60 | 2.5 | 2 | 1016 | 20.31 | 0.085 | 0.10 | 0.15 | 0.11 deg | 4557 |
| 130905 | 60 | 2.5 | 5 | 1016 | 51.02 | 0.181 | 0.17 | 0.24 | 0.18 deg | 3100 |
| 130929 | 60 | 2.5 | 10 | 1016 | 102.46 | 0.353 | 0.11 | 0.19 | 0.14 deg | 2595 |
| 131039 | 60 | 2.5 | 10 | 300 | 29.93 | 0.048 | 0.14 | 0.21 | 0.14 deg | 2595 |
| 131108 | 60 | 2.5 | 5 | 100 | 5.00 | 0.027 | 0.06 | 0.12 | 0.05 deg | 3110 |

Note for 130651: the tool's own "cruise fit" line (17.69 mm/s) is not usable, because its 20 to 80
percent window includes the stop at the first point. In the per-sample table the samples between about
70 and 125 mm along run at 18.9 to 21.7 mm/s. In every path run the controller reported the end pose
149.99 mm from the start (requested 150.00), with X and Z within 0.04 mm of the start values.

**What the path runs show.**

- `cpath()` accepts Cartesian locations (class 1, the same kind `moves()` takes) on this firmware. The
  result was 0 in all seven runs, with up to 60 locations tried. The program allows 64; no limit was
  found.
- No slow-down at interior points. With 15 points the speed between the samples either side of each
  interior point was 96 to 105 percent of cruise. With 60 points at 2 percent the tip covered 145.5 mm
  (3.77 mm to 149.27 mm along) in 7.16 s, which is 20.32 mm/s, the same as the single straight move
  (20.31 to 20.32 mm/s). Samples are about 200 ms apart, so a dip shorter than that would only show as
  a lower average; the matching totals rule out any dip that adds up to more than about 1 percent of
  the time.
- The call blocks before the path runs. During the call the arm gets from where it is to the first
  location, and the path through the remaining locations then starts from rest. The evidence: the
  first sample after the return was at the first location within 0.1 mm in the 4-point, 15-point and
  5 mm/s runs (37.53, 10.06 and 2.58 mm along), and over the next 0.1 s the tip moved 0.02, 0.24 and
  0.03 mm. In the faster 60-point runs the tip was already past the first location and speeding up by
  that sample. The blocked time
  was 9.9 s with the first location 37.5 mm away and 5.7 s with it 10 mm away (both at 2 percent). With
  it 2.5 mm away it was 4.6 s at 2 percent, 3.1 s at 5 percent and 2.6 s at 10 percent. Changing the
  linear speed setting did not change it: 2595 ms at 10 percent with 1016 and with 300 mm/s, and 3100
  and 3110 ms at 5 percent with 1016 and with 100 mm/s. The program cannot sample while the call blocks,
  so how the arm gets to the first location was not observed: not whether it waits and then moves or
  moves slowly throughout, and not whether the travel is straight or joint-interpolated.
- Speeding up and slowing down happen inside the first and last spacing of the path proper. With 37.5
  mm spacing the tip took about 30 mm to reach cruise and about 25 mm to stop. With 10 mm spacing it
  took about 5 to 8 mm for each. With 2.5 mm spacing it was at cruise by the second sample (about
  0.2 s) and stopped within the last sample interval.
- Tip speed = linear speed setting x speed percent / 100, for both `moves()` and `cpath()`.
  `linspd_get` returned 1016.00 mm/s (the default) at the start of each of the three runs that used it,
  which also shows the program's restore at the end worked. Set to 250, 10 percent gave 25.01 mm/s; set
  to 300, 10 percent gave 29.93 mm/s; set to 100, 5 percent gave 5.00 mm/s. So any speed in the range
  tried, 5 to about 100 mm/s, can be dialled in, not only whole multiples of 10.16 mm/s.
- Speeds above 10 percent of the default (about 102 mm/s) were not tried.

**Caution.** `linetest` restores the linear speed itself at the end. If the PC kills it with Ctrl-Z
mid-move while `--linspd` is in force, the controller keeps the test value until it is set back (the ash
`linspd` command, or a controller restart). That did not happen in these runs.

**J3 coupling.** The controller's J3 angle = J3 counts / -277.78 + J2 angle / 100. Two readings from
2026-11-28:

- At 13:05, with J2 at -40.122 degrees, J3 counts were +21102 and the controller showed J3 = -76.368
  (21102 / -277.78 = -75.967, minus 0.401 = -76.368).
- At 13:12, after J2 alone was moved to 0.007 degrees, J3 counts read +21206 while the controller's J3
  angle was -76.342 (21206 / -277.78 = -76.341). The J3 motor counter changed by about 100 counts
  although only J2 was commanded, and J3's displayed angle stayed the same within 0.005 degrees.

The PC-side conversion `counts_to_angles` in `a465/jogd.py`, and the joints stored in `poses.json`,
left this term out until 2026-11-28. Fixed that day: the conversion now lives in one place,
`counts_to_degrees` and `degrees_to_counts` in `a465/calfile.py` (constant `ELBOW_COUPLING`), and
`a465/jogd.py`, `a465/jogtest.py`, `a465/linetest.py`, `a465/v3file.py` and the calibration file's home
angles use it. Saved poses are re-derived from their counts when `poses.json` is loaded, in memory;
the file itself keeps its old joints and x, y, z until the next save. A go-to is sent as counts or as
the controller's own world pose, so no target moved.

The model against the controller's world position, at four poses read from the controller:

| Pose | With the term (mm) | Without it (mm) |
|---|---|---|
| Start of the test line (J2 -40.1) | 0.27 | 2.89 |
| Same pose with J2 at 0 | 0.40 | 0.40 |
| Zenith | 0.40 | 0.40 |
| Saved pose P1 (J2 -54.0) | 0.22 | 3.76 |

What is left is not the conversion: at zenith the model's tool point is at Z 1041.0 mm and the
controller's at 1041.4 mm, so the model and the controller differ by 0.4 mm in the arm's length.

Not changed, because they work in differences of one joint's counts or run on the controller:
`a465/home.py` (homing moves), `a465/segtest.py`, and the controller programs built by
`a465/jogprog.py` and `a465/segprog.py`.

**Not yet answered.** How the arm travels to the first `cpath` location, and whether making the first
location the current pose removes the wait. Whether `ctpath` (path numbers 1 to 8, with a trigger table
that switches an output at a point) behaves the same way. Corners and arcs, and whether speed holds
through a change of direction. Deviation at the real tip measured from outside the arm. A tool offset:
the tested point is the flange centre, and with a torch the tip is further out and wrist motion will
matter more.

## Jogging in world and tool frames

Measured 2026-11-25 and 2026-11-26 on this arm.

### What does not work, and what does

The pendant-style manual mode for world and tool frames (`man_mode_set` 3 or 4, then `man_move_start`)
is accepted by the controller and moves nothing: five trials (world X at 2% and 5%, world Z, a world
rotation, tool X), zero encoder counts each time, while joint mode moved normally straight after.
Ruled out: the robot-level homed flag (`arm_status` in ash says "Robot is calibrated and homed", every
axis homed) and the linear / rotational speed settings (`linspd` 1016.00, `linacc` 2540.00, `rotspd`
2.00000, `rotacc` 20.0000). The pendant also makes an ioctl on `/dev/status` (its live-man switch) at
key-down; not tried. Cause unknown.

What works: the calls behind ash's `wxs`.. and `txs`.. commands (robotlib `jog_ws` and `jog_ts`; axis
1 X, 2 Y, 3 Z, 4 about Z, 5 about Y, 6 about X; distance in mm or degrees), started in online mode,
where the call returns at once, and stopped with `halt()`. In ash, `wzs 10` moved the tool 10.009 mm
in Z with X +0.002 mm, Y +0.019 mm and no rotation; `wzs -10` returned to within 0.06 mm.

### `controller/programs/jogd-c`

Our program `controller/programs/jogd-c` does this. In world (mode 3) and tool (mode 4) a letter
starts one straight move of at most 150 mm (45 degrees for rotations); joint mode (1) is unchanged.
It also has:

- `@` + six signed digits + speed: one straight move along X, Y, Z together.
- `G` + six motor counts + speed: joint go-to.
- `L` + x y z (hundredths of mm) yaw pitch roll (hundredths of a degree) + speed: straight-line go-to.
- `w`: prints the controller's own tool pose in those units.
- `-` by itself when a move ends by itself.

The go-to commands had not run on the arm as of 2026-11-26. The protocol is in `a465/jogprog.py`.

Bench sweep, 24 moves at 2%: X, Y, Z straight within 0.3 mm over 24 mm in both frames; rotation about
world Z kept the tool point within 0.1 mm; two rotation moves (world about -X, tool about +Y) turned
about an axis roughly 30 degrees off the intended one over 2 degrees, unexplained. Speed: 2% is about
20 mm/s, i.e. the percentage applies to the 1016 mm/s linear speed setting; rotations about 2.3 deg/s
at 2%.

Stop after the stop command, world frame at 2%:

| Build | Result |
|---|---|
| First build, 5504 bytes | `-` 0.55 to 0.65 s after `.`, about 11 mm travelled |
| Second design (waiting input read first, status polled at most once a second), 7688 bytes | 0.31 s, 3.4 mm |
| Fourth build, 7916 bytes, with the one-byte keep-alive | 0.28 s, 2.9 mm |

Why the first was slow: every keep-alive could start a status call and every position request a
position call, 75 to 100 ms each, so the stop command sat in a queue.

Keep-alive: repeating a 15-byte vector command every 100 ms as its own keep-alive swamped the program
(about 13 ms per input byte): the start was acknowledged after 734 ms, position requests went
unanswered, and the stop came 1.45 s after it was sent. With the single byte `g` as the keep-alive for
any move, and input read in batches, a diagonal (X and Y together) was acknowledged after 527 ms and
stopped 0.28 s after the stop command, 3.7 mm on, 0.6 degrees from the requested direction.

### Limits and aborts

A vector whose 150 mm end point is out of reach is refused before it starts: `E -67108867 Location out
of reach` (seen at the inner edge of the workspace, joint 3 near its limit). A single-axis jog there
starts and is aborted on the way.

Joint limits, read from the servo board with `controller/programs/jointlim` (robotlib `jointlim_get`;
no ash command prints them):

| Joint | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| Limit read (+/- degrees) | 171.887 | 90.012 | 114.993 | 180.000 | 104.995 | 180.000 |
| Data sheet | 175 | 90 | 110 | 180 | 105 | 180 |

In joint-mode jogging a joint stops at its limit without an error; a straight-line move that reaches a
limit is aborted by the controller with `Error 0x4000006` / `Path error`.

On a path error, a collision or Ctrl-Z the controller sends signal 6 (SIGABRT) to the program holding
control; a program without a handler is killed (`[NNN killed by SIGABRT.]`), control stays held, and
the next start needs the PAUSE/CONTINUE button. A program can install a handler (`signal(6, handler,
0)`). jogd-c does: jogged into the J3 limit on purpose (54 mm inward from J3 -105), it printed `A
-67108870 Path error` 3.4 s after the start and 1.5 s later the same program jogged the arm back out
39.9 mm; no PAUSE/CONTINUE request. An earlier build that survived but quit afterwards also needed no
button for the next program. After a collision arm power is off and has to be switched on at the front
panel.

### The controller's file system

`/` holds `app bin conf dev diag host lib log mnt sbin tmp`; there is no compiler on board. `df` shows
a 213 K RAM file system with 77 K free (2026-11-26). `crosver`: "CROS on a C500", 1.16.471. `axst`
prints status lines forever and must be stopped with Ctrl-E. Leaving ash asks "Are you sure you want
to exit?" and wants `yes`.

## `/diag/setup` and the old cell configuration

`/diag/setup` was run again on 2026-11-24 with the old cell's answers (2 extra axes, track, servo
gripper) but cut off by our script before it saved. The settings were applied live (the controller
listed 8 axes); `/conf/robot.cfg` was not rewritten. The six joints' status words did not change at
all (8c07; axes 7 and 8 read 8808), so that configuration has nothing to do with homing, and the plan
to restore it was dropped. `setup` applies settings as it goes and saves only at the end. Killing it
leaves the robot's point of control held, so the next program that takes control asks for
PAUSE/CONTINUE. The live 8-axis state lasts until power-off.

Measured the same day: with control held like that, `speed 10` at the `$` prompt printed "Press the
PAUSE/CONTINUE button to gain robot point of control." and waited (`speed` alone only prints "Current
Speed: 10% of max."). The controller prints nothing when the button is then pressed. So
`scripts/a465-homezc` does its waiting for the button at its `speed` step, where nothing can move, and
kills the homing program at once if the request appears at the motion step, so that a move never runs
without its time limit.

## Serial ports

The console is `/dev/sio1` (38400, software flow control off: `siocfg -c 1` prints the settings and
changes nothing when given no other option). `/dev/sio0` is a second serial port set to 19200; its
connector on the chassis has not been identified.
