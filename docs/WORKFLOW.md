# Running the arm: the whole workflow

How this cell is run day to day, how the arm knows where it is, and what to do when that goes wrong.
Written 2026-11-27 from the measurements in [CONTROLLER.md](CONTROLLER.md), the README and the session
logs. Everything here was measured on this arm unless it says otherwise; open questions are listed at the
end, not glossed over.

## The pieces

| Piece | What it is |
|---|---|
| Arm | CRS A465, six joints, 1997. No home switches are seen by the controller (the owner's position; status bit 0 never changes). |
| Controller | CRS C500 running CROS 1.16.471. Serial console on the **COMMUNICATION DB-25 behind the front door**, 38400 8N1. Never the rear SYSIO DB-25 (24 V I/O). |
| Front panel | ARM POWER (the only way to switch arm power **on**), PROG RUN/PAUSE (the "PAUSE/CONTINUE" button the controller sometimes asks for), HOME (do not use, see below), E-stop. |
| Serial adapter | StarTech ICUSB232DB25 (Prolific PL2303) on the dev box's USB bus 3, `/dev/ttyUSB0`. |
| Dev box | CheapBourbon (192.168.1.111). All tools are `scripts/a465-*`; every byte they exchange is logged in `sessions/`. |
| Gamepad | DualShock 4, USB (bus 1, port 1-1.3) or Bluetooth (CSR dongle, also bus 1). |
| Pad program | `scripts/a465-padjog --jogd ...`: runs `jogd-c` on the controller and drives it from the pad; serves the status page on port 8466. |
| Camera | `http://192.168.1.96:8080/snapshot.jpg` (Jetson "manhatten"). It shows the arm from the side; the wrist is out of frame. |

Only one program can talk on the serial line at a time: stop the pad program before running any other
`scripts/a465-*` tool, and start it again afterwards.

## How the arm knows where it is

This is the part that causes most of the trouble, so it comes first.

1. **Each joint's position is a motor encoder counter inside the controller.** A reading in degrees is
   that counter divided by the joint's counts per degree: J1 and J2 +277.78, J3 -277.78, J4 -140.28,
   J5 -138.89, J6 -140.28. One motor turn is 1000 counts on J1 to J3 and 500 on J4 to J6, i.e. 3.6 degrees
   of joint travel either way. J3 has one more term: the controller's J3 angle is its counter divided by
   -277.78 plus one hundredth of J2's angle (measured 2026-11-28; `counts_to_degrees` in
   `a465/calfile.py`). So a J2 move changes J3's counter by about 2.8 counts per degree while J3's
   angle stays put.
2. **When the controller boots, every counter starts at 0 wherever the arm happens to be.** The controller
   does not remember positions across a restart.
3. **While the controller is on, all motion is counted**, also with arm power off. Measured 2026-11-27:
   with arm power off, J6 turned by hand from -179.25 to about +3 degrees and the counter followed it.
   **While the controller is off, nothing is counted.** Anything that moves during the power cut (a joint
   sagging as power drops, a hand move) is a silent error in every reading afterwards.
4. **Homing makes the counters true.** Each joint's encoder gives one index pulse per motor turn. The
   calibration file stores, per joint, the counter value that belongs at one particular index pulse (the
   "home point"). The index step (`homezc`) drives the joint to the next index pulse and writes the home
   point into the counter. After that the reading is exact, to the encoder count.
5. **The index step can only find the right pulse if the reading is already close.** It takes the NEXT
   pulse, so the joint is first parked half a motor turn short of the home point. If the reading was more
   than half a turn (1.8 degrees) wrong, it lands on the neighbouring pulse and the joint is then exactly
   one motor turn (3.6 degrees) off, with nothing to tell you except the offset it prints. So **before
   homing, every joint must read within 1.8 degrees of the truth**: either it was homed and never lost
   count, or the arm was put on its zero marks and the counters were zeroed there.
6. **"Homed" is a flag (status bit 11), separate from being right.** The controller sets it after an index
   step or after `/diag/zero`, and clears it at every boot. While it is set the controller enforces the
   joint limits (J1 +/-171.887, J2 +/-90.012, J3 +/-114.993, J4 +/-180, J5 +/-104.995, J6 +/-180 degrees).
   `/diag/zero` sets it at whatever pose the arm is in: run it anywhere but the true zero pose and the
   controller says HOMED with every angle wrong. That is what happened to this arm before 2026-11-23; a
   reboot clears it and nothing is written to any file.
7. **The calibration file `/conf/robot.cal` is intact and is never written by us.** It holds the six home
   points (record 1) and the seek-to-index distances the built-in `home` uses (record 2). Checksum
   0x00000e00, 72 bytes, unchanged since a bulk load long before this project. "Calibrating" means
   rewriting it (`calzc`, `/diag/cal`): **do not**, unless the owner decides to recalibrate.
8. **The built-in home does not work on this arm.** Its first step drives each joint until the home-switch
   bit changes; that bit never changes here, so the joint runs into its hard stop (measured: waist,
   "Runaway error on axis 1"; tool roll, "Collision error on axis 6"). Do not press HOME on the panel or
   the pendant, and do not run `/bin/home` or `/diag/calseek`.

### The numbers per joint

| Joint | Home point (counts / degrees) | Parking point (counts / degrees) | Search moves towards | Joint limit on that side |
|---|---|---|---|---|
| 1 waist | 47145 / +169.72 | 46645 / +167.92 | + degrees | +171.887 |
| 2 shoulder | 676 / +2.43 | 176 / +0.63 | + degrees | +90.012 |
| 3 elbow | 16701 / -60.12 | 16201 / -58.32 | - degrees | -114.993 |
| 4 wrist rotate | -24395 / +173.90 | -24645 / +175.68 | - degrees | (moves away from +180) |
| 5 wrist pitch | -3106 / +22.36 | -3356 / +24.16 | - degrees | -104.995 |
| 6 tool roll | 25133 / -179.16 | 24883 / -177.38 | - degrees | **-180** |

Joint 6 is the awkward one; see [J6: why it is the hard joint](#j6-why-it-is-the-hard-joint).

### Status words

`axst` prints one word per axis (stop it with Ctrl-E; it never ends by itself). Patterns seen on this arm:

| Word | Meaning |
|---|---|
| 8407 | Not homed (every axis after a boot) |
| 8c07 | Homed (bit 11) |
| 8c47 | Homed, index pulse seen (bit 6) after an index step |
| 8c27 | Index search armed (bit 5) and not finished: a search that failed leaves this |
| 8c2f | As 8c27, and limp (bit 3: no servo, e.g. arm power off) |

Bits 0, 1, 2 and 10 read 1 all the time on this arm and say nothing.

## Daily routine

### Switching on

1. Switch the controller on. It takes about 20 s to reach the `$` prompt ("WARNING: system was not properly shut down --
   repairing" is normal; there is no clean shutdown command known).
2. Release control on the teach pendant. Until then `speed` answers "resource busy".
3. Press **ARM POWER** on the front panel.
4. Check the link: the `$` prompt answers, every status word is 8407.
5. **Only if the arm was left at zero when it was switched off** (the normal case):
   ```sh
   scripts/a465-home --plan     # no motion: checks robot.cal, reads the joints, prints the moves
   scripts/a465-home            # operator at the E-stop; joints 2 4 5 3 1 6, each returned to 0
   ```
   About 10 s per joint when not homed. Read the offsets it prints: "centred" on all six means done
   (exit code 0). "Near the edge" (exit 3) means the reading was well off before homing; look at that
   joint's mark, it may be one motor turn (3.6 degrees) out.
   If the arm was NOT at zero, go to [Recovery A](#a-the-controller-restarted-with-the-arm-not-at-zero).
6. Take a camera snapshot to confirm the arm is upright.

Measured after a clean power cycle (2026-11-24): all six offsets within 0.2 degrees of ideal.

### Working

```sh
python3 scripts/a465-padjog --jogd --max-speed 99 --speed 10 --frames joint,world,tool \
    --frame-cap world=10,tool=10 --poses /home/buzz/dev/crs-a465/poses.json --goto-speed 10
```

- Run it from a copy of the code (`git archive HEAD | tar -x -C <folder>`) while anyone edits the tree.
- Status page: `http://192.168.1.111:8466` (joints, tool point, saved poses with hold-to-go buttons).
- L1 must be held for anything to move; Square stops everything; Options changes the frame.
- **In joint mode there is no limit but the controller's own, and only once the arm is homed.** Before
  homing nothing stops a joint short of its hard stop.
- **Saved poses are stored as motor counts.** They are only right when the arm is homed. Never use a
  go-to on an arm that has not been homed since the last boot. Start the pad with an empty pose file
  (any path that does not exist) when it must not go anywhere by itself.

### Switching off

1. Return every joint to 0.000 (pad, or `scripts/a465-joint N <-reading> --speed 8`).
2. Check `w2` and a camera snapshot.
3. Switch off. The next boot then starts with counters that are right to within the sag at the power cut,
   which is what step 5 of switching on relies on.

## Recovery

### A. The controller restarted with the arm NOT at zero

Every counter now reads 0 at a pose that is not zero. Homing straight away would park each joint relative
to the wrong zero and search for the wrong pulse.

- **If the pose is known** (for example the arm was sitting at a saved pose whose angles are recorded):
  move each joint by minus that angle with `scripts/a465-joint`, which puts it at true zero apart from
  whatever moved during the power cut. Lift the tool clear of anything first (J2, J3 first).
- **If the pose is not known:** the operator jogs the arm onto its zero marks with the pad (J1, J2 and J6
  have arrows; J3 to J5 by eye or a level).
- Then zero the counters **in order J1, J2, J3, J4, J5, J6** with `scripts/a465-xzero N` (no motion).
  The order matters: J3's reading depends on J2's counter (zeroing J2 changed J3's reading by 0.541
  degrees on 2026-11-26), so J3 must be zeroed after J2. The tool reports a changed neighbour and exits 1
  in that case; that is expected for J2.
- Then `scripts/a465-home` as in the daily routine, but check J6 first (next section).

What this gave on 2026-11-26 after a restart at saved pose P1: J1, J3, J4 and J5 centred, J2 "near the
edge" at +1.21 degrees (most likely the shoulder sagging at the power cut, which is not counted), J6
failed: see below.

### B. Arm power dropped

Causes seen: a collision error (the servo could not follow: a stall, or the arm hitting something), an
E-stop, and once with no cause found (2026-11-26, idle 118 s after a go-to). The controller prints
`S: Arm power is OFF` and usually `Collision error on axis N`. Only ARM POWER on the front panel turns it
back on. The jog program `jogd-c` survives the abort; the pad program carries on once power is back.
J2 sags about 1.4 degrees when arm power drops with the controller on; that is counted, so nothing is lost.
If it drops every time one particular joint is commanded and that joint moves zero counts, look for a
popped circuit breaker inside the controller (see "J6 did not move under power" below).

### C. An index search failed ("Zerocross Not Found Error")

The joint ran to a limit before it met a pulse. It is left with status 8c27 (search armed). The homing
tool stops everything. Do not repeat the search from the same place: the reading is off by more than the
room the search has (J6 is the joint where that room is small).

### D. The controller asks for PAUSE/CONTINUE

"Press the PAUSE/CONTINUE button to gain robot point of control": a program that held control ended
badly. Press PROG RUN/PAUSE on the front panel. Since jogd-c catches aborts this has not been needed
after a path error. Also seen 2026-11-27 15:52, after arm power had dropped and come back several times
with no program running: `speed 5` was first answered with `speed: device is being reset` and, on the
next try, with this request. `scripts/a465-joint` waits up to 180 s for the button and then carries on.

### E. The gamepad stops answering on USB

Seen 2026-11-27: the pad's data stopped at 11:40:16.9 while it stayed attached; the kernel reset it eight
times (11:40:18 to 11:40:27) and gave up. Software resets, a restart of USB bus 1 and the hub's own port
power cycles did not bring it back; unplugging and replugging the cable did, on the same port. Wireless
(PS button) is the other way in. What triggered it is not known (see open questions). Note that
`dmesg -T` times on this machine run fast (42 s on 2026-11-27); take times from `journalctl -k`.

## J6: why it is the hard joint

J6's home point is at -179.16 degrees and its search runs towards -180, where the controller's joint
limit is (enforced once the arm counts as homed). From the parking point (-177.38) to the limit there are
only 367 counts, against a motor turn of 500. With a true reading the pulse comes after 250 counts. So J6
can only be homed when its reading is off by **less than about 0.7 degrees in the direction that puts the
pulse further away** (and less than 1.8 degrees the other way). The other joints have a full turn of room.

2026-11-24 (J6 put on its triangles, which the owner calls spot on): offsets 251 and 222, no problem.

2026-11-26 evening (J6 zeroed by eye after a restart at P1): the search ran 2.716 degrees (381 counts) to
-180.086, found no pulse, and the controller stopped it there ("Zerocross Not Found Error"). So J6's
reading had been 0.93 to 1.78 degrees off. The owner saw J6 past its physical limit. When arm power
dropped, J6 relaxed by 0.835 degrees to -179.25 (counted).

2026-11-27 morning, with arm power back: a move towards centre (`joint 6 +177.9`) and a pad jog the same
way both stopped with `Collision error on axis 6` and arm power off, without J6 moving a single count; a
pad jog the other way did not move J6 either, and the jog program did not answer the stop within 0.6 s,
so the pad program ended it with Ctrl-Z. The
owner then switched arm power off, turned J6 back by hand (counted: about +3 degrees on the old counter)
and restarted the controller.

What to do about it:

- **Before homing J6, put it on its triangles** (tip to tip) and zero it there. Do not home J6 from a
  zero set by eye.
- Home J6 on its own (`scripts/a465-home 6`) after the other five, and watch it. Since 2026-11-29 the
  tool homes J6 by steps 2 and 3 of "Homing J6 from the triangles in two passes" below and nothing else:
  index step from reading -173.816, move to -3.564, xzero there; it never parks J6 near -180. J6 must be on
  its arrows and zeroed first (the tool prints a reminder, does not check or wait).
- Not built, not tested: home J6 on the index pulse near 0 instead (the home point minus 50 motor turns
  is 133 counts, -0.95 degrees), then subtract 25000 counts from the counter with a compiled program
  (`pos_axis_set`, the routine `/diag/xzero` uses). That search would have a full turn of room either way.
  It relies on exactly 500 counts per motor turn across the whole range, which was measured once (482
  from a start 18 counts past a pulse).

## Recovery with the camera (2026-11-27)

What was done on 2026-11-27 after the controller had been restarted with the arm handled by hand while
it was off. Every joint from J2 to J5 turned out to have moved in that time, which no counter shows.

**What the index step can and cannot tell.** After an index step the counter is exact apart from a whole
number of motor turns (3.6 degrees on J1 to J3, 3.564 on J4 to J6). The offset gives the fraction; only a
mark, an eye or a measurement gives the whole number. "Near the edge" means the whole number is in doubt,
and "centred" does not prove it either if the joint may have moved by more than half a turn.

**Measuring lean with the camera.** The camera looks at the arm from behind (the base's connector side),
about 7.5 degrees off the arm's back axis (measured: a 15 degree forward lean lines up with the camera's
line of sight at J1 = -7.45). From there it cannot see pitch. With the waist at +90 and -90 it sees the
arm from both sides, and half the difference between the two views is the lean:

- Elbow axis: the centre of the three screws on each elbow cap. Shoulder axis: the black end caps.
- Found: upper arm 4.3 degrees forward at a J2 reading of 0.000; forearm about 2.9 degrees back.
- After moving J2 +4.0 and J3 -2.9 and zeroing both (J2 first), the index steps gave offsets of 394 and
  691 (ideal 500), i.e. the camera zero was 0.4 and 0.7 degrees off. Good enough to pick the right pulse.

**Finding a wrist joint that is a pulse out.**

- J5: with J4 at +90 and then -90 the gripper moved 18 pixels sideways and the collar 9: a tool bent 3.6
  degrees. Its first index step had an offset of 1 (dead on the edge) and had taken the neighbouring
  pulse. Fix: move to reading -3.600 (true zero), `a465-xzero 5`, home again: offset 252 (ideal 250).
- J4: its first index step gave 473 (near the edge), and it was in fact six turns out (21.4 degrees): it
  had been dragged about 20 degrees while the wrist was turned by hand. Found by bending the tool 90
  degrees toward the camera and comparing where it points with the waist line of sight above. Fix: move
  to reading +21.386, `a465-xzero 4`, home again: offset 249 (ideal 250).
- The same fix works for any joint known to be N turns out: move to reading -N turns, zero, home.
- **J2's sign** (owner-observed 2026-11-29): a J2 move of -3.6 degrees tilted the upper arm further
  back, so + J2 tilts it forward. That day, after a controller restart, J2 homed "near the edge"
  (offset 12) and the owner saw it leaning back about 3.5 degrees: one turn out. Fix: `a465-joint 2 +3.6`
  (the mark then lined up), `a465-xzero 2`, `a465-home 2`, `a465-home 3`: offsets 502 and 500, centred.
  A "centred" result after a wrong-way move proved nothing; only the mark did.

**Readings that depend on another joint's counter.** J3's reading changes by 1% of a change in J2's
counter (0.541 for 54.03 degrees, 0.040 for 4.00). J6's reading did not change when J4's and J5's counters
were corrected.

**J6 did not move under power: a popped circuit breaker.** After the index search of 2026-11-26 ran J6
into its stop, every commanded J6 move ended with `S: Arm power is OFF` and zero counts moved: 11:38
(`Collision error on axis 6`), the pad at 11:40, 13:24 and 15:46 (a 2 degree test) on 2026-11-27. J6's
counter read +1332 on all 477 readings taken between 12:08 and 13:24 while the other joints were moving.
The signs of one joint's breaker being open, as seen here:

- Arm power comes on and the other five joints run normally.
- Any move of the dead joint: zero counts, then `S: Arm power is OFF` 2 to 3 s after the command.
- With arm power on the joint turns freely by hand and stays where it is put (the owner's twist moved
  J6 by 66 counts and it did not come back; the other joints hold to within a count).

The owner found the breaker popped (inside the controller) and reset it. After that the controller asked
for PAUSE/CONTINUE (section D), and J6 moved +2.010 of 2.000 degrees. The C500C guide says a motor
overload from a collision trips a breaker; it also says an open breaker removes arm power, which is not
what this C500 did.

**Homing J6 from the triangles in two passes (run 2026-11-27 15:55 to 15:59).** The first pass cannot
reach the -180 limit whatever the error, and measures the error; the second is the normal homing.

1. J6 on its triangles, `scripts/a465-xzero 6`.
2. Move to reading -173.816, one motor turn before the usual parking point, and run the index step by
   hand: `scripts/a465-homezc 6 --remote /tmp/homezo --local sessions/controller-files/patched/homezc-offset
   --speed 5 --time-limit 30`. Offset 251 (ideal 250): the triangle zero was one count off. (The tool
   exits with 1 on this by-hand run because the offset program prints lines; read the summary.)
3. The counter is now exactly one turn out: true zero is at reading -3.564. Move there (it stopped 2
   counts short, which does not matter), `scripts/a465-xzero 6`.
4. `scripts/a465-home 6`: offset 252 (ideal 250), centred, back at 0.000.

All six joints were then homed with status 8c47: offsets J1 505, J2 394, J3 691 (ideal 500), J4 249,
J5 252, J6 252 (ideal 250). `/conf/robot.cal` unchanged (72 bytes, sum 0xe00). The camera picture at
15:59 shows the arm upright and J6's triangles tip to tip.

## Never do

- `/tmp/calzc`, `/diag/cal`: they rewrite `/conf/robot.cal`.
- `/bin/home`, `/diag/calseek`, HOME on the panel or pendant: they drive joints into the hard stops.
- `/diag/zero` anywhere but the true zero pose.
- Connect anything serial to the rear SYSIO DB-25.
- Send `online 1` in `ash` when online is already on (the shell hangs); leave `axst` running; leave `ash`
  without answering `yes`.
- `pkill -f scripts/a465-...` from a shell (it kills the shell that runs it); use the process id.
- A go-to to a saved pose when the arm has not been homed since the last boot.

## Open questions

1. **Why J6 could not move in either direction** on 2026-11-27 after resting at its limit (collision error
   towards centre with zero counts moved; no answer the other way). It was cleared by arm power off, a
   hand turn and a controller restart; whether J6 jogs normally now is to be seen.
2. **Where J6's hard stop is** relative to the -180 limit and the home point.
3. **What makes USB devices drop at the cell.** 2026-11-26 21:12:27 the serial adapter disconnected when
   the controller restarted; 2026-11-27 11:40:16.9 the gamepad's USB link died 3 s before arm power was
   reported off. Next time: note exactly which button was pressed when, and compare with `journalctl -k`.
   A deliberate test (pad plugged in, logs running, press the same button once) would settle it.
4. Answered 2026-11-27: J6's reading does not depend on J4's or J5's counter (see "Recovery with the
   camera"). Still not explained: after that morning's restart J5 read -8.54 and J6 -8.69 with nobody
   jogging.
5. **Why arm power dropped while idle** on 2026-11-26 (118 s after a go-to, no error text).
6. Whether the index step honours `speed` beyond the speed it was started at.

## Where the details are

- [CONTROLLER.md](CONTROLLER.md): calibration file format, homing measurements, motion measurements,
  world/tool jogging, limits and aborts, file transfer.
- [TIMELINE.md](../notes/TIMELINE.md): what changed on the controller and when.
- `a465/home.py`: the homing tool (its docstring is the procedure); `scripts/a465-joint`,
  `scripts/a465-xzero`, `scripts/a465-homezc`.
- `sessions/`: where the tools write a log of every exchange with the controller, by time. The logs from the bring-up (2026-11-22 to 2026-11-28) are in `../notes/sessions/`.
