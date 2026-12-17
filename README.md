# crs-a465

Software for bringing a CRS A465 six-axis robot arm and its C500 controller back to life, written
on a Linux machine. It has a Python package (`a465/`), command line tools (`scripts/`), a web
interface with a simulated arm, a way to compile and run programs on the controller, and the written
record of what was measured on the real arm.

## Safety

This software can drive a real industrial robot. Moves can be fast and can hit things or people.

- Stand at the E-stop for any run on the real arm.
- Read [docs/WORKFLOW.md](docs/WORKFLOW.md) before touching the arm. It covers switching on, homing,
  recovery and the list of things never to do.
- Never connect a serial device to the controller's rear-panel SYSIO DB-25. It carries 24 V I/O and
  can damage both ends. The serial port is the DB-25 behind the front panel door.
- Everything that moves the arm from the web page or the pad is a jog that expires, so if the sender
  stops, the arm stops. There is no login and no single-operator lock yet.
- The simulated arm (the default for the web server) moves nothing real.

## The hardware

- Arm: CRS A465, six joints, built in 1997. Link lengths are 330.2 / 304.8 / 330.2 / 76.2 mm.
- Controller: CRS C500 running CROS 1.16.471 (a C500C guide and a T475 track configuration are in
  the manuals; the track and the carousel are not assembled on this unit).
- Connection: RS-232 at 38400 baud, 8N1, no handshake, to the DB-25 behind the front panel door,
  through a USB serial adapter (a Prolific PL2303 type, seen as `/dev/ttyUSB0`).
- Gripper: air operated. [docs/PNEUMATICS.md](docs/PNEUMATICS.md) lists the fittings still to find.
- Optional: a PlayStation 4 controller for jogging, and a bench camera for locating the arm and parts.

## Status (2026-11-28)

What works on the real arm:

- Reading the controller's state over serial, and joint jogging with a proven stop (since 2026-11-23).
- Homing. The built-in `home` does not work on this arm, so homing uses the encoder index pulse,
  six joints, with `scripts/a465-home` (since 2026-11-24).
- Copying files off the controller and putting files on it, each verified by the controller's checksum.
- Compiling RAPL-3 programs on the PC with CRS's own compiler run inside an emulator, and running them
  on the controller (2026-11-26).
- World and tool frame jogging from the pad through our own controller program `jogd-c`
  (2026-11-26), saved poses and go-to moves.
- Timed straight-line moves and continuous paths measured on the controller (2026-11-28).

What is simulated only: the web page, its 3D view and the pick-and-place planner drive a mock arm that
uses the real arm's dimensions, joint ranges, speeds and accelerations.

Not done yet: the web page showing the real arm, a path planner around the table, camera calibration
on the real camera, and the gripper air. The full list is in [docs/ROADMAP.md](docs/ROADMAP.md).

## What you need

- Linux with Python 3 and `sudo apt install python3-aiohttp python3-evdev python3-numpy python3-serial python3-unicorn`
  (`python3-unicorn` is only for the compiler).
- To use the simulated arm, nothing else.
- To use the real arm: the arm, the controller, the serial adapter and cable (how one was made is in
  [docs/USAGE.md](docs/USAGE.md)), and someone at the E-stop.

## Quick start (simulated arm, nothing moves)

```sh
python3 -m a465.server              # web page at http://HOST:8465
```

The page has a live 3D view, jog buttons, the pick-and-place planner and the controller's state.
A PS4 controller works too. Details, the REST API and the pad's button map are in
[docs/USAGE.md](docs/USAGE.md).

## Tests

```sh
python3 -m pytest -q
```

The tests use stand-ins for the controller and do not need hardware. As of 2026-11-28 they give
1463 passed, 1 skipped, in about four minutes. A few tests skip when the git-ignored copies of the
controller's own programs (`sessions/controller-files/`) are absent.

## Map of the repository

| Path | What is in it |
|---|---|
| `a465/` | The Python package: arm model, simulator, planner, web server and page, serial console driver, homing, file transfer, RAPL-3 compiler tooling, camera calibration |
| `scripts/` | Command line tools, all named `a465-*` plus `serial-probe`, `pair-gamepad` and `fetch-manuals.sh` |
| `tests/` | The pytest suite and a fake controller |
| `docs/` | Reference documents, indexed in [docs/README.md](docs/README.md) |
| `notes/` | The dated working record: timeline, findings, and the raw session logs. Indexed in [notes/README.md](notes/README.md) |
| `docs/wiring/` | C500 GPIO wiring sheet (HTML and PDF) and photos of the controller and arm base connectors; see [docs/README.md](docs/README.md) |
| `controller/` | Verified copies of the controller's own files, and the programs we built for it (`controller/programs/`) |
| `vendor/crs/` | CRS Robotics' compiler files, kept only for `scripts/a465-r3c`. They are CRS's, not ours |
| `systemd/`, `udev/` | A user service for the web server, and a rule that lets the server read the pad's motion sensor |
| `sessions/` | Where the tools write new run logs. Not committed; see [sessions/README.md](sessions/README.md) |

Vendor manuals are not committed. `scripts/fetch-manuals.sh` downloads them from the list in
`docs/manuals.tsv` and builds searchable text in `docs/text/`.

## Where to read next

- [docs/WORKFLOW.md](docs/WORKFLOW.md): running the arm day to day, and recovery. Start here for the real arm.
- [docs/USAGE.md](docs/USAGE.md): web interface, simulated arm, REST API, PS4 controller, serial connection and cable.
- [docs/CONTROLLER.md](docs/CONTROLLER.md): the controller's files, calibration file, homing, and motion measurements.
- [docs/ROADMAP.md](docs/ROADMAP.md): what is done and what is wanted.
- [notes/2026-11-real-controller-findings.md](notes/2026-11-real-controller-findings.md): the first measurements on the real controller.
- [notes/TIMELINE.md](notes/TIMELINE.md): a forensic timeline of what the controller recorded.

## Licence

[PolyForm Noncommercial License 1.0.0](LICENSE.md). In short: free to use, change and share for
hobby projects, personal study, research and other noncommercial purposes; not for making money.
Read the licence for the exact terms.

Required Notice: Copyright 2026 og-buzz (https://github.com/og-buzz/CRS465)

The files in `vendor/crs/` and the copies of the controller's own files in `controller/backup-2026-11-23/`
belong to CRS Robotics and are not covered by this licence.
