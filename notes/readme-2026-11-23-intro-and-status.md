# Old README: opening and status (2026-11-23)

This is the opening of the project's first README, kept as it was when the front page was rewritten on 2026-11-28 (the title line is changed to this heading; the links point to where the sections now live). The current status is in the [README](../README.md) and [docs/ROADMAP.md](../docs/ROADMAP.md).

Control stack, notes, manuals and terminal sessions for a CRS A465 six-axis arm on
a C500C controller (T475 configuration: extra axis outputs for a track and a
carousel), worked from a Linux dev box.

## Status (2026-11-23)

- **Web interface + REST API + PS4 controller: working against a mock robot.**
  The mock uses the real arm's dimensions, joint ranges, speeds and accelerations.
- **The real controller answers over serial (since 2026-11-23): 38400 baud, 8N1,**
  `/dev/ttyUSB0`. Reading its state works, and so does joint jogging with a proven stop.
  The built-in home search runs the waist into its end stop; homing on the encoder index pulse
  works (all six joints, 2026-11-24). See [Homing that works](2026-11-real-controller-findings.md#homing-that-works) and
  [The real controller: what has been measured](2026-11-real-controller-findings.md#the-real-controller-what-has-been-measured).
- Manuals gathered and searchable (see [docs/SOURCES.md](../docs/SOURCES.md)).
- **Day-to-day operation, how homing and calibration really work on this arm, recovery and the open
  problems: [docs/WORKFLOW.md](../docs/WORKFLOW.md). Read that first.**

