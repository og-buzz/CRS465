# notes

The working record of the bring-up, kept as it was written. It is not reference documentation and it
is not edited to match later findings: where a note and a document in [../docs/](../docs/README.md)
disagree, the document is newer. The only changes made when files were moved here were to links and
file paths.

| Path | What it is |
|---|---|
| [TIMELINE.md](TIMELINE.md) | A forensic timeline of what the controller recorded, built 2026-11-23 |
| [2026-11-real-controller-findings.md](2026-11-real-controller-findings.md) | The first README's measurements on the real controller (2026-11-23 to 2026-11-25): serial line, homing on the index pulse, tools |
| [readme-2026-11-23-intro-and-status.md](readme-2026-11-23-intro-and-status.md) | The first README's opening and status section |
| [sessions/](sessions/) | Raw logs of every run against the controller, 2026-11-22 to 2026-11-28 (`.log`, `.csv`, `zero-reference.txt`). The tools write new logs to the top-level `sessions/` |
| [misc/](misc/) | Placeholder files from the old top level |

Log names are `<date>_<time>-<tool>.log`. Many hold every byte exchanged with the controller, so they
contain host paths and similar local details.
