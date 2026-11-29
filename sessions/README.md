# sessions/

The tools in `scripts/` write a log of every run here, named `<date>_<time>-<tool>.log` (some also
write a `.csv`). Every byte exchanged with the controller is in them.

New files in this folder are not committed: `.gitignore` ignores everything here except this README.
`sessions/controller-files/` and `sessions/controller-strings/` hold copies of the controller's own
programs for study; they are the maker's code and are also git-ignored. Some tools and tests use
`sessions/controller-files/` as a default location, so keep that name.

The historical logs from the bring-up (2026-11-22 onward) are kept unedited in
[`notes/sessions/`](../notes/sessions/).
