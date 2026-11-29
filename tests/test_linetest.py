"""a465/linetest.py against a fake controller: a `$` shell (cksum, w2) that answers `/tmp/linetest ...` with
scripted I/M/P/W/L lines from a tool point moving along a line (inverse kinematics from a465/model.py), and the
analysis on its own."""
import csv
import math

import numpy as np
import pytest

from a465 import calfile, linetest, model
from fake_acid import FakeClock
from test_segtest import FakeController

PROGRAM = b"linetest program bytes"
# measured on the arm 2026-11-28: counts -> the controller's own joints and world pose
MEASURED_COUNTS = (-3255, -11170, 21072, -1452, 4786, 2627)
MEASURED_JOINTS = (-11.718, -40.212, -76.261, 10.351, -34.459, -18.727)
MEASURED_WORLD = (520.228, -99.993, 349.792)
START_J = list(MEASURED_JOINTS)


def test_counts_to_joints_with_the_elbow_coupling_matches_the_controller():
    j = linetest.joints_from_counts(MEASURED_COUNTS)
    assert j == pytest.approx(MEASURED_JOINTS, abs=0.002)
    plain = [c / d for c, d in zip(MEASURED_COUNTS, calfile.COUNTS_PER_DEGREE)]
    assert abs(plain[2] - MEASURED_JOINTS[2]) > 0.3                   # without the coupling joint 3 is off by 0.4 degrees
    p, rot, _ = linetest.pose(MEASURED_COUNTS)
    assert np.linalg.norm(p - MEASURED_WORLD) < 0.5
    assert linetest.counts_from_joints(j) == list(MEASURED_COUNTS)


def test_tilt_of_the_tool_axis_from_straight_down():
    _, rot, _ = linetest.pose(MEASURED_COUNTS)
    assert linetest.tilt_deg(rot) == pytest.approx(30.0, abs=0.1)     # pitch 59.975 from the horizontal


def test_limit_ms():
    assert linetest.limit_ms(150, 1, 0) == pytest.approx(150 / 10.16 * 2000 + 3000, abs=1)
    assert linetest.limit_ms(100, 2, 500) == pytest.approx(100 / 10 * 2000 + 3000, abs=1)
    assert linetest.limit_ms(1, 10, 0) == 3020
    assert linetest.limit_ms(200, 1, 10) == 60000
    assert linetest.limit_ms(1, 10, 1016) >= 1000


# ---- a moving tool point

def ik(point, q):
    q = np.array(q, float)
    for _ in range(30):
        err = point - model.forward(q)[0]
        if np.linalg.norm(err) < 1e-4:
            break
        q = q + np.degrees(np.linalg.pinv(model.jacobian(q)[:3]) @ err)
    return q


P0 = model.forward(START_J)[0]


class LineController(FakeController):
    """/tmp/linetest: the tool moves along (dx, dy, dz) at `v` mm/s (or follows `along(ms)`), P every 100 ms."""

    def __init__(self, clock, v=25.4, along=None, bend=None, error=None, **kw):
        super().__init__(clock, has_file=False, **kw)
        self.files = {"/tmp/linetest": PROGRAM}
        self.joints = list(START_J)
        self.v, self.along, self.bend, self.err = v, along, bend, error
        self.launched = None

    def _shell(self, line):
        w = line.split()
        if w and w[0] == "/tmp/linetest":
            self.launched = w
            self._launch_line(w)
        else:
            super()._shell(line)

    def _launch_line(self, w):
        kind, dx, dy, dz, count, speed, linspd, limit = w[1], *map(int, w[2:])
        vec = np.array([dx, dy, dz], float)
        length = float(np.linalg.norm(vec))
        d = vec / length
        _, _, side, up = linetest.frame(vec)
        t0 = self.clock()
        out = []

        def say(ms, text):
            out.append([t0 + ms / 1000 + 0.05, (text + "\r\n").encode(), "program"])
        w100 = lambda p: " ".join(str(round(x * 100)) for x in [*p, 0.5, 59.975, 0.02])        # noqa: E731
        say(0, f"I {kind} {dx} {dy} {dz} {count} {speed} {linspd} {limit}")
        calls = ["ctl_get", "speed_get", "speed_set"] + (["linspd_get", "linspd_set"] if linspd else []) + ["here", "online"]
        i = 0
        for i, name in enumerate(calls):
            say(95 * (i + 1), f"M {i} {name} {95 * i} {95 * (i + 1)} 0")
            if name == "linspd_get":
                say(95 * (i + 1), "L 101600")
            if name == "here":
                say(95 * (i + 1), "W " + w100(P0))
        t_call = 95 * (len(calls) + 1) + 100
        t_call_ret = t_call + (300 if kind == "c" else 95)
        move = "moves" if kind == "s" else "cpath"
        if self.err:
            say(t_call_ret, f"M {len(calls)} {move} {t_call} {t_call_ret} {self.err}")
            say(t_call_ret, f"E {self.err} I/O error")
            self._end(out, t0, t_call_ret + 100)
            return
        say(t_call_ret, f"M {len(calls)} {move} {t_call} {t_call_ret} 0")
        start = t_call + 250                           # the tool starts to move this long after the call
        q = np.array(START_J)
        ms = 300
        end_ms = None
        while True:
            s = self.along(ms - start) if self.along else min(max((ms - start) / 1000 * self.v, 0.0), length)
            point = P0 + d * s
            if self.bend:
                point = point + side * self.bend(s)
            q = ik(point, q)
            say(ms, "P " + " ".join(str(c) for c in [ms] + linetest.counts_from_joints(q)))
            if end_ms is None and s >= length - 1e-6:
                end_ms = ms
            ms += 100
            if end_ms is not None and ms > end_ms + 500:
                break
            if ms > 60000:
                break
        n = len(calls) + 1
        end = ms + 100
        for j, name in enumerate(("robotisfinished", "finish", "here", "online", "speed_set", "ctl_rel")):
            say(end + 95 * j, f"M {n + j} {name} {end + 95 * (j - 1)} {end + 95 * j} {1 if j == 0 else 0}")
            if name == "here":
                say(end + 95 * j, "W " + w100(P0 + vec))
        say(end + 700, "done")
        self._end(out, t0, end + 800)


@pytest.fixture
def rig(tmp_path):
    clock = FakeClock()
    local = tmp_path / "linetest"
    local.write_bytes(PROGRAM)

    def go(*argv, **kw):
        ctl = LineController(clock, **kw)
        code = linetest.main(["--local", str(local), *argv], repo=str(tmp_path), open_port=lambda a: ctl,
                             clock=clock, sleep=clock.sleep, log_dir=str(tmp_path))
        go.text = "\n".join(p.read_text() for p in sorted(tmp_path.glob("*-linetest.log")))
        go.dir = tmp_path
        return code, ctl
    return go


def number(pattern, text):
    import re
    return float(re.search(pattern, text).group(1))


def test_a_clean_straight_run_measures_the_cruise_speed(rig):
    code, ctl = rig("s", "60", "-30", "0", "--speed", "2")
    assert code == 0, rig.text
    assert ctl.launched[1:8] == ["s", "60", "-30", "0", "1", "2", "0"]
    assert int(ctl.launched[8]) == linetest.limit_ms(math.hypot(60, 30), 2, 0)
    assert ctl.ctrlz == 0 and ctl.ctrle == 0
    cruise = number(r"cruise fit over (?:\d+) samples between 20 and 80 percent of [\d.]+ mm: ([\d.]+) mm/s", rig.text)
    assert cruise == pytest.approx(25.4, rel=0.01)
    assert "W difference: +60.00 -30.00 +0.00" in rig.text
    assert "difference minus requested: +0.00 +0.00 +0.00" in rig.text
    assert "library calls" in rig.text and "    index  call" in rig.text and "moves" in rig.text
    first = number(r"first more than 0.5 mm from the first sample: ([\d.]+) ms", rig.text)
    assert 250 <= first <= 400                                          # 250 ms after the call, plus 0.5 mm at 25.4 mm/s
    assert number(r"largest sideways deviation ([\d.]+) mm", rig.text) < 0.5
    assert number(r"largest vertical deviation ([\d.]+) mm", rig.text) < 0.5
    assert "cpath call took" not in rig.text and "speed through each knot" not in rig.text
    csvs = list(rig.dir.glob("*-linetest.csv"))
    assert len(csvs) == 1
    rows = list(csv.reader(csvs[0].open()))
    assert rows[0][:7] == ["ms_since_first_P", "controller_ms", "along_mm", "side_mm", "vert_mm", "speed_mm_s", "tilt_deg"]
    assert float(rows[-1][2]) == pytest.approx(math.hypot(60, 30), abs=0.1) and rows[1][0] == "0"


def test_csv_option(rig, tmp_path):
    code, ctl = rig("s", "60", "0", "0", "--csv", str(tmp_path / "mine.csv"))
    assert code == 0 and (tmp_path / "mine.csv").exists()


def test_linspd_is_passed_and_l_line_reported(rig):
    code, ctl = rig("s", "60", "0", "0", "--linspd", "250", "--speed", "3")
    assert code == 0, rig.text
    assert ctl.launched[6:8] == ["3", "250"]
    assert int(ctl.launched[8]) == linetest.limit_ms(60, 3, 250)
    assert "linspd_get returned 1016.00 mm/s" in rig.text


def test_vertical_line_has_a_frame(rig):
    length, d, side, up = linetest.frame((0, 0, -50))
    assert length == 50 and np.allclose(d, [0, 0, -1])
    assert abs(side @ d) < 1e-9 and abs(up @ d) < 1e-9 and abs(np.linalg.norm(side) - 1) < 1e-9


def test_path_run_reports_load_time_and_knots(rig):
    # 5 locations on 100 mm: knots at 20, 40, 60, 80; knot 3 is crossed at a quarter of the speed
    def along(ms):
        s = max(ms, 0) / 1000 * 25.4
        if s > 56:                                  # a slow zone 56..64 mm at 6.35 mm/s
            tz = 56 / 25.4 * 1000
            s = 56 + min(max(ms - tz, 0) / 1000 * 6.35, 8)
            if s >= 64:
                s = 64 + (ms - tz - 8 / 6.35 * 1000) / 1000 * 25.4
        return min(max(s, 0), 100)
    code, ctl = rig("c", "100", "0", "0", "--count", "5", "--speed", "2", along=along)
    assert code == 0, rig.text
    assert ctl.launched[1:8] == ["c", "100", "0", "0", "5", "2", "0"]
    assert "cpath call took 300 ms (the load time)" in rig.text
    assert "knot 1 (20.0 mm along)" in rig.text and "knot 4 (80.0 mm along)" in rig.text and "knot 5" not in rig.text
    low = int(number(r"lowest: knot (\d)", rig.text))
    assert low == 3
    assert number(r"lowest: knot 3 at ([\d.]+) percent", rig.text) < 50


def test_off_the_line_writes_ctrl_z_at_once(rig):
    code, ctl = rig("s", "100", "0", "0", bend=lambda s: 0.4 * s)               # leaves the line by 40 mm
    assert code == 1 and ctl.ctrlz == 1
    assert "OFF THE LINE" in rig.text and "Ctrl-Z WRITTEN AT ONCE" in rig.text
    assert "the controller is back at its `$` prompt" in rig.text
    dist = number(r"the tool point is ([\d.]+) mm from the segment", rig.text)
    assert 10 < dist < 14                                                        # stopped at the first sample over 10 mm


def test_max_off_option(rig):
    code, ctl = rig("s", "100", "0", "0", "--max-off", "3", bend=lambda s: 0.1 * s)
    assert code == 1 and "OFF THE LINE" in rig.text
    code, ctl = rig("s", "100", "0", "0", "--max-off", "12", bend=lambda s: 0.1 * s)
    assert code == 0 and ctl.ctrlz == 0


def test_past_the_end_writes_ctrl_z_at_once(rig):
    code, ctl = rig("s", "50", "0", "0", "--max-off", "30", along=lambda ms: max(ms, 0) / 1000 * 100.0)          # does not stop at 50
    assert code == 1 and ctl.ctrlz == 1
    assert "PAST THE END" in rig.text


def test_joint_travel_writes_ctrl_z_at_once(rig):
    code, ctl = rig("s", "100", "0", "0", "--max-joint", "2")
    assert code == 1 and ctl.ctrlz == 1
    assert "JOINT TRAVEL: joint" in rig.text and "Ctrl-Z WRITTEN AT ONCE" in rig.text


def test_time_limit_writes_ctrl_z(rig):
    code, ctl = rig("s", "100", "0", "0", "--time-limit", "1.5")
    assert code == 1 and ctl.ctrlz == 1 and "TIME LIMIT: 1.5 s" in rig.text


def test_an_e_line_is_a_failure(rig):
    code, ctl = rig("s", "60", "0", "0", error=-5)
    assert code == 1 and ctl.ctrlz == 0
    assert "E lines: E -5 I/O error" in rig.text


@pytest.mark.parametrize("argv", [
    ("x", "10", "0", "0"), ("s", "0", "0", "0"), ("s", "201", "0", "0"), ("s", "150", "150", "0"),
    ("s", "10", "0", "0", "--count", "2"), ("c", "10", "0", "0", "--count", "1"), ("c", "10", "0", "0", "--count", "65"),
    ("s", "10", "0", "0", "--speed", "0"), ("s", "10", "0", "0", "--speed", "11"),
    ("s", "10", "0", "0", "--linspd", "9"), ("s", "10", "0", "0", "--linspd", "1017"),
    ("s", "10", "0", "0", "--max-off", "0"), ("s", "10", "0", "0", "--max-joint", "91"),
])
def test_limits_refused_before_the_port(argv, tmp_path):
    local = tmp_path / "linetest"
    local.write_bytes(PROGRAM)
    opened = []
    with pytest.raises(SystemExit):
        linetest.main(["--local", str(local), *argv], repo=str(tmp_path), open_port=lambda a: opened.append(a))
    assert not opened


# ---- the analysis on its own, from synthetic P lines

def samples_along(vec, speed, every=100, extra=300, knot_slow=None):
    """[(ms, counts)] for a tool point on the line at `speed` mm/s from a start; knot_slow = (mm, mm/s, width)."""
    length, d, _, _ = linetest.frame(vec)
    out, q, ms, s = [], np.array(START_J), 0, 0.0
    while s < length + 0.01 or ms < extra:
        out.append((1000 + ms, linetest.counts_from_joints((q := ik(P0 + d * min(s, length), q)))))
        v = speed
        if knot_slow and abs(s - knot_slow[0]) < knot_slow[2]:
            v = knot_slow[1]
        s += v * every / 1000
        ms += every
        if s > length and ms > extra + 10 ** 5:
            break
    return out


def test_cruise_speed_from_synthetic_p_lines_is_25_4():
    vec = (100, 0, 0)
    rows = linetest.track(samples_along(vec, 25.4), vec)
    fit = linetest.cruise_fit(rows, 100.0)
    assert fit[0] == pytest.approx(25.4, rel=0.01)
    assert fit[1] < 0.2 and fit[2] < 0.2 and fit[3] >= 20
    assert rows[0]["ms"] == 0 and rows[0]["speed"] is None
    assert all(r["speed"] == pytest.approx(25.4, rel=0.03) for r in rows[1:-1])


def test_cruise_fit_needs_three_samples():
    vec = (100, 0, 0)
    rows = linetest.track(samples_along(vec, 25.4, every=100)[::25], vec)       # a sample per 2.5 s
    assert linetest.cruise_fit(rows, 100.0) is None
    assert linetest.cruise_fit(linetest.track(samples_along(vec, 25.4), vec), 100.0)[3] >= 3


def test_knot_table_names_the_slow_knot():
    vec = (100, 0, 0)
    rows = linetest.track(samples_along(vec, 25.4, every=50, knot_slow=(60.0, 6.35, 4.0)), vec)
    fit = linetest.cruise_fit(rows, 100.0)
    found = linetest.knots(rows, 100.0, 5, 25.4)
    assert [k[0] for k in found] == [1, 2, 3, 4]
    pct = {k[0]: k[4] for k in found}
    assert pct[3] < 40 and all(pct[k] == pytest.approx(100, abs=5) for k in (1, 2, 4))
    assert min(found, key=lambda f: f[4])[0] == 3 and fit[0] < 25.4


def test_report_from_parsed_lines():
    vec = (100, 0, 0)
    text = ["I c 100 0 0 4 2 0 8000", "M 0 here 0 95 0", "W 52000 0 35000 0 6000 0", "M 1 cpath 200 700 0",
            "W 62000 0 35000 0 6000 0", "done"]
    text += [f"P {ms} " + " ".join(map(str, c)) for ms, c in samples_along(vec, 25.4)]

    class L:
        def __init__(self):
            self.items = [linetest.classify(t) for t in text]

        def of(self, kind):
            return [g for k, g in self.items if k == kind]
    out = "\n".join(linetest.report(L(), "c", vec, 4))
    assert "cpath call took 500 ms" in out and "lowest: knot" in out
    assert "W difference: +100.00 +0.00 +0.00" in out
