"""a465/pathtest.py against a fake controller: a `$` shell (cksum, w2) that answers `/tmp/pathtest ...` with the
program's console protocol (I, N, K n per location line, R, the byte g) and then scripted M/P/W/L lines from a tool
point that follows the received locations (inverse kinematics from a465/pathplan.py), and the pieces on their own."""
import csv
import math
import re

import numpy as np
import pytest

from a465 import calfile, model, pathplan as pp, pathprog, pathtest
from fake_acid import FakeClock
from test_segtest import FakeController

PROGRAM = b"pathtest program bytes"
START_J = [-11.718, -40.212, -76.261, 10.351, -34.459, -18.727]       # measured on the arm 2026-11-28
OFFSET = np.array([0.3, -0.2, 0.25])           # controller's world minus the model's, mm (0.2 to 0.4 measured)
SQUARE = "50,0,0;0,50,0;-50,0,0;0,-50,0;50,0,0"        # five legs: the corners are the four turns between them


def model_pose():
    return pp.pose_from_joints(START_J)


def controller_world():
    w = list(pp.pose_to_world(model_pose()))
    return [round(w[0] + OFFSET[0], 3), round(w[1] + OFFSET[1], 3), round(w[2] + OFFSET[2], 3)] + [round(v, 3) for v in w[3:]]


def world_pulses(joints):
    return calfile.degrees_to_counts(joints)


class PathController(FakeController):
    """/tmp/pathtest: the protocol, then the tool moves through the received locations at `v` mm/s, P every 100 ms.

    Faults: wrong_k = n answers K n+1 to line n; error_at = n answers line n with an E line; silent_at = n never
    answers line n; junk_after_r prints this text right after R; bend(s) adds mm sideways (model y) at distance s;
    drift = (joint, deg per s) moves a joint besides."""

    def __init__(self, clock, v=20.0, wrong_k=None, error_at=None, silent_at=None, junk_after_r=None, bend=None,
                 drift=None, no_r=False, **kw):
        super().__init__(clock, has_file=False, **kw)
        self.files = {"/tmp/pathtest": PROGRAM}
        self.joints = list(START_J)
        self.v, self.wrong_k, self.error_at, self.silent_at = v, wrong_k, error_at, silent_at
        self.junk_after_r, self.bend, self.drift, self.no_r = junk_after_r, bend, drift, no_r
        self.launched = None
        self.mode = None                 # None, "locs", "go", "run"
        self.expect = 0
        self.locs = []                   # the received lines, as integers
        self.recv_times = []             # clock at each location line's arrival
        self.r_time = self.go_time = None
        self.go_seen = False
        self.other_byte = None
        self.pending = b""

    def _shell(self, line):
        w = line.split()
        if w and w[0] == "/tmp/pathtest":
            self.launched = w
            self.stuck = True
            self.args = [int(x) for x in w[1:6]]
            self.mode = "locs"
            self.expect = self.args[0]
            self._prog(0.05, f"I {' '.join(w[1:6])}\r\nN\r\n")
        elif w and w[0] == "w2":
            wx = controller_world()
            j = self.joints
            cpd = calfile.COUNTS_PER_DEGREE
            counts = world_pulses(j)
            self._put(("\r\nActual Position :\r\n          Axis 1/7   Axis 2/8     Axis 3     Axis 4     Axis 5     Axis 6\r\n"
                       f"PULSES  {' '.join(f'{c:+10d}' for c in counts)}\r\n          +0 +0\r\n"
                       f"JOINTS  {' '.join(f'{x:10.3f}' for x in j)}\r\n             0.000      0.000\r\n\r\n"
                       "          X/TrackX   Y/TrackY          Z      Z-Rot      Y-Rot      X-Rot\r\n"
                       f"WORLD  {' '.join(f'{x:10.3f}' for x in wx)}\r\n             0.000      0.000\r\n$ ").encode(), 0.2)
        else:
            super()._shell(line)

    def _prog(self, delay, text):
        self.out.append([self.clock() + delay, text.encode(), "program"])

    def write(self, data):
        for b in data:
            if b in (0x1A, 0x05) or self.mode is None:
                if b == 0x1A:
                    was = self.mode
                    super().write(bytes([b]))
                    self.mode = None
                    self.stuck = False
                    if was in ("run", "go", "locs"):
                        self.out.append([self.clock() + 0.2, b"A abort\r\n", "program"])
                else:
                    super().write(bytes([b]))
                continue
            self.sent.append(bytes([b]))
            if self.mode == "locs":
                if b == 0x0D:
                    self._location(self.pending.decode())
                    self.pending = b""
                else:
                    self.pending += bytes([b])
            elif self.mode == "go":
                if b == 0x0A:
                    continue
                if b == ord("g"):
                    self.go_seen = True
                    self.go_time = self.clock()
                    self.mode = "run"
                    self._run()
                else:
                    self.other_byte = b
                    self.mode = None
                    self.stuck = False
                    self._prog(0.05, "Q\r\n")
                    self._prog(0.1, "$ ")

    def _location(self, text):
        n = len(self.locs) + 1
        self.recv_times.append(self.clock())
        self.locs.append([int(x) for x in text.split()])
        if self.error_at == n:
            self._prog(0.05, "E -22 bad location line\r\n")
            self._prog(0.1, "$ ")
            self.mode = None
            self.stuck = False
            return
        if self.silent_at == n:
            return
        k = n + 1 if self.wrong_k == n else n
        self._prog(0.05, f"K {k}\r\n")
        if n == self.expect:
            self.mode = "go"
            if not self.no_r:
                self._prog(0.1, "R\r\n")
                self.r_time = self.clock() + 0.1
                if self.junk_after_r:
                    self._prog(0.1, self.junk_after_r + "\r\n")

    def _run(self):
        cpd = calfile.COUNTS_PER_DEGREE
        approach, speed, linspd, limit = self.args[3], self.args[1], self.args[2], self.args[4]
        t0 = self.clock()
        out = []

        def say(ms, text):
            out.append([t0 + ms / 1000 + 0.05, (text + "\r\n").encode(), "program"])
        w100 = lambda p: " ".join(str(int(round(x * 100))) for x in p)               # noqa: E731
        start_pose = model_pose()
        start_w = list(controller_world())
        calls = ["ctl_get", "speed_get", "speed_set"] + (["linspd_get", "linspd_set"] if linspd else []) + ["here"]
        i = 0
        for i, name in enumerate(calls):
            say(95 * (i + 1), f"M {i} {name} {95 * i} {95 * (i + 1)} 0")
            if name == "linspd_get":
                say(95 * (i + 1), "L 101600")
            if name == "here":
                say(95 * (i + 1), "W " + w100(start_w))
        n = len(calls)
        say(95 * n + 95, f"M {n} online {95 * n} {95 * n + 95} 0")
        n += 1
        t = 95 * n + 100                                     # the first P line: the arm is at the start
        way = [np.array(start_w[:3])] + [np.array(loc[:3]) / 100.0 for loc in self.locs]
        way = [p - OFFSET for p in way]                       # into the model's frame
        rot = start_pose.rot
        poly = np.array(way)
        seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        total = float(cum[-1])
        ms_p = t
        q = np.array(START_J)
        move_start = t + 100
        if approach:
            say(move_start - 100 + 50, f"M {n} moves {move_start - 100} {move_start - 5} 0")
        for k in range(3):
            say(move_start + 100 * k, f"M {n + 1 + k} robotisfinished {move_start + 100 * k - 95} {move_start + 100 * k} 0")
        s_ms = 0
        last = None
        while True:
            s = min(max((ms_p - t - 100) / 1000 * self.v, 0.0), total)
            point = np.array([np.interp(s, cum, poly[:, c]) for c in range(3)])
            if self.bend:
                point = point + np.array([0.0, self.bend(s), 0.0])
            res = pp.ik(pp.Pose(point, rot), q)
            q = np.array(res.joints)
            counts = calfile.degrees_to_counts(q)
            if self.drift:
                counts = list(counts)
                counts[self.drift[0] - 1] += round(self.drift[1] * (ms_p - t) / 1000 * cpd[self.drift[0] - 1])
            say(ms_p, "P " + " ".join(str(c) for c in [ms_p] + list(counts)))
            if s >= total - 1e-9 and last is None:
                last = ms_p
            ms_p += 100
            if last is not None and ms_p > last + 400:
                break
        end = ms_p + 100
        say(t + 120, f"M {n + 4} finish {t + 20} {t + 120} 0") if approach else None
        say(t + 130, "W " + " ".join(str(v) for v in self.locs[0])) if approach else None
        say(t + 300, f"M {n + 5} cpath {t + 200} {t + 500} 0")
        say(end, f"M {n + 6} robotisfinished {end - 95} {end} 1")
        say(end + 95, f"M {n + 7} finish {end} {end + 95} 0")
        say(end + 190, f"M {n + 8} here {end + 95} {end + 190} 0")
        say(end + 190, "W " + " ".join(str(v) for v in self.locs[-1]))
        say(end + 285, f"M {n + 9} ctl_rel {end + 190} {end + 285} 0")
        say(end + 400, "done")
        self.out += out
        self.out.append([t0 + (end + 500) / 1000, b"$ ", "program"])
        self.stuck = False


@pytest.fixture
def rig(tmp_path):
    clock = FakeClock()
    local = tmp_path / "pathtest"
    local.write_bytes(PROGRAM)

    def go(*argv, **kw):
        ctl = PathController(clock, **kw)
        code = pathtest.main([*argv, "--local", str(local)], repo=str(tmp_path), open_port=lambda a: ctl,
                             clock=clock, sleep=clock.sleep, log_dir=str(tmp_path))
        go.text = "\n".join(p.read_text() for p in sorted(tmp_path.glob("*-pathtest.log")))
        go.dir = tmp_path
        return code, ctl
    return go


def number(pattern, text):
    return float(re.search(pattern, text).group(1))


def sent_text(ctl):
    return b"".join(ctl.sent)


# ---- argument parsing

def parse(*argv):
    return pathtest.parse_args(list(argv), ".")


def test_line_arguments_and_defaults():
    a = parse("line", "100", "-20", "0.5")
    assert (a.shape, a.dx, a.dy, a.dz) == ("line", 100, -20, 0.5)
    assert (a.spacing, a.speed, a.linspd, a.approach, a.tilt) == (5.0, 2, 0, 1, "fixed")
    assert (a.max_off, a.max_joint, a.time_limit, a.csv, a.dry) == (8.0, 60.0, None, None, False)
    assert (a.remote, a.corner_radius, a.turn_over, a.z_wave) == ("/tmp/pathtest", 0.0, 0.0, None)
    assert a.local.endswith("controller/programs/pathtest")


def test_poly_arguments_with_a_leading_minus_and_every_option():
    a = parse("poly", "-50,0,0;0,50,0; 0,0,-10", "--spacing", "2.5", "--speed", "3", "--linspd", "400", "--approach", "0",
              "--tilt", "follow", "--turn-over", "6", "--corner-radius", "10", "--z-wave", "-1.5,40", "--max-off", "4",
              "--max-joint", "30", "--time-limit", "90", "--csv", "x.csv", "--dry", "--remote", "/tmp/p2", "--port", "/dev/x")
    assert a.legs == [(-50, 0, 0), (0, 50, 0), (0, 0, -10)]
    assert (a.spacing, a.speed, a.linspd, a.approach, a.tilt) == (2.5, 3, 400, 0, "follow")
    assert (a.turn_over, a.corner_radius, a.z_wave, a.max_off, a.max_joint) == (6, 10, (-1.5, 40), 4, 30)
    assert (a.time_limit, a.csv, a.dry, a.remote, a.port) == (90, "x.csv", True, "/tmp/p2", "/dev/x")


def test_arc_arguments_with_a_negative_sweep():
    a = parse("arc", "0", "-40", "-90")
    assert (a.shape, a.cx, a.cy, a.sweep) == ("arc", 0, -40, -90)
    assert parse("arc", "30", "0", "360").sweep == 360


@pytest.mark.parametrize("argv", [
    (), ("line", "0", "0", "0"), ("line", "1", "2"), ("poly", "1,2"), ("poly", "1,2,3;0,0,0"), ("poly", ""), ("arc", "0", "0", "90"),
    ("arc", "10", "0", "0"), ("arc", "10", "0", "361"), ("line", "10", "0", "0", "--speed", "0"),
    ("line", "10", "0", "0", "--speed", "11"), ("line", "10", "0", "0", "--linspd", "9"), ("line", "10", "0", "0", "--linspd", "1017"),
    ("line", "10", "0", "0", "--approach", "2"), ("line", "10", "0", "0", "--tilt", "up"), ("line", "10", "0", "0", "--spacing", "0"),
    ("line", "10", "0", "0", "--max-off", "0"), ("line", "10", "0", "0", "--max-off", "51"),
    ("line", "10", "0", "0", "--max-joint", "91"), ("line", "10", "0", "0", "--time-limit", "0"),
    ("line", "10", "0", "0", "--time-limit", "301"), ("line", "10", "0", "0", "--z-wave", "1"),
    ("line", "10", "0", "0", "--z-wave", "1,0"), ("line", "10", "0", "0", "--corner-radius", "5"),
    ("line", "10", "0", "0", "--remote", "/tmp/a b"), ("line", "10", "0", "0", "--local", "/nonexistent/pathtest"),
    ("poly", "10,0,0;0,10,0", "--corner-radius", "-1"),
])
def test_arguments_refused_before_the_port(argv, tmp_path):
    opened = []
    with pytest.raises(SystemExit):
        pathtest.main(list(argv), repo=str(tmp_path), open_port=lambda a: opened.append(a))
    assert not opened


# ---- the pieces

def test_parse_world_reads_the_row_with_six_numbers_or_the_next_line():
    row = "WORLD      525.260    -75.020    350.090     -0.011     -0.029   -143.001\r\n             0.000      0.000\r\n"
    assert pathtest.parse_world("x\r\n" + row) == [525.26, -75.02, 350.09, -0.011, -0.029, -143.001]
    layout2 = "WORLD         (mm)       (mm)       (mm)      (deg)      (deg)      (deg)\r\n   1.0 2.0 3.0 4.0 5.0 6.0\r\n  0 0\r\n"
    assert pathtest.parse_world(layout2) == [1, 2, 3, 4, 5, 6]
    assert pathtest.parse_world("JOINTS 1 2 3 4 5 6\r\n") is None


def test_program_limits_each_refusal():
    start = (50000, 0, 40000, 0, 0, 0)
    ok = [(50000 + 500 * k, 0, 40000, 0, 0, 0) for k in range(1, 5)]
    assert pathtest.program_limits(start, ok) == []
    assert any("2 to" in r for r in pathtest.program_limits(start, ok[:1]))
    assert any("2 to" in r for r in pathtest.program_limits(start, [ok[0]] * (pathprog.MAXPTS + 1)))
    far = [(50000 + 5000 * k, 0, 40000, 0, 0, 0) for k in range(1, 8)]               # 50 mm steps, 350 mm out
    assert any("from the start" in r for r in pathtest.program_limits(start, far))
    assert not any("step" in r for r in pathtest.program_limits(start, far))
    jump = [(50000, 0, 40000, 0, 0, 0), (50000, 6001, 40000, 0, 0, 0)]
    assert any("step into location 2 is 60.0" in r for r in pathtest.program_limits(start, jump))
    assert pathtest.program_limits(start, [(50000, 0, 40000, 0, 0, 0), (50000, 6000, 40000, 0, 0, 0)]) == []
    assert any("outside" in r for r in pathtest.program_limits(start, [(50000, 0, 40000, 0, 0, 0), (50000, 0, 120000, 0, 0, 0)]))


def test_limit_ms_and_tip_speed():
    assert pathtest.tip_speed(2, 0) == pytest.approx(20.32)
    assert pathtest.tip_speed(3, 400) == 12.0
    assert pathtest.limit_ms(100, 2, 0) == round(100 / 20.32 * 2000 + 3000)


def test_distance_to_a_polyline():
    d = pathtest.Distance([[0, 0, 0], [10, 0, 0], [10, 10, 0]])
    assert d(np.array([5.0, 3.0, 0.0])) == pytest.approx(3.0)
    assert d(np.array([12.0, 5.0, 0.0])) == pytest.approx(2.0)
    assert d(np.array([-4.0, 0.0, 3.0])) == pytest.approx(5.0)


# ---- the start pose comes from the WORLD row

def test_dry_run_reads_the_world_row_plans_from_it_and_starts_nothing(rig):
    code, ctl = rig("line", "60", "0", "0", "--dry", "--spacing", "10")
    assert code == 0, rig.text
    assert ctl.launched is None and b"/tmp/pathtest " not in sent_text(ctl) and not ctl.go_seen
    w = controller_world()
    first = number(r"first location: (-?[\d.]+) ", rig.text)
    assert first == pytest.approx(w[0] + 10, abs=0.011)                        # the controller's x, not the model's
    assert first != pytest.approx(model_pose().pos[0] + 10, abs=0.1)
    last = re.search(r"last location:  (\S+) (\S+) (\S+)", rig.text)
    assert float(last.group(1)) == pytest.approx(w[0] + 60, abs=0.011)
    assert float(last.group(2)) == pytest.approx(w[1], abs=0.011) and float(last.group(3)) == pytest.approx(w[2], abs=0.011)
    assert "plan: 6 locations, length 60.0 mm, 0 corners" in rig.text
    assert "preflight: smallest joint limit margin" in rig.text and "largest joint step" in rig.text
    assert "fastest joint: joint" in rig.text and "singularity measure" in rig.text
    assert "dry run" in rig.text and "Nothing was started" in rig.text


def test_preflight_refusal_exits_2_and_starts_nothing(rig):
    code, ctl = rig("line", "250", "0", "0", "--spacing", "30")      # joint 3 would have to jump
    assert code == 2 and ctl.launched is None and not ctl.go_seen
    assert "REFUSED: " in rig.text and "joint 3 changes" in rig.text and "Nothing was started" in rig.text


def test_reach_refusal_exits_2(rig):
    code, ctl = rig("line", "310", "0", "0", "--spacing", "30", "--dry")
    assert code == 2 and ctl.launched is None
    assert "from the start (the program refuses more than 300 mm)" in rig.text or "REFUSED" in rig.text


def test_step_refusal_exits_2(rig):
    code, ctl = rig("line", "200", "0", "0", "--spacing", "70", "--dry")
    assert code == 2 and ctl.launched is None
    assert "the step into location 1 is 70.0 mm" in rig.text or "REFUSED" in rig.text


def test_count_refusal_exits_2(rig):
    code, ctl = rig("line", "1", "0", "0", "--spacing", "5", "--dry")                # one location
    assert code == 2 and ctl.launched is None and "1 locations; the program takes 2 to 256" in rig.text
    code, ctl = rig("line", "290", "0", "0", "--spacing", "1", "--dry")              # 290 locations
    assert code == 2 and ctl.launched is None and "290 locations; the program takes 2 to 256" in rig.text


def test_a_path_too_long_for_the_polling_limit_exits_2(rig):
    code, ctl = rig("line", "100", "0", "0", "--spacing", "20", "--speed", "1", "--linspd", "10", "--dry")
    assert code == 2 and "polling limit" in rig.text and ctl.launched is None


def test_unplannable_path_exits_2(rig):
    code, ctl = rig("poly", "20,0,0;0,20,0", "--corner-radius", "50", "--dry")
    assert code == 2 and "cannot be planned" in rig.text and ctl.launched is None


# ---- a normal run

def test_a_clean_line_run(rig):
    code, ctl = rig("line", "60", "0", "0", "--spacing", "10", "--speed", "2")
    assert code == 0, rig.text
    assert ctl.launched[1:5] == ["6", "2", "0", "1"]
    assert int(ctl.launched[5]) == pathtest.limit_ms(60, 2, 0)
    assert ctl.ctrlz == 0 and ctl.go_seen
    w = controller_world()
    want = [round(v * 100) for v in (w[0] + 10 * k for k in range(1, 7))]
    assert [loc[0] for loc in ctl.locs] == want
    assert "`done` seen: yes; prompt back: yes; g sent: yes; Ctrl-Z sent: no" in rig.text
    assert "E lines: none" in rig.text and "A lines: none" in rig.text
    assert "pathtest: " in rig.text and "cruise" in rig.text and "largest off-path distance" in rig.text
    assert "largest orientation error" in rig.text
    assert number(r"cruise ([\d.]+) mm/s over s", rig.text) == pytest.approx(20.0, rel=0.05)
    assert "cpath call blocked 300 ms" in rig.text
    assert "approach move took" in rig.text
    assert "last W minus last planned:    +0.00 +0.00 +0.00 +0.00 +0.00 +0.00" in rig.text
    assert "robotisfinished rows with result 0 left out" in rig.text
    shown = [ln for ln in rig.text.split("\n") if re.match(r"\s+\d+  robotisfinished", ln)]
    assert len(shown) == 1 and shown[0].split()[-1] == "1"


def test_without_approach_there_is_no_approach_line(rig):
    code, ctl = rig("line", "60", "0", "0", "--spacing", "10", "--approach", "0")
    assert code == 0, rig.text
    assert ctl.launched[4] == "0" and "approach move" not in rig.text


def test_linspd_is_passed_and_the_l_line_reported(rig):
    code, ctl = rig("line", "60", "0", "0", "--spacing", "10", "--linspd", "500", "--speed", "4", v=20.0)
    assert code == 0, rig.text
    assert ctl.launched[2:4] == ["4", "500"]
    assert int(ctl.launched[5]) == pathtest.limit_ms(60, 4, 500)
    assert "linspd_get returned 1016.00 mm/s" in rig.text


def test_the_lines_sent_are_the_planned_hundredths_each_after_the_previous_k(rig):
    code, ctl = rig("poly", "40,0,0;0,40,0", "--spacing", "10")
    assert code == 0, rig.text
    start = pp.world_to_pose(controller_world())
    plan = pp.polyline(start, [(40, 0, 0), (0, 40, 0)], 10)
    assert ctl.locs == [list(pp.pose_to_hundredths(p)) for p in plan.poses]
    assert len(ctl.locs) == 8
    assert sent_text(ctl).count(b"\r") >= 8
    gaps = [b - a for a, b in zip(ctl.recv_times, ctl.recv_times[1:])]
    assert all(g >= 0.05 for g in gaps)                        # the K (50 ms after the line) was read before the next line


def test_g_is_sent_only_after_r(rig):
    code, ctl = rig("line", "40", "0", "0", "--spacing", "10")
    assert code == 0 and ctl.go_seen
    assert ctl.go_time >= ctl.r_time
    assert sent_text(ctl).index(b"g") > sent_text(ctl).rindex(b"\r", 0, sent_text(ctl).index(b"g"))
    assert len(ctl.locs) == 4


def test_a_square_with_sharp_corners_reports_four_corners(rig):
    code, ctl = rig("poly", SQUARE, "--spacing", "10", "--speed", "3", "--csv", "")
    assert code == 0, rig.text
    assert "plan: 25 locations, length 250.0 mm, 4 corners" in rig.text
    assert len(re.findall(r"^corner \d at s = ", rig.text, re.M)) == 4
    assert number(r"largest off-path distance ([\d.]+) mm", rig.text) < 0.2
    assert number(r"largest orientation error ([\d.]+) deg", rig.text) < 0.2


def test_the_frame_shift_removes_the_controller_model_difference(rig):
    """The controller's world differs from the model's by about 0.45 mm; the samples follow the plan in the model's
    frame, so the off-path distance is near zero, and it would not be without the shift."""
    code, ctl = rig("line", "60", "0", "0", "--spacing", "10")
    assert code == 0, rig.text
    assert np.linalg.norm(OFFSET) > 0.4
    assert number(r"largest off-path distance ([\d.]+) mm", rig.text) < 0.05
    moved = [float(v) for v in re.search(r"the plan is moved by ([+-][\d.]+) ([+-][\d.]+) ([+-][\d.]+) mm", rig.text).groups()]
    assert moved == pytest.approx(list(-OFFSET), abs=0.02)             # the model's tool point minus the plan's start


def test_unshifted_plan_would_show_the_offset():
    start = pp.world_to_pose(controller_world())
    plan = pp.line(start, (60, 0, 0), 10)
    pts = [model_pose().pos + np.array([k, 0, 0]) for k in (0, 20, 40, 60)]
    d = pathtest.Distance(plan.dense_pos)
    assert max(d(p) for p in pts) > 0.3
    shifted = pathtest.shifted_plan(plan, pts[0] - plan.dense_pos[0])
    d2 = pathtest.Distance(shifted.dense_pos)
    assert max(d2(p) for p in pts) < 1e-6
    assert shifted.corners == plan.corners and shifted.poses is plan.poses


def test_an_arc_run(rig):
    code, ctl = rig("arc", "0", "30", "90", "--spacing", "8")
    assert code == 0, rig.text
    assert "plan:" in rig.text and "0 corners" in rig.text
    assert number(r"largest off-path distance ([\d.]+) mm", rig.text) < 0.3


# ---- the csv

def test_csv_default_next_to_the_log_and_option(rig, tmp_path):
    code, ctl = rig("line", "40", "0", "0", "--spacing", "10")
    assert code == 0
    csvs = list(rig.dir.glob("*-pathtest.csv"))
    assert len(csvs) == 1
    rows = list(csv.reader(csvs[0].open()))
    assert rows[0][:5] == ["ms_since_first_P", "controller_ms", "s_mm", "off_mm", "vert_mm"]
    assert rows[1][0] == "0" and float(rows[-1][2]) == pytest.approx(40, abs=0.5) and len(rows) > 10
    mine = tmp_path / "mine.csv"
    code, ctl = rig("line", "40", "0", "0", "--spacing", "10", "--csv", str(mine))
    assert code == 0 and mine.exists()


# ---- the exchange before g

def test_a_wrong_k_sends_no_g_and_ctrl_z(rig):
    code, ctl = rig("line", "40", "0", "0", "--spacing", "10", wrong_k=2)
    assert code == 1 and not ctl.go_seen and ctl.ctrlz == 1
    assert "after location 2 the program answered K 3" in rig.text and "The arm has not moved" in rig.text
    assert len(ctl.locs) == 2                                   # nothing more was sent
    assert "the controller is back at its `$` prompt" in rig.text


def test_an_e_line_sends_no_g(rig):
    code, ctl = rig("line", "40", "0", "0", "--spacing", "10", error_at=3)
    assert code == 1 and not ctl.go_seen and ctl.ctrlz == 0 and ctl.other_byte is None
    assert "E -22 bad location line while waiting for `K 3` after location 3" in rig.text
    assert len(ctl.locs) == 3 and "prompt back: yes" in rig.text
    assert "E lines: E -22 bad location line" in rig.text


def test_a_timeout_sends_no_g_and_ctrl_z(rig):
    code, ctl = rig("line", "40", "0", "0", "--spacing", "10", silent_at=2)
    assert code == 1 and not ctl.go_seen and ctl.ctrlz == 1
    assert "timeout waiting for `K 2` after location 2" in rig.text
    assert len(ctl.locs) == 2


def test_a_missing_r_sends_no_g(rig):
    code, ctl = rig("line", "40", "0", "0", "--spacing", "10", no_r=True)
    assert code == 1 and not ctl.go_seen and ctl.ctrlz == 1
    assert "timeout waiting for `R` after the last `K`" in rig.text


def test_an_e_line_after_r_sends_another_byte_not_g(rig):
    code, ctl = rig("line", "40", "0", "0", "--spacing", "10", junk_after_r="E -62 timeout reading locations")
    assert code == 1 and not ctl.go_seen and ctl.ctrlz == 0
    assert ctl.other_byte is not None and ctl.other_byte != ord("g")
    assert "after `R`" in rig.text and "sent one byte that is not `g`" in rig.text


def test_the_timeouts_are_five_seconds_per_line():
    assert pathtest.LINE_WAIT_S == 5.0 and pathtest.START_WAIT_S >= 5.0 and pathtest.R_WAIT_S >= 5.0


# ---- the guards while it runs

def test_off_the_path_writes_ctrl_z_at_once(rig):
    code, ctl = rig("line", "100", "0", "0", "--spacing", "10", bend=lambda s: 0.4 * s, **{})
    assert code == 1 and ctl.ctrlz == 1
    assert "OFF THE PATH" in rig.text and "Ctrl-Z WRITTEN AT ONCE" in rig.text
    dist = number(r"the tool point is ([\d.]+) mm from the planned path", rig.text)
    assert 8 < dist < 12
    assert "A lines: A abort" in rig.text and "prompt back: yes" in rig.text


def test_max_off_option(rig):
    code, ctl = rig("line", "100", "0", "0", "--spacing", "10", "--max-off", "2", bend=lambda s: 0.05 * s)
    assert code == 1 and "OFF THE PATH" in rig.text
    code, ctl = rig("line", "100", "0", "0", "--spacing", "10", "--max-off", "12", bend=lambda s: 0.05 * s)
    assert code == 0 and ctl.ctrlz == 0


def test_joint_travel_writes_ctrl_z_at_once(rig):
    code, ctl = rig("line", "100", "0", "0", "--spacing", "10", "--max-joint", "3")
    assert code == 1 and ctl.ctrlz == 1
    assert "JOINT TRAVEL: joint" in rig.text and "Ctrl-Z WRITTEN AT ONCE" in rig.text


def test_time_limit_writes_ctrl_z(rig):
    code, ctl = rig("line", "100", "0", "0", "--spacing", "10", "--time-limit", "1.5")
    assert code == 1 and ctl.ctrlz == 1 and "TIME LIMIT: 1.5 s since `g`" in rig.text


def test_an_a_line_is_a_failure(tmp_path):
    # a controller abort in the middle of the run: the program's A line, then its prompt
    clock = FakeClock()

    class Aborting(PathController):
        def _run(self):
            super()._run()
            t0 = self.clock()
            self.out = [e for e in self.out if e[1] not in (b"done\r\n",)]
            self.out.append([t0 + 1.0, b"A -9 path error\r\n", "program"])
    (tmp_path / "pathtest").write_bytes(PROGRAM)
    ctl = Aborting(clock)
    code = pathtest.main(["line", "40", "0", "0", "--spacing", "10", "--local", str(tmp_path / "pathtest")], repo=str(tmp_path),
                         open_port=lambda a: ctl, clock=clock, sleep=clock.sleep, log_dir=str(tmp_path))
    assert code == 1
    text = "\n".join(p.read_text() for p in sorted(tmp_path.glob("*-pathtest.log")))
    assert "A lines: A -9 path error" in text and "`done` seen: NO" in text


def test_an_e_line_during_the_run_is_a_failure(rig, tmp_path):
    clock = FakeClock()
    (tmp_path / "pathtest").write_bytes(PROGRAM)

    class Failing(PathController):
        def _run(self):
            super()._run()
            self.out = [e for e in self.out if e[1] not in (b"done\r\n",)]
            self.out.append([self.clock() + 1.0, b"E -5 I/O error\r\n", "program"])
    local = tmp_path / "pathtest"
    ctl = Failing(clock)
    code = pathtest.main(["line", "40", "0", "0", "--spacing", "10", "--local", str(local)], repo=str(tmp_path),
                         open_port=lambda a: ctl, clock=clock, sleep=clock.sleep, log_dir=str(tmp_path))
    assert code == 1 and ctl.ctrlz == 0
    text = "\n".join(p.read_text() for p in sorted(tmp_path.glob("*-pathtest.log")))
    assert "E lines: E -5 I/O error" in text


# ---- the text shape

PEN_Z = 340.0            # the fake tool starts at z 350.26: travel height 346 is below it, so the start is high enough
TEXT = ("text", "AB", "--pen-z", str(PEN_Z), "--height", "20")


def test_text_arguments_and_defaults():
    a = parse("text", "ANGLE0", "--pen-z", "-12.5")
    assert (a.shape, a.text, a.pen_z, a.height, a.lift, a.along, a.up, a.at, a.max_step, a.preview) == (
        "text", "ANGLE0", -12.5, 25.0, 6.0, "+y", "-x", None, 30.0, None)
    b = parse("text", "X", "--pen-z", "5", "--along", "-x", "--up", "-y", "--at", "-10,5", "--max-step", "20", "--height", "10")
    assert (b.along, b.up, b.at, b.max_step, b.height) == ("-x", "-y", (-10.0, 5.0), 20.0, 10.0)


@pytest.mark.parametrize("argv", [
    ("text", "AB"),                                                                # no --pen-z
    ("text", "AB", "--pen-z", "340", "--along", "+y", "--up", "+x"),               # mirrored
    ("text", "AB", "--pen-z", "340", "--along", "+x", "--up", "-y"),               # mirrored
    ("text", "AB", "--pen-z", "340", "--along", "+x", "--up", "+x"),               # not perpendicular
    ("text", "AB", "--pen-z", "340", "--along", "+x", "--up", "-x"),
    ("text", "AB", "--pen-z", "340", "--along", "z"),
    ("text", "AB", "--pen-z", "340", "--spacing", "3"), ("text", "AB", "--pen-z", "340", "--tilt", "follow"),
    ("text", "AB", "--pen-z", "340", "--turn-over", "2"), ("text", "AB", "--pen-z", "340", "--corner-radius", "2"),
    ("text", "AB", "--pen-z", "340", "--z-wave", "1,10"),
    ("text", "A@", "--pen-z", "340"), ("text", "  ", "--pen-z", "340"),
    ("text", "AB", "--pen-z", "340", "--lift", "0"), ("text", "AB", "--pen-z", "340", "--height", "0"),
    ("text", "AB", "--pen-z", "340", "--max-step", "61"), ("text", "AB", "--pen-z", "340", "--at", "5"),
])
def test_text_arguments_refused_before_the_port(argv, tmp_path):
    opened = []
    with pytest.raises(SystemExit):
        pathtest.main(list(argv), repo=str(tmp_path), open_port=lambda a: opened.append(a))
    assert not opened


def test_mirrored_directions_name_the_valid_up_choice(capsys, tmp_path):
    with pytest.raises(SystemExit):
        pathtest.main(["text", "AB", "--pen-z", "340", "--along", "+y", "--up", "+x"], repo=str(tmp_path))
    err = capsys.readouterr().err
    assert "mirrored" in err and "--up -x" in err and "--up +x" in err


def test_direction_pairs_accepted_and_refused():
    ok = {("+x", "+y"), ("-x", "-y"), ("+y", "-x"), ("-y", "+x")}
    for along in pathtest.DIRECTIONS:
        for up in pathtest.DIRECTIONS:
            problem = pathtest.direction_problem(along, up)
            assert (problem is None) == ((along, up) in ok), (along, up)
    assert "not perpendicular" in pathtest.direction_problem("+x", "-x")


def test_text_start_too_low_exits_2_and_starts_nothing(rig):
    code, ctl = rig("text", "AB", "--pen-z", "345", "--lift", "6")           # travel height 351 > 350.26 + 0.5 is false: 350.5 > 350.26
    assert code == 2 and ctl.launched is None and not ctl.go_seen
    assert "lower than pen-z + lift - 0.5" in rig.text and "Nothing was started" in rig.text


def test_text_start_just_above_the_limit_is_accepted(rig):
    code, ctl = rig("text", "I", "--pen-z", "344.7", "--lift", "6", "--height", "10", "--dry")        # 350.7 - 0.5 = 350.2 < 350.26
    assert code == 0, rig.text


def test_text_dry_run_preview_writes_the_picture_and_starts_nothing(rig, tmp_path):
    png = tmp_path / "prev.png"
    code, ctl = rig(*TEXT, "--dry", "--preview", str(png))
    assert code == 0, rig.text
    assert ctl.launched is None and not ctl.go_seen and b"/tmp/pathtest " not in sent_text(ctl)
    assert png.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"
    assert "preview written" in rig.text and "dry run" in rig.text
    assert "REFUSED" not in rig.text
    for word in ("strokes", "pen lifts", "pen-down length", "travel length", "locations", "expected time", "wide",
                 "baseline origin", "the pen covers world x"):
        assert word in rig.text


def test_text_preview_is_written_even_when_the_path_is_refused(rig, tmp_path):
    png = tmp_path / "prev2.png"
    code, ctl = rig("text", "AB", "--pen-z", "340", "--height", "400", "--preview", str(png))
    assert code == 2 and png.exists() and ctl.launched is None


def test_text_default_placement_centres_the_block_on_the_tool_point(rig):
    code, ctl = rig(*TEXT, "--dry")
    assert code == 0, rig.text
    w = controller_world()
    width = number(r"([\d.]+) mm wide", rig.text)
    assert number(r"and ([\d.]+) mm high", rig.text) == 20.0
    x = re.search(r"world x (-?[\d.]+) to (-?[\d.]+) mm and y (-?[\d.]+) to (-?[\d.]+) mm", rig.text)
    x0, x1, y0, y1 = (float(v) for v in x.groups())
    # default --along +y --up -x: the width runs along y, the height along -x; the block is centred on the tool point
    assert (y0 + y1) / 2 == pytest.approx(w[1], abs=0.01) and (x0 + x1) / 2 == pytest.approx(w[0], abs=0.01)
    assert width == pytest.approx(pathtest.strokefont.layout("AB", 20.0)[1], abs=0.06)
    org = re.search(r"baseline origin .* world x (-?[\d.]+) y (-?[\d.]+) mm", rig.text)
    assert float(org.group(1)) == pytest.approx(w[0] + 10.0, abs=0.01)       # up is -x: the baseline is 10 mm "below" in letters, +x in world
    assert float(org.group(2)) == pytest.approx(w[1] - width / 2, abs=0.01)


def test_text_blocks_centre_in_build_plan():
    a = pathtest.parse_args(list(TEXT), ".")
    st = model_pose()
    pathtest.build_plan(a, st)
    xs = np.vstack(a.world_strokes)
    assert xs[:, 1].min() == pytest.approx(st.pos[1] - a.text_width / 2, abs=1e-6)
    assert xs[:, 1].max() == pytest.approx(st.pos[1] + a.text_width / 2, abs=1e-6)
    assert xs[:, 0].min() == pytest.approx(st.pos[0] - 10.0, abs=1e-6)
    assert xs[:, 0].max() == pytest.approx(st.pos[0] + 10.0, abs=1e-6)


def test_text_at_places_the_baseline_origin():
    a = pathtest.parse_args([*TEXT, "--at", "-30,15", "--along", "+x", "--up", "+y"], ".")
    st = model_pose()
    pathtest.build_plan(a, st)
    assert tuple(np.round(a.origin, 6)) == (round(st.pos[0] - 30, 6), round(st.pos[1] + 15, 6))
    xs = np.vstack(a.world_strokes)
    assert xs[:, 0].min() == pytest.approx(st.pos[0] - 30, abs=1e-6)          # the A starts at x = 0 of the text frame
    assert xs[:, 1].min() == pytest.approx(st.pos[1] + 15, abs=1e-6)
    assert xs[:, 1].max() == pytest.approx(st.pos[1] + 35, abs=1e-6)


def test_text_directions_orient_the_letters():
    st = model_pose()
    for along, up in (("+x", "+y"), ("-x", "-y"), ("+y", "-x"), ("-y", "+x")):
        a = pathtest.parse_args(["text", "L", "--pen-z", str(PEN_Z), "--height", "20", "--at", "0,0", "--along", along,
                                 "--up", up], ".")
        pathtest.build_plan(a, st)
        s = a.world_strokes[0]                  # L: down the stem from the top, then along the baseline
        d_up = (s[0] - s[1]) / 20.0
        d_along = (s[2] - s[1])
        d_along = d_along / np.linalg.norm(d_along)
        assert tuple(np.round(d_up)) == pathtest.DIRECTIONS[up] and tuple(np.round(d_along)) == pathtest.DIRECTIONS[along]


def test_a_clean_text_run(rig):
    code, ctl = rig(*TEXT, "--speed", "3", "--csv", "")
    assert code == 0, rig.text
    assert ctl.ctrlz == 0 and ctl.go_seen
    assert "`done` seen: yes; prompt back: yes; g sent: yes; Ctrl-Z sent: no" in rig.text
    assert len(ctl.locs) == int(ctl.launched[1]) and len(ctl.locs) > 20
    assert len(ctl.locs) <= pathprog.MAXPTS
    assert not re.search(r"^corner \d+ at s = ", rig.text, re.M)
    assert re.search(r"^\d+ corners \(", rig.text, re.M)
    assert "lowest corner speed" in rig.text
    assert re.search(r"^pen down \(\d+ samples\): largest off-path distance [\d.]+ mm at s = .*largest vertical deviation", rig.text, re.M)
    assert number(r"pen down \(\d+ samples\): largest off-path distance ([\d.]+) mm", rig.text) < 1.0
    assert "corners at s = " not in rig.text


def test_text_pen_heights_of_the_locations(rig):
    code, ctl = rig(*TEXT, "--dry")
    assert code == 0, rig.text
    a = pathtest.parse_args(list(TEXT), ".")
    plan = pathtest.build_plan(a, pp.world_to_pose(controller_world()))
    zs = sorted({round(p.pos[2], 3) for p in plan.poses})
    assert zs[0] == pytest.approx(PEN_Z) and zs[-1] == pytest.approx(PEN_Z + 6.0)
    assert all(z <= PEN_Z + 6.0 + 1e-9 for z in zs)


def test_text_too_long_for_the_program_is_refused(rig):
    code, ctl = rig("text", "ANGLE0 ANGLE0 ANGLE0 ANGLE0", "--pen-z", "340", "--dry")
    assert code == 2 and ctl.launched is None
    assert "REFUSED" in rig.text


# ---- --rotate

def _rot_plan(*extra):
    a = pathtest.parse_args([*TEXT, "--along", "+x", "--up", "+y", *extra], ".")
    return a, pathtest.build_plan(a, model_pose())


def test_rotate_zero_is_the_same_as_no_option():
    _, base = _rot_plan("--at", "10,20")
    _, zero = _rot_plan("--at", "10,20", "--rotate", "0")
    assert len(base.poses) == len(zero.poses)
    assert all(np.array_equal(p.pos, q.pos) for p, q in zip(base.poses, zero.poses))


@pytest.mark.parametrize("argv", [
    (*TEXT, "--rotate", "90"), (*TEXT, "--rotate", "-45.5"), (*TEXT, "--rotate", "45.1"),
    ("line", "10", "0", "0", "--rotate", "5"),
])
def test_rotate_refused_out_of_range_or_for_other_shapes(argv, tmp_path):
    opened = []
    with pytest.raises(SystemExit):
        pathtest.main(list(argv), repo=str(tmp_path), open_port=lambda a: opened.append(a))
    assert not opened


def test_rotate_turns_every_location_about_the_baseline_origin():
    st = model_pose()
    _, base = _rot_plan("--at", "10,20")
    a, rot = _rot_plan("--at", "10,20", "--rotate", "30")
    origin = np.array([st.pos[0] + 10.0, st.pos[1] + 20.0])
    assert np.allclose(a.origin, origin)
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    assert len(base.poses) == len(rot.poses)
    moved = 0
    down = 0
    for p, q in zip(base.poses, rot.poses):
        if abs(p.pos[2] - PEN_Z) > 1e-6:
            continue                                                       # travel poses may be shaped by the start
        down += 1
        d = np.array(p.pos[:2]) - origin
        want = origin + np.array([c * d[0] - s * d[1], s * d[0] + c * d[1]])
        assert np.allclose(q.pos[:2], want, atol=1e-6)
        assert q.pos[2] == pytest.approx(p.pos[2], abs=1e-9)
        moved += not np.allclose(p.pos[:2], q.pos[:2])
    assert moved and down > 5


def test_positive_rotate_lifts_the_right_end_of_the_baseline():
    _, base = _rot_plan("--at", "0,0")
    a, _ = _rot_plan("--at", "0,0", "--rotate", "20")
    o = model_pose().pos
    pts = np.vstack(a.world_strokes)
    far = pts[np.argmax(pts[:, 0] - o[0] + 0 * pts[:, 1])]            # the right-most point, on the writing side
    assert far[1] > o[1] + 1.0


def test_rotate_centres_the_unrotated_block_then_turns_about_the_origin():
    st = model_pose()
    a, _ = _rot_plan("--rotate", "30")
    b, _ = _rot_plan()
    assert np.allclose(a.origin, b.origin)
    c, s = math.cos(math.radians(30)), math.sin(math.radians(30))
    for w0, w1 in zip(b.world_strokes, a.world_strokes):
        d = w0 - b.origin
        assert np.allclose(w1, b.origin + d @ np.array([[c, s], [-s, c]]), atol=1e-6)
