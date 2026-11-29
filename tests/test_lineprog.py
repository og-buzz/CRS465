"""a465/lineprog.py: the linetest bench program, run in a465/r3vm.py against a fake robot library.

The fake's here() fills the location it is given with a Cartesian pose (class 1, x y z yaw pitch roll as floats);
pos_get(1) answers moving counts; linspd_get writes a float word; linspd_set is recorded with the float it was
given by pointer. The committed build under controller/programs/ must be what lineprog builds now.
"""
import re
import struct

import pytest

from a465 import crosprog, lineprog, r3asm, r3dis, r3vm

IMAGE = lineprog.build()
NAMES = {v: k for k, v in lineprog.ROUTINES.items()}
SAVED = 40
SAVED_LIN = 1016.0
POSE = [520.25, -99.5, 349.75, 0.5, 59.25, -0.125]       # exactly representable floats


def fw(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def ff(w):
    return struct.unpack("<f", struct.pack("<I", w & 0xFFFFFFFF))[0]


def checksum_ok(words):
    return sum(struct.pack("<9I", *words)) & 0xFF == 0


class Robot(r3vm.FakeRobot):
    def __init__(self, results=None, latency_ms=10, finished_after=3):
        def speed_get(vm, args):
            vm.store(args[0], 0, SAVED)
            return 0

        def linspd_get(vm, args):
            vm.store(args[0], 0, fw(SAVED_LIN))
            return 0

        def linspd_set(vm, args):
            self.lin_sets.append(ff(vm.load(args[0], 0)))
            return 0

        def here(vm, args):
            vm.store(args[0], 0, 1 | 7 << 8 | 1 << 16)                # class 1, machine type 7, flags 1
            for k, v in enumerate(POSE + [0.0, 0.0]):
                vm.store(args[0], 1 + k, fw(v))
            vm.b_loc_re_check([args[0]])
            self.here_calls += 1
            return 0

        def pos_get(vm, args):
            r3vm.store_location(vm, args[1], [1000, -2000, 3000, -4000, 5000, -6000 + vm.clock // 10, 0, 0])
            return 0

        def moves(vm, args):
            self.moved.append(list(args))
            return 0

        def cpath(vm, args):
            locs, start, finish, trig = args
            self.path = [[vm.load(locs, 9 * k + w) for w in range(9)] for k in range(start, finish + 1)]
            self.triggers = [vm.load(trig, k) for k in range(32)]
            return 0
        res = {0x43: speed_get, 0x26: linspd_get, 0x27: linspd_set, 0x62: here, 0x0E: pos_get, 0x2D: moves,
               0x39: cpath, 0x3E: [0] * (finished_after - 1) + [1]}
        res.update(results or {})
        super().__init__(res, latency_ms=latency_ms)
        self.moved, self.path, self.triggers, self.lin_sets, self.here_calls = [], None, None, [], 0


class Run:
    def __init__(self, *argv, results=None, latency_ms=10, finished_after=3, until=120_000):
        self.robot = Robot(results, latency_ms, finished_after)
        self.syslib = r3vm.FakeSyslib({5: "I/O error", 13: "not the controlling client"})
        self.vm = r3vm.VM(IMAGE, argv=["/tmp/linetest", *argv], libs={"robotlib": self.robot, "syslib": self.syslib})
        self.code = self.vm.run(until_ms=until)
        self.calls = [(NAMES[n],) + tuple(a) for n, a in self.robot.calls]
        self.names = [c[0] for c in self.calls if not (c[0] == "pos_get" and c[1] == 1)]
        self.lines = self.vm.stdout().splitlines()

    def of(self, letter):
        return [ln.split() for ln in self.lines if ln.startswith(letter + " ")]


S_ARGS = ("s", "30", "-40", "10", "1", "2", "0", "8000")
START_SEQ = ["ctl_get", "speed_get", "speed_set", "here", "online"]
END_SEQ = ["robotisfinished"] * 3 + ["finish", "here", "online", "speed_set", "ctl_rel"]


def test_built_files_are_current():
    out = lineprog.OUT
    if not (out / "linetest").exists():
        pytest.skip("controller/programs/linetest has not been built")
    assert (out / "linetest").read_bytes() == IMAGE
    assert (out / "linetest.r3s").read_text() == lineprog.source()
    assert (out / "linetest.lst").read_text() == lineprog.listing(IMAGE)


def test_file_is_a_program_for_this_controller_and_its_listing_disassembles():
    assert IMAGE[:4] == bytes.fromhex("1fabad10") and crosprog.check_ok(IMAGE)
    stamps = [(lib.name, lib.slot, lib.build_time, lib.signature) for lib in crosprog.parse(IMAGE).libs]
    assert stamps == [("syslib", 2, 0x377A8993, 0x0A0D4875), ("robotlib", 3, 0x377A899B, 0xAE952686)]
    assert r3asm.assemble(r3asm.lift(IMAGE, "linetest")) == IMAGE
    assert len(IMAGE) < 6000
    text = lineprog.listing(IMAGE)
    for name in ("linspd_get", "linspd_set", "moves", "cpath", "here"):
        assert name in text
    assert len(r3dis.decode(r3dis.Module(IMAGE))) > 100


def test_every_function_frame_covers_its_locals():
    frame = None
    for ins in r3dis.decode(r3dis.Module(IMAGE))[1:]:
        if ins.op == 0x54 and ins.kind != "data":
            frame = -r3dis.s16(ins.word >> 16)
            continue
        for n in re.findall(r"\bL(\d+)", ins.text):
            assert 1 <= int(n) <= frame, (hex(ins.addr), ins.text)


def test_straight_kind_calls_moves_once_with_the_shifted_class_1_location():
    r = Run(*S_ARGS)
    assert r.code == 0 and r.lines[-1] == "done"
    assert r.names == START_SEQ + ["moves"] + END_SEQ
    (loc,) = r.robot.moved
    assert len(loc) == 9 and checksum_ok(loc)
    assert loc[0] & 0xFFFFFF == 1 | 7 << 8 | 1 << 16                  # class 1, machine type and flags kept
    words = [ff(w) for w in loc[1:]]
    assert words[:3] == [POSE[0] + 30, POSE[1] - 40, POSE[2] + 10]
    assert words[3:] == POSE[3:] + [0.0, 0.0]                           # orientation words unchanged
    assert r.lines[0] == "I s 30 -40 10 1 2 0 8000"


def test_path_kind_calls_cpath_once_with_count_locations_on_the_line():
    r = Run("c", "30", "-40", "10", "5", "2", "0", "8000")
    assert r.code == 0
    assert r.names == START_SEQ + ["cpath"] + END_SEQ
    (_, locs, start, finish, trig), = [c for c in r.calls if c[0] == "cpath"]
    assert (start, finish) == (0, 4)
    assert r.robot.triggers == [0] * 32
    assert len(r.robot.path) == 5 and all(checksum_ok(loc) for loc in r.robot.path)
    for k, loc in enumerate(r.robot.path, 1):
        w = [ff(x) for x in loc[1:]]
        assert w[:3] == pytest.approx([POSE[0] + 30 * k / 5, POSE[1] - 40 * k / 5, POSE[2] + 10 * k / 5], abs=1e-3)
        assert w[3:] == POSE[3:] + [0.0, 0.0]
        assert loc[0] & 0xFF == 1


def test_path_kind_64_points():
    r = Run("c", "0", "0", "-200", "64", "1", "0", "60000")
    assert r.code == 0 and len(r.robot.path) == 64
    assert ff(r.robot.path[-1][3]) == POSE[2] - 200


def test_w_lines_before_and_after_in_hundredths():
    r = Run(*S_ARGS)
    assert r.of("W") == [["W", "52025", "-9950", "34975", "50", "5925", "-13"]] * 2    # -12.5 rounds away from zero
    assert r.lines.index("W 52025 -9950 34975 50 5925 -13") < [i for i, ln in enumerate(r.lines) if ln.startswith("M")][
        [m[2] for m in r.of("M")].index("online")]


def test_speed_is_set_and_put_back_and_linspd_left_alone_at_zero():
    r = Run(*S_ARGS)
    assert [c[1] for c in r.calls if c[0] == "speed_set"] == [2, SAVED]
    assert "linspd_get" not in r.names and "linspd_set" not in r.names and r.of("L") == []
    assert [c[1] for c in r.calls if c[0] == "online"] == [1, 0]


def test_linspd_is_read_set_before_the_move_and_put_back():
    r = Run("s", "30", "0", "0", "1", "3", "250", "8000")
    assert r.code == 0
    assert r.names == ["ctl_get", "speed_get", "speed_set", "linspd_get", "linspd_set", "here", "online", "moves"] + END_SEQ[:-1] \
        + ["linspd_set", "ctl_rel"]
    assert r.robot.lin_sets == [250.0, SAVED_LIN]
    assert r.of("L") == [["L", "101600"]]
    assert r.lines.index("L 101600") < r.lines.index("W 52025 -9950 34975 50 5925 -13")
    assert r.lines[0] == "I s 30 0 0 1 3 250 8000"


def test_error_path_puts_both_speeds_back():
    r = Run("s", "30", "0", "0", "1", "3", "250", "8000", results={0x2D: -5})
    assert r.code == 1
    assert r.names == ["ctl_get", "speed_get", "speed_set", "linspd_get", "linspd_set", "here", "online", "moves",
                       "halt", "online", "speed_set", "linspd_set", "ctl_rel"]
    assert [c[1] for c in r.calls if c[0] == "speed_set"] == [3, SAVED]
    assert r.robot.lin_sets == [250.0, SAVED_LIN]
    assert [c[1] for c in r.calls if c[0] == "online"] == [1, 0]
    assert "E -5 I/O error" in r.lines and "done" not in r.lines


def test_error_before_linspd_was_read_does_not_set_it():
    r = Run("s", "30", "0", "0", "1", "3", "250", "8000", results={0x26: -22})
    assert r.code == 1
    assert r.names == ["ctl_get", "speed_get", "speed_set", "linspd_get", "halt", "speed_set", "ctl_rel"]
    assert r.robot.lin_sets == []


def test_no_control_no_halt():
    r = Run(*S_ARGS, results={0x02: -13})
    assert r.code == 1 and r.names == ["ctl_get"]
    assert r.lines[-1] == "E -13 not the controlling client"


def test_a_failing_here_is_an_error():
    r = Run(*S_ARGS, results={0x62: -5})
    assert r.code == 1
    assert r.names == ["ctl_get", "speed_get", "speed_set", "here", "halt", "speed_set", "ctl_rel"]


def test_m_lines_time_every_call_and_p_lines_come_at_most_every_50_ms():
    r = Run(*S_ARGS, latency_ms=95)
    ms = r.of("M")
    assert [int(m[1]) for m in ms] == list(range(len(ms)))
    assert [m[2] for m in ms] == r.names
    assert all(int(m[4]) - int(m[3]) == 95 for m in ms)
    ps = r.of("P")
    assert ps and all(len(p) == 8 for p in ps)
    r = Run(*S_ARGS, latency_ms=0, finished_after=400)
    times = [int(p[1]) for p in r.of("P")]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert len(times) > 10 and min(gaps[:-1]) >= 50


@pytest.mark.parametrize("limit,low,high", [(1000, 900, 1400), (3000, 2900, 3400)])
def test_polling_ends_at_limit_ms_and_finish_still_waits(limit, low, high):
    r = Run("s", "30", "0", "0", "1", "2", "0", str(limit), finished_after=10_000)
    assert r.code == 0 and r.lines[-1] == "done"
    (finish,) = [m for m in r.of("M") if m[2] == "finish"]
    polls = [m for m in r.of("M") if m[2] == "robotisfinished"]
    assert low <= int(finish[3]) - int(polls[0][3]) <= high


BAD = [
    (), S_ARGS[:-1], ("x", "30", "0", "0", "1", "2", "0", "8000"),
    ("s", "0", "0", "0", "1", "2", "0", "8000"),                       # zero vector
    ("s", "201", "0", "0", "1", "2", "0", "8000"), ("s", "0", "-201", "0", "1", "2", "0", "8000"),
    ("s", "0", "0", "201", "1", "2", "0", "8000"),
    ("s", "150", "150", "0", "1", "2", "0", "8000"),                   # each within 200, length 212
    ("s", "120", "120", "120", "1", "2", "0", "8000"),                 # 207.8
    ("s", "30", "0", "0", "2", "2", "0", "8000"), ("s", "30", "0", "0", "0", "2", "0", "8000"),    # s: count must be 1
    ("c", "30", "0", "0", "1", "2", "0", "8000"), ("c", "30", "0", "0", "65", "2", "0", "8000"),
    ("s", "30", "0", "0", "1", "0", "0", "8000"), ("s", "30", "0", "0", "1", "11", "0", "8000"),
    ("s", "30", "0", "0", "1", "2", "9", "8000"), ("s", "30", "0", "0", "1", "2", "1017", "8000"),
    ("s", "30", "0", "0", "1", "2", "-5", "8000"),
    ("s", "30", "0", "0", "1", "2", "0", "999"), ("s", "30", "0", "0", "1", "2", "0", "60001"),
    ("s", "x", "0", "0", "1", "2", "0", "8000"),
]


@pytest.mark.parametrize("argv", BAD)
def test_limits_are_refused_before_any_call(argv):
    r = Run(*argv)
    assert r.code == 1 and r.calls == []
    assert r.vm.stderr() == ("/tmp/linetest: invalid command line arguments.\n"
                             "Usage: /tmp/linetest s|c dx dy dz count speed linspd limit_ms\n")


@pytest.mark.parametrize("argv", [
    ("s", "200", "0", "0", "1", "10", "1016", "60000"), ("s", "-1", "0", "0", "1", "1", "10", "1000"),
    ("s", "0", "0", "-200", "1", "1", "0", "1000"), ("c", "100", "100", "100", "2", "5", "500", "5000"),
    ("c", "-115", "115", "0", "64", "5", "0", "5000"),
])
def test_limits_at_the_edge_are_allowed(argv):
    assert Run(*argv).code == 0
