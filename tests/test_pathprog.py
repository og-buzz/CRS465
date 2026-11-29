"""a465/pathprog.py: the pathtest bench program, run in a465/r3vm.py against a fake robot library.

The locations come in on a fake /dev/cin. The fake's here() fills the location it is given with a Cartesian pose
(class 1, x y z yaw pitch roll as floats); pos_get(1) answers moving counts; cpath and moves record the locations
they were given; robot_error_get writes a word. The committed build under controller/programs/ must be what
pathprog builds now.
"""
import re
import struct

import pytest

from a465 import crosprog, pathprog, r3asm, r3dis, r3vm

IMAGE = pathprog.build()
NAMES = {v: k for k, v in pathprog.ROUTINES.items()}
SAVED = 40
SAVED_LIN = 1016.0
POSE = [520.25, -99.5, 349.75, 0.5, 59.25, -0.125]       # exactly representable floats
POSE_HU = [52025, -9950, 34975, 50, 5925, -13]            # what the W line shows
TEXTS = {5: "I/O error", 13: "not the controlling client", 22: "invalid argument", 0x4000006: "Path error"}


def fw(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


def ff(w):
    return struct.unpack("<f", struct.pack("<I", w & 0xFFFFFFFF))[0]


def checksum_ok(words):
    return sum(struct.pack("<9I", *words)) & 0xFF == 0


class Robot(r3vm.FakeRobot):
    def __init__(self, results=None, latency_ms=10, finished_after=3, error_word=0):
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
            for k, v in enumerate(POSE + [0.5, 1.5]):                 # words 7 and 8 must be kept
                vm.store(args[0], 1 + k, fw(v))
            vm.b_loc_re_check([args[0]])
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

        def error_get(vm, args):
            vm.store(args[0], 0, error_word & 0xFFFFFFFF)
            return 0
        res = {0x43: speed_get, 0x26: linspd_get, 0x27: linspd_set, 0x62: here, 0x0E: pos_get, 0x2D: moves,
               0x39: cpath, 0x3E: [0] * (finished_after - 1) + [1], 0x7A: error_get}
        res.update(results or {})
        super().__init__(res, latency_ms=latency_ms)
        self.moved, self.path, self.triggers, self.lin_sets = [], None, None, []


def line(*nums):
    return " ".join(str(n) for n in nums).encode() + b"\r"


def near(dx, dy=0, dz=0):
    """A location (hundredths) offset from the start by dx, dy, dz hundredths of a mm."""
    return [POSE_HU[0] + dx, POSE_HU[1] + dy, POSE_HU[2] + dz] + POSE_HU[3:]


PATH = [near(0), near(2000), near(2000, 2000), near(0, 2000)]


def feed(locs, go=b"g", at=0):
    return [(at, b"".join(line(*p) for p in locs) + go)]


class Run:
    def __init__(self, *argv, inputs=None, results=None, latency_ms=10, finished_after=3, until=200_000, signals=(),
                 error_word=0):
        self.robot = Robot(results, latency_ms, finished_after, error_word)
        self.syslib = r3vm.FakeSyslib(TEXTS)
        files = {"/dev/cin": r3vm.Input([] if inputs is None else inputs)}
        self.vm = r3vm.VM(IMAGE, argv=["/tmp/pathtest", *argv], libs={"robotlib": self.robot, "syslib": self.syslib},
                          files=files)
        for t, sig in signals:
            self.vm.post_signal(t, sig)
        self.code = self.vm.run(until_ms=until)
        self.calls = [(NAMES[n],) + tuple(a) for n, a in self.robot.calls]
        self.names = [c[0] for c in self.calls if not (c[0] == "pos_get" and c[1] == 1)]
        self.lines = self.vm.stdout().splitlines()
        self.e = [ln for ln in self.lines if ln.startswith("E ")]

    def of(self, letter):
        return [ln.split() for ln in self.lines if ln.startswith(letter + " ")]


def good(argv=("4", "2", "0", "0", "8000"), locs=PATH, **kw):
    return Run(*argv, inputs=feed(locs), **kw)


START_SEQ = ["ctl_get", "speed_get", "speed_set", "here", "online"]
END_SEQ = ["robotisfinished"] * 3 + ["finish", "here", "online", "speed_set", "ctl_rel"]
CLEAN = ["halt", "online", "speed_set", "ctl_rel"]


def test_built_files_are_current():
    out = pathprog.OUT
    if not (out / "pathtest").exists():
        pytest.skip("controller/programs/pathtest has not been built")
    assert (out / "pathtest").read_bytes() == IMAGE == pathprog.build()
    assert (out / "pathtest.r3s").read_text() == pathprog.source()
    assert (out / "pathtest.lst").read_text() == pathprog.listing(IMAGE)


def test_file_is_a_program_for_this_controller_and_its_listing_disassembles():
    assert IMAGE[:4] == bytes.fromhex("1fabad10") and crosprog.check_ok(IMAGE)
    stamps = [(lib.name, lib.slot, lib.build_time, lib.signature) for lib in crosprog.parse(IMAGE).libs]
    assert stamps == [("syslib", 2, 0x377A8993, 0x0A0D4875), ("robotlib", 3, 0x377A899B, 0xAE952686)]
    assert r3asm.assemble(r3asm.lift(IMAGE, "pathtest")) == IMAGE
    text = pathprog.listing(IMAGE)
    for name in ("linspd_get", "linspd_set", "moves", "cpath", "here", "robot_error_get"):
        assert name in text
    assert len(r3dis.decode(r3dis.Module(IMAGE))) > 100


def test_file_size_does_not_grow_with_maxpts():
    assert pathprog.MAXPTS == 256
    assert len(IMAGE) < 12000
    assert abs(len(pathprog.build(maxpts=64)) - len(IMAGE)) <= 8


def test_every_function_frame_covers_its_locals():
    frame = None
    for ins in r3dis.decode(r3dis.Module(IMAGE))[1:]:
        if ins.op == 0x54 and ins.kind != "data":
            frame = -r3dis.s16(ins.word >> 16)
            continue
        for n in re.findall(r"\bL(\d+)", ins.text):
            assert 1 <= int(n) <= frame, (hex(ins.addr), ins.text)


# ---- the command line ------------------------------------------------------------------------------------

BAD = [
    (), ("4", "2", "0", "0"), ("4", "2", "0", "0", "8000", "1"),
    ("1", "2", "0", "0", "8000"), ("0", "2", "0", "0", "8000"), ("257", "2", "0", "0", "8000"),
    ("-3", "2", "0", "0", "8000"),
    ("4", "0", "0", "0", "8000"), ("4", "11", "0", "0", "8000"),
    ("4", "2", "9", "0", "8000"), ("4", "2", "1017", "0", "8000"), ("4", "2", "-5", "0", "8000"),
    ("4", "2", "0", "2", "8000"), ("4", "2", "0", "-1", "8000"),
    ("4", "2", "0", "0", "999"), ("4", "2", "0", "0", "120001"),
    ("x", "2", "0", "0", "8000"), ("4", "2", "0", "0", "x"),
]


@pytest.mark.parametrize("argv", BAD)
def test_limits_are_refused_before_any_call_or_read(argv):
    r = Run(*argv, inputs=feed(PATH))
    assert r.code == 1 and r.calls == [] and r.lines == []
    assert r.vm.stderr() == ("/tmp/pathtest: invalid command line arguments.\n"
                             "Usage: /tmp/pathtest count speed linspd approach limit_ms\n")


@pytest.mark.parametrize("argv", [
    ("2", "1", "0", "0", "1000"), ("4", "10", "1016", "1", "120000"), ("4", "5", "10", "0", "5000"),
])
def test_limits_at_the_edge_are_allowed(argv):
    r = Run(*argv, inputs=feed(PATH[:2] * 2), until=300_000)
    assert r.vm.stderr() == "" and r.lines[0] == "I " + " ".join(argv)


def test_256_locations_are_accepted_and_257_refused():
    locs = [near(100 * (k % 2)) for k in range(256)]
    r = Run("256", "2", "0", "0", "8000", inputs=feed(locs), until=400_000)
    assert r.code == 0 and r.lines.count("N") == 1 and r.lines[-1] == "done"
    assert [ln for ln in r.lines if ln.startswith("K ")][-1] == "K 256"
    assert len(r.robot.path) == 256 and all(checksum_ok(loc) for loc in r.robot.path)
    assert Run("257", "2", "0", "0", "8000").calls == []


# ---- the read protocol -------------------------------------------------------------------------------------

def test_protocol_and_normal_run():
    r = good()
    assert r.code == 0
    assert r.lines[:8] == ["I 4 2 0 0 8000", "N", "K 1", "K 2", "K 3", "K 4", "R", "M 0 ctl_get " + r.lines[7].split(" ", 3)[3]]
    assert r.lines[-1] == "done"
    assert r.names == START_SEQ + ["cpath"] + END_SEQ
    assert not any(ln.startswith(("E ", "A ", "Q")) for ln in r.lines)
    assert r.lines.index("R") < [i for i, ln in enumerate(r.lines) if ln.startswith("M")][0]


def test_no_robot_call_before_the_g():
    r = Run("4", "2", "0", "0", "8000", inputs=feed(PATH, go=b""), until=60_000)
    assert r.code == 0 and r.lines[-2:] == ["R", "Q"] and r.calls == []


@pytest.mark.parametrize("byte", [b"x", b"q", b"G", b"\r", b" "])
def test_another_byte_than_g_is_Q_with_no_motion(byte):
    r = Run("4", "2", "0", "0", "8000", inputs=feed(PATH, go=byte))
    assert r.code == 0 and r.lines[-1] == "Q" and r.calls == []


def test_silence_after_R_is_Q_after_go_limit():
    r = Run("4", "2", "0", "0", "8000", inputs=feed(PATH, go=b""))
    assert r.code == 0 and r.lines[-1] == "Q" and r.calls == []
    assert pathprog.GO_LIMIT_MS <= r.vm.clock <= pathprog.GO_LIMIT_MS + 200


def test_g_that_arrives_late_still_counts():
    r = Run("4", "2", "0", "0", "8000", inputs=feed(PATH, go=b"") + [(10_000, b"g")])
    assert r.code == 0 and r.lines[-1] == "done"


def test_crlf_line_ends_work():
    data = b"".join(line(*p) + b"\n" for p in PATH) + b"g"
    r = Run("4", "2", "0", "0", "8000", inputs=[(0, data)])
    assert r.code == 0 and r.lines[-1] == "done" and len(r.robot.path) == 4


def test_bytes_arriving_slowly_one_at_a_time():
    data = b"".join(line(*p) for p in PATH) + b"g"
    r = Run("4", "2", "0", "0", "8000", inputs=[(13 * i, bytes([b])) for i, b in enumerate(data)])
    assert r.code == 0 and r.lines[-1] == "done"


def test_the_numbers_are_taken_as_sent_signs_and_all():
    r = good(("2", "2", "0", "0", "8000"), locs=[[52025, -9950, 34975, -50, 5925, 13], [52000, -9900, 34900, 1, 2, -3]])
    got = [[ff(w) for w in loc[1:7]] for loc in r.robot.path]
    assert got == [pytest.approx([520.25, -99.5, 349.75, -0.5, 59.25, 0.13], abs=1e-3),
                   pytest.approx([520.0, -99.0, 349.0, 0.01, 0.02, -0.03], abs=1e-3)]


MALFORMED = [
    b"1 2 3 4 5\r", b"1 2 3 4 5 6 7\r", b"1  2 3 4 5 6\r", b"1 2 3 4 5 6 \r", b"1 2 3 4 5 6x\r", b"a 2 3 4 5 6\r",
    b"-\r", b"- 2 3 4 5 6\r", b"--1 2 3 4 5 6\r", b"+1 2 3 4 5 6\r", b"1.5 2 3 4 5 6\r", b"\r",
    b"1 2 3 4 5 1234567890\r", b" 1 2 3 4 5 6\r", b"1 2 3 4 5 6\x00\r",
]


@pytest.mark.parametrize("bad", MALFORMED)
def test_malformed_line_is_E_and_no_robot_call(bad):
    r = Run("4", "2", "0", "0", "8000", inputs=[(0, line(*PATH[0]) + bad + b"g")])
    assert r.code == 1 and r.calls == []
    assert r.lines == ["I 4 2 0 0 8000", "N", "K 1", "E -22 bad location line"]


@pytest.mark.parametrize("bad", [
    [90001, 0, 0, 0, 0, 0], [-90001, 0, 0, 0, 0, 0], [0, 90001, 0, 0, 0, 0], [0, -90001, 0, 0, 0, 0],
    [0, 0, 115001, 0, 0, 0], [0, 0, -1, 0, 0, 0], [0, 0, 0, 18001, 0, 0], [0, 0, 0, -18001, 0, 0],
    [0, 0, 0, 0, 18001, 0], [0, 0, 0, 0, -18001, 0], [0, 0, 0, 0, 0, 18001], [0, 0, 0, 0, 0, -18001],
    [999999999, 0, 0, 0, 0, 0],
])
def test_value_out_of_range_is_E_and_no_robot_call(bad):
    r = Run("4", "2", "0", "0", "8000", inputs=[(0, line(*PATH[0]) + line(*bad) + b"g")])
    assert r.code == 1 and r.calls == []
    assert r.e == ["E -34 location out of range"] and "K 2" not in r.lines


@pytest.mark.parametrize("edge", [
    [90000, -90000, 115000, 18000, -18000, 18000], [-90000, 90000, 0, -18000, 18000, -18000],
])
def test_values_at_the_limits_are_read(edge):
    r = Run("2", "2", "0", "0", "8000", inputs=[(0, line(*edge) + line(*edge) + b"g")])
    assert "K 2" in r.lines and "R" in r.lines and r.e == ["E -7 location out of reach"]


def test_read_timeout_after_20_s_without_a_complete_line():
    r = Run("4", "2", "0", "0", "8000", inputs=[(0, line(*PATH[0]) + b"1 2 3")], until=100_000)
    assert r.code == 1 and r.calls == []
    assert r.e == ["E -62 timeout reading locations"] and "K 2" not in r.lines
    assert 20_000 <= r.vm.clock <= 21_000


def test_read_timeout_counts_from_the_end_of_the_previous_line():
    arrivals = feed(PATH[:1], go=b"") + [(15_000, line(*PATH[1]))] + [(34_000, line(*PATH[2])), (60_000, b"x")]
    r = Run("4", "2", "0", "0", "8000", inputs=arrivals, until=100_000)
    assert "K 3" in r.lines and r.e == ["E -62 timeout reading locations"]
    assert r.vm.clock < 60_000


def test_no_input_at_all_times_out_after_N():
    r = Run("4", "2", "0", "0", "8000", until=100_000)
    assert r.code == 1 and r.lines[-2:] == ["N", "E -62 timeout reading locations"] and r.calls == []


# ---- reach and step ----------------------------------------------------------------------------------------

def refused(locs, text):
    r = good(("%d" % len(locs), "2", "250", "0", "8000"), locs=locs)
    assert r.code == 1
    assert r.names == ["ctl_get", "speed_get", "speed_set", "linspd_get", "linspd_set", "here", "halt", "speed_set",
                       "linspd_set", "ctl_rel"], "no motion call, the speeds back"
    assert r.e == [text] and "done" not in r.lines and r.robot.path is None and r.robot.moved == []
    assert [c[1] for c in r.calls if c[0] == "speed_set"] == [2, SAVED]
    assert r.robot.lin_sets == [250.0, SAVED_LIN]
    return r


def test_reach_exactly_300_mm_is_allowed_and_a_bit_more_is_not():
    ok = [near(5000 * k) for k in range(7)]                         # x up to 300 mm, 50 mm steps
    r = good(("7", "2", "0", "0", "8000"), locs=ok)
    assert r.code == 0 and r.lines[-1] == "done"
    ok2 = [near(0, 0, -5000 * k) for k in range(7)]                 # z down to 300 mm below
    assert good(("7", "2", "0", "0", "8000"), locs=ok2).code == 0
    refused(ok[:-1] + [near(30001)], "E -7 location out of reach")
    refused(ok2[:-1] + [near(0, 0, -30001)], "E -7 location out of reach")
    refused([near(5000 * k) for k in range(-1, -8, -1)][:6] + [near(-30001)], "E -7 location out of reach")


def test_reach_is_a_distance_not_a_per_axis_limit():
    # 50 mm steps out to (200, 0) and then up to (200, 200): 283 mm from the start, inside; each axis alone is < 300
    path = [near(0)] + [near(5000 * k, 0, 0) for k in range(1, 5)] + [near(20000, 5000 * k, 0) for k in range(1, 5)]
    r = good((str(len(path)), "2", "0", "0", "8000"), locs=path)
    assert r.code == 0
    far = path + [near(20000, 5000 * k, 0) for k in range(5, 7)]   # (200, 300): 360 mm, but x and y are each <= 300
    refused(far, "E -7 location out of reach")


def test_a_far_location_far_from_the_start_does_not_overflow():
    refused([near(0), near(0, 0, 80000)], "E -7 location out of reach")      # step too: the reach is reported first
    r = good(("2", "2", "0", "0", "8000"), locs=[near(0), [-90000, 90000, 115000, 0, 0, 0]])
    assert r.code == 1 and r.e in (["E -7 location out of reach"], ["E -8 step too long"]) and r.robot.path is None


def test_step_limit_60_mm_between_locations():
    assert good(("2", "2", "0", "0", "8000"), locs=[near(0), near(6000)]).code == 0
    assert good(("2", "2", "0", "0", "8000"), locs=[near(6000), near(0)]).code == 0
    assert good(("2", "2", "0", "0", "8000"), locs=[near(3000, 3000, 3000), near(0)]).code == 0   # 52 mm
    refused([near(0), near(6001)], "E -8 step too long")
    refused([near(0), near(3500, 3500, 3500)], "E -8 step too long")                      # 60.6 mm
    refused([near(0), near(5000), near(11001)], "E -8 step too long")                    # the third


def test_step_from_the_start_to_location_1_is_checked():
    refused([near(6001), near(6001)], "E -8 step too long")
    refused([near(0, 0, -6001), near(0)], "E -8 step too long")
    assert good(("2", "2", "0", "0", "8000"), locs=[near(-6000, 0, 0), near(-6000, 6000, 0)]).code == 0


def test_reach_and_step_squares_cannot_overflow_32_bits():
    locs = [[-90000, 90000, 115000, 0, 0, 0], [90000, -90000, 0, 0, 0, 0]]
    r = good(("2", "2", "0", "0", "8000"), locs=locs)
    assert r.code == 1 and r.robot.path is None and r.e and r.e[0].startswith("E -")


# ---- the locations -----------------------------------------------------------------------------------------

def test_locations_are_the_start_cloc_with_words_1_to_6_replaced():
    locs = [near(100, -200, 300), near(2000, -200, 300), [52025 + 3000, -9950, 34975, -50, 5925, 17999],
            [52025 + 4000, -9950 + 20, 34975 - 20, 18000, -18000, 0]]
    r = good(locs=locs)
    assert r.code == 0 and len(r.robot.path) == 4 and all(checksum_ok(loc) for loc in r.robot.path)
    for loc, want in zip(r.robot.path, locs):
        assert loc[0] & 0xFFFFFF == 1 | 7 << 8 | 1 << 16                                # class, machine type, flags as here() gave
        assert [ff(w) for w in loc[1:7]] == pytest.approx([n / 100 for n in want], abs=2e-3)
        assert [ff(w) for w in loc[7:9]] == [0.5, 1.5]                       # words 7 and 8 as here() gave them
    assert r.robot.triggers == [0] * 32


def test_cpath_arguments_are_pointer_start_finish_and_no_triggers():
    r = good()
    (_, locs, start, finish, trig), = [c for c in r.calls if c[0] == "cpath"]
    assert (start, finish) == (0, 3) and trig != 0 and locs != 0
    assert [c for c in r.calls if c[0] == "moves"] == []


# ---- the sequence ------------------------------------------------------------------------------------------

def test_approach_0_calls_cpath_from_where_the_arm_is():
    r = good()
    assert r.names == START_SEQ + ["cpath"] + END_SEQ
    assert r.robot.moved == []
    assert [c[1] for c in r.calls if c[0] == "online"] == [1, 0]
    assert [c[1] for c in r.calls if c[0] == "speed_set"] == [2, SAVED]
    assert r.of("W") == [["W", *map(str, POSE_HU)]] * 2 and r.of("L") == []


def test_approach_1_moves_to_location_1_first_with_finish_P_and_W():
    r = good(("4", "2", "0", "1", "8000"))
    assert r.code == 0
    assert r.names == START_SEQ + ["moves"] + ["robotisfinished"] * 3 + ["finish", "here", "cpath"] + END_SEQ[2:]
    (loc,) = r.robot.moved
    assert len(loc) == 9 and checksum_ok(loc) and loc == r.robot.path[0]
    assert len(r.robot.path) == 4                                         # cpath through 1..count
    assert len(r.of("W")) == 3 and r.lines.count("done") == 1
    first_w = r.lines.index("W " + " ".join(map(str, POSE_HU)), r.lines.index("W " + " ".join(map(str, POSE_HU))) + 1)
    ms = [m[2] for m in r.of("M")]
    assert first_w > [i for i, ln in enumerate(r.lines) if ln.startswith("M ") and ln.split()[2] == "finish"][0]
    assert ms.index("moves") < ms.index("finish") < ms.index("cpath")


def test_P_line_before_the_first_move_and_after_each_finish():
    r = good(("4", "2", "0", "1", "8000"), latency_ms=0)
    idx = {n: i for i, n in enumerate(m[2] for m in r.of("M"))}
    assert r.of("P")
    kinds = [("P" if ln.startswith("P ") else ln.split()[2]) for ln in r.lines if ln[0] in "PM" and ln[1] == " "]
    on = kinds.index("online")
    assert kinds[on + 1] == "P" and kinds[on + 2] == "moves"
    fin = [i for i, k in enumerate(kinds) if k == "finish"]
    assert all(kinds[i + 1] == "P" for i in fin)


def test_linspd_is_read_set_before_the_path_and_put_back():
    r = good(("4", "3", "250", "0", "8000"))
    assert r.code == 0
    assert r.names == ["ctl_get", "speed_get", "speed_set", "linspd_get", "linspd_set", "here", "online", "cpath"] \
        + END_SEQ[:-1] + ["linspd_set", "ctl_rel"]
    assert r.robot.lin_sets == [250.0, SAVED_LIN]
    assert r.of("L") == [["L", "101600"]] and r.lines[0] == "I 4 3 250 0 8000"
    assert r.lines.index("L 101600") < r.lines.index("W " + " ".join(map(str, POSE_HU)))


def test_linspd_zero_leaves_it_alone():
    r = good()
    assert "linspd_get" not in r.names and "linspd_set" not in r.names


def test_m_lines_time_every_call_and_p_lines_come_at_most_every_50_ms():
    r = good(latency_ms=95)
    ms = r.of("M")
    assert [int(m[1]) for m in ms] == list(range(len(ms)))
    assert [m[2] for m in ms] == r.names
    assert all(int(m[4]) - int(m[3]) == 95 for m in ms)
    assert r.of("P") and all(len(p) == 8 for p in r.of("P"))
    r = good(latency_ms=0, finished_after=400)
    times = [int(p[1]) for p in r.of("P")]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert len(times) > 10 and min(gaps[:-1]) >= 50


@pytest.mark.parametrize("limit,low,high", [(1000, 900, 1400), (3000, 2900, 3400)])
def test_polling_ends_at_limit_ms_and_finish_still_waits(limit, low, high):
    r = good(("4", "2", "0", "0", str(limit)), finished_after=10_000)
    assert r.code == 0 and r.lines[-1] == "done"
    (finish,) = [m for m in r.of("M") if m[2] == "finish"]
    polls = [m for m in r.of("M") if m[2] == "robotisfinished"]
    assert low <= int(finish[3]) - int(polls[0][3]) <= high


def test_each_move_of_approach_1_has_its_own_limit():
    r = good(("4", "2", "0", "1", "1000"), finished_after=10_000)
    assert r.code == 0
    polls = [m for m in r.of("M") if m[2] in ("robotisfinished", "finish", "cpath", "moves")]
    names = [m[2] for m in polls]
    assert names.count("finish") == 2 and "cpath" in names


# ---- errors ------------------------------------------------------------------------------------------------

def test_error_path_puts_both_speeds_back_and_releases():
    r = good(("4", "2", "250", "0", "8000"), results={0x39: -5})
    assert r.code == 1
    assert r.names == ["ctl_get", "speed_get", "speed_set", "linspd_get", "linspd_set", "here", "online", "cpath"] + CLEAN[:3] \
        + ["linspd_set", "ctl_rel"] and r.names[-5:] == ["halt", "online", "speed_set", "linspd_set", "ctl_rel"]
    assert [c[1] for c in r.calls if c[0] == "speed_set"] == [2, SAVED]
    assert r.robot.lin_sets == [250.0, SAVED_LIN]
    assert [c[1] for c in r.calls if c[0] == "online"] == [1, 0]
    assert "E -5 I/O error" in r.lines and "done" not in r.lines


def test_error_in_the_approach_move():
    r = good(("4", "2", "0", "1", "8000"), results={0x2D: -5})
    assert r.code == 1 and "cpath" not in r.names and r.names[-4:] == CLEAN
    assert [c[1] for c in r.calls if c[0] == "online"] == [1, 0]


def test_error_before_linspd_was_read_does_not_set_it():
    r = good(("4", "2", "250", "0", "8000"), results={0x26: -22})
    assert r.code == 1
    assert r.names == ["ctl_get", "speed_get", "speed_set", "linspd_get", "halt", "speed_set", "ctl_rel"]
    assert r.robot.lin_sets == []


def test_no_control_no_halt():
    r = good(results={0x02: -13})
    assert r.code == 1 and r.names == ["ctl_get"] and r.e == ["E -13 not the controlling client"]


def test_a_failing_here_is_an_error():
    r = good(results={0x62: -5})
    assert r.code == 1 and r.names == ["ctl_get", "speed_get", "speed_set", "here", "halt", "speed_set", "ctl_rel"]


def test_a_failing_pos_get_is_an_error():
    r = good(results={0x0E: -5})
    assert r.code == 1 and r.e == ["E -5 I/O error"] and "ctl_rel" in r.names and r.names[-1] == "ctl_rel"


# ---- aborts ------------------------------------------------------------------------------------------------

def abort_run(number=0x39, error_word=-0x4000006, argv=("4", "2", "250", "0", "8000"), at=0, signal=True, inputs=None):
    done = []

    def interrupted(vm, args):
        if not done:
            done.append(vm.clock)
            if signal:
                vm.post_signal(vm.clock, 6)                # the handler runs as the call returns
            return -4
        return 0
    return Run(*argv, inputs=feed(PATH) if inputs is None else inputs, results={number: interrupted},
               error_word=error_word), done


def test_a_sigabrt_handler_is_installed_and_survives_the_signal():
    r, done = abort_run()
    assert done and r.code == 1
    assert r.vm.handlers.get(6)
    assert [ln for ln in r.lines if ln.startswith("A ")] == ["A -67108870 Path error"]
    assert not [ln for ln in r.lines if ln.startswith("E ")] and "done" not in r.lines


def test_abort_cleanup_speeds_back_online_off_control_released_and_no_halt():
    r, _ = abort_run()
    assert r.names == ["ctl_get", "speed_get", "speed_set", "linspd_get", "linspd_set", "here", "online", "cpath",
                       "robot_error_get", "online", "speed_set", "linspd_set", "ctl_rel"]
    assert [c[1] for c in r.calls if c[0] == "speed_set"] == [2, SAVED]
    assert r.robot.lin_sets == [250.0, SAVED_LIN]
    assert [c[1] for c in r.calls if c[0] == "online"] == [1, 0]


def test_abort_with_unknown_code_is_A_abort():
    r, _ = abort_run(error_word=0)
    assert r.code == 1 and "A abort" in r.lines and r.names[-1] == "ctl_rel"


@pytest.mark.parametrize("number", [0x2D, 0x3A, 0x3E, 0x0E, 0x62, 0x44])
def test_abort_whichever_call_it_hits_is_one_A_line(number):
    r, done = abort_run(number, argv=("4", "2", "0", "1", "8000"))
    assert done and r.code == 1
    assert [ln for ln in r.lines if ln.startswith("A ")] == ["A -67108870 Path error"]
    assert not [ln for ln in r.lines if ln.startswith("E ")]
    assert r.names[-1] == "ctl_rel"
    assert r.names.count("speed_set") >= 2 and r.names.count("online") <= 2
    if "online" in r.names:
        assert [c[1] for c in r.calls if c[0] == "online"][-1] == 0


def test_abort_with_the_lockout_waits_and_asks_again():
    answers = [-42, 0]
    done = []

    def error_get(vm, args):
        done.append(vm.clock)
        vm.store(args[0], 0, -0x4000006)
        return answers.pop(0)

    def cpath(vm, args):
        vm.post_signal(vm.clock, 6)
        return -4
    r = Run("4", "2", "0", "0", "8000", inputs=feed(PATH), results={0x39: cpath, 0x7A: error_get})
    assert len(done) == 2 and done[1] - done[0] >= pathprog.ABORT_WAIT_MS
    assert "A -67108870 Path error" in r.lines and r.names[-1] == "ctl_rel"


def test_signal_during_the_polling_loop():
    def finished(vm, args):
        if vm.clock > 1500 and not r_sig:
            r_sig.append(1)
            vm.post_signal(vm.clock, 6)
        return 0
    r_sig = []
    r = good(results={0x3E: finished}, error_word=-0x4000006)
    assert r.code == 1 and "A -67108870 Path error" in r.lines and "finish" not in r.names
    assert r.names[-1] == "ctl_rel" and [c[1] for c in r.calls if c[0] == "online"] == [1, 0]


def test_signal_while_reading_the_console_makes_no_robot_call():
    r = Run("4", "2", "0", "0", "8000", inputs=[(0, line(*PATH[0]))], signals=[(500, 6)], error_word=-0x4000006)
    assert r.code == 1 and r.calls == [] and r.lines[-1] == "A abort"


def test_ctrl_z_after_the_end_of_the_path_is_still_cleaned_up():
    r, _ = abort_run(0x3A)
    assert r.code == 1 and r.names[-1] == "ctl_rel" and "done" not in r.lines
