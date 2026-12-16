"""a465/hscanprog.py: the hscan program, run in a465/r3vm.py against a fake robot library.

The fake's motor() moves the axis by a fraction of the pulses asked (1.0 = the whole move) and can clear bit 0 of
the status word, the way a firmware stop on the home switch would look from the program. The committed build under
controller/programs/ must be what hscanprog builds now, with the size and byte sum recorded in the module.
"""
import re

import pytest

from a465 import crosprog, hscanprog, r3asm, r3dis, r3vm

IMAGE = hscanprog.build()
NAMES = {v: k for k, v in hscanprog.ROUTINES.items()}
START = [1000, -2000, 3000, -4000, 5000, -6000, 0, 0]


class Robot(r3vm.FakeRobot):
    """Actual counts move by `fraction` of the pulses at motor(); commanded counts likewise; bit 0 of the axis's
    status word becomes `bit_after`."""

    def __init__(self, fraction=1.0, words=None, bit_after=None, results=None, finished_after=3):
        self.counts = list(START)
        self.words = list(words or [0x8C07] * 6 + [0x8808] * 2)

        def axis_status(vm, args):
            for k, w in enumerate(self.words):
                vm.store(args[0], k, w)
            return 0

        def pos_get(vm, args):
            r3vm.store_location(vm, args[1], self.counts, header=2 | 9 << 8 | 1 << 16)
            return 0

        def motor(vm, args):
            axis, pulses = r3vm.s32(args[0]), r3vm.s32(args[1])
            self.counts[axis - 1] += int(pulses * fraction)
            if bit_after is not None:
                self.words[axis - 1] = (self.words[axis - 1] & ~1) | bit_after
            return 0
        res = {0x4B: axis_status, 0x0E: pos_get, 0x1B: motor, 0x3E: [0] * (finished_after - 1) + [1]}
        res.update(results or {})
        super().__init__(res, latency_ms=20)


class Run:
    def __init__(self, *argv, robot=None, until=200_000):
        self.robot = robot or Robot()
        self.vm = r3vm.VM(IMAGE, argv=["/tmp/hscan", *argv],
                          libs={"robotlib": self.robot, "syslib": r3vm.FakeSyslib({22: "invalid argument", 4: "interrupted"})})
        self.code = self.vm.run(until_ms=until)
        self.calls = [(NAMES[n],) + tuple(a) for n, a in self.robot.calls]
        self.names = [c[0] for c in self.calls]
        self.lines = self.vm.stdout().splitlines()
        self.err = self.vm.stderr()


READ = ["axis_status", "pos_get", "pos_get"]
CLEAN = ["ctl_get"] + READ + ["online", "motor", "robotisfinished", "robotisfinished", "robotisfinished", "finish",
                              "online"] + READ + ["ctl_rel"]


def test_built_files_are_current_and_their_sum_is_recorded():
    out = hscanprog.OUT
    assert (out / "hscan").read_bytes() == IMAGE
    assert (out / "hscan.r3s").read_text() == hscanprog.source()
    assert (out / "hscan.lst").read_text() == hscanprog.listing(IMAGE)
    assert (len(IMAGE), sum(IMAGE)) == (hscanprog.SIZE, hscanprog.BYTE_SUM)
    assert f"{hscanprog.SIZE} bytes, byte sum {hscanprog.BYTE_SUM:#x}" in hscanprog.__doc__


def test_file_is_a_program_for_this_controller():
    assert IMAGE[:4] == bytes.fromhex("1fabad10") and crosprog.check_ok(IMAGE)
    stamps = [(lib.name, lib.slot, lib.build_time, lib.signature) for lib in crosprog.parse(IMAGE).libs]
    assert stamps == [("syslib", 2, 0x377A8993, 0x0A0D4875), ("robotlib", 3, 0x377A899B, 0xAE952686)]
    assert r3asm.assemble(r3asm.lift(IMAGE, "hscan")) == IMAGE


def test_every_function_frame_covers_its_locals():
    frame = None
    for ins in r3dis.decode(r3dis.Module(IMAGE))[1:]:
        if ins.op == 0x54 and ins.kind != "data":
            frame = -r3dis.s16(ins.word >> 16)
            continue
        for n in re.findall(r"\bL(\d+)", ins.text):
            assert 1 <= int(n) <= frame, (hex(ins.addr), ins.text)


def test_never_sets_the_speed_and_writes_no_file():
    robot = {n for _, n in crosprog.calls(IMAGE)}
    assert robot <= set(hscanprog.ROUTINES.values())
    assert not robot & {0x43, 0x44, 0x45}, "no speed_get, speed_set or speed"
    used = {r3dis.BUILTINS[ins.word >> 16].rstrip("*") for ins in r3dis.decode(r3dis.Module(IMAGE))[1:]
            if ins.kind != "data" and ins.op in (0x5B, 0x67)}
    assert used == {"mtime", "argc", "argv", "str_to_int", "printf", "fprintf", "exit", "signal", "loc_pdata_get"}


@pytest.mark.parametrize("cond", ["-32000", "32000", "0"])
def test_a_full_move_calls_in_order_and_prints_before_and_after(cond):
    r = Run("2", "5556", cond)
    assert r.code == 0 and r.names == CLEAN
    assert [c[1:] for c in r.calls if c[0] == "motor"] == [(2, 5556, int(cond))]
    assert [c[1] for c in r.calls if c[0] == "pos_get"] == [1, 2, 1, 2]           # actual, then commanded
    assert [c[1] for c in r.calls if c[0] == "online"] == [1, 0]
    assert r.lines[0] == "before axis 2 status 8c07 pulses -2000 commanded -2000"
    assert re.fullmatch(r"after status 8c07 pulses 3556 commanded 3556 moved 5556 r 0 short 0 ms \d+", r.lines[1])
    assert r.lines[2:] == ["done"]


def test_a_firmware_stop_on_the_switch_is_reported_short_with_the_new_status_word():
    r = Run("2", "5556", "-32000", robot=Robot(fraction=0.4, bit_after=0))
    assert r.code == 0 and r.names == CLEAN
    assert r.lines[1].startswith("after status 8c06 pulses 222 commanded 222 moved 2222 r 0 short 1 ")


@pytest.mark.parametrize("pulses,fraction,short", [(-2806, 1.0, 0), (-2806, 0.5, 1), (2806, 0.995, 0), (2806, 0.99, 1),
                                                   (-100, 0.85, 0), (-100, 0.75, 1)])
def test_short_means_more_than_20_counts_short_in_either_direction(pulses, fraction, short):
    r = Run("6", str(pulses), "32000", robot=Robot(fraction=fraction))
    assert r.code == 0
    moved = int(pulses * fraction)
    assert f" moved {moved} r 0 short {short} " in r.lines[1]


@pytest.mark.parametrize("argv", [("2", "5556"), ("2", "5556", "-32000", "1"), ("0", "100", "0"), ("7", "100", "0"),
                                  ("2", "0", "0"), ("2", "9001", "0"), ("2", "-9001", "0"), ("2", "100", "1"),
                                  ("2", "100", "31999"), ("2", "100", "-1"), ("2", "x", "0")])
def test_bad_arguments_print_the_usage_before_any_library_call(argv):
    r = Run(*argv)
    assert r.code == 1 and r.calls == [] and r.lines == []
    assert "invalid command line arguments" in r.err and "Usage:" in r.err


def test_the_largest_move_is_accepted():
    assert Run("1", "-9000", "0").code == 0


def test_a_motor_error_prints_after_then_E_and_cleans_up():
    r = Run("3", "1000", "32000", robot=Robot(results={0x1B: -22}))
    assert r.code == 1
    assert r.names == ["ctl_get"] + READ + ["online", "motor", "online"] + READ + ["halt", "ctl_rel"]
    assert r.lines[1].startswith("after ") and " r -22 " in r.lines[1]
    assert r.lines[2] == "E -22 invalid argument" and "done" not in r.lines


def test_an_error_before_the_move_ends_cleanly_without_moving():
    r = Run("3", "1000", "32000", robot=Robot(results={0x02: -13}))
    assert r.code == 1 and r.names == ["ctl_get"] and r.lines == ["E -13 error 13"]
    r = Run("3", "1000", "32000", robot=Robot(results={0x4B: -5}))
    assert r.code == 1 and "motor" not in r.names and r.names[-2:] == ["halt", "ctl_rel"]


def test_a_sigabrt_while_waiting_prints_A_and_releases_control_without_halt():
    robot = Robot()

    def robotisfinished(vm, args):
        vm.post_signal(vm.clock, 6)
        return -4
    robot.results[0x3E] = robotisfinished
    robot.results[0x7A] = lambda vm, args: (vm.store(args[0], 0, -0x4000006), 0)[1]
    r = Run("2", "5556", "-32000", robot=robot)
    assert r.code == 1
    assert r.names[-4:] == ["robotisfinished", "robot_error_get", "online", "ctl_rel"] and "halt" not in r.names
    assert r.lines[-1].startswith("A -67108870 ")
