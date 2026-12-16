"""a465/hscan.py (scripts/a465-hscan) against a fake `$` shell (no serial port, no waiting: a FakeClock).

The fake models encoder counts per joint, a home sensor that conducts (bit 0 = 0) over a band of counts and reads
1 elsewhere, `w2` (PULSES and JOINTS), `axst`, `speed`, `cksum`, and the controller program /tmp/hscan: one motor()
move that ends a few counts past the first count where the stop condition holds. Its stop conditions follow the
reading in a465/hscan.py's docstring (bit 0 = 1 is "on") unless polarity="inverted".
"""
import pytest

from a465 import hscan
from fake_acid import FakeClock
from test_homezc import BUTTON, FakeShell

PROGRAM = b"\x1f\xab\xad\x10" + bytes(range(80))
CPD = hscan.COUNTS_PER_DEGREE
COAST = 10                       # counts the fake's joint runs on after its stop condition holds


def counts(joint, degrees):
    return round(degrees * CPD[joint])


class HscanShell(FakeShell):
    def __init__(self, clock, start=None, sensor=None, polarity="as-documented", program="ok", **kw):
        super().__init__(clock, **kw)
        self.counts = list(start or [0] * 6)
        self.sensor = dict(sensor or {})     # joint -> (low counts, high counts) where the sensor conducts
        self.polarity, self.program = polarity, program
        self.files["/tmp/hscan"] = PROGRAM
        self.runs = []                       # (joint, pulses, cond) of every /tmp/hscan started
        self._words()

    def bit0(self, joint, c=None):
        c = self.counts[joint - 1] if c is None else c
        lo, hi = self.sensor.get(joint, (None, None))
        return 0 if lo is not None and min(lo, hi) <= c <= max(lo, hi) else 1

    def _words(self):
        for j in range(1, 7):
            self.words[j - 1] = 0x8C06 | self.bit0(j)

    def _finish(self, partial=False):
        if self.running and self.running[1] == "hang":
            self.counts[self.running[0] - 1] += 1000
            self._words()
        self.running = None

    def _run(self, line):
        w = line.split()
        if w and w[0] == "w2":
            if self.clock() < self.reset_until:
                return super()._run(line)
            c = self.counts
            deg = [c[i] / CPD[i + 1] + 0.0 for i in range(6)]
            self._put((f"\r\nActual Position :\r\nPULSES  {' '.join(f'{x:+10d}' for x in c)}\r\n          +0 +0\r\n"
                       f"JOINTS  {' '.join(f'{x:10.3f}' for x in deg)}\r\n             0.000      0.000\r\n\r\nWORLD ...\r\n$ ").encode(), 0.2)
        elif w and w[0] == "/tmp/hscan":
            self._hscan(w[1:])
        else:
            super()._run(line)

    def _hscan(self, args):
        j, p, cond = (int(a) for a in args)
        self.runs.append((j, p, cond))
        start, w0 = self.counts[j - 1], self.words[j - 1]
        before = f"before axis {j} status {w0:x} pulses {start} commanded {start}\r\n".encode()
        if self.program == "hangs":
            self._put(before, 0.5)
            self.running = (j, "hang")
            return
        if self.program == "button":
            self._put(b"\r\n" + BUTTON.encode(), 0.5)
            self.running = (j, "button")
            return
        if self.program == "half":                             # ends half way, for no reason the input shows
            self.counts[j - 1] = start + p // 2
            self._put(before + f"after status {w0:x} pulses {start + p // 2} commanded {start + p // 2} moved {p // 2} "
                      "r 0 short 1 ms 1000\r\ndone\r\n$ ".encode(), 1.0)
            return
        on = 1 if self.polarity == "as-documented" else 0
        level = {32000: on, -32000: 1 - on}.get(cond)          # the input level that ends the move (or is in)
        step, end = (1 if p > 0 else -1), start + p
        final = end
        if level is not None:
            for x in range(start, end + step, step):
                if self.bit0(j, x) == level:
                    final = x + step * COAST if abs(x + step * COAST - start) < abs(p) else end
                    break
        self.counts[j - 1] = final
        self._words()
        short = int(abs(final - start) < abs(p) - 20)
        word = w0 if self.program == "stale" else self.words[j - 1]       # "stale": the after line still has the old word
        self._put(before + f"after status {word:x} pulses {final} commanded {final} moved {final - start} "
                  f"r 0 short {short} ms 2000\r\ndone\r\n$ ".encode(), 2.0)


@pytest.fixture
def rig(tmp_path):
    clock = FakeClock()
    local = tmp_path / "hscan"
    local.write_bytes(PROGRAM)

    def go(*argv, shell=None, upload=None, **kw):
        shell = shell or HscanShell(clock, **kw)
        go.opened = []

        def open_port(a):
            go.opened.append(a)
            return shell
        code = hscan.main(["--local", str(local), *argv], repo=str(tmp_path), open_port=open_port, clock=clock,
                          sleep=clock.sleep, upload=upload, log_dir=str(tmp_path))
        return code, shell
    go.tmp = tmp_path
    return go


def moving(shell):
    return [s for s in shell.sent if s.startswith(("speed", "/tmp/hscan", "joint"))]


# ---------------------------------------------------------------------------------------- limits and chunks

def test_default_range_is_the_tighter_of_controller_and_data_sheet_less_5_degrees():
    want = {1: 166.887, 2: 85.0, 3: 105.0, 4: 175.0, 5: 99.995, 6: 175.0}
    for j, edge in want.items():
        assert hscan.default_range(j) == (pytest.approx(-edge), pytest.approx(edge))


def test_chunks_are_at_most_the_chunk_size_and_end_on_the_target():
    assert [p for _, _, p in hscan.plan_chunks(2, 0.0, 50.0, 20.0)] == [5556, 5556, 2777]
    assert [p for _, _, p in hscan.plan_chunks(1, 0.0, -30.0, 20.0)] == [-5556, -2777]
    j4 = hscan.plan_chunks(4, 10.0, -40.0, 20.0)                  # J4 counts the other way
    assert [p for _, _, p in j4] == [2806, 2806, 1402]
    assert j4[0][0] == 10.0 and j4[-1][1] == pytest.approx(-40.0, abs=0.01)
    assert hscan.plan_chunks(2, 10.0, 10.02, 20.0) == []          # within ARRIVE_DEG: nothing to do
    assert hscan.next_pulses(2, 0, 10, 20.0) == 0 and hscan.next_pulses(2, 0, 20, 20.0) == 20


def test_cond_is_chosen_to_stop_on_a_change_of_bit_0():
    assert hscan.choose_cond(1) == -32000           # MSTOP_OFFHOME: ends when bit 0 goes to 0
    assert hscan.choose_cond(0) == 32000            # MSTOP_ONHOME: ends when bit 0 goes to 1
    assert hscan.choose_cond(1, forced=32000) == 32000 and hscan.choose_cond(0, forced=0) == 0


@pytest.mark.parametrize("argv", [("2", "--to", "86"), ("2", "--to", "-85.5"), ("2", "--to", "30", "--max", "20"),
                                  ("6", "--to", "-170", "--min", "-181"), ("1", "--to", "170"), ("3", "--to", "106"),
                                  ("2", "--to", "30", "--chunk", "31"), ("2", "--to", "30", "--speed", "11"),
                                  ("2", "--to", "30", "--from", "0")])
def test_refused_before_the_port_is_opened(rig, argv):
    with pytest.raises(SystemExit) as e:
        rig(*argv)
    assert e.value.code == 2 and rig.opened == []


def test_a_joint_outside_the_range_is_not_moved(rig, capsys):
    code, shell = rig("2", "--to", "60", start=[0, counts(2, 87.0), 0, 0, 0, 0])
    assert code == 2 and moving(shell) == []
    assert "outside --min -85 / --max 85" in capsys.readouterr().out


# ---------------------------------------------------------------------------------------- --plan

def test_plan_from_a_given_reading_never_opens_the_port(rig, capsys):
    code, _ = rig("2", "--to", "50", "--from", "0", "--plan")
    out = capsys.readouterr().out
    assert code == 0 and rig.opened == []
    assert "/tmp/hscan 2 5556 <cond>" in out and "/tmp/hscan 2 2777 <cond>" in out and "the port was not opened" in out


def test_plan_reads_the_joint_and_moves_nothing(rig, capsys):
    code, shell = rig("2", "--to", "50", "--plan")
    out = capsys.readouterr().out
    assert code == 0 and moving(shell) == [] and shell.runs == []
    assert not any(s.startswith("cksum") for s in shell.sent), "no upload or check in --plan"
    assert "bit 0 reads 1 now, so the first chunk's stop condition is -32000" in out
    assert "/tmp/hscan 2 5556 -32000" in out and "nothing was moved" in out


# ---------------------------------------------------------------------------------------- runs

SENSOR_J2 = {2: (counts(2, 25.0), counts(2, 35.0))}


def test_stops_where_the_firmware_stopped_the_move_short(rig, capsys):
    code, shell = rig("2", "--to", "60", sensor=SENSOR_J2)
    out = capsys.readouterr().out
    assert code == 0 and "^Z" not in shell.sent
    assert shell.runs == [(2, 5556, -32000), (2, 5556, -32000)]          # the second ends at the sensor
    rest = counts(2, 25.0) + COAST
    assert f"SENSOR CHANGED: joint 2 bit0 1->0 at {rest} counts ({rest / CPD[2]:.3f} degrees)" in out
    assert "CHANGES FOUND (joint 2)" in out and "stopping at the change" in out
    sent = shell.sent
    first = sent.index("/tmp/hscan 2 5556 -32000")
    assert sent[first - 2:first] == ["speed 3", "speed"] and "w2" in sent[first:] and "axst" in sent[first:]


def test_bit_0_reading_0_uses_onhome(rig, capsys):
    code, shell = rig("2", "--to", "60", sensor=SENSOR_J2, start=[0, counts(2, 30.0), 0, 0, 0, 0])
    out = capsys.readouterr().out
    assert code == 0 and shell.runs[0][2] == 32000
    rest = counts(2, 35.0) + 1 + COAST
    assert f"SENSOR CHANGED: joint 2 bit0 0->1 at {rest} counts" in out


def test_continue_records_each_change_and_flips_the_condition(rig, capsys):
    code, shell = rig("2", "--to", "60", "--continue", sensor=SENSOR_J2)
    out = capsys.readouterr().out
    assert code == 0
    assert [c for _, _, c in shell.runs] == [-32000, -32000, 32000, -32000, -32000]
    assert out.count("SENSOR CHANGED") == 2 and "1->0" in out and "0->1" in out
    assert shell.counts[1] == counts(2, 60.0) and "the sweep is over" in out


def test_forced_cond_is_sent_and_flipped_with_continue(rig, capsys):
    code, shell = rig("2", "--to", "60", "--cond", "-32000", "--continue", sensor=SENSOR_J2)
    assert code == 0 and [c for _, _, c in shell.runs][:3] == [-32000, -32000, 32000]


def test_no_change_on_the_way_is_exit_3(rig, capsys):
    code, shell = rig("4", "--to", "-30")
    out = capsys.readouterr().out
    assert code == 3 and [p for _, p, _ in shell.runs] == [2806, 1402]
    assert "no change of joint 4's bit 0 was found" in out


def test_cond_0_sees_a_change_only_between_chunks(rig, capsys):
    code, shell = rig("2", "--to", "60", "--cond", "0", sensor={2: (counts(2, 25.0), counts(2, 45.0))})
    out = capsys.readouterr().out
    assert code == 0 and shell.runs == [(2, 5556, 0), (2, 5556, 0)]
    assert "SENSOR CHANGED: joint 2 bit0 1->0 at 11112 counts" in out and "WARNING: bit 0 changed" not in out


def test_a_stop_that_comes_at_once_stops_everything(rig, capsys):
    code, shell = rig("2", "--to", "60", sensor=SENSOR_J2, polarity="inverted")
    out = capsys.readouterr().out
    assert code == 1 and len(shell.runs) == 1
    assert "STOPPED AT ONCE" in out and "--cond 32000" in out and "SENSOR CHANGED" not in out


def test_a_chunk_past_its_time_limit_is_halted(rig, capsys):
    code, shell = rig("2", "--to", "60", program="hangs")
    out = capsys.readouterr().out
    assert code == 1 and shell.sent.count("^Z") == 1 and len(shell.runs) == 1
    assert "HALTED" in out and "STOPPED: chunk 1" in out


def test_the_button_at_the_motion_step_kills_the_program_before_it_moves(rig, capsys):
    code, shell = rig("2", "--to", "60", program="button")
    out = capsys.readouterr().out
    assert code == 1 and "^E" in shell.sent and "^Z" not in shell.sent and shell.counts[1] == 0
    assert "PAUSE/CONTINUE at the motion step" in out


def test_the_program_is_uploaded_when_missing_and_checked(rig, capsys):
    shell = HscanShell(FakeClock(), sensor=SENSOR_J2)
    del shell.files["/tmp/hscan"]
    shell.clock = None

    def upload(link, args, say):
        shell.files["/tmp/hscan"] = PROGRAM
    clock = FakeClock()
    shell.clock = clock
    code = hscan.main(["--local", str(rig.tmp / "hscan"), "2", "--to", "60"], repo=str(rig.tmp),
                      open_port=lambda a: shell, clock=clock, sleep=clock.sleep, upload=upload, log_dir=str(rig.tmp))
    out = capsys.readouterr().out
    assert code == 0 and "Uploading it." in out and "now matches" in out


def test_everything_goes_to_the_session_log(rig, capsys):
    rig("2", "--to", "60", sensor=SENSOR_J2)
    logs = list(rig.tmp.glob("*-hscan.log"))
    assert len(logs) == 1
    text = logs[0].read_text()
    assert "SENSOR CHANGED: joint 2 bit0 1->0" in text and "-> /tmp/hscan 2 5556 -32000" in text


def test_a_short_stop_with_bit_0_unchanged_is_reported_and_ends_the_sweep_even_with_continue(rig, capsys):
    code, shell = rig("2", "--to", "60", "--continue", program="half")
    out = capsys.readouterr().out
    assert code == 0 and len(shell.runs) == 1
    assert "SENSOR CHANGED: joint 2 bit0 1->1 at 2778 counts" in out and "not carried on in spite of --continue" in out


def test_a_change_seen_only_by_axst_still_counts(rig, capsys):
    code, shell = rig("2", "--to", "60", sensor=SENSOR_J2, program="stale")
    out = capsys.readouterr().out
    assert code == 0 and len(shell.runs) == 2
    assert "SENSOR CHANGED: joint 2 bit0 1->0" in out and "in the program's `after` line but 0 by `axst`" in out
