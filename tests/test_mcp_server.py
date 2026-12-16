"""a465/mcp_server.py (scripts/a465-mcp): the JSON-RPC protocol, the tools against the mock controller (a465/mcp_mock.py,
which speaks the `$` shell the way tests/test_home.py's fake does), the guard and the caps. No serial port is ever opened."""
import io
import json
import os
import subprocess
import sys
import threading
import time

import pytest

from a465 import console, mcp_mock, mcp_server

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class Rig:
    """The server's handle() called directly (one thread per call, as the real loop does), replies collected."""

    def __init__(self, shell=None, extra=()):
        self.args = mcp_server.parse_args(["--arm", "mock", *extra])
        self.shell = shell or mcp_mock.MockShell()
        self.arm = mcp_server.Arm(self.args, open_port=self._open)
        self.out = io.StringIO()
        self.server = mcp_server.Server(self.arm, self.args, self.out)
        self.next_id = 0
        self.opened = 0

    def _open(self):
        self.opened += 1
        return self.shell

    def start(self, method, params=None):
        self.next_id += 1
        msg = {"jsonrpc": "2.0", "id": self.next_id, "method": method, "params": params or {}}
        t = threading.Thread(target=self.server.handle, args=(msg,))
        t.start()
        return self.next_id, t

    def call(self, name, **arguments):
        """-> (text of the first content item, isError)"""
        rid, t = self.start("tools/call", {"name": name, "arguments": arguments})
        t.join(60)
        res = self.result(rid)
        return res["content"][0]["text"], res["isError"]

    def result(self, rid):
        for line in self.out.getvalue().splitlines():
            msg = json.loads(line)
            if msg["id"] == rid:
                return msg["result"] if "result" in msg else msg
        raise AssertionError(f"no reply to {rid}")

    def joints(self):
        c = self.shell.counts
        return [c[i] / mcp_mock.CPD[i + 1] for i in range(6)]


@pytest.fixture
def rig():
    r = Rig()
    yield r
    r.arm.close()


# ------------------------------------------------------------------------------------------------ protocol

def test_initialize_list_ping_and_unknowns(rig):
    rid, t = rig.start("initialize", {"protocolVersion": "2024-11-05", "capabilities": {}, "clientInfo": {"name": "t", "version": "1"}})
    t.join()
    init = rig.result(rid)
    assert init["protocolVersion"] == "2024-11-05" and "tools" in init["capabilities"] and init["serverInfo"]["name"] == "a465-mcp"
    rig.server.handle({"jsonrpc": "2.0", "method": "notifications/initialized"})     # a notification: no answer
    assert len(rig.out.getvalue().splitlines()) == 1
    rid, t = rig.start("tools/list")
    t.join()
    tools = {x["name"]: x for x in rig.result(rid)["tools"]}
    assert set(tools) == {"status", "move_joint", "move_joints", "stop", "zero_joint", "home", "gripper", "snapshot", "disconnect"}
    assert all(x["description"] and x["inputSchema"]["type"] == "object" for x in tools.values())
    assert tools["move_joint"]["inputSchema"]["required"] == ["joint", "degrees"]
    rid, t = rig.start("ping")
    t.join()
    assert rig.result(rid) == {}
    rid, t = rig.start("nope/nope")
    t.join()
    assert rig.result(rid)["error"]["code"] == -32601
    rid, t = rig.start("tools/call", {"name": "no_such_tool", "arguments": {}})
    t.join()
    assert rig.result(rid)["error"]["code"] == -32602
    assert rig.opened == 0                   # nothing so far touched the port


def test_subprocess_stdio_round_trip():
    """The real launcher, --arm mock, newline-delimited JSON on its stdin and stdout; logs only on stderr."""
    proc = subprocess.Popen([sys.executable, os.path.join(REPO, "scripts", "a465-mcp"), "--arm", "mock"], stdin=subprocess.PIPE,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)

    def ask(rid, method, params=None):
        proc.stdin.write(json.dumps({"jsonrpc": "2.0", "id": rid, "method": method, "params": params or {}}) + "\n")
        proc.stdin.flush()
        reply = json.loads(proc.stdout.readline())
        assert reply["id"] == rid
        return reply["result"]
    try:
        assert ask(1, "initialize", {"protocolVersion": "2025-06-18"})["protocolVersion"] == "2025-06-18"
        proc.stdin.write(json.dumps({"jsonrpc": "2.0", "method": "notifications/initialized"}) + "\n")
        assert len(ask(2, "tools/list")["tools"]) == 9
        moved = ask(3, "tools/call", {"name": "move_joint", "arguments": {"joint": 2, "degrees": 2, "speed": 10}})
        assert not moved["isError"] and "J2 0.000 -> 2.00" in moved["content"][0]["text"]
        assert "J2 2.00" in ask(4, "tools/call", {"name": "status", "arguments": {}})["content"][0]["text"]
    finally:
        proc.stdin.close()
        proc.wait(30)
        err = proc.stderr.read()
        proc.stdout.close()
        proc.stderr.close()
    assert "connected" in err and proc.returncode == 0


# ------------------------------------------------------------------------------------------------ tools

def test_status_opens_lazily_and_reports(rig):
    assert rig.opened == 0
    text, err = rig.call("status")
    assert not err and rig.opened == 1
    assert "J1 0.000" in text and "arm power: on" in text and "homed bit (J1-6): 000000" in text and "server homed: no" in text and "last error: none" in text
    rig.call("status")
    assert rig.opened == 1                   # kept open


def test_move_joint_reports_before_after_and_keeps_state(rig):
    start = time.monotonic()
    text, err = rig.call("move_joint", joint=3, degrees=-4, speed=10)
    took = time.monotonic() - start
    assert not err and "J3 0.000 -> -4.000 deg" in text and "moved -4.000" in text
    assert abs(rig.joints()[2] + 4) < 0.01
    assert took < 8, took
    sent = [s for s in rig.shell.sent if s.startswith(("joint", "speed 10"))]
    assert sent == ["speed 10", "joint 3 -4.000"]
    text, _ = rig.call("status")
    assert "J3 -4.000" in text


def test_move_joints_in_order_and_stops_at_first_failure(rig):
    text, err = rig.call("move_joints", moves=[{"joint": 1, "degrees": 2}, {"joint": 2, "degrees": -3}], speed=20)
    assert not err and text.count("\n") == 1
    assert [s for s in rig.shell.sent if s.startswith("joint")] == ["joint 1 2.000", "joint 2 -3.000"]
    rig.shell.fail_joint = 4
    text, err = rig.call("move_joints", moves=[{"joint": 5, "degrees": 1}, {"joint": 4, "degrees": 1}, {"joint": 6, "degrees": 1}])
    assert err and "Collision error on axis 4" in text and "J5 0.000 -> 1.001" in text
    assert not any(s == "joint 6 1.000" for s in rig.shell.sent)         # J6 was never sent
    status, _ = rig.call("status")
    assert "last error: controller said: Collision error on axis 4" in status


def test_stop_during_a_move(rig):
    results = {}
    rid, t = rig.start("tools/call", {"name": "move_joint", "arguments": {"joint": 1, "degrees": 30, "speed": 10}})   # about 6 s on the mock
    deadline = time.monotonic() + 5
    while "joint 1 30.000" not in rig.shell.sent and time.monotonic() < deadline:
        time.sleep(0.05)
    time.sleep(0.5)
    began = time.monotonic()
    text, err = rig.call("stop")                      # the request loop is free while the move runs
    stopped_in = time.monotonic() - began
    assert not err and "Ctrl-Z" in text and "^Z" in rig.shell.sent and stopped_in < 1.0
    t.join(30)
    res = rig.result(rid)
    assert res["isError"] and "stopped by the stop tool" in res["content"][0]["text"]
    reached = rig.joints()[0]
    assert 0 < reached < 29, reached                  # halted part way
    time.sleep(1.0)
    assert abs(rig.joints()[0] - reached) < 0.01      # and stays there
    results["after"] = rig.call("status")
    assert not results["after"][1] and f"J1 {reached:.3f}"[:6] in results["after"][0]


def test_one_motion_at_a_time(rig):
    rid, t = rig.start("tools/call", {"name": "move_joint", "arguments": {"joint": 1, "degrees": 10, "speed": 10}})
    while "joint 1 10.000" not in rig.shell.sent:
        time.sleep(0.05)
    text, err = rig.call("move_joint", joint=2, degrees=1)
    assert err and text.startswith("busy:")
    text, err = rig.call("zero_joint", joint=2, confirm_on_zero_mark=True)
    assert err and text.startswith("busy:")
    text, err = rig.call("status")                    # status does not touch the port: it reports BUSY and the last reading
    assert not err and text.startswith("BUSY")
    text, err = rig.call("disconnect")
    assert err and "stop" in text
    t.join(30)
    assert not rig.result(rid)["isError"]
    assert sum(s.startswith("joint") for s in rig.shell.sent) == 1


def test_caps_and_argument_checks(rig):
    for args, word in [(dict(joint=1, degrees=46), "per-call cap"), (dict(joint=1, degrees=-100), "per-call cap"),
                       (dict(joint=1, degrees=5, speed=21), "above the cap of 20"), (dict(joint=7, degrees=5), "joint must be"),
                       (dict(joint=1, degrees="x"), "degrees must be"), (dict(joint=1, degrees=5, speed=0), "speed must be")]:
        text, err = rig.call("move_joint", **args)
        assert err and word in text, (args, text)
    assert rig.opened == 0 and not rig.shell.sent                       # refused before the port was even opened
    text, err = rig.call("move_joint", joint=1, degrees=45, speed=20)   # exactly at the caps is fine
    assert not err


def test_caps_are_configurable():
    r = Rig(extra=["--max-speed", "8", "--max-move", "10"])
    assert r.call("move_joint", joint=1, degrees=11)[1] and r.call("move_joint", joint=1, degrees=5, speed=9)[1]
    assert not r.call("move_joint", joint=1, degrees=10, speed=8)[1]
    r.arm.close()
    with pytest.raises(SystemExit):
        mcp_server.parse_args(["--max-speed", "50"])


def test_refuses_when_arm_power_is_off():
    r = Rig(mcp_mock.MockShell(arm_power=False))
    text, err = r.call("move_joint", joint=1, degrees=3)
    assert err and "arm power is OFF" in text and "ARM POWER" in text
    assert not any(s.startswith(("joint", "speed")) for s in r.shell.sent)
    status, _ = r.call("status")
    assert "arm power: OFF" in status
    r.shell.arm_power = True
    assert not r.call("move_joint", joint=1, degrees=3)[1]
    r.arm.close()


def test_zero_joint_needs_confirmation_and_zeroes_in_place(rig):
    rig.call("move_joint", joint=2, degrees=5, speed=20)
    text, err = rig.call("zero_joint", joint=2)
    assert err and "confirm_on_zero_mark" in text and rig.shell.counts[1] != 0
    text, err = rig.call("zero_joint", joint=2, confirm_on_zero_mark=True)
    assert not err and "joint 2 read 5.000 and now reads 0.000" in text
    assert rig.shell.counts[1] == 0 and "/diag/xzero 2" in rig.shell.sent
    status, _ = rig.call("status")
    assert "J2 zeroed this session" in status and "homed bit (J1-6): 010000" in status


def test_home_needs_confirmation_then_homes_with_the_script_code():
    rig = Rig(mcp_mock.MockShell(rate=30.0))             # the parking moves are 175 degrees
    text, err = rig.call("home", joints=[2])
    assert err and "confirm_readings_within_1_8_degrees" in text and not rig.shell.sent
    text, err = rig.call("home", joints=[2, 4], confirm_readings_within_1_8_degrees=True)
    assert not err and "J2 offset 500" in text and "J4 offset 250" in text and "centred" in text, text
    assert [s for s in rig.shell.sent if s.startswith("/tmp/homezo")] == ["/tmp/homezo 2", "/tmp/homezo 4"]
    status, _ = rig.call("status")
    assert "J2,J4 homed this session" in status
    assert abs(rig.joints()[1]) < 0.1                                    # each joint comes back to 0.000
    rig.arm.close()


def test_home_refuses_without_the_program_on_the_controller():
    shell = mcp_mock.MockShell()
    r = Rig(shell)
    r.call("status")                                                     # connects and sets the stand-in program
    shell.files.pop("/tmp/homezo")
    text, err = r.call("home", joints=[2], confirm_readings_within_1_8_degrees=True)
    assert err and "run scripts/a465-home once" in text and not any(s.startswith("joint") for s in shell.sent)
    r.arm.close()


def test_gripper_mock_ok_real_refused(rig):
    assert rig.call("gripper", action="open")[0].startswith("gripper open (mock only")
    assert rig.call("gripper", action="grab")[1]
    real = Rig(extra=[])
    real.args.arm = "real"
    text, err = real.call("gripper", action="close")
    assert err and "not connected" in text and real.opened == 0


def test_disconnect_releases_and_the_next_call_reconnects(rig):
    assert rig.call("disconnect") == ("not connected; nothing to release", False)
    rig.call("status")
    text, err = rig.call("disconnect")
    assert not err and "port released" in text and rig.shell.closed
    rig.shell.closed = False
    rig.call("status")
    assert rig.opened == 2 and not rig.shell.closed


def test_snapshot_downscales_and_needs_no_arm(rig, tmp_path):
    import cv2
    import http.server
    import numpy as np
    ok, buf = cv2.imencode(".jpg", np.random.randint(0, 255, (1920, 1080, 3), dtype=np.uint8))
    body = buf.tobytes()

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass
    httpd = http.server.HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    rig.args.camera_url = f"http://127.0.0.1:{httpd.server_port}/snapshot.jpg"
    rid, t = rig.start("tools/call", {"name": "snapshot", "arguments": {}})
    t.join(30)
    httpd.shutdown()
    content = rig.result(rid)["content"]
    assert content[0]["type"] == "image" and content[0]["mimeType"] == "image/jpeg"
    import base64
    img = cv2.imdecode(np.frombuffer(base64.b64decode(content[0]["data"]), np.uint8), cv2.IMREAD_COLOR)
    assert max(img.shape[:2]) == 1000 and img.shape[:2] == (1000, 562)
    assert "562x1000" in content[1]["text"]
    assert rig.opened == 0
    rig.args.camera_url = "http://127.0.0.1:9/none.jpg"
    text, err = rig.call("snapshot")
    assert err and "camera fetch failed" in text


# ------------------------------------------------------------------------------------------------ the guard

@pytest.mark.parametrize("line", ["calzc", "/tmp/calzc", "/diag/cal", "/diag/calseek", "/bin/home", "home", "/diag/zero 1", "/diag/zero",
                                  "online 1", "rm /conf/robot.cal", "speed 26", "joint 1 200", "axst; calzc", "joint 7 1", "cksum /etc/passwd"])
def test_guard_refuses_everything_off_the_list(line):
    shell = mcp_mock.MockShell()
    guard = mcp_server.GuardPort(shell)
    with pytest.raises(mcp_server.ToolError):
        guard.write(line.encode() + b"\r")
    assert shell.sent == []                      # not one byte reached the port


@pytest.mark.parametrize("line", ["w2", "axst", "speed", "speed 10", "joint 3 -4.5", "/diag/xzero 3", "/tmp/homezo 2", "cksum /conf/robot.cal", ""])
def test_guard_passes_what_the_tools_send(line):
    shell = mcp_mock.MockShell()
    guard = mcp_server.GuardPort(shell)
    guard.write(line.encode() + b"\r")
    guard.write(console.CTRL_Z)
    guard.write(console.CTRL_E)
    assert shell.sent[-2:] == ["^Z", "^E"] and shell.sent[0] == line
    with pytest.raises(mcp_server.ToolError):
        guard.write(bytes([0x07, 0x16, 0xff]))   # binary (a file transfer): never from here


# ------------------------------------------------------------------------------------------------ the fast path

def commands(rig, since=0):
    """What the controller was sent after the first `since` entries, without the bare prompt checks."""
    return [s for s in rig.shell.sent[since:] if s != ""]


def fast_rig(**kw):
    return Rig(mcp_mock.MockShell(rate=50.0), extra=kw.pop("extra", ()))


def test_cold_and_warm_command_sequences():
    r = fast_rig()
    assert not r.call("move_joint", joint=1, degrees=3, speed=10)[1]
    assert commands(r) == ["axst", "^E", "w2", "speed 10", "speed", "joint 1 3.000", "w2"]      # cold: power, before, speed, move, after
    n = len(r.shell.sent)
    text, err = r.call("move_joint", joint=2, degrees=-2, speed=10)
    assert not err and "J2 0.000 -> -2.00" in text
    assert commands(r, n) == ["joint 2 -2.000", "w2"]                                           # warm: the move and one reading
    r.arm.close()


def test_speed_is_sent_only_when_it_changes_and_again_after_stop_or_error():
    r = fast_rig()
    r.call("move_joint", joint=1, degrees=1, speed=10)
    n = len(r.shell.sent)
    r.call("move_joint", joint=1, degrees=1, speed=15)
    assert commands(r, n) == ["speed 15", "speed", "joint 1 1.000", "w2"]
    n = len(r.shell.sent)
    r.call("move_joint", joint=1, degrees=1, speed=15)
    assert not any(c.startswith("speed") for c in commands(r, n))
    r.shell.fail_joint = 3                                       # an error drops the cache: speed and readings are sent again
    assert r.call("move_joint", joint=3, degrees=1, speed=15)[1]
    r.shell.fail_joint = None
    n = len(r.shell.sent)
    r.call("move_joint", joint=1, degrees=1, speed=15)
    assert commands(r, n)[:3] == ["axst", "^E", "w2"] and "speed 15" in commands(r, n)
    r.arm.close()


def test_before_reading_reuse_follows_age_and_invalidation():
    r = fast_rig(extra=["--cache-age", "0"])                    # never reuse
    r.call("move_joint", joint=1, degrees=1)
    n = len(r.shell.sent)
    r.call("move_joint", joint=1, degrees=1)
    assert commands(r, n)[:2] == ["axst", "^E"] and commands(r, n).count("w2") == 2
    r.arm.close()
    r = fast_rig()
    r.call("move_joint", joint=1, degrees=1)
    r.arm.last_read_at -= 61                                    # older than the default 60 s
    n = len(r.shell.sent)
    r.call("move_joint", joint=1, degrees=1)
    assert commands(r, n).count("w2") == 2
    n = len(r.shell.sent)
    r.call("move_joint", joint=1, degrees=1)                     # fresh again
    assert commands(r, n) == ["joint 1 1.000", "w2"]
    r.call("disconnect")
    n = len(r.shell.sent)
    r.call("move_joint", joint=1, degrees=1)                     # disconnect dropped it all
    assert commands(r, n)[:3] == ["axst", "^E", "w2"] and "speed 5" in commands(r, n)
    r.arm.close()


def test_a_cached_power_check_is_not_trusted_after_it_expires():
    r = fast_rig()
    r.call("move_joint", joint=1, degrees=1)
    r.shell.arm_power = False
    assert not r.call("move_joint", joint=1, degrees=1)[1]       # inside the cache age the power check is not repeated (documented)
    r.arm.words_at -= 61
    r.arm.last_read_at -= 61
    text, err = r.call("move_joint", joint=1, degrees=1)
    assert err and "arm power is OFF" in text
    r.shell.arm_power = True
    n = len(r.shell.sent)
    assert not r.call("move_joint", joint=1, degrees=1)[1] and commands(r, n)[:2] == ["axst", "^E"]
    r.arm.close()


def test_controller_error_text_still_returned_and_clears_cache():
    r = fast_rig()
    r.call("move_joint", joint=1, degrees=1)
    r.shell.fail_joint = 2
    text, err = r.call("move_joint", joint=2, degrees=1)
    assert err and "Collision error on axis 2" in text and not r.arm.fresh_until_error and r.arm.speed_set is None
    r.arm.close()


def test_stop_cases():
    r = fast_rig()
    r.call("status")
    n = len(r.shell.sent)
    text, err = r.call("stop")
    assert not err and text.startswith("nothing running") and "^Z" not in r.shell.sent and len(r.shell.sent) == n
    text, err = r.call("stop", force=True)
    assert not err and "forced" in text and r.shell.sent[-1] == "^Z"
    r.call("move_joint", joint=1, degrees=1)
    assert r.arm.speed_set == 5
    r.call("stop", force=True)
    assert r.arm.speed_set is None and not r.arm.fresh_until_error      # stop drops the cache
    r.arm.close()


def test_warm_move_latency_is_one_w2_after_the_move():
    """With a controller that takes 1 s to answer w2, a warm move costs about one w2 plus the motion, not four."""
    shell = mcp_mock.MockShell(rate=200.0)
    shell.w2_delay = 1.0
    r = Rig(shell)
    r.call("move_joint", joint=1, degrees=1)
    t = time.monotonic()
    r.call("move_joint", joint=1, degrees=1)
    warm = time.monotonic() - t
    assert 1.0 <= warm < 2.0, warm
    r.arm.close()
