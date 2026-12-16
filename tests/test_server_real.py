"""`python3 -m a465.server --arm real` against the fake controller (tests/test_jogdarm.py): no serial port is ever opened."""
import asyncio
import importlib.machinery
import importlib.util
import os
import time

import pytest
from aiohttp.test_utils import TestClient, TestServer

from a465 import jogd, realmode, server
from a465.gamepad import GamepadJog
from a465.sim import RobotError, SimRobot
from test_jogdarm import PROGRAM, FakeController

SCRIPT = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "scripts", "a465-padjog")
NEUTRAL = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "l2": 0.0, "r2": 0.0}
LEFT = dict(NEUTRAL, lx=-1.0)          # left stick pushed left: joint 1 positive


def real_args(tmp_path, *extra):
    local = tmp_path / "jogd-c"
    local.write_bytes(PROGRAM)
    return server.parse_args(["--arm", "real", "--serial", "fake", "--program-c", str(local),
                              "--poses", str(tmp_path / "poses.json"), *extra])


def start(tmp_path, *extra, **port_kw):
    """The same two calls server.start_real makes, with the fake controller as the port. -> (args, port, said, RealRobot)"""
    args = real_args(tmp_path, *extra)
    port = FakeController(time.monotonic, ready_after=0.05, **port_kw)
    said = []
    arm, store = realmode.build_arm(args, said.append, serial_port=port, log_dir=str(tmp_path))
    realmode.start_arm(arm, args, said.append)
    return args, port, said, realmode.RealRobot(arm, store)


def with_real(tmp_path, scenario, *extra):
    """Run `scenario(client, port, robot)` against the server in real mode; the app's own cleanup then closes the arm."""
    args, port, said, robot = start(tmp_path, *extra)

    async def go():
        app = server.build_app(use_gamepad=False, real=robot)
        async with TestClient(TestServer(app)) as client:
            await scenario(client, port, robot)
    asyncio.run(go())
    return port, said, robot


async def post(client, op, body=None):
    response = await client.post(f"/api/{op}", json=body if body is not None else {})
    return response.status, await response.json()


async def drive(logic, axes, buttons, seconds):
    """What Gamepad.run does: one update every 20 ms."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        logic.update(axes, set(buttons))
        await asyncio.sleep(0.02)


def test_state_has_every_key_the_page_reads_and_the_real_ones(tmp_path):
    async def scenario(client, port, robot):
        state = (await (await client.get("/api/state")).json())["robot"]
        for key in SimRobot().state():
            assert key in state, key
        assert state["backend"] == "c500+jogd" and len(state["joints"]) == 6 and set(state["pose"]) == {"x", "y", "z", "yaw", "pitch", "roll"}
        assert state["homed"] is False and state["real"]["angles"] == "controller"
        for key in ("jogd", "controller_message", "speed", "max_speed", "joint_caps", "frame_caps", "limit", "goto", "frame", "counts"):
            assert key in state, key
        assert state["real"]["jogd"] == "running" and state["real"]["needs_button"] is False
        assert state["real"]["frames"] == ["joint", "world", "tool"] and state["real"]["selected_pose"] is None
        assert state["joint_caps"] == {"2": 25, "3": 25} and state["frame_caps"] == {"world": 15, "tool": 15} and state["max_speed"] == 25
        model = await (await client.get("/api/model")).json()
        assert model["real"] is True and model["gamepad_help"]["after"] == realmode.REAL_HELP_AFTER
        job = await client.get("/api/job")
        assert job.status == 200
    with_real(tmp_path, scenario)


def test_joint_readouts_follow_the_arm_and_zero_at_gives_true_angles(tmp_path):
    async def scenario(client, port, robot):
        port.set_joints([5.0, 10.0, 15.0, 20.0, 25.0, 30.0])
        await asyncio.sleep(1.0)                     # jogd answers `p` every 0.25 s
        state = (await (await client.get("/api/state")).json())["robot"]
        assert state["homed"] is True and state["real"]["angles"] == "true"
        raw, true = state["controller_joints"], state["joints"]
        assert raw[0] == pytest.approx(5.0, abs=0.1) and true[0] == pytest.approx(raw[0] - 1.0, abs=0.01)
    with_real(tmp_path, scenario, "--zero-at", "1,2,3,4,5,6")


def test_a_pad_jog_reaches_the_fake_as_padjog_sends_it(tmp_path):
    """Same stick, same bytes: through the server's pad and through the pad as a465-padjog builds it (straight on the arm)."""
    seen = {}

    async def through_server(client, port, robot):
        app = client.app
        await drive(app[server.GAMEPAD].logic, LEFT, {"l1"}, 0.8)
        await drive(app[server.GAMEPAD].logic, NEUTRAL, set(), 0.3)
        seen["server"] = [d for _, d in port.moves()]
    with_real(tmp_path, through_server)

    (tmp_path / "again").mkdir()
    args, port, said, robot = start(tmp_path / "again")

    async def straight():
        pad = realmode.build_pad(robot.arm)                   # a465-padjog hands the pad the arm itself
        await drive(pad.logic, LEFT, {"l1"}, 0.8)
        await drive(pad.logic, NEUTRAL, set(), 0.3)
    asyncio.run(straight())
    seen["padjog"] = [d for _, d in port.moves()]
    robot.close()
    assert seen["server"] and set(seen["server"]) == set(seen["padjog"])
    assert seen["server"][0] == jogd.command_bytes(0, 1, 10)


def test_stop_square_and_the_dead_man(tmp_path):
    async def scenario(client, port, robot):
        logic = client.app[server.GAMEPAD].logic
        await drive(logic, LEFT, {"l1"}, 0.6)
        assert port.move is not None
        n = len(port.writes)
        await drive(logic, LEFT, {"l1", "square"}, 0.1)     # Square: stop, no matter what
        await asyncio.sleep(0.4)
        assert port.move is None and b"." in [d for _, d in port.writes[n:]]
        await drive(logic, LEFT, {"l1"}, 0.6)
        assert port.move is not None
        await drive(logic, LEFT, set(), 0.1)                # L1 let go: the jog ends
        await asyncio.sleep(0.4)
        assert port.move is None
        await drive(logic, LEFT, {"l1"}, 0.6)
        assert port.move is not None
        await asyncio.sleep(0.8)                            # the pad goes quiet: nothing refreshes the jog
        assert port.move is None
        await drive(logic, LEFT, {"l1"}, 0.6)
        logic.release()                                     # controller gone or silent: the arm is halted
        await asyncio.sleep(0.4)
        assert port.move is None
    with_real(tmp_path, scenario)


def test_every_unproven_action_is_refused_with_its_message_and_nothing_is_sent(tmp_path):
    async def scenario(client, port, robot):
        bodies = {"goto": {"pose": "ready"}, "armpower": {"on": True}, "gripper": {"open": False}, "light": {"on": True},
                  "tool": {"on": True}, "track": {"fitted": True}, "job": {"picks": ["C10"], "places": ["L20"]}}
        for op in realmode.REFUSED:
            status, body = await post(client, op, bodies.get(op, {}))
            assert status == 400 and body["error"] == realmode.REFUSED[op], op
        status, body = await post(client, "goto", {"joints": [0, 0, 0, 0, 0, 0]})
        assert status == 400 and body["error"] == realmode.REFUSED["goto"]
        status, body = await post(client, "jog", {"frame": "joint", "vec": [1, 0, 0, 0, 0, 0]})
        assert status == 400 and body["error"] == realmode.JOG_REFUSED
        status, body = await post(client, "jog", {"frame": "world", "vec": [0] * 6, "aux": [1, 0]})
        assert status == 400
        ws = await client.ws_connect("/api/ws")
        await ws.send_json({"op": "home"})
        for _ in range(30):
            msg = await ws.receive_json(timeout=2)
            if msg.get("error"):
                assert msg == {"error": realmode.REFUSED["home"], "op": "home"}
                break
        else:
            pytest.fail("no refusal over the WebSocket")
        await ws.close()
        assert port.moves() == [] and robot.arm.frame == "joint"
        state = (await (await client.get("/api/state")).json())["robot"]
        assert set(state["real"]["refused"]) == set(realmode.REFUSED) | {"jog"}
    with_real(tmp_path, scenario)


def test_halt_speed_and_a_zero_jog_still_work_from_the_page(tmp_path):
    async def scenario(client, port, robot):
        assert (await post(client, "halt"))[0] == 200
        status, body = await post(client, "speed", {"percent": 15})
        assert status == 200 and body["robot"]["speed"] == 15
        status, body = await post(client, "speed", {"percent": 60})        # held to --max-speed
        assert status == 400 and "25%" in body["error"] and robot.arm.speed == 25
        status, _ = await post(client, "jog", {"frame": "joint", "vec": [0] * 6, "ttl": 0.05})
        assert status == 200 and robot.arm.frame == "joint"
    with_real(tmp_path, scenario)


def test_clean_shutdown_halts_and_leaves_the_controller_at_its_prompt(tmp_path):
    async def scenario(client, port, robot):
        await drive(client.app[server.GAMEPAD].logic, LEFT, {"l1"}, 0.6)
        assert port.move is not None                        # the app is torn down with the arm moving
        scenario.t = time.monotonic()
    port, said, robot = with_real(tmp_path, scenario)
    tail = [d for t, d in port.writes if t >= scenario.t]
    assert b"." in tail and b"q" in tail and tail.index(b".") < tail.index(b"q")
    assert port.mode == "shell" and port.closed and not robot.arm._thread.is_alive()
    assert not [s for s in said if "!!!" in s]


def test_a_missing_pad_is_not_a_problem_and_a_bad_frame_list_is_refused(tmp_path):
    for extra in (("--frames", "world"), ("--frames", "joint,sideways"), ("--joint-cap", "2=0"), ("--speed", "30"),
                  ("--frame-cap", "joint=5"), ("--max-speed", "0")):
        with pytest.raises(SystemExit):
            real_args(tmp_path, *extra)


def test_the_sim_is_the_default_and_unchanged(tmp_path):
    args = server.parse_args([])
    assert args.arm == "sim" and args.port == 8465
    app = server.build_app(use_gamepad=False)
    assert app[server.REAL] is None and isinstance(app[server.ROBOT], SimRobot)
    for extra in (["--serial", "x"], ["--speed", "20"], ["--max-speed", "30"], ["--frames", "joint"], ["--zero-at", "0,0,0,0,0,0"], ["--poses", "x"]):
        with pytest.raises(SystemExit):
            server.parse_args(extra)

    async def scenario():
        async with TestClient(TestServer(app)) as client:
            state = (await (await client.get("/api/state")).json())["robot"]
            assert state["backend"] == "mock" and "real" not in state
            model = await (await client.get("/api/model")).json()
            assert model["real"] is False and model["gamepad_help"]["after"] != realmode.REAL_HELP_AFTER
            assert (await post(client, "armpower", {"on": True}))[0] == 200
            assert (await post(client, "home"))[0] == 200
    asyncio.run(scenario())


def load_padjog():
    loader = importlib.machinery.SourceFileLoader("padjog_script", SCRIPT)
    spec = importlib.util.spec_from_loader("padjog_script", loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


def test_padjog_and_the_server_build_the_same_arm_from_the_same_options(tmp_path, monkeypatch):
    calls = []

    class Recorder:
        def __init__(self, *args, **kwargs):
            calls.append((args, kwargs))

    monkeypatch.setattr(jogd, "JogdArm", Recorder)
    padjog = load_padjog()
    local = tmp_path / "jogd-c"
    local.write_bytes(PROGRAM)
    common = ["--baud", "9600", "--speed", "12", "--zero-at", "1,2,3,4,5,6", "--no-respeed", "--stick-speed", "--frames", "joint,world,tool",
              "--program-c", str(local), "--max-speed", "30", "--joint-cap", "1=20", "--frame-cap", "world=10", "--no-limit-guard",
              "--poses", str(tmp_path / "p.json"), "--goto-speed", "7"]
    for option in ([], ["--max-speed", "40"]):
        calls.clear()
        pad_args = padjog.parse_args(["--jogd", "--port", "/dev/fake", *common, *option])
        padjog.make_arm(pad_args)
        srv_args = server.parse_args(["--arm", "real", "--serial", "/dev/fake", *common, *option])
        realmode.build_arm(srv_args)
        (pa, pk), (sa, sk) = calls
        assert pa == sa == ("/dev/fake", 9600)
        store_p, store_s = pk.pop("poses"), sk.pop("poses")
        assert store_p.path == store_s.path
        assert pk.pop("say") is padjog.say and sk.pop("say") is realmode.say
        assert pk == sk
        assert pk["frames"] == ("joint", "world", "tool") and pk["max_speed"] == (40 if option else 30) and pk["respeed"] is False
        assert pk["stick_speed"] is True and pk["joint_caps"] == {1: 20} and pk["limit_guard"] is False and pk["goto_speed"] == 7
        assert pk["zero_at"] == [1.0, 2.0, 3.0, 4.0, 5.0, 6.0] and pk["frame_caps"]["world"] == 10


def test_padjog_defaults_are_unchanged(tmp_path, monkeypatch):
    calls = []

    class Recorder:
        def __init__(self, *args, **kwargs):
            calls.append((args, kwargs))

    monkeypatch.setattr(jogd, "JogdArm", Recorder)
    padjog = load_padjog()
    args = padjog.parse_args(["--jogd", "--poses", str(tmp_path / "p.json")])
    assert args.status_port == 8466 and args.frames == ("joint",) and args.speed == 10 and args.baud == 38400
    padjog.make_arm(args)
    (_, kwargs), = calls
    kwargs.pop("say"), kwargs.pop("poses")
    assert kwargs == dict(zero_at=None, max_speed=25, respeed=True, stick_speed=False, joint_caps=None, frame_caps=None,
                          frames=("joint",), local_c=jogd.LOCAL_C, limit_guard=True, goto_speed=10)
    plain = padjog.parse_args([])
    assert plain.status_port == 0 and plain.serial == os.environ.get("A465_PORT", "/dev/ttyUSB0")


def test_the_server_pad_is_built_by_the_shared_function_and_lets_the_arm_answer_the_pad(tmp_path):
    args, port, said, robot = start(tmp_path)
    try:
        app = server.build_app(use_gamepad=False, real=robot)
        pad = app[server.GAMEPAD]
        assert pad.logic.robot is robot and robot.pad is pad
        for name in ("jog", "halt", "set_speed", "goto_hold", "save_pose", "next_pose", "selected_pose", "set_gripper", "home", "cycle_start"):
            assert getattr(robot, name) == getattr(robot.arm, name), name        # the pad's calls are the arm's own
        for call in (lambda: robot.home(), lambda: robot.cycle_start(), lambda: robot.set_gripper(True), lambda: robot.set_arm_power(True)):
            with pytest.raises(RobotError):
                call()
    finally:
        robot.close()


def test_api_frame_sets_the_pad_frame_and_the_arm_follows(tmp_path):
    async def scenario(client, port, robot):
        pad = client.server.app[server.GAMEPAD]
        watch = realmode.PadWatch(robot.arm, pad, robot.store, lambda *_: None)
        status, body = await post(client, "frame", {"frame": "tool"})
        assert status == 200 and body["frame"] == "tool" and pad.logic.frame == "tool"
        assert (await (await client.get("/api/state")).json())["robot"]["real"]["pad_frame"] == "tool"
        watch.poll()
        assert robot.arm._frame_req == "tool"
        for bad in ({"frame": "sideways"}, {}, {"frame": 3}):
            status, body = await post(client, "frame", bad)
            assert status == 400 and "unknown frame" in body["error"]
        assert pad.logic.frame == "tool"
    with_real(tmp_path, scenario)


def test_api_frame_refuses_a_frame_switched_off(tmp_path):
    async def scenario(client, port, robot):
        status, body = await post(client, "frame", {"frame": "world"})
        assert status == 400 and "switched off" in body["error"]
        assert client.server.app[server.GAMEPAD].logic.frame == "joint"
        assert (await post(client, "frame", {"frame": "joint"}))[0] == 200
    with_real(tmp_path, scenario, "--frames", "joint,tool")
