"""Web server for the A465: REST commands, a WebSocket state stream, and the web page.

    python3 -m a465.server            # http://<this machine>:8465, the simulated arm
    python3 -m a465.server --arm real # the same page and pad on the REAL arm, through jogd (see docs/USAGE.md)

REST: GET /api/state, GET /api/model, GET /api/job, POST /api/<command> with a JSON body.
WebSocket /api/ws: pushes state 20 times a second; accepts {"op": <command>, ...}.
Commands: jog, halt, speed, armpower, home, goto, cycle, job, track, gripper, light, tool (see README).
"""
import argparse
import asyncio
import json
import pathlib

from aiohttp import WSCloseCode, WSMsgType, web

from . import model, realmode
from .gamepad import HELP, Gamepad
from .sim import FRAMES, RobotError, SimRobot

WEB = pathlib.Path(__file__).parent / "web"
SIM_HZ, PUSH_HZ = 50, 20
COMMANDS = ("jog", "halt", "speed", "armpower", "home", "goto", "cycle", "job", "track", "gripper", "light", "tool")
ROBOT = web.AppKey("robot", SimRobot)
GAMEPAD = web.AppKey("gamepad", Gamepad)
USE_GAMEPAD = web.AppKey("use_gamepad", bool)
SOCKETS = web.AppKey("sockets", set)
REAL = web.AppKey("real", object)        # the realmode.RealRobot, or None for the simulated arm


def _flag(body, key):
    if not isinstance(body.get(key), bool):
        raise RobotError(f"'{key}' must be true or false")
    return body[key]


def apply(robot, op, body, source):
    """Run one command against the robot. Raises RobotError with the reason if refused."""
    if not isinstance(body, dict):
        raise RobotError("command body must be a JSON object")
    screen = getattr(robot, "screen", None)       # the real arm refuses what has not been proven on it
    if screen is not None and op in COMMANDS and screen(op, body, source):
        return
    if op == "jog":
        robot.jog(body.get("frame"), body.get("vec"), body.get("ttl", 0.3), source, body.get("aux", (0.0, 0.0)))
    elif op == "halt":
        robot.halt()
    elif op == "speed":
        robot.set_speed(body.get("percent"))
    elif op == "armpower":
        robot.set_arm_power(_flag(body, "on"))
    elif op == "goto":
        if "pose" not in body and "joints" not in body:
            raise RobotError("goto needs 'pose' or 'joints'")
        robot.goto(body["pose"] if "pose" in body else body["joints"], source)
    elif op == "home":
        robot.home(source)
    elif op == "cycle":
        robot.cycle_start(source)
    elif op == "job":
        robot.set_job(body.get("picks"), body.get("places"), body.get("plane_z"), body.get("zones"))
    elif op == "track":
        robot.set_track(body.get("fitted"), body.get("moves"), body.get("carousel"))
    elif op == "gripper":
        robot.set_gripper(_flag(body, "open"))
    elif op == "light":
        robot.set_light(_flag(body, "on"))
    elif op == "tool":
        robot.set_tool(_flag(body, "on"))
    else:
        raise RobotError(f"unknown command '{op}'; commands are {', '.join(COMMANDS)}")


def snapshot(app):
    return {"robot": app[ROBOT].state(), "gamepad": app[GAMEPAD].status()}


async def get_state(request):
    return web.json_response(snapshot(request.app))


async def get_model(request):
    real = request.app[REAL]
    help_ = HELP if real is None else {**HELP, "after": realmode.REAL_HELP_AFTER}
    return web.json_response({**model.describe(), "frames": FRAMES, "commands": COMMANDS, "gamepad_help": help_, "real": real is not None})


def job_report(robot):
    """The grid, the chosen cells, and the cycle planned from where the arm is now."""
    return robot.job.describe(robot.plan(), robot.track)


async def get_job(request):
    return web.json_response(job_report(request.app[ROBOT]))


async def post_command(request):
    robot, op = request.app[ROBOT], request.match_info["op"]
    try:
        body = await request.json() if request.can_read_body else {}
        apply(robot, op, body, "api")
    except json.JSONDecodeError:
        return web.json_response({"error": "body is not valid JSON"}, status=400)
    except RobotError as err:
        return web.json_response({"error": str(err)}, status=400)
    reply = {"ok": True, "robot": robot.state()}
    if op in ("job", "track"):
        reply["job"] = job_report(robot)
    return web.json_response(reply)


async def post_frame(request):
    """Set the pad's frame (what the Options button cycles). In real mode PadWatch carries it to the arm within 0.1 s."""
    app = request.app
    try:
        body = await request.json() if request.can_read_body else {}
    except json.JSONDecodeError:
        return web.json_response({"error": "body is not valid JSON"}, status=400)
    frame = body.get("frame") if isinstance(body, dict) else None
    allowed = list(app[REAL].arm.frames) if app[REAL] is not None else list(FRAMES)
    if frame not in FRAMES:
        return web.json_response({"error": f"unknown frame {frame!r}: use one of {', '.join(FRAMES)}"}, status=400)
    if frame not in allowed:
        return web.json_response({"error": f"{frame} frame is switched off here (--frames): allowed are {', '.join(allowed)}"}, status=400)
    app[GAMEPAD].logic.frame = frame
    return web.json_response({"ok": True, "frame": frame})


async def websocket(request):
    ws = web.WebSocketResponse(heartbeat=10)
    await ws.prepare(request)
    request.app[SOCKETS].add(ws)
    try:
        async for msg in ws:
            if msg.type != WSMsgType.TEXT:
                continue
            op = None
            try:
                body = json.loads(msg.data)
                op = body.get("op") if isinstance(body, dict) else None
                apply(request.app[ROBOT], op, body, "web")
            except json.JSONDecodeError:
                await ws.send_json({"error": "message is not valid JSON"})
            except RobotError as err:
                await ws.send_json({"error": str(err), "op": op})
    finally:
        request.app[SOCKETS].discard(ws)
    return ws


async def index(request):
    return web.FileResponse(WEB / "index.html")


async def _simulate(app):
    loop = asyncio.get_running_loop()
    last = loop.time()
    while True:
        await asyncio.sleep(1 / SIM_HZ)
        now = loop.time()
        app[ROBOT].step(min(now - last, 0.1))
        last = now


async def _push(app):
    while True:
        await asyncio.sleep(1 / PUSH_HZ)
        if not app[SOCKETS]:
            continue
        text = json.dumps(snapshot(app))
        for ws in list(app[SOCKETS]):
            try:
                await ws.send_str(text)
            except (ConnectionError, RuntimeError):
                app[SOCKETS].discard(ws)


async def _watch_pad(app):
    """Real arm: the pad's frame goes to the arm at once, and changes are printed like a465-padjog prints them."""
    watch = realmode.PadWatch(app[REAL].arm, app[GAMEPAD], app[REAL].store, realmode.say)
    while True:
        watch.poll()
        await asyncio.sleep(0.1)


async def _background(app):
    real = app[REAL]
    jobs = [_push(app)] + ([_watch_pad(app)] if real is not None else [_simulate(app)])
    if app[USE_GAMEPAD]:
        jobs.append(app[GAMEPAD].run())
    tasks = [asyncio.ensure_future(j) for j in jobs]
    yield
    for task in tasks:                     # the pad's task halts the arm as it ends
        task.cancel()
    await asyncio.gather(*tasks, return_exceptions=True)
    if real is not None:                   # halt, leave jogd, leave the controller at its prompt
        await asyncio.to_thread(real.close)
        realmode.say("stopped; the controller is back at its system prompt")


async def _on_shutdown(app):
    """First thing on SIGINT / SIGTERM: stop the real arm, and close the pages so the server does not wait for them."""
    if app[REAL] is not None:
        app[REAL].halt()
    for ws in list(app[SOCKETS]):
        await ws.close(code=WSCloseCode.GOING_AWAY, message=b"server shutting down")


@web.middleware
async def _no_cache(request, handler):
    response = await handler(request)
    response.headers.setdefault("Cache-Control", "no-cache")
    return response


def build_app(use_gamepad=True, gamepad_device=None, track=True, carousel=True, real=None):
    """`track` and `carousel` say whether those axes start fitted (the command line starts without them).
    `real`: a realmode.RealRobot (a JogdArm already started) to serve instead of the simulated arm."""
    app = web.Application(middlewares=[_no_cache])
    app[REAL] = real
    if real is None:
        app[ROBOT] = SimRobot()
        app[ROBOT].job.track_fitted = track
        app[ROBOT].carousel_fitted = carousel
    else:
        app[ROBOT] = real
    app[GAMEPAD] = realmode.build_pad(app[ROBOT], gamepad_device)
    if real is not None:
        real.pad = app[GAMEPAD]
    app[USE_GAMEPAD] = use_gamepad
    app[SOCKETS] = set()
    app.add_routes([
        web.get("/", index),
        web.get("/api/state", get_state),
        web.get("/api/model", get_model),
        web.get("/api/job", get_job),
        web.get("/api/ws", websocket),
        web.post("/api/frame", post_frame),
        web.post("/api/{op}", post_command),
        web.static("/static", WEB),
    ])
    app.on_shutdown.append(_on_shutdown)
    app.cleanup_ctx.append(_background)
    return app


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="0.0.0.0", help="address to listen on (default: all interfaces)")
    ap.add_argument("--port", type=int, default=8465)
    ap.add_argument("--no-gamepad", action="store_true", help="do not look for a game controller")
    ap.add_argument("--gamepad", metavar="DEVICE", help="use this input device (e.g. /dev/input/event17) instead of the first controller found")
    ap.add_argument("--track", action="store_true", help="start with the track fitted (default: not fitted; the page can change it)")
    ap.add_argument("--carousel", action="store_true", help="start with the carousel fitted (default: not fitted; the page can change it)")
    ap.add_argument("--arm", choices=("sim", "real"), default="sim",
                    help="sim (default): the simulated arm. real: the REAL arm through jogd, with the options below, "
                         "the same ones as scripts/a465-padjog --jogd (the serial port is --serial here, --port is the web port)")
    realmode.add_arguments(ap, serial_flag="--serial", frames_default=realmode.SERVER_FRAMES, scope="with --arm real: ")
    args = ap.parse_args(argv)
    real = args.arm == "real"
    if not real:
        used = [("--serial" if dest == "serial" else "--" + dest.replace("_", "-")) for dest in realmode.ARM_DESTS
                if getattr(args, dest) != ap.get_default(dest)]
        if used:
            ap.error(f"{', '.join(used)} need --arm real")
    realmode.normalise(ap, args, real)
    return args


def start_real(args):
    """Build the real arm exactly as a465-padjog --jogd does (realmode.build_arm), and wrap it for the server."""
    try:
        arm, store = realmode.build_arm(args)
    except RobotError as err:
        raise SystemExit(f"cannot start: {err}")
    try:
        realmode.start_arm(arm, args)
    except BaseException:
        arm.close()
        raise
    return realmode.RealRobot(arm, store)


def main():
    args = parse_args()
    real = start_real(args) if args.arm == "real" else None
    try:
        app = build_app(not args.no_gamepad, args.gamepad, args.track, args.carousel, real=real)
        if real is not None:
            realmode.say(f"web page: http://{realmode.lan_address()}:{args.port}  (real arm: the pad jogs through this program)")
        web.run_app(app, host=args.host, port=args.port)      # SIGINT and SIGTERM end it through the cleanup above
    finally:
        if real is not None:
            real.close()                       # harmless when the cleanup already did it


if __name__ == "__main__":
    main()
