"""The real arm through jogd, built in ONE place for both programs that drive it.

`scripts/a465-padjog --jogd` and `python3 -m a465.server --arm real` both build their arm, their pad and their
status lines with the functions here, so they cannot drift apart. The options are defined once (add_arguments),
checked once (normalise) and turned into a JogdArm once (build_arm).

RealRobot is the thin adapter the web server needs on top of a JogdArm: the server's page and API were written for
the simulated arm (a465/sim.py) and read state keys (pose, homed, track, parts ...) that JogdArm does not have.
RealRobot adds them, and refuses every page or API command that has not been proven on the real arm. The pad does
not go through those refusals: its calls reach the JogdArm unchanged (attribute lookup falls through to the arm).
"""
import os
import socket
import sys
import time

import numpy as np

from . import crs, jogd, model, planner, poses
from .gamepad import Gamepad
from .sim import RobotError

START = time.monotonic()
DEFAULT_SERIAL = "/dev/ttyUSB0"
DEFAULT_SPEED = 10
SERVER_FRAMES = "joint,world,tool"      # the server's default: the page and the pad's Options button have all three
PAUSE_STATE = "waiting for the front-panel button"


def say(text):
    print(f"{time.monotonic() - START:8.1f}  {text}", flush=True)


def lan_address():
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.connect(("192.0.2.1", 9))         # no packet is sent: this only picks the outgoing interface
            return probe.getsockname()[0]
    except OSError:
        return "localhost"


# ---- options ---------------------------------------------------------------------------------------------------

JOGD_ONLY_OPTIONS = ("--max-speed", "--no-respeed", "--stick-speed", "--joint-cap", "--frame-cap", "--no-limit-guard",
                     "--poses", "--goto-speed")


def add_arguments(ap, serial_flag="--port", frames_default="joint", scope="with --jogd: "):
    """The options both programs have, with the same names and defaults. `scope` is put in front of the help of the
    ones that only mean something for the jogd arm."""
    ap.add_argument(serial_flag, dest="serial", default=os.environ.get("A465_PORT", DEFAULT_SERIAL),
                    metavar="PORT" if serial_flag == "--port" else "DEVICE", help="the controller's serial port")
    ap.add_argument("--baud", type=int, default=38400)
    ap.add_argument("--speed", type=int, default=DEFAULT_SPEED, choices=range(1, 100), metavar="PERCENT",
                    help=f"starting speed (default {DEFAULT_SPEED}); "
                    + (f"at most {crs.MAX_SPEED_PCT} without --jogd, at most --max-speed with it" if serial_flag == "--port" else "at most --max-speed"))
    ap.add_argument("--zero-at", metavar="J1,J2,J3,J4,J5,J6",
                    help="the controller's reading of each joint at the true zero pose (arm straight up, every joint mid-travel); "
                         "use 0,0,0,0,0,0 after /diag/zero at that pose. Turns on soft limits")
    ap.add_argument("--no-respeed", action="store_true", help=scope + "never change the speed of a jog that is running (it stays what the first 0.12 s picked)")
    ap.add_argument("--stick-speed", action="store_true",
                    help=scope + "how far the stick is pushed sets the speed of a jog when it starts. Without it the stick "
                         "gives the direction only and every jog runs at the pad's speed setting (L1 + R1 + L2 / R2)")
    ap.add_argument("--frames", default=frames_default, metavar="joint[,world,tool]",
                    help=scope + f"the frames the Options button may use (default {frames_default}"
                         + ("" if "," in frames_default else ": world and tool stay off until a bench run has confirmed what each axis does on this arm") + ")")
    ap.add_argument("--program-c", metavar="LOCAL", default=None,
                    help=scope + "with world or tool in --frames: the local jogd-c file to use (default controller/programs/jogd-c)")
    ap.add_argument("--max-speed", type=int, default=jogd.DEFAULT_MAX_SPEED, choices=range(1, 101), metavar="1-100",
                    help=scope + "the most speed (percent) the arm is ever sent, also jogd's own clamp (default %(default)s)")
    ap.add_argument("--joint-cap", metavar="J=PCT,...", default=None,
                    help=scope + "speed cap (percent, 1 to 99) per joint in the joint frame, like 2=25,3=25 (the default); `none` for no caps")
    ap.add_argument("--frame-cap", metavar="FRAME=PCT,...", default=None,
                    help=scope + "speed cap (percent, 1 to 99) for the world and tool frames, like world=15,tool=15 (the default)")
    ap.add_argument("--no-limit-guard", action="store_true",
                    help=scope + "turn the joint-limit guard off (in world and tool frames the PC otherwise stops a move before a joint "
                         "reaches its limit, and refuses a start that would push further into one)")
    ap.add_argument("--poses", metavar="FILE", default=None,
                    help=scope + f"the file of saved poses (default {poses.DEFAULT_PATH})")
    ap.add_argument("--goto-speed", type=int, default=jogd.DEFAULT_GOTO_SPEED, choices=range(1, 51), metavar="1-50",
                    help=scope + "the speed (percent) of a go-to to a saved pose (default %(default)s; never above --max-speed)")


ARM_DESTS = ("serial", "baud", "speed", "zero_at", "no_respeed", "stick_speed", "frames", "program_c", "max_speed", "joint_cap",
             "frame_cap", "no_limit_guard", "poses", "goto_speed")     # the options of add_arguments, by name in args


def jogd_options_used(args):
    """True when an option that only the jogd arm has was given a non-default value."""
    return (args.max_speed != jogd.DEFAULT_MAX_SPEED or args.no_respeed or args.stick_speed or args.joint_cap is not None
            or args.frame_cap is not None or args.no_limit_guard or args.poses is not None
            or args.goto_speed != jogd.DEFAULT_GOTO_SPEED)


def normalise(ap, args, jogd_arm):
    """Check the options and turn their text into values (args.joint_caps, frame_caps, frames as a tuple). ap.error() on a
    mistake. `jogd_arm` says whether the jogd arm is the one being built."""
    try:
        args.joint_caps = None if args.joint_cap is None else jogd.parse_joint_caps(args.joint_cap)
        args.frame_caps = None if args.frame_cap is None else jogd.parse_frame_caps(args.frame_cap)
    except ValueError as err:
        ap.error(str(err))
    args.frames = tuple(f.strip() for f in args.frames.split(",") if f.strip())
    if "joint" not in args.frames or any(f not in jogd.FRAME_MODE for f in args.frames):
        ap.error(f"--frames must include joint and come from {', '.join(jogd.FRAME_MODE)}")
    if args.program_c is not None and not (jogd_arm and {"world", "tool"} & set(args.frames)):
        ap.error("--program-c needs --jogd (a465-padjog) or --arm real (the server), and world or tool in --frames")
    if jogd_arm and args.max_speed > jogd.TOP_SPEED:
        print(f"--max-speed {args.max_speed}: jogd's command carries two digits, so {jogd.TOP_SPEED} is the top; using {jogd.TOP_SPEED}")
        args.max_speed = jogd.TOP_SPEED
    if args.speed > (args.max_speed if jogd_arm else crs.MAX_SPEED_PCT):
        ap.error(f"--speed {args.speed} is above the limit of {args.max_speed if jogd_arm else crs.MAX_SPEED_PCT}")


def zero_at_of(args):
    zero_at = [float(v) for v in args.zero_at.split(",")] if args.zero_at else None
    if zero_at is not None and len(zero_at) != 6:
        sys.exit("--zero-at needs six numbers, one per joint")
    return zero_at


# ---- building --------------------------------------------------------------------------------------------------

def arm_kwargs(args, store, say_fn=say):
    """The JogdArm constructor arguments for these options (the one definition of what `--jogd` builds)."""
    return dict(say=say_fn, zero_at=zero_at_of(args), max_speed=args.max_speed, respeed=not args.no_respeed,
                stick_speed=args.stick_speed, joint_caps=args.joint_caps, frame_caps=args.frame_caps,
                frames=args.frames, local_c=args.program_c or jogd.LOCAL_C,
                limit_guard=not args.no_limit_guard, poses=store, goto_speed=args.goto_speed)


def build_arm(args, say_fn=say, **extra):
    """(JogdArm, PoseStore) for the options. `extra` is for tests (serial_port=, log_dir=, local=, clock= ...). RobotError
    when the arm cannot be started: the caller reports it."""
    store = poses.PoseStore(args.poses)
    say_fn(f"poses: {store.path}: {len(store)} saved" + (f" (selected {store.selected()})" if store.selected() else ""))
    if store.message:
        say_fn(store.message)
    kwargs = arm_kwargs(args, store, say_fn)
    kwargs.update(extra)
    return jogd.JogdArm(args.serial, args.baud, **kwargs), store


def build_pad(robot, device=None):
    """The pad driver. Both programs call this, so both have the same button map and the same dead-man."""
    return Gamepad(robot, device)


def say_caps(arm, say_fn=say):
    joints = arm.joint_caps
    say_fn("speed caps: " + (", ".join(f"joint {j} {c}%" for j, c in sorted(joints.items())) if joints else "no joint caps")
           + "; " + ", ".join(f"{f} frame {c}%" for f, c in arm.frame_caps.items()) + f"; max speed {arm.max_speed}%")
    if arm.limit_guard:
        say_fn("joint-limit guard (world and tool frames): " + ", ".join(f"J{i + 1} {lo:g}..{hi:g}" for i, (lo, hi) in enumerate(arm.guard_limits))
               + f"; margin {jogd.GUARD_MARGIN_DEG:g} deg, look-ahead {jogd.GUARD_LOOKAHEAD_S:g} s")
    else:
        say_fn("joint-limit guard: OFF (--no-limit-guard): a move into a joint limit makes the controller kill the jog program")


def say_connected(arm, say_fn=say):
    switches = arm.state()["home_switches"]
    say_fn(("connected to the arm, true angles, NO soft limits (jogd).  " if arm.zero_at else "connected to the arm, NO soft limits.  ")
           + "  ".join(f"J{i + 1} {a:8.2f}" for i, a in enumerate(arm.true_joints() or arm.joints))
           + ("   home switches " + "".join(str(b) for b in switches) if switches else ""))


def start_arm(arm, args, say_fn=say):
    """What a465-padjog --jogd does once the arm is built: the starting speed and the report of what was built."""
    arm.speed = args.speed
    say_caps(arm, say_fn)
    say_connected(arm, say_fn)


def pad_state(arm, pad, store):
    """The arm's state plus the pad's, for the status page (a465/indicator.py)."""
    state = arm.state()
    status = pad.status()
    state["pad"] = {"connected": status["connected"], "name": status["name"], "l1": bool(status["enabled"])}
    state["speed"] = arm.speed
    state["selected"] = store.selected() if store is not None else None
    return state


class PadWatch:
    """Once per 0.1 s: carry the pad's frame (Options button) to the arm at once, and print a line when something changed.
    The arm's frame switch happens at the button press, not at the next push."""

    def __init__(self, arm, pad, store, say_fn=say, jogd_arm=True):
        self.arm, self.pad, self.store, self.say, self.jogd = arm, pad, store, say_fn, jogd_arm
        self.last = None
        self.frame_seen = getattr(arm, "frame", None)

    def poll(self):
        arm, store, status = self.arm, self.store, self.pad.status()
        if self.jogd and status["frame"] != self.frame_seen:
            self.frame_seen = status["frame"]
            try:
                arm.set_frame(self.frame_seen)
            except RobotError as err:
                self.say(f"cannot change frame: {err}")
        goto = arm.state().get("goto") if self.jogd else None
        goto_text = (f"{goto['name']} {'arrived' if goto['arrived'] else 'running' if goto['running'] else 'starting'}"
                     + (" (line)" if goto["straight"] else "")) if goto else ""
        now = (status["connected"], status["name"], status["message"], status["enabled"], status["frame"], arm.speed, arm.notice,
               store.selected() if store is not None else None, goto_text)
        if now != self.last:
            self.say(f"pad: {'connected' if now[0] else 'NOT connected'} ({now[1]})  L1 {'held' if now[3] else 'up'}  mode {now[4]}  speed {now[5]}%"
                     + (f"  | {now[2]}" if now[2] else "") + (f"  | arm: {now[6]}" if now[6] else "")
                     + (f"  | pose {now[7]}" if now[7] else "") + (f"  | go-to {now[8]}" if now[8] else ""))
            self.last = now


# ---- the web server's view of the real arm ----------------------------------------------------------------------

# What the page and the API refuse on the real arm: nothing here has been tried on it. The pad's own buttons are not in this
# table: they reach the arm directly and behave as a465-padjog --jogd does.
REFUSED = {
    "home": "home is not available on the real arm from the page: homing is done with scripts/a465-home",
    "goto": "go-to from the page is not available on the real arm yet: use a saved pose on the pad (hold L1 + Triangle)",
    "cycle": "the pick and place cycle runs only on the simulated arm so far",
    "job": "pick and place is not available on the real arm: it runs only on the simulated arm so far",
    "track": "the track and the carousel are not connected to the real arm",
    "gripper": "the gripper is not connected to the real arm from this program yet",
    "light": "the light output is not connected to the real arm from this program yet",
    "tool": "the tool output is not connected to the real arm from this program yet",
    "armpower": "arm power is switched at the controller's front panel",
}
JOG_REFUSED = "jogging from the page is not available on the real arm yet: use the pad (hold L1 and push a stick)"

# The legend for the pad on the real arm (the sim legend lists buttons that do nothing here).
REAL_HELP_AFTER = [
    ["L1 + R1 + L2 / R2", "speed down / up"],
    ["L1 + Triangle", "hold to go to the selected saved pose (joint move)"],
    ["L1 + R1 + Triangle", "hold to go to the selected saved pose in a straight line"],
    ["L1 + R1 + Cross", "select the next saved pose"],
]


class RealRobot:
    """A JogdArm shaped for the web server. Everything not defined here is the arm's own (the pad calls it that way)."""

    backend = jogd.JogdArm.backend

    def __init__(self, arm, store=None):
        self.arm, self.store = arm, store
        self.pad = None                    # set by the server: the Gamepad, for the pad's frame and enable in state()
        self.job = planner.Job()           # nothing is planned on the real arm: an empty job keeps /api/job answering
        self.job.track_fitted = False
        self.track = 0.0
        self.carousel_fitted = False
        self.job_version = 0
        self.t0 = time.monotonic()

    def __getattr__(self, name):           # only for names RealRobot does not have: jog, halt, set_speed, goto_hold, speed ...
        return getattr(self.arm, name)

    def step(self, dt=0.0):
        """The simulation's tick. The arm has a thread of its own: nothing to do."""

    def plan(self):
        return self.job.plan(np.zeros(6), 0.0, self.arm.speed, True)

    def screen(self, op, body, source):
        """The server calls this before a command from the page or the API. Raises RobotError for what is not allowed on the
        real arm; returns True when it has dealt with the command itself, False to let it run."""
        if op == "jog":
            vec = body.get("vec") if isinstance(body, dict) else None
            aux = body.get("aux", (0.0, 0.0)) if isinstance(body, dict) else None
            try:
                still = not any(float(v) for v in list(vec) + list(aux))
            except (TypeError, ValueError):
                still = False
            if not still:
                raise RobotError(JOG_REFUSED)
            self.arm.halt()                # the page's "let go" is a zero jog: it stops, and never changes the frame
            return True
        if op in REFUSED:
            raise RobotError(REFUSED[op])
        return False

    def state(self):
        s = self.arm.state()
        true = s["true_joints"]
        angles = list(true if true is not None else s["joints"])
        tcp, rot, _, _ = model.forward(angles, 0.0)
        yaw, pitch, roll = model.yaw_pitch_roll(rot)
        limit = s["limit"]
        at_limit = [bool(limit) and i + 1 == limit["joint"] for i in range(6)]
        pad = self.pad.status() if self.pad is not None else None
        stored = self.store.list() if self.store is not None else []
        out = dict(s)
        out.update({
            "t": round(time.monotonic() - self.t0, 3),
            "joints": [round(float(a), 3) for a in angles],
            "controller_joints": list(s["joints"]),
            "track": 0.0, "carousel": 0.0, "carousel_fitted": False, "track_fitted": False, "track_moves": False,
            "pose": {"x": round(float(tcp[0]), 2), "y": round(float(tcp[1]), 2), "z": round(float(tcp[2]), 2),
                     "yaw": round(yaw, 2) + 0.0, "pitch": round(pitch, 2) + 0.0, "roll": round(roll, 2) + 0.0},
            "arm_power": True,
            "homed": true is not None,
            "at_limit": at_limit, "track_at_limit": False,
            "gripper_open": True, "light": False, "tool": False,
            "parts": [], "job_version": 0,
        })
        out["real"] = {
            "angles": "true" if true is not None else "controller",
            "jogd": s["jogd"],
            "needs_button": s["jogd"] == PAUSE_STATE,
            "controller_message": s["controller_message"],
            "frames": list(self.arm.frames),
            "pad_frame": pad["frame"] if pad else None,
            "pad_enabled": bool(pad and pad["enabled"]),
            "selected_pose": self.store.selected() if self.store is not None else None,
            "poses": [{"name": p["name"], "joints": p["joints"]} for p in stored],
            "refused": sorted(REFUSED) + ["jog"],
            "refused_text": {**REFUSED, "jog": JOG_REFUSED},
        }
        return out

    def close(self):
        self.arm.close()
