"""Test paths for the tool point, a check against the kinematic model, and analysis of a recorded run.

Pure software: nothing here talks to the arm. Units are millimetres and degrees unless a name says otherwise.

The pieces:
  * Pose: a tool position and a rotation matrix, with conversion to and from the controller's six numbers
    (x y z yaw pitch roll) and to the integer hundredths that controller programs exchange.
  * Path generators line(), polyline(), arc() and pen_strokes(). Each returns a PlannedPath: the locations to send plus the
    ideal geometry as a dense polyline (positions, rotations, distance along the path, corner positions).
  * ik() and preflight(): solve every location with the model before anything is sent, and report joint
    margins, joint steps, estimated joint speeds and nearness to a singularity.
  * analyse() and format_report(): compare recorded samples (time, motor counts) with the plan.

Pose convention (checked 2026-11-28 against four readings taken from the controller): the controller's
Z-Rot, Y-Rot and X-Rot are yaw, pitch and roll with R = Rz(yaw) Ry(pitch) Rx(roll), the same as
model.yaw_pitch_roll. The tool axis is column 0 of R. At pitch = +/-90 yaw and roll are not separate; the
model returns roll 0 there, and rot_from_ypr(yaw_pitch_roll(R)) still returns R.
"""
import math
from dataclasses import dataclass, field
from typing import List, NamedTuple, Optional, Tuple

import numpy as np

from . import calfile, model

DENSE_STEP_MM = 0.5      # default spacing of the dense ideal polyline
JACOBIAN_SCALE_MM = 500.0   # preflight singularity measure: linear Jacobian rows are divided by this (mm per radian)

# ---------------------------------------------------------------------------------- rotations and poses


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def rot_from_ypr(yaw, pitch, roll):
    """Rotation matrix Rz(yaw) Ry(pitch) Rx(roll), angles in degrees. The inverse of model.yaw_pitch_roll."""
    return _rz(math.radians(yaw)) @ _ry(math.radians(pitch)) @ _rx(math.radians(roll))


def rot_about(axis, angle_rad):
    """Rotation by angle_rad about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(angle_rad), math.sin(angle_rad)
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + s * k + (1.0 - c) * (k @ k)


def rot_angle_deg(a, b):
    """Angle in degrees of the rotation that takes matrix a to matrix b."""
    c = (np.trace(a.T @ b) - 1.0) / 2.0
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def tilt_deg(rot):
    """Angle of the tool axis (column 0 of the rotation) from straight down."""
    return math.degrees(math.acos(max(-1.0, min(1.0, -rot[2, 0]))))


def round_half_away(x):
    """Round to an integer, halves away from zero."""
    return int(math.floor(abs(x) + 0.5)) * (1 if x >= 0 else -1)


@dataclass
class Pose:
    """A tool pose: position (3 floats, mm) and a 3x3 rotation matrix (tool axis is column 0)."""
    pos: np.ndarray
    rot: np.ndarray

    def __post_init__(self):
        self.pos = np.array(self.pos, float).reshape(3)
        self.rot = np.array(self.rot, float).reshape(3, 3)


def pose_from_joints(joints):
    """The model's pose for joint angles in degrees."""
    p, r = model.forward(joints)[:2]
    return Pose(p, r)


def pose_to_world(pose):
    """(x, y, z, yaw, pitch, roll): mm and degrees, as the controller reports a world pose."""
    yaw, pitch, roll = model.yaw_pitch_roll(pose.rot)
    return (float(pose.pos[0]), float(pose.pos[1]), float(pose.pos[2]), yaw, pitch, roll)


def world_to_pose(six):
    """The Pose for (x, y, z, yaw, pitch, roll)."""
    x, y, z, yaw, pitch, roll = six
    return Pose((x, y, z), rot_from_ypr(yaw, pitch, roll))


def pose_to_hundredths(pose):
    """Six integers in hundredths (mm and degrees), rounded half away from zero: the `W x y z yaw pitch roll` numbers."""
    return tuple(round_half_away(v * 100.0) for v in pose_to_world(pose))


def pose_from_hundredths(six):
    """The Pose for six integers in hundredths."""
    return world_to_pose([v / 100.0 for v in six])


# ---------------------------------------------------------------------------------- path generators

@dataclass
class PlannedPath:
    """Locations to send plus the ideal geometry.

    poses: the locations in order (the start pose is first only when include_start was set).
    dense_pos (n x 3), dense_rot (n x 3 x 3): the ideal path as a dense polyline with the ideal rotation at each point.
    dense_s: distance along the dense polyline from its first point (the start), mm, measured on the final
        points (so it includes the effect of z_wave).
    dense_heading_deg: the heading (direction of travel projected on XY, degrees, unwrapped) applied at each point.
    loc_index: for each pose in `poses`, its index into the dense arrays.
    corners: s values of the corners: the vertex for a sharp corner, the middle of the arc for a rounded one.
    """
    start: Pose
    poses: List[Pose]
    dense_pos: np.ndarray
    dense_rot: np.ndarray
    dense_s: np.ndarray
    dense_heading_deg: np.ndarray
    loc_index: List[int]
    corners: List[float] = field(default_factory=list)
    spacing: float = 0.0

    @property
    def length(self):
        return float(self.dense_s[-1])

    def location_s(self):
        """Distance along the path of each pose in `poses`."""
        return [float(self.dense_s[i]) for i in self.loc_index]


def _unit(v):
    v = np.array(v, float)
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        raise ValueError("zero-length direction")
    return v / n


class _Line:
    def __init__(self, p0, p1):
        self.p0, self.p1 = np.array(p0, float), np.array(p1, float)
        self.length = float(np.linalg.norm(self.p1 - self.p0))
        self.tan = (self.p1 - self.p0) / self.length if self.length > 0 else np.zeros(3)

    def at(self, f):
        f = np.asarray(f, float)[:, None]
        return self.p0 + f * (self.p1 - self.p0), np.tile(self.tan, (len(f), 1))


class _Arc:
    def __init__(self, centre, axis, r0, sweep_rad):
        self.centre, self.axis, self.r0, self.sweep = np.array(centre, float), _unit(axis), np.array(r0, float), sweep_rad
        self.radius = float(np.linalg.norm(self.r0))
        self.length = abs(sweep_rad) * self.radius

    def at(self, f):
        pts, tans = [], []
        sign = 1.0 if self.sweep >= 0 else -1.0
        for fi in f:
            r = rot_about(self.axis, self.sweep * float(fi)) @ self.r0
            pts.append(self.centre + r)
            t = np.cross(self.axis, r)
            tans.append(sign * t / np.linalg.norm(t))
        return np.array(pts), np.array(tans)


def _heading(tangent, first_valid_fill=True):
    """Unwrapped heading (rad) of each tangent's XY part; a vertical tangent keeps the previous heading."""
    psi = np.zeros(len(tangent))
    valid = np.hypot(tangent[:, 0], tangent[:, 1]) > 1e-6
    last = None
    for i in range(len(tangent)):
        if valid[i]:
            psi[i] = math.atan2(tangent[i, 1], tangent[i, 0])
            last = psi[i]
        elif last is not None:
            psi[i] = last
    if valid.any():
        first = int(np.argmax(valid))
        psi[:first] = psi[first]
    return np.unwrap(psi)


def _build(start, prims, corner_marks, spacing, tilt, turn_over, z_wave, include_start, dense_step):
    """Sample primitives into locations and a dense polyline. corner_marks: list of (primitive index, 'end' or 'mid')."""
    if spacing <= 0:
        raise ValueError("spacing must be positive")
    if tilt not in ("fixed", "follow"):
        raise ValueError("tilt must be 'fixed' or 'follow'")
    m = max(1, int(math.ceil(spacing / dense_step - 1e-9)))
    pos, tan, loc_index, prim_start, prim_count = [], [], [], [], []
    for k, prim in enumerate(prims):
        n = max(1, int(math.ceil(prim.length / spacing - 1e-9)))
        pts, tans = prim.at(np.linspace(0.0, 1.0, n * m + 1))
        last = k == len(prims) - 1
        keep = slice(None) if last else slice(0, -1)
        base = sum(prim_count)
        prim_start.append(base)
        prim_count.append(len(pts[keep]))
        pos.append(pts[keep])
        tan.append(tans[keep])
        loc_index.extend(base + j * m for j in range(0 if k == 0 else 1, n + 1))
    # the shared point between two primitives takes the later primitive's tangent (outgoing direction)
    pos, tan = np.vstack(pos), np.vstack(tan)
    nominal_s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pos, axis=0), axis=1))])

    corner_f = []
    for k, kind in corner_marks:
        if kind == "end":
            corner_f.append(float(prim_start[k] + prim_count[k]))
        else:
            n_k = prim_count[k] if k < len(prims) - 1 else prim_count[k] - 1
            corner_f.append(prim_start[k] + n_k / 2.0)

    psi = _heading(tan)
    psi_first = float(psi[0])
    if turn_over > 0 and all(isinstance(p, _Line) for p in prims) and len(prims) > 1:
        legs = [_heading(p.tan[None, :])[0] if math.hypot(p.tan[0], p.tan[1]) > 1e-6 else None for p in prims]
        fill = None
        for i, h in enumerate(legs):
            if h is None:
                legs[i] = fill
            else:
                fill = h
        first = next((h for h in legs if h is not None), 0.0)
        legs = [first if h is None else h for h in legs]
        delta = np.zeros(len(pos))
        for k in range(len(prims) - 1):
            jump = (legs[k + 1] - legs[k] + math.pi) % (2 * math.pi) - math.pi
            sc = nominal_s[int(corner_f[k])]
            delta += jump * np.clip((nominal_s - (sc - turn_over / 2.0)) / turn_over, 0.0, 1.0)
        psi = legs[0] + delta
        psi_first = float(legs[0])

    rot0 = start.rot
    rots = np.empty((len(pos), 3, 3))
    for i in range(len(pos)):
        rots[i] = rot0 if tilt == "fixed" else _rz(psi[i] - psi_first) @ rot0

    if z_wave is not None:
        amp, wavelength = z_wave
        pos = pos.copy()
        pos[:, 2] += amp * np.sin(2.0 * math.pi * nominal_s / wavelength)

    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pos, axis=0), axis=1))])
    corners = [float(np.interp(f, np.arange(len(s)), s)) for f in corner_f]
    poses = [Pose(pos[i], rots[i]) for i in loc_index]
    idx = list(loc_index)
    if not include_start:
        poses.pop(0)
        idx.pop(0)
    return PlannedPath(start=Pose(start.pos, start.rot), poses=poses, dense_pos=pos, dense_rot=rots, dense_s=s,
                       dense_heading_deg=np.degrees(psi), loc_index=idx, corners=corners, spacing=spacing)


def line(start, vector, spacing, tilt="fixed", include_start=False, z_wave=None, dense_step=DENSE_STEP_MM):
    """A straight line from start.pos by `vector` (mm). Locations every `spacing` mm (the last is the end point).
    A line has constant heading, so "follow" and "fixed" give the same rotations."""
    v = np.array(vector, float)
    if np.linalg.norm(v) <= 0:
        raise ValueError("zero-length line")
    return _build(start, [_Line(start.pos, start.pos + v)], [], spacing, tilt, 0.0, z_wave, include_start, dense_step)


def polyline(start, legs, spacing, corner_radius=0.0, tilt="fixed", turn_over=0.0, include_start=False, z_wave=None,
             dense_step=DENSE_STEP_MM):
    """Legs (displacement vectors in mm) run one after another from start.pos.

    corner_radius 0: each corner is one sharp vertex and exactly one of the locations. Otherwise each corner
    is replaced by a tangent arc of that radius (sampled at `spacing` or finer); a corner whose legs are
    collinear stays as it is. Each leg must be long enough to hold the tangent lengths of the arcs at its
    two ends (ValueError otherwise). turn_over (mm) matters only for tilt="follow" at sharp corners: the
    heading change is spread linearly over that distance centred on the corner.
    `corners` of the result: the vertex's s for a sharp corner, the arc's middle s for a rounded one."""
    legs = [np.array(v, float) for v in legs]
    if not legs:
        raise ValueError("no legs")
    lengths = [float(np.linalg.norm(v)) for v in legs]
    if min(lengths) <= 0:
        raise ValueError("zero-length leg")
    dirs = [v / n for v, n in zip(legs, lengths)]
    verts = [np.array(start.pos, float)]
    for v in legs:
        verts.append(verts[-1] + v)
    trims, thetas = [0.0], [0.0]
    for i in range(1, len(legs)):
        theta = math.acos(max(-1.0, min(1.0, float(dirs[i - 1] @ dirs[i]))))
        thetas.append(theta)
        if corner_radius > 0 and theta > 1e-6:
            if theta > math.pi - 1e-6:
                raise ValueError("a leg reverses on itself; no corner arc fits")
            trims.append(corner_radius * math.tan(theta / 2.0))
        else:
            trims.append(0.0)
    trims.append(0.0)
    prims, marks = [], []
    for i, (d, n) in enumerate(zip(dirs, lengths)):
        if trims[i] + trims[i + 1] > n + 1e-9:
            raise ValueError("leg %d (%.1f mm) is too short for the corner arcs at its ends" % (i + 1, n))
        a = verts[i] + d * trims[i]
        b = verts[i + 1] - d * trims[i + 1]
        if np.linalg.norm(b - a) > 1e-9:
            prims.append(_Line(a, b))
        if i < len(legs) - 1:
            if trims[i + 1] > 0:
                u, v = d, dirs[i + 1]
                inward = _unit(v - (v @ u) * u)
                p_in = verts[i + 1] - u * trims[i + 1]
                centre = p_in + corner_radius * inward
                prims.append(_Arc(centre, np.cross(u, v), p_in - centre, thetas[i + 1]))
                marks.append((len(prims) - 1, "mid"))
            elif thetas[i + 1] > 1e-6:
                marks.append((len(prims) - 1, "end"))
    if not prims:
        raise ValueError("empty path")
    return _build(start, prims, marks, spacing, tilt, turn_over, z_wave, include_start, dense_step)


def arc(start, centre_offset, sweep_deg, spacing, normal=(0.0, 0.0, 1.0), tilt="fixed", include_start=False,
        z_wave=None, dense_step=DENSE_STEP_MM):
    """A circular arc about the axis `normal` through start.pos + centre_offset, starting at the start position.
    Positive sweep is counter-clockwise seen from the tip of `normal`; 360 is a full circle (the last location
    is the start point again). The centre offset must be perpendicular to `normal`. `spacing` is along the arc."""
    n = _unit(normal)
    r0 = -np.array(centre_offset, float)
    radius = float(np.linalg.norm(r0))
    if radius <= 0 or sweep_deg == 0:
        raise ValueError("arc needs a radius and a sweep")
    if abs(float(r0 @ n)) > 1e-6:
        raise ValueError("centre_offset is not perpendicular to normal")
    prim = _Arc(np.array(start.pos, float) + np.array(centre_offset, float), n, r0, math.radians(sweep_deg))
    return _build(start, [prim], [], spacing, tilt, 0.0, z_wave, include_start, dense_step)


@dataclass
class PenPath(PlannedPath):
    """A PlannedPath from pen_strokes(), with where the pen is down.

    pen_down: (s_from, s_to) intervals of distance along the path during which the pen touches.
    pen_down_length, travel_length: mm of path with the pen down, and all the rest."""
    pen_down: List[Tuple[float, float]] = field(default_factory=list)
    pen_down_length: float = 0.0
    travel_length: float = 0.0


TOUCH_MM = 0.05          # pen_strokes: a stroke that starts this close to where the last one ended is not lifted for


def pen_strokes(start, strokes_xy, pen_z, lift, max_step=30.0, dense_step=DENSE_STEP_MM):
    """One continuous path that draws strokes with a pen fixed to the tool, orientation fixed at the start's.

    strokes_xy: polylines of world (x, y) in mm. pen_z: world z of the tool point when the pen touches. lift (mm,
    above 0): travel height above pen_z. The path goes from the start straight to height pen_z + lift (if it is not
    there), across to above the first stroke, straight down, along the stroke at pen_z, straight up, across to the
    next stroke, and so on, ending with a lift after the last stroke. A stroke that starts within TOUCH_MM of where
    the previous one ended continues without a lift. The locations are the vertices, with any segment longer than
    max_step divided into equal parts; the start is not a location. `corners` holds the s of every interior vertex."""
    if lift <= 0:
        raise ValueError("lift must be above 0")
    if max_step <= 0:
        raise ValueError("max_step must be above 0")
    strokes = [np.array(s, float).reshape(-1, 2) for s in strokes_xy]
    if not strokes:
        raise ValueError("no strokes")
    if any(len(s) < 2 for s in strokes):
        raise ValueError("a stroke needs at least 2 points")
    top = pen_z + lift
    p0 = np.array(start.pos, float)
    verts, down = [p0], []          # down: (first vertex index, last vertex index) of each pen-down run
    end_xy = None
    for k, s in enumerate(strokes):
        if end_xy is not None and float(np.linalg.norm(s[0] - end_xy)) <= TOUCH_MM:
            pts = s[1:]
        else:
            if end_xy is None and abs(p0[2] - top) > 1e-9:
                verts.append(np.array([p0[0], p0[1], top]))
            if end_xy is not None:
                verts.append(np.array([end_xy[0], end_xy[1], top]))
            verts.append(np.array([s[0][0], s[0][1], top]))
            verts.append(np.array([s[0][0], s[0][1], pen_z]))
            pts = s[1:]
            down.append([len(verts) - 1, len(verts) - 1])
        for q in pts:
            verts.append(np.array([q[0], q[1], pen_z]))
        down[-1][1] = len(verts) - 1
        end_xy = s[-1]
    verts.append(np.array([end_xy[0], end_xy[1], top]))
    keep, kept_idx = [], []
    for i, v in enumerate(verts):
        if keep and float(np.linalg.norm(v - keep[-1])) < 1e-6:
            kept_idx.append(len(keep) - 1)
            continue
        keep.append(v)
        kept_idx.append(len(keep) - 1)
    verts = keep
    down = [(kept_idx[a], kept_idx[b]) for a, b in down]
    # locations: vertices plus equal divisions of long segments; the dense polyline is built between locations
    loc_pts, vert_loc = [], [0]
    for a, b in zip(verts[:-1], verts[1:]):
        n = max(1, int(math.ceil(float(np.linalg.norm(b - a)) / max_step - 1e-9)))
        for j in range(1, n + 1):
            loc_pts.append(a + (b - a) * (j / n))
        vert_loc.append(len(loc_pts))
    pos, loc_index = [p0], []
    prev = p0
    for q in loc_pts:
        m = max(1, int(math.ceil(float(np.linalg.norm(q - prev)) / dense_step - 1e-9)))
        for j in range(1, m + 1):
            pos.append(prev + (q - prev) * (j / m))
        loc_index.append(len(pos) - 1)
        prev = q
    pos = np.array(pos)
    s_all = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pos, axis=0), axis=1))])
    vert_dense = [0] + [loc_index[i - 1] for i in vert_loc[1:]]
    corners = [float(s_all[vert_dense[i]]) for i in range(1, len(verts) - 1)]
    intervals = [(float(s_all[vert_dense[a]]), float(s_all[vert_dense[b]])) for a, b in down]
    tan = np.diff(pos, axis=0)
    tan = np.vstack([tan, tan[-1:]])
    psi = _heading(tan)
    rots = np.tile(np.array(start.rot, float), (len(pos), 1, 1))
    poses = [Pose(pos[i], start.rot) for i in loc_index]
    pen_len = sum(b - a for a, b in intervals)
    return PenPath(start=Pose(start.pos, start.rot), poses=poses, dense_pos=pos, dense_rot=rots, dense_s=s_all,
                   dense_heading_deg=np.degrees(psi), loc_index=loc_index, corners=corners, spacing=max_step,
                   pen_down=intervals, pen_down_length=float(pen_len), travel_length=float(s_all[-1] - pen_len))


# ---------------------------------------------------------------------------------- inverse kinematics

class IKResult(NamedTuple):
    joints: list          # degrees
    pos_err_mm: float
    rot_err_deg: float
    converged: bool


def _rot_error(target, current):
    """Rotation vector (rad, world frame) that turns `current` into `target`."""
    dr = target @ current.T
    c = (np.trace(dr) - 1.0) / 2.0
    ang = math.acos(max(-1.0, min(1.0, c)))
    axis = np.array([dr[2, 1] - dr[1, 2], dr[0, 2] - dr[2, 0], dr[1, 0] - dr[0, 1]])
    nrm = float(np.linalg.norm(axis))
    if nrm < 1e-12:
        if ang < 1e-6:
            return np.zeros(3)
        w, v = np.linalg.eigh((dr + dr.T) / 2.0 - np.eye(3))      # angle near 180: axis from the symmetric part
        a = v[:, int(np.argmin(w))]
        return a * ang
    return axis / nrm * ang


def ik(pose, guess_joints, tol_mm=0.005, tol_deg=0.002, max_iter=200):
    """Joint angles (degrees) that put the model's tool at `pose`, found from `guess_joints` by damped least squares.

    Returns IKResult(joints, pos_err_mm, rot_err_deg, converged). The joints are not clamped to the limits; check them
    (preflight does)."""
    q = np.radians(np.array(guess_joints, float))
    scale = 100.0           # mm per radian when weighing position against orientation inside the solver
    lam = 0.01

    def err(qv):
        p, r = model.forward(np.degrees(qv))[:2]
        return np.concatenate([(pose.pos - p) / scale, _rot_error(pose.rot, r)]), p, r

    e, p, r = err(q)
    for _ in range(max_iter):
        pe, re = float(np.linalg.norm(e[:3]) * scale), math.degrees(float(np.linalg.norm(e[3:])))
        if pe < tol_mm and re < tol_deg:
            return IKResult(list(np.degrees(q)), pe, re, True)
        j = model.jacobian(np.degrees(q))
        j = j.copy()
        j[:3] /= scale
        step_ok = False
        for _try in range(12):
            dq = j.T @ np.linalg.solve(j @ j.T + lam * lam * np.eye(6), e)
            e2, p2, r2 = err(q + dq)
            if np.linalg.norm(e2) < np.linalg.norm(e):
                q, e = q + dq, e2
                lam = max(lam / 3.0, 1e-6)
                step_ok = True
                break
            lam *= 4.0
        if not step_ok:
            break
    pe, re = float(np.linalg.norm(e[:3]) * scale), math.degrees(float(np.linalg.norm(e[3:])))
    return IKResult(list(np.degrees(q)), pe, re, pe < tol_mm and re < tol_deg)


# ---------------------------------------------------------------------------------- pre-flight check

@dataclass
class PreflightReport:
    """Result of preflight(). Location indices are 0-based positions in the poses list given.

    joints: per location, degrees. solved / pos_err_mm / rot_err_deg: per location.
    min_margin_deg, margin_joint (0-5), margin_location: the smallest distance to any joint limit (negative if outside).
    max_step_deg, step_joint, step_location: the largest joint change between consecutive solutions (the step into
        location 0 is measured from start_joints).
    peak_speed_deg_s (6): each joint's estimated peak speed if the tool point runs at speed_mm_s; max_speed_deg_s
        (6): model.MAX_SPEED_DEG_S; speed_fraction (6) their ratio; speed_joint, speed_location: where the highest ratio is.
    min_singular_value, singular_location: smallest singular value of the Jacobian with the linear rows divided by
        scale_mm (default 500 mm per radian) so position and orientation rows are comparable; the smallest over
        all locations.
    ok, reasons: ok is False when any default refusal applies; reasons say which."""
    joints: list
    solved: list
    pos_err_mm: list
    rot_err_deg: list
    min_margin_deg: float
    margin_joint: int
    margin_location: int
    max_step_deg: float
    step_joint: int
    step_location: int
    peak_speed_deg_s: list
    max_speed_deg_s: list
    speed_fraction: list
    speed_joint: int
    speed_location: int
    min_singular_value: float
    singular_location: int
    scale_mm: float
    ok: bool
    reasons: list

    @property
    def last_joints(self):
        return self.joints[-1] if self.joints else None


def preflight(start_joints, poses, speed_mm_s, min_margin_deg=5.0, max_step_deg=20.0, max_speed_fraction=0.8,
              scale_mm=JACOBIAN_SCALE_MM):
    """Solve every location in order (each from the previous solution, the first from start_joints) and check the result.

    `poses` is a list of Pose or a PlannedPath. Refuses (ok False, with reasons) when a location does not solve, the
    smallest joint-limit margin is below min_margin_deg, a joint changes by more than max_step_deg between
    consecutive locations, or a joint's estimated peak speed exceeds max_speed_fraction of its maximum."""
    if isinstance(poses, PlannedPath):
        poses = poses.poses
    poses = list(poses)
    prev_q = [float(a) for a in start_joints]
    prev_pos = np.array(model.forward(prev_q)[0], float)
    joints, solved, pe, re = [], [], [], []
    margin, mj, ml = float("inf"), -1, -1
    step, sj, sl = 0.0, -1, -1
    peak = np.zeros(6)
    worst_frac, sp_loc = 0.0, -1
    sigma, sig_loc = float("inf"), -1
    for i, pose in enumerate(poses):
        res = ik(pose, prev_q)
        q = res.joints
        joints.append(q)
        solved.append(res.converged)
        pe.append(res.pos_err_mm)
        re.append(res.rot_err_deg)
        for k, (lo, hi) in enumerate(model.LIMITS_DEG):
            mg = min(q[k] - lo, hi - q[k])
            if mg < margin:
                margin, mj, ml = mg, k, i
        dq = np.abs(np.array(q) - np.array(prev_q))
        k = int(np.argmax(dq))
        if dq[k] > step:
            step, sj, sl = float(dq[k]), k, i
        dist = float(np.linalg.norm(pose.pos - prev_pos))
        if dist > 1e-9:
            rate = dq / (dist / speed_mm_s)
            peak = np.maximum(peak, rate)
            worst = float(np.max(rate / np.array(model.MAX_SPEED_DEG_S)))
            if worst > worst_frac:
                worst_frac, sp_loc = worst, i
        j = model.jacobian(q).copy()
        j[:3] /= scale_mm
        sv = float(np.linalg.svd(j, compute_uv=False)[-1])
        if sv < sigma:
            sigma, sig_loc = sv, i
        prev_q, prev_pos = q, np.array(pose.pos, float)
    maxv = np.array(model.MAX_SPEED_DEG_S)
    frac = peak / maxv
    sp_joint = int(np.argmax(frac))
    reasons = []
    bad = [i for i, ok in enumerate(solved) if not ok]
    if bad:
        reasons.append("%d location(s) did not solve (first: %d)" % (len(bad), bad[0]))
    if margin < min_margin_deg:
        reasons.append("joint %d margin %.2f deg at location %d is below %.1f deg" % (mj + 1, margin, ml, min_margin_deg))
    if step > max_step_deg:
        reasons.append("joint %d changes %.2f deg into location %d, above %.1f deg" % (sj + 1, step, sl, max_step_deg))
    if frac.max() > max_speed_fraction:
        reasons.append("joint %d would need %.1f deg/s, %.0f%% of its maximum (limit %.0f%%)"
                       % (sp_joint + 1, peak[sp_joint], 100 * frac[sp_joint], 100 * max_speed_fraction))
    return PreflightReport(joints=joints, solved=solved, pos_err_mm=pe, rot_err_deg=re, min_margin_deg=margin,
                           margin_joint=mj, margin_location=ml, max_step_deg=step, step_joint=sj, step_location=sl,
                           peak_speed_deg_s=[float(v) for v in peak], max_speed_deg_s=list(model.MAX_SPEED_DEG_S),
                           speed_fraction=[float(v) for v in frac], speed_joint=sp_joint,
                           speed_location=sp_loc, min_singular_value=sigma,
                           singular_location=sig_loc, scale_mm=scale_mm, ok=not reasons, reasons=reasons)


# ---------------------------------------------------------------------------------- analysis of a recorded run

@dataclass
class Analysis:
    """rows: one dict per sample with keys ms (since the first sample), t_ms, p (x y z), joints, s, off, vert (signed z
    part of the off-path vector), horiz (its XY length), speed (mm/s, None for the first sample), tilt, orient_err (deg).
    summary: a dict, see analyse()."""
    rows: list
    summary: dict


def analyse(samples, plan, window_mm=10.0, cruise_range=None, back_mm=5.0, ahead_mm=100.0):
    """Compare recorded samples [(time_ms, six motor counts)] with a PlannedPath.

    Each sample's tool pose comes from calfile.counts_to_degrees and model.forward. Its s is the distance along the
    dense polyline of the nearest point, searched only between s_prev - back_mm and s_prev + ahead_mm (s_prev is the
    previous sample's s, 0 for the first), so a closed circle does not jump back to its start.

    summary keys: length; cruise (None, or dict speed_mm_s, rms_mm, max_mm, speed_std, samples, range) fitted over
    cruise_range = (s_from, s_to) in mm (default 20 to 80 percent of the length); max_off (mm), max_off_s, max_off_index;
    corners (list of dict s, min_speed, min_speed_s, max_off, max_off_s, samples) over +/- window_mm; max_orient_err
    (deg), max_orient_s, max_orient_index; max_tilt_change (deg, largest departure of the tilt from the plan's tilt at the
    same point)."""
    pos, rots, S = plan.dense_pos, plan.dense_rot, plan.dense_s
    ab = pos[1:] - pos[:-1]
    seg_len = S[1:] - S[:-1]
    seg_sq = np.einsum("ij,ij->i", ab, ab)
    rows, s_prev, prev, t0 = [], 0.0, None, None
    for t, counts in samples:
        joints = calfile.counts_to_degrees(counts)
        p, r = model.forward(joints)[:2]
        p = np.array(p, float)
        lo = 0 if prev is None else max(0, int(np.searchsorted(S, s_prev - back_mm)) - 1)
        hi = min(len(ab), int(np.searchsorted(S, s_prev + ahead_mm)) + 1)
        a, d = pos[lo:hi], ab[lo:hi]
        sq = seg_sq[lo:hi]
        tt = np.where(sq > 0, np.einsum("ij,ij->i", p - a, d) / np.where(sq > 0, sq, 1.0), 0.0)
        tt = np.clip(tt, 0.0, 1.0)
        q = a + tt[:, None] * d
        dist = np.linalg.norm(p - q, axis=1)
        k = int(np.argmin(dist))
        i = lo + k
        s = float(S[i] + tt[k] * seg_len[i])
        vec = p - q[k]
        ideal = rots[min(i + (1 if tt[k] >= 0.5 else 0), len(rots) - 1)]
        if t0 is None:
            t0 = t
        speed = (s - prev[1]) * 1000.0 / (t - prev[0]) if prev is not None and t > prev[0] else None
        rows.append(dict(ms=t - t0, t_ms=t, p=p, joints=joints, s=s, off=float(dist[k]), vert=float(vec[2]),
                         horiz=float(math.hypot(vec[0], vec[1])), speed=speed, tilt=tilt_deg(r),
                         orient_err=rot_angle_deg(np.array(r), ideal), ideal_tilt=tilt_deg(ideal)))
        prev, s_prev = (t, s), s
    return Analysis(rows, _summarise(rows, plan, window_mm, cruise_range))


def _summarise(rows, plan, window_mm, cruise_range):
    length = plan.length
    out = {"length": length, "samples": len(rows), "window_mm": window_mm}
    if not rows:
        return out
    lo, hi = cruise_range if cruise_range else (0.2 * length, 0.8 * length)
    use = [r for r in rows if lo <= r["s"] <= hi]
    cruise = None
    if len(use) >= 3:
        t = np.array([r["ms"] for r in use], float) / 1000.0
        s = np.array([r["s"] for r in use], float)
        slope, icpt = np.polyfit(t, s, 1)
        dev = s - (slope * t + icpt)
        sp = [r["speed"] for r in use if r["speed"] is not None]
        cruise = dict(speed_mm_s=float(slope), rms_mm=float(np.sqrt((dev ** 2).mean())), max_mm=float(np.abs(dev).max()),
                      speed_std=float(np.std(sp)) if sp else 0.0, samples=len(use), range=(float(lo), float(hi)))
    out["cruise"] = cruise
    k = int(np.argmax([r["off"] for r in rows]))
    out.update(max_off=rows[k]["off"], max_off_s=rows[k]["s"], max_off_index=k)
    corners = []
    for sc in plan.corners:
        win = [r for r in rows if abs(r["s"] - sc) <= window_mm]
        speeds = [r for r in win if r["speed"] is not None]
        c = dict(s=sc, samples=len(win), min_speed=None, min_speed_s=None, max_off=None, max_off_s=None)
        if speeds:
            m = min(speeds, key=lambda r: r["speed"])
            c.update(min_speed=m["speed"], min_speed_s=m["s"])
        if win:
            m = max(win, key=lambda r: r["off"])
            c.update(max_off=m["off"], max_off_s=m["s"])
        corners.append(c)
    out["corners"] = corners
    k = int(np.argmax([r["orient_err"] for r in rows]))
    out.update(max_orient_err=rows[k]["orient_err"], max_orient_s=rows[k]["s"], max_orient_index=k)
    out["max_tilt_change"] = max(abs(r["tilt"] - r["ideal_tilt"]) for r in rows)
    return out


def _f(v, spec):
    return "-" if v is None else format(v, spec)


def pen_down_stats(analysis, intervals):
    """Over the samples whose s lies in one of the pen-down intervals: dict with samples, max_off, max_off_s,
    max_vert (largest absolute vertical deviation) and max_vert_s; the values are None when there are no samples."""
    use = [r for r in analysis.rows if any(a <= r["s"] <= b for a, b in intervals)]
    out = dict(samples=len(use), max_off=None, max_off_s=None, max_vert=None, max_vert_s=None)
    if use:
        m = max(use, key=lambda r: r["off"])
        v = max(use, key=lambda r: abs(r["vert"]))
        out.update(max_off=m["off"], max_off_s=m["s"], max_vert=abs(v["vert"]), max_vert_s=v["s"])
    return out


def format_report(analysis, title="path run", corner_summary=False, pen_down=None):
    """The per-sample table and the summary as plain text. corner_summary: one line for all the corners (their number,
    the lowest speed and the largest off-path distance near a corner, with where) instead of one line each.
    pen_down: a list of (s_from, s_to) intervals; adds the largest off-path distance and vertical deviation over them."""
    rows, sm = analysis.rows, analysis.summary
    out = ["%s: %d samples over a planned path of %.1f mm" % (title, sm.get("samples", 0), sm.get("length", 0.0)), "",
           "   ms        s     off    vert   horiz   mm/s    tilt  orient"]
    for r in rows:
        out.append("%6d %8.2f %7.3f %7.3f %7.3f %6s %7.2f %7.3f" % (
            r["ms"], r["s"], r["off"], r["vert"], r["horiz"], _f(r["speed"], "6.1f").strip(), r["tilt"], r["orient_err"]))
    if not rows:
        return "\n".join(out + ["", "no samples"])
    out.append("")
    c = sm.get("cruise")
    if c:
        out.append("cruise %.2f mm/s over s %.1f to %.1f mm (%d samples); departure from a constant-speed fit rms %.3f mm, "
                   "max %.3f mm; scatter of sample speeds %.2f mm/s" % (
                       c["speed_mm_s"], c["range"][0], c["range"][1], c["samples"], c["rms_mm"], c["max_mm"], c["speed_std"]))
    else:
        out.append("cruise: too few samples in the middle part to fit")
    out.append("largest off-path distance %.3f mm at s = %.1f mm" % (sm["max_off"], sm["max_off_s"]))
    if corner_summary:
        cs = sm["corners"]
        sp = [c for c in cs if c["min_speed"] is not None]
        of = [c for c in cs if c["max_off"] is not None]
        line = "%d corners (+/- %.0f mm windows)" % (len(cs), sm["window_mm"])
        if sp:
            m = min(sp, key=lambda c: c["min_speed"])
            line += "; lowest corner speed %.1f mm/s at s = %.1f mm" % (m["min_speed"], m["min_speed_s"])
        if of:
            m = max(of, key=lambda c: c["max_off"])
            line += "; largest off-path distance near a corner %.3f mm at s = %.1f mm" % (m["max_off"], m["max_off_s"])
        out.append(line)
    for n, cn in enumerate([] if corner_summary else sm["corners"], 1):
        out.append("corner %d at s = %.1f mm (+/- %.0f mm, %d samples): lowest speed %s mm/s at s = %s; largest off-path %s mm at s = %s"
                   % (n, cn["s"], sm["window_mm"], cn["samples"], _f(cn["min_speed"], ".1f"), _f(cn["min_speed_s"], ".1f"),
                      _f(cn["max_off"], ".3f"), _f(cn["max_off_s"], ".1f")))
    if pen_down is not None:
        st = pen_down_stats(analysis, pen_down)
        if st["samples"]:
            out.append("pen down (%d samples): largest off-path distance %.3f mm at s = %.1f mm; largest vertical deviation "
                       "%.3f mm at s = %.1f mm" % (st["samples"], st["max_off"], st["max_off_s"], st["max_vert"], st["max_vert_s"]))
        else:
            out.append("pen down: no samples inside the pen-down intervals")
    out.append("largest orientation error %.3f deg at s = %.1f mm; largest tilt departure %.3f deg" % (
        sm["max_orient_err"], sm["max_orient_s"], sm["max_tilt_change"]))
    return "\n".join(out)
