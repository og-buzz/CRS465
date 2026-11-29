import math

import numpy as np
import pytest

from a465 import calfile, model, pathplan as pp

VECTORS = [
    ([-3182, -11145, 21102, -1423, 4768, 2572], (520.359, -97.722, 350.059, -0.030, 59.906, -0.012)),
    ([-3181, 2, 21206, -1426, -1, 2574], (386.994, -78.396, 731.024, -11.453, -13.673, -8.183)),
    ([-1, 2, -1, -1, -2, 0], (-0.135, 0.0, 1041.4, -180.0, -89.975, -179.997)),
    ([22296, -15012, 18086, 348, 7075, 4923], (94.81, 537.70, 270.47, 68.62, 80.42, -48.15)),
]
START_COUNTS = VECTORS[0][0]
END_JOINTS = (6.188, -38.920, -78.344, -5.739, -32.904, 10.187)


def start_pose():
    return pp.pose_from_joints(calfile.counts_to_degrees(START_COUNTS))


def start_joints():
    return calfile.counts_to_degrees(START_COUNTS)


def angle_diff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


# ------------------------------------------------------------------ convention

@pytest.mark.parametrize("i", [0, 1, 3])
def test_controller_angles(i):
    counts, w = VECTORS[i]
    p, rot = model.forward(calfile.counts_to_degrees(counts))[:2]
    ypr = model.yaw_pitch_roll(rot)
    for a, b in zip(ypr, w[3:]):
        assert angle_diff(a, b) < 0.02
    assert np.linalg.norm(p - np.array(w[:3])) < 0.45


def test_controller_singular_vector_by_matrix():
    counts, w = VECTORS[2]
    rot = model.forward(calfile.counts_to_degrees(counts))[1]
    assert pp.rot_angle_deg(rot, pp.rot_from_ypr(*w[3:])) < 0.02


def test_rot_from_ypr_round_trips():
    rng = np.random.default_rng(1)
    for _ in range(50):
        y, r = rng.uniform(-179, 179, 2)
        p = rng.uniform(-89, 89)
        got = model.yaw_pitch_roll(pp.rot_from_ypr(y, p, r))
        assert np.allclose(got, (y, p, r), atol=1e-9)
    for p in (89.9, 89.9999, -89.9, -89.9999, 90.0, -90.0):
        rot = pp.rot_from_ypr(33.0, p, -70.0)
        assert np.allclose(pp.rot_from_ypr(*model.yaw_pitch_roll(rot)), rot, atol=1e-5)  # model drops roll within 0.08 deg of the pole
    for q in ([10, 20, -30, 40, 50, 60], [0, 0, 0, 0, 0, 0], [-80, 30, -20, 100, -90, 5]):
        rot = model.forward(q)[1]
        assert np.allclose(pp.rot_from_ypr(*model.yaw_pitch_roll(rot)), rot, atol=1e-9)


def test_pose_conversions():
    pose = start_pose()
    six = pp.pose_to_world(pose)
    back = pp.world_to_pose(six)
    assert np.allclose(back.pos, pose.pos) and np.allclose(back.rot, pose.rot, atol=1e-12)
    h = pp.pose_to_hundredths(pose)
    assert all(isinstance(v, int) for v in h)
    assert h[0] == round(six[0] * 100) and h[4] == round(six[4] * 100)
    again = pp.pose_from_hundredths(h)
    assert np.linalg.norm(again.pos - pose.pos) < 0.0071
    assert pp.rot_angle_deg(again.rot, pose.rot) < 0.02


def test_round_half_away():
    assert [pp.round_half_away(v) for v in (0.5, 1.5, 2.5, -0.5, -1.5, -2.5, 0.49, -0.49)] == [1, 2, 3, -1, -2, -3, 0, 0]
    p = pp.Pose((1.005 + 0.0, -2.5 / 100, 3.0), np.eye(3))
    h = pp.pose_to_hundredths(p)
    assert h[1] == -3 and h[2] == 300


# ------------------------------------------------------------------ generators

def test_line_geometry():
    st = start_pose()
    plan = pp.line(st, (0, 150, 0), 10)
    assert len(plan.poses) == 15
    pos = np.array([p.pos for p in plan.poses])
    assert np.allclose(pos[0], st.pos + (0, 10, 0))
    assert np.allclose(pos[-1], st.pos + (0, 150, 0))
    assert np.allclose(np.linalg.norm(np.diff(np.vstack([st.pos, pos]), axis=0), axis=1), 10)
    assert plan.length == pytest.approx(150)
    assert all(np.allclose(p.rot, st.rot) for p in plan.poses)
    inc = pp.line(st, (0, 150, 0), 10, include_start=True)
    assert len(inc.poses) == 16 and np.allclose(inc.poses[0].pos, st.pos)
    # non-divisible length: spacing no larger than requested
    odd = pp.line(st, (0, 105, 0), 10)
    assert len(odd.poses) == 11
    assert np.allclose(odd.poses[-1].pos, st.pos + (0, 105, 0))
    # locations are on the dense polyline
    for p, i in zip(plan.poses, plan.loc_index):
        assert np.allclose(p.pos, plan.dense_pos[i])


def test_polyline_sharp_corner():
    st = start_pose()
    plan = pp.polyline(st, [(0, 60, 0), (-45, 0, 0)], 10)
    pos = np.array([p.pos for p in plan.poses])
    vertex = st.pos + (0, 60, 0)
    assert any(np.allclose(p, vertex) for p in pos)
    assert np.allclose(pos[-1], st.pos + (-45, 60, 0))
    assert len(plan.corners) == 1 and plan.corners[0] == pytest.approx(60)
    steps = np.linalg.norm(np.diff(pos, axis=0), axis=1)
    assert steps.max() <= 10 + 1e-9
    j = plan.loc_index[[np.allclose(p, vertex) for p in pos].index(True)]
    assert plan.dense_s[j] == pytest.approx(60)


def test_polyline_rounded_corner_tangent():
    st = start_pose()
    r = 20.0
    plan = pp.polyline(st, [(0, 80, 0), (-80, 0, 0)], 5, corner_radius=r)
    d = plan.dense_pos
    # tangent points: 20 mm before and after the vertex for a 90 degree corner
    vertex = st.pos + (0, 80, 0)
    i0 = int(np.argmin(np.abs(plan.dense_s - 60)))
    assert np.allclose(d[i0], vertex - (0, 20, 0), atol=0.2)
    # arc points sit at distance r from the centre
    centre = vertex + (-20, -20, 0)
    on_arc = [p for p in d if vertex[1] - 20 + 1e-6 < p[1] < vertex[1] - 1e-6 and st.pos[0] - 20 + 1e-6 < p[0] < st.pos[0] - 1e-6]
    assert on_arc
    assert np.allclose([np.linalg.norm(p - centre) for p in on_arc], r, atol=1e-9)
    # tangent continuity: direction changes smoothly (no kink larger than the sampling step implies)
    dirs = np.diff(d, axis=0)
    dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    kinks = np.degrees(np.arccos(np.clip(np.einsum("ij,ij->i", dirs[1:], dirs[:-1]), -1, 1)))
    assert kinks.max() < math.degrees(0.5 / r) * 1.05 + 1e-6
    # corner stat is at the arc middle, nearest the vertex
    mid = np.interp(plan.corners[0], plan.dense_s, np.arange(len(d)))
    assert np.linalg.norm(d[int(round(mid))] - vertex) == pytest.approx(r * (math.sqrt(2) - 1), abs=0.3)
    spacing = np.linalg.norm(np.diff(np.array([p.pos for p in plan.poses]), axis=0), axis=1)
    assert spacing.max() <= 5 + 1e-9
    with pytest.raises(ValueError):
        pp.polyline(st, [(0, 10, 0), (-80, 0, 0)], 5, corner_radius=r)


def test_arc_geometry_and_circle_closes():
    st = start_pose()
    plan = pp.arc(st, (0, 100, 0), 90, 5)
    centre = st.pos + (0, 100, 0)
    pos = np.array([p.pos for p in plan.poses])
    assert np.allclose(np.linalg.norm(pos - centre, axis=1), 100, atol=1e-9)
    # ccw seen from +z, starting at -y of the centre: first move is toward +x
    assert pos[0][0] > st.pos[0]
    assert np.allclose(pos[-1], centre + (100, 0, 0), atol=1e-9)
    assert plan.length == pytest.approx(math.pi / 2 * 100, rel=1e-3)
    cw = pp.arc(st, (0, 100, 0), -90, 5)
    assert cw.poses[0].pos[0] < st.pos[0]
    full = pp.arc(st, (0, 100, 0), 360, 5)
    assert np.linalg.norm(full.poses[-1].pos - st.pos) < 1e-6
    assert np.linalg.norm(full.dense_pos[-1] - st.pos) < 1e-6
    steps = np.linalg.norm(np.diff(np.array([p.pos for p in full.poses]), axis=0), axis=1)
    assert steps.max() <= 5 + 1e-9
    # a different normal
    side = pp.arc(pp.Pose((0, 0, 0), np.eye(3)), (0, 0, 50), 90, 5, normal=(1, 0, 0))
    assert np.allclose(side.poses[-1].pos, (0, 50, 50), atol=1e-9)
    with pytest.raises(ValueError):
        pp.arc(st, (0, 100, 5), 90, 5)


def lean_minus_heading(plan):
    """Angle (deg) of the tool axis's horizontal part from the heading, per dense point."""
    ax = plan.dense_rot[:, :2, 0]
    lean = np.degrees(np.arctan2(ax[:, 1], ax[:, 0]))
    return (lean - plan.dense_heading_deg + 180.0) % 360.0 - 180.0


def test_follow_keeps_lean_on_arc():
    st = start_pose()
    plan = pp.arc(st, (0, 100, 0), 300, 5, tilt="follow")
    rel = lean_minus_heading(plan)
    assert np.ptp(rel) < 1e-6
    # independent check from the chords of the positions
    d = np.diff(plan.dense_pos, axis=0)
    chord = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
    lean = np.degrees(np.arctan2(plan.dense_rot[:-1, 1, 0], plan.dense_rot[:-1, 0, 0]))
    rel2 = (lean - chord + 180.0) % 360.0 - 180.0
    assert np.ptp(rel2) < 0.3
    # the tool really turns
    half = pp.arc(st, (0, 100, 0), 150, 5, tilt="follow")
    assert pp.rot_angle_deg(half.dense_rot[0], half.dense_rot[-1]) > 100
    fixed = pp.arc(st, (0, 100, 0), 300, 5, tilt="fixed")
    assert all(np.allclose(r, st.rot) for r in fixed.dense_rot[::50])


def test_follow_keeps_tilt_from_vertical():
    st = start_pose()
    t0 = pp.tilt_deg(st.rot)
    assert t0 == pytest.approx(30, abs=0.1)
    for plan in (pp.arc(st, (0, 100, 0), 360, 5, tilt="follow"),
                 pp.polyline(st, [(0, 60, 0), (-40, 0, 0), (0, -30, 0)], 5, tilt="follow", turn_over=10)):
        assert all(abs(pp.tilt_deg(r) - t0) < 1e-9 for r in plan.dense_rot)


def test_follow_sharp_corner_and_turn_over():
    st = start_pose()
    legs = [(0, 60, 0), (-60, 0, 0)]
    jump = pp.polyline(st, legs, 10, tilt="follow")
    # heading changes by 90 degrees (+y to -x is a left turn) at the vertex location
    assert jump.dense_heading_deg[-1] - jump.dense_heading_deg[0] == pytest.approx(90)
    vi = int(np.argmin(np.abs(jump.dense_s - 60)))
    assert pp.rot_angle_deg(jump.dense_rot[vi - 1], jump.dense_rot[vi]) == pytest.approx(90, abs=0.5)
    smooth = pp.polyline(st, legs, 10, tilt="follow", turn_over=20)
    h = smooth.dense_heading_deg
    s = smooth.dense_s
    assert h[np.searchsorted(s, 49)] == pytest.approx(h[0])
    assert h[np.searchsorted(s, 60)] == pytest.approx(h[0] + 45, abs=0.5)
    assert h[np.searchsorted(s, 71)] == pytest.approx(h[0] + 90)
    steps = np.abs(np.diff(h))
    assert steps.max() < 0.5 * 90 / 20 * 1.01 + 1e-9    # slope 4.5 deg/mm times the dense step
    assert pp.rot_angle_deg(smooth.dense_rot[0], smooth.dense_rot[-1]) == pytest.approx(90, abs=0.1)


def test_z_wave():
    st = start_pose()
    plan = pp.line(st, (0, 100, 0), 5, z_wave=(3.0, 40.0))
    for p, s in zip(plan.poses, np.arange(1, 21) * 5.0):
        assert p.pos[2] - st.pos[2] == pytest.approx(3.0 * math.sin(2 * math.pi * s / 40.0), abs=1e-9)
        assert p.pos[1] == pytest.approx(st.pos[1] + s)
    assert plan.dense_pos[:, 2].max() - st.pos[2] == pytest.approx(3.0, abs=0.01)
    assert plan.length > 100


# ------------------------------------------------------------------ ik and preflight

def test_ik_recovers_joints():
    for q in ([10, -30, -60, 20, -40, 15], [-50, -10, -90, -30, 60, -100], start_joints()):
        pose = pp.pose_from_joints(q)
        guess = np.array(q) + np.array([3, -2, 2, 4, -3, 5])
        res = pp.ik(pose, guess)
        assert res.converged and res.pos_err_mm < 0.005 and res.rot_err_deg < 0.002
        got = pp.pose_from_joints(res.joints)
        assert np.linalg.norm(got.pos - pose.pos) < 0.005
        assert pp.rot_angle_deg(got.rot, pose.rot) < 0.002
        assert np.allclose(res.joints, q, atol=0.05)


def test_ik_reports_failure():
    res = pp.ik(pp.Pose((2000, 0, 300), np.eye(3)), start_joints())
    assert not res.converged and res.pos_err_mm > 1


def test_preflight_150mm_line():
    plan = pp.line(start_pose(), (0, 150, 0), 10)
    rep = pp.preflight(start_joints(), plan.poses, 20.0)
    assert rep.ok, rep.reasons
    assert all(rep.solved) and len(rep.joints) == 15
    assert np.allclose(rep.last_joints, END_JOINTS, atol=0.05)
    assert rep.min_margin_deg > 5 and rep.max_step_deg < 20
    assert len(rep.peak_speed_deg_s) == 6 and rep.max_speed_deg_s[0] == model.MAX_SPEED_DEG_S[0]
    assert rep.min_singular_value > 0.01
    assert rep.margin_joint in range(6) and 0 <= rep.margin_location < 15


def test_preflight_accepts_plan_directly():
    plan = pp.line(start_pose(), (0, 50, 0), 10)
    assert pp.preflight(start_joints(), plan, 20.0).ok


def test_preflight_refuses_out_of_reach():
    plan = pp.line(start_pose(), (700, 0, 0), 20)
    rep = pp.preflight(start_joints(), plan.poses, 20.0)
    assert not rep.ok and not all(rep.solved)
    assert any("did not solve" in r for r in rep.reasons)


def test_preflight_refuses_joint_limit():
    # a big circle about the base swings the waist past its limit of 175 degrees
    st = start_pose()
    centre_offset = (-st.pos[0], -st.pos[1], 0.0)
    plan = pp.arc(st, centre_offset, 200, 20)
    rep = pp.preflight(start_joints(), plan.poses, 20.0)
    assert not rep.ok
    assert rep.margin_joint == 0 and rep.min_margin_deg < 5
    assert any("margin" in r for r in rep.reasons)


def test_preflight_refuses_big_step():
    # two locations on opposite sides of the base: one jump, far more than 20 degrees at the waist
    st = start_pose()
    far = pp.Pose((-st.pos[0], st.pos[1], st.pos[2]), st.rot)
    rep = pp.preflight(start_joints(), [pp.Pose(st.pos + (0, 5, 0), st.rot), far], 20.0)
    assert not rep.ok
    assert rep.max_step_deg > 20 or not all(rep.solved)
    # the same check by lowering the limit on a path that is otherwise fine
    plan = pp.line(st, (0, 150, 0), 10)
    rep2 = pp.preflight(start_joints(), plan.poses, 20.0, max_step_deg=1.0)
    assert not rep2.ok and any("changes" in r for r in rep2.reasons)


def test_preflight_refuses_fast_joint():
    plan = pp.line(start_pose(), (0, 150, 0), 10)
    rep = pp.preflight(start_joints(), plan.poses, 1000.0)
    assert not rep.ok and any("deg/s" in r for r in rep.reasons)
    assert max(rep.speed_fraction) > 0.8


# ------------------------------------------------------------------ analysis

def synth_samples(positions, rot, speed, dt_ms, q0):
    """Samples from running ik along positions at constant speed. positions: dense list of points."""
    pts = np.asarray(positions, float)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))])
    times = np.arange(0.0, s[-1] / speed * 1000.0, dt_ms)
    q, out = list(q0), []
    for t in times:
        sx = t / 1000.0 * speed
        p = np.array([np.interp(sx, s, pts[:, k]) for k in range(3)])
        res = pp.ik(pp.Pose(p, rot), q)
        assert res.converged
        q = res.joints
        out.append((float(t), calfile.degrees_to_counts(q)))
    return out


def test_analysis_straight_line_speed_and_offpath():
    st = start_pose()
    plan = pp.line(st, (0, 150, 0), 10)
    samples = synth_samples([st.pos, st.pos + (0, 150, 0)], st.rot, 40.0, 100, start_joints())
    an = pp.analyse(samples, plan)
    sm = an.summary
    assert sm["cruise"]["speed_mm_s"] == pytest.approx(40.0, rel=0.01)
    assert sm["max_off"] < 0.15
    assert sm["max_orient_err"] < 0.05
    assert an.rows[0]["speed"] is None and an.rows[5]["speed"] == pytest.approx(40.0, rel=0.03)
    assert abs(an.rows[5]["tilt"] - 30) < 0.2
    text = pp.format_report(an, "test")
    assert "cruise" in text and "largest off-path" in text


def test_analysis_circle_does_not_jump_back():
    st = start_pose()
    plan = pp.arc(st, (0, 60, 0), 360, 5, tilt="follow")
    samples = synth_samples(plan.dense_pos[::10], plan.dense_rot[0], 30.0, 150, start_joints())
    # use ideal rotation of "fixed" at ik (the follow rotations are exercised by the orientation column below)
    an = pp.analyse(samples, plan)
    s = [r["s"] for r in an.rows]
    assert all(b >= a - 1.0 for a, b in zip(s, s[1:]))
    assert s[-1] > plan.length - 10
    assert an.summary["max_off"] < 0.15
    assert an.summary["cruise"]["speed_mm_s"] == pytest.approx(30.0, rel=0.01)


def test_analysis_corner_cut():
    st = start_pose()
    legs = [(0, 60, 0), (-50, 0, 0)]
    plan = pp.polyline(st, legs, 10)
    u, v = np.array([0, 1.0, 0]), np.array([-1.0, 0, 0])
    vertex = st.pos + (0, 60, 0)
    cut = [st.pos, vertex - 4 * u, vertex + 4 * v, vertex + 50 * v]
    samples = synth_samples(cut, st.rot, 40.0, 25, start_joints())
    an = pp.analyse(samples, plan, window_mm=10)
    c = an.summary["corners"][0]
    assert c["s"] == pytest.approx(60)
    assert c["max_off"] == pytest.approx(2.0, abs=0.3)
    assert c["min_speed"] is not None
    assert an.summary["max_off"] == pytest.approx(c["max_off"])
    assert "corner 1" in pp.format_report(an)


def test_analysis_empty_and_orientation():
    st = start_pose()
    plan = pp.line(st, (0, 50, 0), 10)
    assert pp.analyse([], plan).rows == []
    assert "no samples" in pp.format_report(pp.analyse([], plan))
    # a tool turned 5 degrees about world z shows as a 5 degree orientation error
    q = start_joints()
    turned = pp.Pose(st.pos, pp._rz(math.radians(5)) @ st.rot)
    res = pp.ik(turned, q)
    an = pp.analyse([(0, calfile.degrees_to_counts(q)), (100, calfile.degrees_to_counts(res.joints))], plan)
    assert an.rows[0]["orient_err"] < 0.05
    assert an.rows[1]["orient_err"] == pytest.approx(5.0, abs=0.1)


# ------------------------------------------------------------------ pen_strokes

def pen_start(z=350.0):
    return pp.Pose((500.0, 0.0, z), start_pose().rot)


def test_pen_strokes_heights_and_vertical_legs():
    st = pen_start(330.0)
    plan = pp.pen_strokes(st, [[(500, 0), (520, 0)], [(520, 10), (500, 10)]], 300.0, 6.0)
    pts = [p.pos for p in plan.poses]
    assert isinstance(plan, pp.PenPath)
    # start (500,0,330) down to 306, down to 300, along, up, across, down, along, up
    assert [tuple(np.round(p, 6)) for p in pts] == [(500, 0, 306), (500, 0, 300), (520, 0, 300), (520, 0, 306),
                                                    (520, 10, 306), (520, 10, 300), (500, 10, 300), (500, 10, 306)]
    assert np.allclose(plan.dense_pos[0], st.pos) and np.allclose(plan.dense_pos[-1], (500, 10, 306))
    assert plan.dense_pos[:, 2].min() == pytest.approx(300.0)
    assert plan.poses[0].pos[2] == pytest.approx(306.0)


def test_pen_strokes_start_below_travel_height_goes_up_first():
    plan = pp.pen_strokes(pen_start(302.0), [[(510, 0), (520, 0)]], 300.0, 6.0)
    first = plan.poses[0].pos
    assert first[0] == pytest.approx(500.0) and first[1] == pytest.approx(0.0) and first[2] == pytest.approx(306.0)


def test_pen_strokes_start_at_travel_height_goes_straight_across():
    plan = pp.pen_strokes(pen_start(306.0), [[(510, 0), (520, 0)]], 300.0, 6.0)
    assert tuple(np.round(plan.poses[0].pos, 6)) == (510, 0, 306)


def test_pen_strokes_down_and_up_legs_are_vertical():
    plan = pp.pen_strokes(pen_start(), [[(500, 5), (520, 5), (520, 25)], [(540, 0), (560, 0)]], 300.0, 6.0)
    pts = [p.pos for p in plan.poses]
    for a, b in zip(pts[:-1], pts[1:]):
        if abs(a[2] - b[2]) > 1e-9:
            assert np.allclose(a[:2], b[:2])


def test_pen_strokes_no_lift_between_touching_strokes():
    plan = pp.pen_strokes(pen_start(), [[(500, 0), (510, 0)], [(510.03, 0), (510, 10)], [(530, 10), (540, 10)]], 300.0, 6.0)
    assert len(plan.pen_down) == 2
    a, b = plan.pen_down
    assert b[0] > a[1]
    assert a[1] - a[0] == pytest.approx(10.0 + 10.0, abs=0.1)
    assert plan.pen_down_length == pytest.approx(a[1] - a[0] + b[1] - b[0])


def test_pen_strokes_touching_strokes_that_are_not_end_to_start_are_lifted():
    plan = pp.pen_strokes(pen_start(), [[(500, 0), (510, 0)], [(500, 0), (500, 10)]], 300.0, 6.0)
    assert len(plan.pen_down) == 2


def test_pen_strokes_max_step_is_respected_and_start_not_included():
    plan = pp.pen_strokes(pen_start(306.0), [[(500, 0), (600, 0)]], 300.0, 6.0, max_step=30.0)
    prev = pen_start(306.0).pos
    for p in plan.poses:
        assert np.linalg.norm(p.pos - prev) <= 30.0 + 1e-9
        prev = p.pos
    pts = [p.pos for p in plan.poses]
    assert not np.allclose(pts[0], pen_start(306.0).pos)
    legs = [np.linalg.norm(b - a) for a, b in zip(pts[1:4], pts[2:5])]
    assert legs[0] == pytest.approx(100 / 4)         # 100 mm cut into four equal parts of 25 mm
    assert len(plan.poses) == 1 + 4 + 1             # down leg (the start is already at travel height), four parts, final lift


def test_pen_strokes_intervals_and_lengths():
    plan = pp.pen_strokes(pen_start(), [[(500, 0), (520, 0)], [(520, 10), (500, 10)]], 300.0, 6.0)
    # 44 down to travel height, 6 down to the pen, 20 along | 6 up, 10 across, 6 down | 20 along | 6 up
    assert plan.pen_down == [(pytest.approx(50.0), pytest.approx(70.0)), (pytest.approx(92.0), pytest.approx(112.0))]
    assert plan.pen_down_length == pytest.approx(40.0)
    assert plan.travel_length == pytest.approx(50 + 22 + 6)
    assert plan.length == pytest.approx(plan.pen_down_length + plan.travel_length)
    assert plan.corners == pytest.approx([44, 50, 70, 76, 86, 92, 112])
    # the dense point at the end of an interval is at the pen height and the next one is above it
    ds = plan.dense_s
    for a, b in plan.pen_down:
        i, j = int(np.argmin(abs(ds - a))), int(np.argmin(abs(ds - b)))
        assert plan.dense_pos[i, 2] == pytest.approx(300.0) and plan.dense_pos[j, 2] == pytest.approx(300.0)


def test_pen_strokes_orientation_fixed_and_dense_consistent():
    st = pen_start()
    plan = pp.pen_strokes(st, [[(500, 0), (520, 20)]], 300.0, 6.0)
    assert all(np.allclose(p.rot, st.rot) for p in plan.poses)
    assert np.allclose(plan.dense_rot, st.rot)
    assert len(plan.dense_pos) == len(plan.dense_s) == len(plan.dense_heading_deg) == len(plan.dense_rot)
    assert np.all(np.diff(plan.dense_s) > 0)
    assert np.max(np.diff(plan.dense_s)) <= 0.5 + 1e-9
    assert [plan.dense_pos[i].tolist() for i in plan.loc_index] == [p.pos.tolist() for p in plan.poses]


def test_pen_strokes_drops_consecutive_duplicate_points():
    plan = pp.pen_strokes(pen_start(), [[(500, 0), (500, 0), (510, 0)]], 300.0, 6.0)
    pts = [tuple(np.round(p.pos, 6)) for p in plan.poses]
    assert len(pts) == len(set(pts))


def test_pen_strokes_errors():
    st = pen_start()
    with pytest.raises(ValueError):
        pp.pen_strokes(st, [[(500, 0), (510, 0)]], 300.0, 0.0)
    with pytest.raises(ValueError):
        pp.pen_strokes(st, [[(500, 0), (510, 0)]], 300.0, -1.0)
    with pytest.raises(ValueError):
        pp.pen_strokes(st, [], 300.0, 6.0)
    with pytest.raises(ValueError):
        pp.pen_strokes(st, [[(500, 0), (510, 0)], [(510, 0)]], 300.0, 6.0)


def test_format_report_options_leave_the_default_alone_and_add_the_pen_lines():
    st = start_pose()
    plan = pp.line(st, (0, 50, 0), 10)
    an = pp.analyse([(0, calfile.degrees_to_counts(start_joints()))], plan)
    assert pp.format_report(an) == pp.format_report(an, "path run", False, None)
    st = start_pose()
    rows = [dict(s=1.0, off=0.2, vert=-0.1), dict(s=5.0, off=0.5, vert=0.3), dict(s=9.0, off=9.0, vert=9.0)]
    fake = pp.Analysis(rows, {})
    r = pp.pen_down_stats(fake, [(0.0, 6.0)])
    assert r["samples"] == 2 and r["max_off"] == 0.5 and r["max_vert"] == 0.3
    assert pp.pen_down_stats(fake, [(20.0, 30.0)])["max_off"] is None
