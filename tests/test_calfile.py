"""a465/calfile.py against this unit's real calibration file, copied off the controller on 2026-11-23."""
import pytest

from a465 import calfile

# /conf/robot.cal exactly as the controller printed it (72 bytes; its own cksum gives a byte sum of 0xe00).
ROBOT_CAL = bytes.fromhex(
    "0209023d" "29b80000" "a4020000" "3d410000" "b5a0ffff" "def3ffff" "2d620000" "00000000" "00000000"
    "0209041f" "bc020000" "a6010000" "12020000" "9b010000" "f4010000" "c7010000" "00000000" "00000000")


def test_the_copy_in_this_test_is_the_file_the_controller_has():
    assert len(ROBOT_CAL) == 72 and sum(ROBOT_CAL) == 0xE00


def test_both_records_are_read():
    cal = calfile.parse(ROBOT_CAL)
    assert cal.machine_type == 9
    assert cal.home_counts == (47145, 676, 16701, -24395, -3106, 25133, 0, 0)
    assert cal.switch_offsets == (700, 422, 530, 411, 500, 455, 0, 0)
    assert cal.check_bytes == (0x3D, 0x1F)


def test_home_points_come_out_near_the_manuals_switch_positions():
    degrees = calfile.parse(ROBOT_CAL).home_degrees()
    assert degrees == pytest.approx((169.72, 2.43, -60.10, 173.90, 22.36, -179.16), abs=0.01)
    manual = (175, 10, -60, 180, 25, 180)                       # Table 14 of the A465 guide
    for got, want in zip(degrees, manual):
        assert abs(abs(got) - abs(want)) < 8                  # signs follow the controller, not the manual


def test_the_order_of_the_two_records_does_not_matter():
    swapped = ROBOT_CAL[36:] + ROBOT_CAL[:36]
    assert calfile.parse(swapped).home_counts == calfile.parse(ROBOT_CAL).home_counts


@pytest.mark.parametrize("bad, why", [
    (ROBOT_CAL[:71], "expected 72 bytes"),
    (ROBOT_CAL[:36] + ROBOT_CAL[:36], "expected one each"),
    (bytes([2, 9, 7, 0]) + ROBOT_CAL[4:], "has type 7"),
    (ROBOT_CAL[:37] + bytes([8]) + ROBOT_CAL[38:], "different machine types"),
])
def test_anything_else_is_refused_with_the_reason(bad, why):
    with pytest.raises(calfile.CalFileError, match=why):
        calfile.parse(bad)


def test_the_description_names_every_joint():
    lines = calfile.describe(calfile.parse(ROBOT_CAL))
    assert len(lines) == 9 and "J3 elbow" in lines[4] and "-60.10" in lines[4]
    assert "not calibrated" in lines[-1]


# Readings from the controller's own `w2` (PULSES and JOINTS together), 2026-11-28: counts, joints, world x y z.
W2_VECTORS = (
    ([-3182, -11145, 21102, -1423, 4768, 2572], [-11.455, -40.122, -76.368, 10.144, -34.330, -18.335], [520.359, -97.722, 350.059]),
    ([-3181, 2, 21206, -1426, -1, 2574], [-11.452, 0.007, -76.342, 10.166, 0.007, -18.349], [386.994, -78.396, 731.024]),
    ([-1, 2, -1, -1, -2, 0], [-0.004, 0.007, 0.004, 0.007, 0.014, 0.000], [-0.135, 0.000, 1041.400]),
)


@pytest.mark.parametrize("counts, joints, world", W2_VECTORS)
def test_counts_to_degrees_matches_the_controllers_joints(counts, joints, world):
    got = calfile.counts_to_degrees(counts)
    assert all(abs(a - b) <= 0.005 for a, b in zip(got, joints))


@pytest.mark.parametrize("counts, joints, world", W2_VECTORS + (([22296, -15012, 18086, 348, 7075, 4923], None, [94.81, 537.70, 270.47]),))
def test_the_model_agrees_with_the_controllers_world_position(counts, joints, world):
    from a465 import model
    import numpy as np
    tcp = model.forward(calfile.counts_to_degrees(counts))[0]
    assert np.linalg.norm(tcp - np.array(world)) < 0.5


def test_without_the_coupling_the_first_pose_is_about_three_mm_out():
    from a465 import model
    import numpy as np
    counts = [22296, -15012, 18086, 348, 7075, 4923]
    plain = [c / k for c, k in zip(counts, calfile.COUNTS_PER_DEGREE)]
    assert np.linalg.norm(model.forward(plain)[0] - np.array([94.81, 537.70, 270.47])) > 3.0


@pytest.mark.parametrize("counts, joints, world", W2_VECTORS)
def test_degrees_to_counts_is_the_inverse(counts, joints, world):
    assert calfile.degrees_to_counts(calfile.counts_to_degrees(counts)) == counts


def test_the_coupling_is_one_hundredth_of_joint_2_on_joint_3_only():
    got = calfile.counts_to_degrees([0, 27778, 0, 0, 0, 0])
    assert got == pytest.approx([0, 100.0, 1.0, 0, 0, 0])
    assert calfile.degrees_to_counts([0, 100.0, 1.0, 0, 0, 0]) == [0, 27778, 0, 0, 0, 0]


def test_extra_axes_are_ignored_and_the_zenith_reads_near_zero():
    got = calfile.counts_to_degrees([0] * 8)
    assert got == [0.0] * 6
    assert calfile.degrees_to_counts([0.0] * 6) == [0] * 6


def test_home_degrees_use_the_coupling():
    cal = calfile.parse(ROBOT_CAL)
    old = tuple(round(c / k, 2) for c, k in zip(cal.home_counts, calfile.COUNTS_PER_DEGREE))
    new = cal.home_degrees()
    assert new[:2] == old[:2] and new[3:] == old[3:]
    assert new[2] == pytest.approx(old[2] + old[1] / 100, abs=0.011)
