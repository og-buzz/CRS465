"""The controller's calibration file, /conf/robot.cal.

Worked out from this unit's own file on 2026-11-23 (72 bytes, copied with scripts/a465-getfile) and
from the text inside its robot server, which reads the file in two parts, each checked separately.

The file is two 36-byte records. Each record is a four-byte header and eight little-endian
32-bit signed values, one per axis (six arm joints, then two spare axes):

    byte 0   0x02 in both records of this file (meaning not known)
    byte 1   machine type; 9 on this arm (the same code its stored locations carry)
    byte 2   record type: 2 = home points, 4 = switch-to-index offsets
    byte 3   a check byte (how it is computed is not known; this module never writes the file)

Record type 2 holds each joint's home point in encoder counts from true zero: where the index
pulse that homing stops on sits. Record type 4 holds, per joint, the distance in counts from the
home switch to that index pulse.

COUNTS_PER_DEGREE was measured on this arm by reading counts and degrees together from the
controller's `wact`.
"""
import struct
from dataclasses import dataclass

RECORD_BYTES = 36
HOME_POINTS, SWITCH_OFFSETS = 2, 4
COUNTS_PER_DEGREE = (277.78, 277.78, -277.78, -140.28, -138.89, -140.28)   # elbow from two `w2` readings on 2026-11-24 (24461 counts = -88.053 deg)
ELBOW_COUPLING = 0.01     # degrees of joint 3 per degree of joint 2 (the controller's own joint 3 angle includes it)


def counts_to_degrees(counts):
    """Joint angles in degrees from motor counts, the way the controller reports them (its `w2` PULSES and JOINTS).

    angle = counts / COUNTS_PER_DEGREE for every joint, and joint 3 also gets ELBOW_COUPLING times joint 2's angle:
    J3 deg = J3 counts / -277.78 + J2 deg / 100. Measured 2026-11-28: counts (-3182, -11145, +21102, -1423, +4768,
    +2572) gave controller joints (-11.455, -40.122, -76.368, 10.144, -34.330, -18.335). Only the first six counts are
    used (axes 7 and 8 are ignored); fewer than three counts give no coupling."""
    j = [c / k for c, k in zip(counts, COUNTS_PER_DEGREE)]
    if len(j) >= 3:
        j[2] += ELBOW_COUPLING * j[1]
    return j


def degrees_to_counts(joints):
    """The inverse of counts_to_degrees: joint 3's J2 term is removed before multiplying; rounded to whole counts."""
    j = [float(a) for a in joints][:len(COUNTS_PER_DEGREE)]
    if len(j) >= 3:
        j[2] -= ELBOW_COUPLING * j[1]
    return [round(a * k) for a, k in zip(j, COUNTS_PER_DEGREE)]


class CalFileError(ValueError):
    """The bytes are not a calibration file this module understands."""


@dataclass
class Calibration:
    machine_type: int
    home_counts: tuple          # eight values, counts from true zero
    switch_offsets: tuple       # eight values, counts from home switch to index pulse
    check_bytes: tuple          # the two header check bytes, kept as read

    def home_degrees(self):
        """Home point of each arm joint in degrees from true zero, in the controller's sign."""
        return tuple(round(d, 2) for d in counts_to_degrees(self.home_counts[:6]))


def parse(data):
    if len(data) != 2 * RECORD_BYTES:
        raise CalFileError(f"expected {2 * RECORD_BYTES} bytes, got {len(data)}")
    found, checks, machine = {}, [], None
    for start in (0, RECORD_BYTES):
        _, kind_machine, kind, check = data[start:start + 4]
        if kind not in (HOME_POINTS, SWITCH_OFFSETS) or kind in found:
            raise CalFileError(f"record at byte {start} has type {kind}; expected one each of {HOME_POINTS} and {SWITCH_OFFSETS}")
        if machine not in (None, kind_machine):
            raise CalFileError("the two records name different machine types")
        machine = kind_machine
        found[kind] = struct.unpack_from("<8i", data, start + 4)
        checks.append(check)
    return Calibration(machine, found[HOME_POINTS], found[SWITCH_OFFSETS], tuple(checks))


def describe(cal):
    """Lines of text for a person: one row per arm joint."""
    names = ("waist", "shoulder", "elbow", "wrist rotate", "wrist pitch", "tool roll")
    lines = [f"machine type {cal.machine_type}",
             f"{'joint':<16}{'home point (counts)':>20}{'(degrees)':>12}{'switch to index (counts)':>28}"]
    for i, name in enumerate(names):
        lines.append(f"J{i + 1} {name:<13}{cal.home_counts[i]:>20}{cal.home_degrees()[i]:>12.2f}{cal.switch_offsets[i]:>28}")
    spare = [*cal.home_counts[6:], *cal.switch_offsets[6:]]
    lines.append("axes 7 and 8: " + ("all zero (not calibrated)" if not any(spare) else f"home {cal.home_counts[6:]}, offsets {cal.switch_offsets[6:]}"))
    return lines
