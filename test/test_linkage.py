import math

from CRHand_URDF_description.linkage import (
    ACTUATORS, DEPENDENT_JOINTS, DRIVEN_JOINTS, HAND_JOINTS, PASSIVE_REST,
    hand_joint_positions, stroke_to_angles)


def deg(x):
    return math.degrees(x)


def test_joint_sets():
    assert len(HAND_JOINTS) == 10 and len(DEPENDENT_JOINTS) == 16
    assert len(set(DRIVEN_JOINTS)) == 26
    assert len(hand_joint_positions({})) == 29


def test_finger_end_points_and_mid_point():
    mp, pip = stroke_to_angles(0.0)
    assert mp == 0.0 and pip == 0.0
    mp, pip = stroke_to_angles(0.020)
    assert math.isclose(deg(mp), 90.0, abs_tol=1e-3) and math.isclose(deg(pip), 90.0, abs_tol=1e-3)
    mp, pip = stroke_to_angles(0.010)   # measured on Fusion: 45.669 / 59.643 deg
    assert math.isclose(deg(mp), 45.669, abs_tol=1e-3)
    assert math.isclose(deg(pip), 59.643, abs_tol=1e-3)


def test_thumb_ranges():
    assert math.isclose(deg(stroke_to_angles(0.0, 'thumb_cm')[0]), -3.09, abs_tol=0.01)
    assert math.isclose(deg(stroke_to_angles(0.020, 'thumb_cm')[0]), 93.12, abs_tol=0.01)
    assert math.isclose(deg(stroke_to_angles(0.0, 'thumb_mcp')[0]), 35.89, abs_tol=0.01)
    assert math.isclose(deg(stroke_to_angles(0.020, 'thumb_mcp')[0]), 87.23, abs_tol=0.01)


def test_monotonic_and_clamped():
    for a in ACTUATORS:
        assert stroke_to_angles(-0.01, a) == stroke_to_angles(0.0, a)
        assert stroke_to_angles(0.05, a) == stroke_to_angles(0.020, a)
        prev = None
        for i in range(201):
            cur = stroke_to_angles(i * 1e-4, a)
            if prev is not None:
                assert all(c > p for c, p in zip(cur, prev))
            prev = cur


def test_rod_travel_matches_stroke():
    for a in ACTUATORS:
        for s in (0.0, 0.0037, 0.0125, 0.020):
            q = hand_joint_positions({a: s})
            assert math.isclose(q[a + '_actuator_slide'], s, abs_tol=2e-5)


def test_passive_defaults():
    q = hand_joint_positions({'middle': 0.02})
    for name, rest in PASSIVE_REST.items():
        assert q[name] == rest
