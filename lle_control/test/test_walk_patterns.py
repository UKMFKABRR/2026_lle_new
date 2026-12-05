"""ROS-independent tests of the walking patterns."""
import math

from lle_control.walker import WFunc, Walker

LIMITS = {'j_hip_r': (-0.6, 1.3), 'j_hip_l': (-0.6, 1.3),
          'j_knee_r': (-1.6, 0.1), 'j_knee_l': (-1.6, 0.1)}


def test_joint_names_match_urdf():
    assert set(WFunc().joints) == set(LIMITS)


def test_ready_pose_is_zero():
    ready = WFunc().get(True, 0, [0, 0, 0])
    assert all(abs(v) < 1e-12 for v in ready.values())


def test_cpg_within_software_limits_and_alternates():
    f = WFunc()
    for phase in (True, False):
        for i in range(51):
            for v in (0.0, 1.0):
                a = f.get(phase, i / 50, [v, 0, 0])
                for j, (lo, hi) in LIMITS.items():
                    assert lo <= a[j] <= hi, (j, a[j])
    mid_p = f.get(True, 0.5, [0, 0, 0])
    mid_a = f.get(False, 0.5, [0, 0, 0])
    assert math.isclose(mid_p['j_hip_l'], 0.5) and math.isclose(mid_p['j_knee_l'], -1.0)
    assert math.isclose(mid_a['j_hip_r'], 0.5) and abs(mid_a['j_hip_l']) < 1e-12


def test_distance():
    assert Walker.get_distance({'a': 0.0, 'b': 1.0}, {'a': 1.0, 'b': 1.0}) == 0.5
