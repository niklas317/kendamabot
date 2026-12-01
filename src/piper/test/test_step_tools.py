"""Unit tests for the command validation and step-schedule safety checks."""
import copy
import math
import os
from types import SimpleNamespace

import numpy as np
from piper.joint_utils import ARM_JOINTS, mdeg_to_rad, rad_to_mdeg, validate_arm_command
from piper.step_analyze import analyse_step
from piper.step_response import (build_schedule, check_status, check_tracking,
                                 ConfigError, load_config)
import pytest

CFG = os.path.join(os.path.dirname(__file__), '..', 'config', 'step_tests.yaml')
GOOD = [0.0, 0.8, -0.8, 0.0, 0.5, 0.0]


# ---------------- joint_utils ----------------
def test_unit_conversion_roundtrip():
    assert rad_to_mdeg(math.pi) == 180000
    assert mdeg_to_rad(90000) == pytest.approx(math.pi / 2)
    assert mdeg_to_rad(rad_to_mdeg(0.123456)) == pytest.approx(0.123456, abs=1e-5)


def test_validate_accepts_full_command_with_gripper():
    ok, out = validate_arm_command(list(ARM_JOINTS) + ['gripper'], GOOD + [0.01])
    assert ok and set(out) == set(ARM_JOINTS)


def test_validate_rejects_missing_joint():
    ok, reason = validate_arm_command(['joint1', 'joint2'], [0.0, 0.5])
    assert not ok and 'missing' in reason


def test_validate_rejects_nan_and_out_of_limit():
    bad = list(GOOD)
    bad[2] = float('nan')
    assert not validate_arm_command(ARM_JOINTS, bad)[0]
    bad = list(GOOD)
    bad[4] = 2.0            # joint5 limit is 1.22
    assert not validate_arm_command(ARM_JOINTS, bad)[0]


def test_validate_rejects_length_mismatch():
    assert not validate_arm_command(ARM_JOINTS, GOOD[:5])[0]


# ---------------- schedule ----------------
def _cfg():
    return load_config(CFG)


def test_default_config_is_valid():
    test, safety = _cfg()
    base, rest, groups = build_schedule(test, safety)
    assert groups and all(g['steps'] for g in groups)
    # every step starts and ends at base
    for g in groups:
        for s in g['steps']:
            assert s['back_target'] == base
            moved = [j for j in ARM_JOINTS if s['out_target'][j] != base[j]]
            assert moved == [g['joint']]


def test_schedule_rejects_target_near_limit():
    test, safety = _cfg()
    test = copy.deepcopy(test)
    test['joints'] = ['joint5']
    test['base_pose_deg'][4] = 50.0      # 50 + 20 > 69.9 - 10
    test['amplitudes_deg'] = [20.0]
    with pytest.raises(ConfigError):
        build_schedule(test, safety)


def test_schedule_hard_caps():
    test, safety = _cfg()
    test, safety = copy.deepcopy(test), copy.deepcopy(safety)
    safety['max_amplitude_deg'] = 90.0   # YAML cannot lift the hard cap of 30 deg
    test['amplitudes_deg'] = [35.0]
    with pytest.raises(ConfigError):
        build_schedule(test, safety)
    test['amplitudes_deg'] = [2.0]
    test['speeds_pct'] = [150]
    with pytest.raises(ConfigError):
        build_schedule(test, safety)


def test_schedule_rejects_base_at_limit():
    test, safety = _cfg()
    test = copy.deepcopy(test)
    test['base_pose_deg'][1] = 0.0       # joint2 lower limit
    with pytest.raises(ConfigError):
        build_schedule(test, safety)


# ---------------- watchdog checks ----------------
def _pose(values):
    return dict(zip(ARM_JOINTS, values))


def test_tracking_check():
    start = _pose(GOOD)
    target = dict(start, joint6=start['joint6'] + math.radians(5))
    m, d = math.radians(3), math.radians(2)
    assert check_tracking(start, target, start, m, d) is None           # at start
    assert check_tracking(target, target, start, m, d) is None          # at target
    wrong_way = dict(start, joint6=start['joint6'] - math.radians(4))
    assert 'joint6' in check_tracking(wrong_way, target, start, m, d)
    drift = dict(start, joint2=start['joint2'] + math.radians(3))
    assert 'joint2' in check_tracking(drift, target, start, m, d)


def test_status_check():
    ok = SimpleNamespace(arm_status=0, err_code=0,
                         **{f'joint_{i}_angle_limit': False for i in range(1, 7)},
                         **{f'communication_status_joint_{i}': False for i in range(1, 7)})
    assert check_status(ok) is None
    assert check_status(SimpleNamespace(**{**vars(ok), 'arm_status': 1})) is not None
    assert check_status(SimpleNamespace(**{**vars(ok), 'joint_3_angle_limit': True})) is not None


# ---------------- analysis ----------------
def test_analyse_first_order_step():
    tau, delay, amp = 0.1, 0.02, math.radians(5)
    t = np.arange(0.0, 2.0, 0.005)
    y = np.where(t < delay, 0.0, amp * (1 - np.exp(-(t - delay) / tau)))
    pre_t = np.arange(-0.2, 0.0, 0.005)
    res = analyse_step(t, y, np.zeros_like(t), np.zeros_like(t), 0.0, amp,
                       pre_t, np.zeros_like(pre_t))
    assert res['rise_10_90_s'] == pytest.approx(tau * math.log(9), abs=0.01)
    assert res['dead_time_s'] == pytest.approx(delay, abs=0.01)
    assert res['overshoot_pct'] == pytest.approx(0.0, abs=0.1)
    assert res['settling_2pct_s'] == pytest.approx(delay + tau * math.log(50), abs=0.02)
