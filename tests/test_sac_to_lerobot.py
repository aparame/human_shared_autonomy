"""Tests for tools/sac_to_lerobot.py.

Run with the lerobot-ur5 env (has numpy, PyYAML, pytest and the LeRobot source):
    ~/anaconda3/envs/lerobot-ur5/bin/python -m pytest tests/test_sac_to_lerobot.py
"""

import json
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import sac_to_lerobot as s  # noqa: E402

LEROBOT_SRC = s.LEROBOT_REPO / "src"
# Taught PS4 home and the TCP pose RTDE reported there (pendant TCP = flange).
HOME_DEG = [2.065730096541473, -71.64758154525389, 117.34846926199191,
            -138.0184421632354, -92.63197173228406, 181.31612782050442]
HOME_TCP_OBSERVED = [-0.50187981, -0.12398198, 0.13282306]
BASE_LO = np.array([-103.0, -100.0, 75.0, -256.0, -135.0, 90.0])
BASE_HI = np.array([100.0, 5.0, 151.0, -116.0, -45.0, 270.0])


def test_fk_matches_recorded_home():
    xyz = s.ur5_tcp_xyz(np.deg2rad(HOME_DEG), [0, 0, 0, 0, 0, 0])
    assert np.linalg.norm(xyz - HOME_TCP_OBSERVED) < 0.002


def test_fk_tcp_offset_follows_tool_z():
    q = np.deg2rad(HOME_DEG)
    flange = s.ur5_flange_pose(q)
    xyz = s.ur5_tcp_xyz(q, [0, 0, 0.172, 0, 0, 0])
    np.testing.assert_allclose(xyz, flange[:3, 3] + 0.172 * flange[:3, 2], atol=1e-9)


def test_joint_limits_intersect_and_keep_wrists():
    env_lo = np.array([-30.0, -90.0, 80.0, -200.0, -100.0, 170.0])
    env_hi = np.array([30.0, -50.0, 130.0, -150.0, -80.0, 190.0])
    lo, hi, notes = s.build_joint_limits(env_lo, env_hi, BASE_LO, BASE_HI, wrist_mode="base")
    np.testing.assert_allclose(lo[:3], [-30, -90, 80])
    np.testing.assert_allclose(hi[:3], [30, -50, 130])
    np.testing.assert_allclose(lo[3:], BASE_LO[3:])
    np.testing.assert_allclose(hi[3:], BASE_HI[3:])
    assert notes == []


def test_joint_limits_never_wider_than_base():
    env_lo = np.array([-150.0, -120.0, 60.0, -300.0, -160.0, 60.0])
    env_hi = np.array([150.0, 20.0, 170.0, -100.0, -20.0, 300.0])
    lo, hi, _ = s.build_joint_limits(env_lo, env_hi, BASE_LO, BASE_HI, wrist_mode="calibrated")
    np.testing.assert_allclose(lo, BASE_LO)
    np.testing.assert_allclose(hi, BASE_HI)


def test_wrist_envelope_is_shifted_by_whole_turns():
    # wrist_3 recorded as -10..10 deg; same physical range as 350..370, closest to base 90..270.
    env_lo = np.array([-30.0, -90.0, 80.0, -200.0, -100.0, 170.0 - 360.0])
    env_hi = np.array([30.0, -50.0, 130.0, -150.0, -80.0, 190.0 - 360.0])
    lo, hi, _ = s.build_joint_limits(env_lo, env_hi, BASE_LO, BASE_HI, wrist_mode="calibrated")
    assert (lo[5], hi[5]) == pytest.approx((170.0, 190.0))


def test_home_outside_envelope_widens_within_base():
    env_lo = np.array([10.0, -90.0, 80.0, -200.0, -100.0, 170.0])
    env_hi = np.array([40.0, -50.0, 130.0, -150.0, -80.0, 190.0])
    lo, hi, notes = s.build_joint_limits(env_lo, env_hi, BASE_LO, BASE_HI, np.array(HOME_DEG))
    assert lo[0] == pytest.approx(HOME_DEG[0] - s.HOME_MARGIN_DEG)
    assert hi[0] == 40.0
    assert len(notes) == 1 and "shoulder_pan_joint" in notes[0]


def test_disjoint_envelope_is_an_error():
    env_lo = np.array([-30.0, 20.0, 80.0, -200.0, -100.0, 170.0])
    env_hi = np.array([30.0, 60.0, 130.0, -150.0, -80.0, 190.0])
    with pytest.raises(s.ConversionError, match="shoulder_lift_joint"):
        s.build_joint_limits(env_lo, env_hi, BASE_LO, BASE_HI)


def make_calibration(tmp_path, box_min, box_max, robot_ip="192.168.1.102", tcp_z=0.0):
    rec = np.deg2rad([HOME_DEG, [-20, -80, 100, -150, -90, 180], [25, -60, 125, -160, -95, 185]])
    calib = {
        "meta": {"robot_ip": robot_ip, "timestamp": "2026-12-04T12:00:00"},
        "tcp": {"ur_tcp_pose": [0, 0, tcp_z, 0, 0, 0]},
        "workspace": {"min": box_min, "max": box_max},
        "joints": {"envelope_min_rad": (rec.min(0) - np.deg2rad(10)).tolist(),
                   "envelope_max_rad": (rec.max(0) + np.deg2rad(10)).tolist()},
    }
    path = tmp_path / "calibration.json"
    path.write_text(json.dumps(calib))
    return path


def run_main(tmp_path, calib_path, *extra):
    out = tmp_path / "out"
    rc = s.main([str(calib_path), "--out-dir", str(out), *extra])
    return rc, out


@pytest.mark.skipif(not s.DEFAULT_BASE_CONFIG.is_file(), reason="lerobot-so101-ur5 checkout not found")
def test_end_to_end_config_loads_in_lerobot(tmp_path, capsys):
    calib = make_calibration(tmp_path, [-0.75, -0.40, 0.02], [-0.25, 0.35, 0.45])
    rc, out = run_main(tmp_path, calib)
    assert rc == 0
    assert "WARNING" not in capsys.readouterr().out

    cfg = yaml.safe_load((out / "ur5_ps4_calibrated.yaml").read_text())
    robot = cfg["robot"]
    assert robot["cartesian_workspace_limits_enabled"] and robot["cartesian_z_limits_enabled"]
    assert robot["cartesian_min"] == [-0.75, -0.4, 0.02]
    assert robot["joint_limits_task"] == "sac_calibrated"
    assert Path(robot["joint_limits_yaml"]).is_file()
    assert cfg["teleop"] == yaml.safe_load(s.DEFAULT_BASE_CONFIG.read_text())["teleop"]

    # The real LeRobot config class must accept it (joint home inside limits, sane bounds).
    sys.path.insert(0, str(LEROBOT_SRC))
    try:
        from lerobot.robots.ur5.config_ur5 import UR5RobotConfig
    except ImportError as exc:
        pytest.skip(f"LeRobot not importable: {exc}")
    robot_kwargs = {k: v for k, v in robot.items() if k != "type"}
    ur5 = UR5RobotConfig(**robot_kwargs)
    assert ur5.joint_lower_limits[0] < np.deg2rad(HOME_DEG[0]) < ur5.joint_upper_limits[0]


@pytest.mark.skipif(not s.DEFAULT_BASE_CONFIG.is_file(), reason="lerobot-so101-ur5 checkout not found")
def test_warns_when_home_is_outside_box(tmp_path, capsys):
    calib = make_calibration(tmp_path, [0.25, -0.40, 0.02], [0.70, 0.35, 0.45])
    rc, _ = run_main(tmp_path, calib)
    assert rc == 0
    assert "outside the calibrated box on x" in capsys.readouterr().out


@pytest.mark.skipif(not s.DEFAULT_BASE_CONFIG.is_file(), reason="lerobot-so101-ur5 checkout not found")
def test_sim_calibration_needs_flag(tmp_path, capsys):
    calib = make_calibration(tmp_path, [-0.75, -0.40, 0.02], [-0.25, 0.35, 0.45], robot_ip="sim")
    rc, _ = run_main(tmp_path, calib)
    assert rc == 1 and "--allow-sim" in capsys.readouterr().err
    rc, _ = run_main(tmp_path, calib, "--allow-sim")
    assert rc == 0


def test_bad_box_is_rejected():
    with pytest.raises(s.ConversionError, match="Bad workspace box"):
        s.convert({"workspace": {"min": [0, 0, 1], "max": [1, 1, 0]}, "tcp": {"ur_tcp_pose": [0] * 6}},
                  {}, BASE_LO, BASE_HI, task_name="t", limits_path=Path("x"),
                  wrist_mode="base", boundary_margin=0.0)
