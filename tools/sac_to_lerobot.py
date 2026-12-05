#!/usr/bin/env python3
"""Turn a sac_calibration ``calibration.json`` into LeRobot UR5 settings.

Writes two files that the lerobot-so101-ur5 UR5 robot already understands:

* ``joint_limits_<task>.yaml`` - a joint-limit profile (degrees) built from the
  calibrated joint envelope, intersected with an existing task profile.
* ``ur5_ps4_calibrated.yaml`` - a copy of the PS4 teleop config with the
  calibrated TCP box as ``cartesian_min``/``cartesian_max``, software XYZ
  limits switched on, and ``joint_limits_yaml``/``joint_limits_task`` pointing
  at the profile above.

Nothing in the LeRobot checkout is modified. Run teleop with the new config:

    cd ~/lerobot-so101-ur5
    ./teleop_ps4.sh --config_path=<out-dir>/ur5_ps4_calibrated.yaml

The calibrated box is in TCP coordinates for the TCP measured during
calibration. LeRobot checks bounds with the TCP that is active on the pendant,
so the pendant TCP must match ``tcp.ur_tcp_pose`` (printed below).

Only numpy and PyYAML are needed (both in the lerobot-ur5 env).
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

UR5_JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
WRIST_JOINTS = (3, 4, 5)
LEROBOT_REPO = Path.home() / "lerobot-so101-ur5"
DEFAULT_BASE_CONFIG = LEROBOT_REPO / "configs" / "ur5_ps4.yaml"
DEFAULT_BASE_LIMITS = LEROBOT_REPO / "src" / "lerobot" / "robots" / "ur5" / "joint_limits.yaml"
HOME_MARGIN_DEG = 1.0

# Nominal UR5 (CB3) DH parameters: d1, a2, a3, d4, d5, d6 in metres. Used only
# for a warning about the saved joint home; LeRobot itself asks the controller.
UR5_DH_D = [0.089159, 0.0, 0.0, 0.10915, 0.09465, 0.0823]
UR5_DH_A = [0.0, -0.425, -0.39225, 0.0, 0.0, 0.0]
UR5_DH_ALPHA = [math.pi / 2, 0.0, 0.0, math.pi / 2, -math.pi / 2, 0.0]


class ConversionError(ValueError):
    pass


# --------------------------------------------------------------------------- #
# Kinematics helpers
# --------------------------------------------------------------------------- #
def rotvec_to_matrix(rv) -> np.ndarray:
    rv = np.asarray(rv, dtype=float)
    angle = float(np.linalg.norm(rv))
    if angle < 1e-12:
        return np.eye(3)
    k = rv / angle
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * kx + (1 - math.cos(angle)) * kx @ kx


def ur5_flange_pose(joints_rad) -> np.ndarray:
    """4x4 base->flange transform with nominal UR5 DH parameters."""
    t = np.eye(4)
    for q, d, a, alpha in zip(joints_rad, UR5_DH_D, UR5_DH_A, UR5_DH_ALPHA, strict=True):
        ct, st, ca, sa = math.cos(q), math.sin(q), math.cos(alpha), math.sin(alpha)
        t = t @ np.array([
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ])
    return t


def ur5_tcp_xyz(joints_rad, tcp_pose) -> np.ndarray:
    flange = ur5_flange_pose(joints_rad)
    tcp = np.eye(4)
    tcp[:3, :3] = rotvec_to_matrix(tcp_pose[3:6])
    tcp[:3, 3] = tcp_pose[:3]
    return (flange @ tcp)[:3, 3]


# --------------------------------------------------------------------------- #
# Joint limits
# --------------------------------------------------------------------------- #
def load_task_limits_deg(path: Path, task: str) -> tuple[np.ndarray, np.ndarray]:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    tasks = data.get("tasks", data)
    if task not in tasks:
        raise ConversionError(f"Task {task!r} not in {path}; available: {sorted(tasks)}")
    profile = tasks[task]
    unit = str(profile.get("unit", profile.get("units", "degrees"))).lower()

    def values(section):
        raw = profile[section]
        vals = [raw[j] for j in UR5_JOINT_NAMES] if isinstance(raw, dict) else list(raw)
        arr = np.asarray(vals, dtype=float)
        return arr if unit.startswith("deg") else np.rad2deg(arr)

    return values("lower"), values("upper")


def align_to_window(lo: float, hi: float, ref_lo: float, ref_hi: float) -> tuple[float, float]:
    """Shift [lo, hi] by whole turns so its centre is nearest the reference window."""
    centre, ref_centre = 0.5 * (lo + hi), 0.5 * (ref_lo + ref_hi)
    turns = round((ref_centre - centre) / 360.0)
    return lo + 360.0 * turns, hi + 360.0 * turns


def build_joint_limits(
    env_min_deg, env_max_deg, base_lower, base_upper, home_deg=None, wrist_mode="base"
):
    """Return (lower, upper, notes). Never wider than the base task profile,
    except to keep the saved joint home reachable (reported in notes)."""
    lower, upper, notes = base_lower.copy(), base_upper.copy(), []
    for i, name in enumerate(UR5_JOINT_NAMES):
        if wrist_mode == "base" and i in WRIST_JOINTS:
            continue
        lo, hi = align_to_window(env_min_deg[i], env_max_deg[i], base_lower[i], base_upper[i])
        new_lo, new_hi = max(lo, base_lower[i]), min(hi, base_upper[i])
        if new_lo >= new_hi:
            raise ConversionError(
                f"{name}: calibrated envelope [{lo:.1f}, {hi:.1f}] deg does not overlap the base "
                f"profile [{base_lower[i]:.1f}, {base_upper[i]:.1f}] deg. Was the calibration run "
                "on this robot with the same joint configuration (elbow up/down, wrist turns)?"
            )
        lower[i], upper[i] = new_lo, new_hi

    if home_deg is not None:
        for i, name in enumerate(UR5_JOINT_NAMES):
            q = home_deg[i]
            if not lower[i] <= q <= upper[i]:
                if not base_lower[i] <= q <= base_upper[i]:
                    raise ConversionError(
                        f"{name}: saved joint home {q:.2f} deg is outside the base profile itself."
                    )
                old = (lower[i], upper[i])
                lower[i] = max(base_lower[i], min(lower[i], q - HOME_MARGIN_DEG))
                upper[i] = min(base_upper[i], max(upper[i], q + HOME_MARGIN_DEG))
                notes.append(
                    f"{name}: widened [{old[0]:.1f}, {old[1]:.1f}] -> [{lower[i]:.1f}, {upper[i]:.1f}] "
                    f"deg to include the saved joint home ({q:.1f} deg)."
                )
    return lower, upper, notes


# --------------------------------------------------------------------------- #
# Conversion
# --------------------------------------------------------------------------- #
def convert(calib: dict, base_config: dict, base_lower, base_upper, *, task_name: str,
            limits_path: Path, wrist_mode: str, boundary_margin: float):
    ws = calib["workspace"]
    cmin, cmax = np.asarray(ws["min"], float), np.asarray(ws["max"], float)
    if cmin.shape != (3,) or cmax.shape != (3,) or not np.all(cmin < cmax):
        raise ConversionError(f"Bad workspace box: min={cmin.tolist()} max={cmax.tolist()}")
    if np.any(2 * boundary_margin >= cmax - cmin):
        raise ConversionError("boundary margin must be smaller than half of each box span.")

    robot = base_config.get("robot", {})
    home_deg = robot.get("joint_home_degrees")
    home_deg = None if home_deg is None else np.asarray(home_deg, float)

    warnings: list[str] = []
    joints = calib.get("joints") or {}
    if joints.get("envelope_min_rad") and joints.get("envelope_max_rad"):
        lower, upper, notes = build_joint_limits(
            np.rad2deg(joints["envelope_min_rad"]), np.rad2deg(joints["envelope_max_rad"]),
            base_lower, base_upper, home_deg, wrist_mode,
        )
        warnings += notes
    else:
        lower, upper = base_lower.copy(), base_upper.copy()
        warnings.append("calibration.json has no joint envelope; joint limits copied from the base profile.")

    tcp_pose = np.asarray(calib["tcp"]["ur_tcp_pose"], float)
    if home_deg is not None:
        home_xyz = ur5_tcp_xyz(np.deg2rad(home_deg), tcp_pose)
        outside = (home_xyz < cmin) | (home_xyz > cmax)
        if outside.any():
            axes = ", ".join("xyz"[i] for i in np.flatnonzero(outside))
            warnings.append(
                f"saved joint home puts the TCP at ~{np.round(home_xyz, 3).tolist()} m (nominal UR5 FK), "
                f"outside the calibrated box on {axes}. Startup/Square homing will be rejected near the "
                "boundary; re-teach joint_home_degrees inside the box."
            )

    limits_doc = {
        "tasks": {
            task_name: {
                "description": (
                    f"From sac_calibration {calib.get('meta', {}).get('timestamp', '?')} "
                    f"(wrist limits: {wrist_mode})."
                ),
                "unit": "degrees",
                "lower": {n: round(float(v), 3) for n, v in zip(UR5_JOINT_NAMES, lower, strict=True)},
                "upper": {n: round(float(v), 3) for n, v in zip(UR5_JOINT_NAMES, upper, strict=True)},
            }
        }
    }

    config = copy.deepcopy(base_config)
    r = config.setdefault("robot", {})
    r["cartesian_min"] = [round(float(v), 4) for v in cmin]
    r["cartesian_max"] = [round(float(v), 4) for v in cmax]
    r["cartesian_boundary_margin"] = boundary_margin
    r["cartesian_workspace_limits_enabled"] = True
    r["cartesian_z_limits_enabled"] = True
    r["joint_limits_yaml"] = str(limits_path)
    r["joint_limits_task"] = task_name
    return limits_doc, config, warnings, tcp_pose


def header(calib_path: Path, calib: dict, tcp_pose) -> str:
    tcp = ", ".join(f"{v:.4f}" for v in tcp_pose)
    return (
        f"# Generated by sac_calibration/tools/sac_to_lerobot.py from {calib_path}\n"
        f"# Calibration time: {calib.get('meta', {}).get('timestamp', '?')}\n"
        f"# Bounds are for TCP [{tcp}] (m, rotvec). The pendant's active TCP must match.\n"
        "# Regenerate rather than hand-editing.\n"
    )


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("calibration", type=Path, help="calibration.json from calibrate_workspace")
    p.add_argument("--out-dir", type=Path, default=Path("lerobot_config"),
                   help="where to write the two YAML files (default ./lerobot_config)")
    p.add_argument("--base-config", type=Path, default=DEFAULT_BASE_CONFIG)
    p.add_argument("--base-limits", type=Path, default=DEFAULT_BASE_LIMITS)
    p.add_argument("--base-task", default=None,
                   help="task profile to intersect with (default: the base config's joint_limits_task)")
    p.add_argument("--task-name", default="sac_calibrated")
    p.add_argument("--wrist-limits", choices=("base", "calibrated"), default="base",
                   help="'base' keeps the base profile's wrist limits so PS4 camera wrist control "
                        "still works; 'calibrated' clamps wrists to the recorded envelope too")
    p.add_argument("--boundary-margin", type=float, default=0.0,
                   help="extra inset in metres (the calibration already applied its own margins)")
    p.add_argument("--allow-sim", action="store_true", help="accept a --sim calibration")
    args = p.parse_args(argv)

    try:
        calib = json.loads(args.calibration.read_text(encoding="utf-8"))
        if calib.get("meta", {}).get("robot_ip") == "sim" and not args.allow_sim:
            raise ConversionError("this calibration came from --sim; pass --allow-sim to convert it anyway.")
        base_config = yaml.safe_load(args.base_config.read_text(encoding="utf-8")) or {}
        base_task = args.base_task or base_config.get("robot", {}).get("joint_limits_task")
        if not base_task:
            raise ConversionError("no --base-task given and the base config has no joint_limits_task.")
        base_lower, base_upper = load_task_limits_deg(args.base_limits, base_task)

        out_dir = args.out_dir.expanduser().resolve()
        limits_path = out_dir / f"joint_limits_{args.task_name}.yaml"
        config_path = out_dir / "ur5_ps4_calibrated.yaml"
        limits_doc, config, warnings, tcp_pose = convert(
            calib, base_config, base_lower, base_upper, task_name=args.task_name,
            limits_path=limits_path, wrist_mode=args.wrist_limits, boundary_margin=args.boundary_margin,
        )
    except (ConversionError, KeyError, OSError, json.JSONDecodeError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1

    out_dir.mkdir(parents=True, exist_ok=True)
    head = header(args.calibration.resolve(), calib, tcp_pose)
    limits_path.write_text(head + yaml.safe_dump(limits_doc, sort_keys=False), encoding="utf-8")
    config_path.write_text(
        head + f"# Base config: {args.base_config.resolve()}\n" + yaml.safe_dump(config, sort_keys=False),
        encoding="utf-8",
    )

    r = config["robot"]
    task = limits_doc["tasks"][args.task_name]
    print(f"Wrote {limits_path}\nWrote {config_path}\n")
    print(f"Cartesian box (m): min {r['cartesian_min']}  max {r['cartesian_max']}  (XYZ limits ON)")
    print(f"Joint limits '{args.task_name}' (deg, wrists from {args.wrist_limits}):")
    for n in UR5_JOINT_NAMES:
        print(f"  {n:20s} [{task['lower'][n]:8.2f}, {task['upper'][n]:8.2f}]")
    print(f"\nSet the pendant's active TCP to {[round(float(v), 4) + 0.0 for v in tcp_pose]} before teleop.")
    for w in warnings:
        print(f"WARNING: {w}")
    print(f"\nRun:  cd {LEROBOT_REPO} && ./teleop_ps4.sh --config_path={config_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
