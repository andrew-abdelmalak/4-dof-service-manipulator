#!/usr/bin/env python3
"""Export Cartesian trajectory CSVs for paper pgfplots figures from committed joint CSVs."""

from __future__ import annotations

import csv
import sys
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "simulation" / "ros" / "src" / "my_robot_gazebo" / "scripts"
TRAJ_DIR = REPO_ROOT / "hardware" / "arduino" / "trajectories"
OUT_DIR = REPO_ROOT / "docs" / "data"

if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import forward_kinematics as fk  # noqa: E402


def load_joint_csv(path: Path) -> np.ndarray:
    """Load 4-DOF joint angles in degrees from a trajectory CSV."""
    rows: list[list[float]] = []
    with path.open(newline="", encoding="utf-8") as handle:
        for row_num, row in enumerate(csv.reader(handle), start=1):
            if not row or len(row) < 4:
                continue
            try:
                rows.append([float(x) for x in row[:4]])
            except ValueError:
                if row_num == 1:
                    continue
                raise
    return np.asarray(rows, dtype=float)


def fk_path(q_deg: np.ndarray) -> np.ndarray:
    """Map joint angles in degrees to Cartesian end-effector coordinates (m)."""
    q_rad = np.radians(q_deg)
    return np.asarray([fk.forward_kinematics_func(*q) for q in q_rad], dtype=float)


def main() -> int:
    q_circle = load_joint_csv(TRAJ_DIR / "trajectory_data_combined_5_circle.csv")
    q_square = load_joint_csv(TRAJ_DIR / "trajectory_data_combined_1_square1.csv")

    pts_circle = fk_path(q_circle)
    pts_square = fk_path(q_square)

    # Assert published circular trajectory geometry before writing CSVs.
    assert pts_circle.shape == (101, 3), f"Expected 101 circle points, got {pts_circle.shape}"
    radii = np.hypot(pts_circle[:, 0] - 0.15, pts_circle[:, 1] - 0.0)
    assert np.max(np.abs(radii - 0.03)) < 1.5e-4, "Circle radius mismatch"
    assert np.max(np.abs(pts_circle[:, 2] - 0.15)) < 1.5e-4, "Circle z height mismatch"

    # Assert published square trajectory geometry before writing CSVs.
    assert pts_square.shape == (103, 3), f"Expected 103 square points, got {pts_square.shape}"
    assert np.max(np.abs(pts_square[:, 0] - 0.15)) < 1.5e-4, "Square x plane mismatch"
    for idx, (ey, ez) in {
        0: (0.10, 0.15),
        30: (0.10, 0.20),
        61: (0.00, 0.20),
        92: (0.00, 0.15),
        102: (0.00, 0.15),
    }.items():
        err = float(np.hypot(pts_square[idx, 1] - ey, pts_square[idx, 2] - ez))
        assert err < 2.0e-4, f"Square corner {idx} error {err:.6f} m"

    OUT_DIR.mkdir(parents=True, exist_ok=True)

    circle_csv = OUT_DIR / "trajectory_circle_xy.csv"
    with circle_csv.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["t", "x", "y", "z"])
        for i, (x, y, z) in enumerate(pts_circle):
            writer.writerow([f"{i * 0.1:.1f}", f"{x:.6f}", f"{y:.6f}", f"{z:.6f}"])

    square_csv = OUT_DIR / "trajectory_square_yz.csv"
    with square_csv.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle, lineterminator="\n")
        writer.writerow(["step", "x", "y", "z"])
        for i, (x, y, z) in enumerate(pts_square):
            writer.writerow([str(i), f"{x:.6f}", f"{y:.6f}", f"{z:.6f}"])

    print(f"Wrote {circle_csv.relative_to(REPO_ROOT)} ({len(pts_circle)} rows)")
    print(f"Wrote {square_csv.relative_to(REPO_ROOT)} ({len(pts_square)} rows)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
