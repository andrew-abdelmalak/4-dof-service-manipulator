#!/usr/bin/env python3
"""Render README trajectory validation charts (light and dark SVG) from committed CSV data.

Reads the committed hardware/Arduino joint-angle CSVs (cross-checked against
site/assets/trajectory.js), runs forward kinematics from
simulation/ros/src/my_robot_gazebo/scripts/forward_kinematics.py, asserts all
published trajectory waypoints before writing any output, and saves deterministic
light and dark SVGs under docs/figures/.
"""

from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPTS_DIR = REPO_ROOT / "simulation" / "ros" / "src" / "my_robot_gazebo" / "scripts"
TRAJ_DIR = REPO_ROOT / "hardware" / "arduino" / "trajectories"
SITE_TRAJ_JS = REPO_ROOT / "site" / "assets" / "trajectory.js"
FIGURES_DIR = REPO_ROOT / "docs" / "figures"

if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

import forward_kinematics as fk  # noqa: E402

THEMES = {
    "light": {
        "bg": "#ffffff",
        "fg": "#1f2328",
        "muted": "#57606a",
        "grid": "#d0d7de",
        "a": "#0969da",
        "b": "#cf222e",
        "c": "#1a7f37",
    },
    "dark": {
        "bg": "#0d1117",
        "fg": "#e6edf3",
        "muted": "#8b949e",
        "grid": "#30363d",
        "a": "#58a6ff",
        "b": "#ff7b72",
        "c": "#3fb950",
    },
}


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


def load_site_trajectories() -> list[np.ndarray]:
    """Parse window.TRAJ from site/assets/trajectory.js to verify site parity."""
    text = SITE_TRAJ_JS.read_text(encoding="utf-8")
    marker = "window.TRAJ="
    idx = text.find(marker)
    if idx < 0:
        raise ValueError(f"Could not locate {marker!r} in {SITE_TRAJ_JS}")
    payload = text[idx + len(marker) :].strip().rstrip(";")
    phases = json.loads(payload)
    return [np.asarray(phase, dtype=float) for phase in phases]


def fk_path(q_deg: np.ndarray) -> np.ndarray:
    """Map joint angles in degrees to Cartesian end-effector coordinates (m)."""
    q_rad = np.radians(q_deg)
    return np.asarray([fk.forward_kinematics_func(*q) for q in q_rad], dtype=float)


def load_and_verify() -> tuple[np.ndarray, np.ndarray]:
    """Load CSV trajectories, verify site parity and published coordinates, return (circle, square)."""
    q_square = load_joint_csv(TRAJ_DIR / "trajectory_data_combined_1_square1.csv")
    q_circle = load_joint_csv(TRAJ_DIR / "trajectory_data_combined_5_circle.csv")

    site_phases = load_site_trajectories()
    assert len(site_phases) == 5, f"Expected 5 site phases, got {len(site_phases)}"
    assert np.max(np.abs(q_square - site_phases[0])) <= 0.01, "Square CSV differs from site data"
    assert np.max(np.abs(q_circle - site_phases[4])) <= 0.01, "Circle CSV differs from site data"

    pts_circle = fk_path(q_circle)
    pts_square = fk_path(q_square)

    # Assert published circular trajectory geometry: center (0.15, 0.00), radius 0.03 m, z = 0.15 m.
    assert pts_circle.shape == (101, 3), f"Expected 101 circle points, got {pts_circle.shape}"
    radii = np.hypot(pts_circle[:, 0] - 0.15, pts_circle[:, 1] - 0.0)
    assert np.max(np.abs(radii - 0.03)) < 1.5e-4, (
        f"Circle radius mismatch: {radii.min()}..{radii.max()}"
    )
    assert np.max(np.abs(pts_circle[:, 2] - 0.15)) < 1.5e-4, "Circle z height mismatch"

    quarter_expected = {
        0: (0.18, 0.00),
        25: (0.15, 0.03),
        50: (0.12, 0.00),
        75: (0.15, -0.03),
        100: (0.18, 0.00),
    }
    for idx, (ex, ey) in quarter_expected.items():
        err = float(np.hypot(pts_circle[idx, 0] - ex, pts_circle[idx, 1] - ey))
        assert err < 2.0e-4, f"Circle waypoint {idx} error {err:.6f} m exceeds 2e-4 m"

    # Assert published square trajectory geometry: x = 0.15 m, corners (0.10, 0.15) -> (0.10, 0.20)
    # -> (0.00, 0.20) -> (0.00, 0.15).
    assert pts_square.shape == (103, 3), f"Expected 103 square points, got {pts_square.shape}"
    assert np.max(np.abs(pts_square[:, 0] - 0.15)) < 1.5e-4, "Square x plane mismatch"
    corner_expected = {
        0: (0.10, 0.15),
        30: (0.10, 0.20),
        61: (0.00, 0.20),
        92: (0.00, 0.15),
        102: (0.00, 0.15),
    }
    for idx, (ey, ez) in corner_expected.items():
        err = float(np.hypot(pts_square[idx, 1] - ey, pts_square[idx, 2] - ez))
        assert err < 2.0e-4, f"Square corner {idx} error {err:.6f} m exceeds 2e-4 m"

    return pts_circle, pts_square


def render_charts(pts_circle: np.ndarray, pts_square: np.ndarray) -> list[Path]:
    """Render deterministic light and dark README SVG charts."""
    written: list[Path] = []
    plt.rcParams["svg.hashsalt"] = "4-dof-service-manipulator"
    plt.rcParams["mathtext.fontset"] = "dejavusans"

    for name, t in THEMES.items():
        plt.rcParams.update(
            {
                "font.family": "DejaVu Sans",
                "font.size": 9,
                "text.color": t["fg"],
                "axes.labelcolor": t["fg"],
                "xtick.color": t["fg"],
                "ytick.color": t["fg"],
                "axes.edgecolor": t["grid"],
            }
        )

        fig, (ax_c, ax_s) = plt.subplots(
            1, 2, figsize=(8.8, 4.15), facecolor=t["bg"], constrained_layout=True
        )

        # Panel 1: Circular trajectory (X-Y plane)
        ax_c.set_facecolor(t["bg"])
        ax_c.plot(
            pts_circle[:, 0],
            pts_circle[:, 1],
            color=t["c"],
            lw=2.0,
            label="Trajectory path",
            zorder=3,
        )
        ax_c.scatter(
            [0.15],
            [0.00],
            marker="x",
            s=42,
            linewidths=1.6,
            color=t["fg"],
            label="Center (0.15, 0.00)",
            zorder=4,
        )
        ax_c.scatter(
            [pts_circle[0, 0]],
            [pts_circle[0, 1]],
            s=36,
            color=t["b"],
            label="Start / End (t = 0, 10 s)",
            zorder=5,
        )

        ax_c.annotate(
            "t = 0 s / 10 s",
            xy=(pts_circle[0, 0], pts_circle[0, 1]),
            xytext=(-7, 0),
            textcoords="offset points",
            ha="right",
            va="center",
            fontsize=8,
            color=t["fg"],
        )
        ax_c.annotate(
            "t = 2.5 s",
            xy=(pts_circle[25, 0], pts_circle[25, 1]),
            xytext=(0, 5),
            textcoords="offset points",
            ha="center",
            va="bottom",
            fontsize=8,
            color=t["fg"],
        )
        ax_c.annotate(
            "t = 5.0 s",
            xy=(pts_circle[50, 0], pts_circle[50, 1]),
            xytext=(7, 0),
            textcoords="offset points",
            ha="left",
            va="center",
            fontsize=8,
            color=t["fg"],
        )
        ax_c.annotate(
            "t = 7.5 s",
            xy=(pts_circle[75, 0], pts_circle[75, 1]),
            xytext=(0, -6),
            textcoords="offset points",
            ha="center",
            va="top",
            fontsize=8,
            color=t["fg"],
        )

        ax_c.set_aspect("equal", adjustable="box")
        ax_c.set_xlim(0.111, 0.189)
        ax_c.set_ylim(-0.040, 0.056)
        ax_c.set_xticks([0.12, 0.13, 0.14, 0.15, 0.16, 0.17, 0.18])
        ax_c.set_yticks([-0.03, -0.02, -0.01, 0.00, 0.01, 0.02, 0.03])
        ax_c.grid(True, color=t["grid"], lw=0.6, linestyle="--", alpha=0.8)
        ax_c.set_xlabel("X position (m)")
        ax_c.set_ylabel("Y position (m)")
        ax_c.set_title("Circular trajectory (X-Y plane, z = 0.15 m)", loc="left", fontsize=9.5)
        ax_c.legend(
            loc="upper center",
            ncol=2,
            columnspacing=0.9,
            handletextpad=0.5,
            frameon=True,
            facecolor=t["bg"],
            edgecolor=t["grid"],
            framealpha=0.94,
            fontsize=7.3,
        )

        # Panel 2: Square trajectory (Y-Z plane)
        ax_s.set_facecolor(t["bg"])
        ax_s.plot(
            pts_square[:, 1],
            pts_square[:, 2],
            color=t["a"],
            lw=2.0,
            label="End-effector path",
            zorder=3,
        )
        corners = [
            (pts_square[0, 1], pts_square[0, 2], "Start\n(0.10, 0.15)", (-4, -10), "right", "top"),
            (
                pts_square[30, 1],
                pts_square[30, 2],
                "Corner 1\n(0.10, 0.20)",
                (-4, 7),
                "right",
                "bottom",
            ),
            (
                pts_square[61, 1],
                pts_square[61, 2],
                "Corner 2\n(0.00, 0.20)",
                (4, 7),
                "left",
                "bottom",
            ),
            (pts_square[92, 1], pts_square[92, 2], "End\n(0.00, 0.15)", (4, -10), "left", "top"),
        ]
        ax_s.scatter(
            [c[0] for c in corners],
            [c[1] for c in corners],
            s=36,
            color=t["b"],
            label="Waypoints",
            zorder=5,
        )
        for cy, cz, label, offset, ha, va in corners:
            ax_s.annotate(
                label,
                xy=(cy, cz),
                xytext=offset,
                textcoords="offset points",
                ha=ha,
                va=va,
                fontsize=8,
                color=t["fg"],
            )

        ax_s.set_xlim(-0.012, 0.112)
        ax_s.set_ylim(0.128, 0.222)
        ax_s.set_xticks([0.00, 0.02, 0.04, 0.06, 0.08, 0.10])
        ax_s.set_yticks([0.14, 0.16, 0.18, 0.20, 0.22])
        ax_s.grid(True, color=t["grid"], lw=0.6, linestyle="--", alpha=0.8)
        ax_s.set_xlabel("Y position (m)")
        ax_s.set_ylabel("Z position (m)")
        ax_s.set_title("Square trajectory (Y-Z plane, x = 0.15 m)", loc="left", fontsize=9.5)
        ax_s.legend(
            loc="lower center",
            frameon=True,
            facecolor=t["bg"],
            edgecolor=t["grid"],
            framealpha=0.92,
            fontsize=7.5,
        )

        out_path = FIGURES_DIR / f"trajectory_validation-{name}.svg"
        fig.savefig(out_path, facecolor=t["bg"], metadata={"Date": None})
        plt.close(fig)
        written.append(out_path)

    return written


def main() -> int:
    pts_circle, pts_square = load_and_verify()
    written = render_charts(pts_circle, pts_square)
    for path in written:
        print(f"Wrote {path.relative_to(REPO_ROOT)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
