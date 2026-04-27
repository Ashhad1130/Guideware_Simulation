"""Matplotlib-based visualization for simulation and dataset records."""

from __future__ import annotations

from typing import Optional

import numpy as np

try:
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401 (needed for 3D projection)
except Exception:  # pragma: no cover
    plt = None


def _require_matplotlib():
    if plt is None:
        raise RuntimeError("matplotlib is not installed; pip install matplotlib")


def plot_vessel(ax, vessel, color="C0", alpha=0.35):
    pts = vessel.points
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], color=color, lw=1.5, label="centerline")
    # Draw tube as a coarse wireframe (rings at each centerline point).
    for i in range(len(pts)):
        center = pts[i]
        r = float(vessel.radii[i])
        if i < len(pts) - 1:
            tangent = pts[i + 1] - pts[i]
        else:
            tangent = pts[i] - pts[i - 1]
        tangent = tangent / max(np.linalg.norm(tangent), 1e-9)
        # Build two perpendicular vectors to the tangent.
        up = np.array([0.0, 1.0, 0.0]) if abs(tangent[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
        n1 = np.cross(tangent, up); n1 /= max(np.linalg.norm(n1), 1e-9)
        n2 = np.cross(tangent, n1)
        theta = np.linspace(0, 2 * np.pi, 24)
        ring = center[None, :] + r * (np.cos(theta)[:, None] * n1 + np.sin(theta)[:, None] * n2)
        ax.plot(ring[:, 0], ring[:, 1], ring[:, 2], color=color, lw=0.4, alpha=alpha)


def plot_guidewire(ax, positions: np.ndarray, color="C3"):
    ax.plot(positions[:, 0], positions[:, 1], positions[:, 2], color=color, lw=2.0, label="guidewire")
    ax.scatter(positions[:, 0], positions[:, 1], positions[:, 2], color=color, s=20)


def plot_scene(vessel, positions: np.ndarray, title: str = "", save: Optional[str] = None, show: bool = True):
    _require_matplotlib()
    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection="3d")
    if vessel is not None:
        plot_vessel(ax, vessel)
    plot_guidewire(ax, positions)
    if title:
        ax.set_title(title)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    ax.legend(loc="upper right")
    _equal_aspect(ax, np.vstack([vessel.points if vessel is not None else positions, positions]))
    if save:
        fig.savefig(save, dpi=120, bbox_inches="tight")
    if show:
        plt.show()
    else:
        plt.close(fig)


def _equal_aspect(ax, pts: np.ndarray) -> None:
    mins = pts.min(axis=0)
    maxs = pts.max(axis=0)
    span = (maxs - mins).max()
    mids = 0.5 * (mins + maxs)
    ax.set_xlim(mids[0] - span / 2, mids[0] + span / 2)
    ax.set_ylim(mids[1] - span / 2, mids[1] + span / 2)
    ax.set_zlim(mids[2] - span / 2, mids[2] + span / 2)


def animate_rollout(vessel, positions_frames, save_path: Optional[str] = None, interval_ms: int = 50):
    """Simple 3D animation of a rollout. `positions_frames` is a list of (N,3) arrays."""
    _require_matplotlib()
    from matplotlib.animation import FuncAnimation

    fig = plt.figure(figsize=(8, 6))
    ax = fig.add_subplot(111, projection="3d")
    if vessel is not None:
        plot_vessel(ax, vessel)
    positions0 = positions_frames[0]
    line, = ax.plot(positions0[:, 0], positions0[:, 1], positions0[:, 2], "C3-o", lw=2, markersize=4)
    ax.set_xlabel("x"); ax.set_ylabel("y"); ax.set_zlabel("z")
    all_pts = np.vstack([vessel.points if vessel is not None else positions0] + list(positions_frames))
    _equal_aspect(ax, all_pts)

    def update(idx):
        p = positions_frames[idx]
        line.set_data(p[:, 0], p[:, 1])
        line.set_3d_properties(p[:, 2])
        ax.set_title(f"frame {idx}/{len(positions_frames)-1}")
        return (line,)

    anim = FuncAnimation(fig, update, frames=len(positions_frames), interval=interval_ms, blit=False)
    if save_path:
        anim.save(save_path, writer="pillow", fps=max(1, int(1000 / interval_ms)))
    plt.show()
