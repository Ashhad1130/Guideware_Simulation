"""Vessel representation and random vessel generator.

A vessel is a polyline centerline with a per-point inner radius.
Collision queries project a point to the nearest polyline segment and compare
radial distance to the interpolated radius.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass
class VesselCenterline:
    points: np.ndarray        # (N, 3) centerline points
    radii: np.ndarray         # (N,) inner radius at each point
    default_radius: float = 10.0

    def __post_init__(self):
        self.points = np.asarray(self.points, dtype=np.float64)
        self.radii = np.asarray(self.radii, dtype=np.float64)
        assert self.points.ndim == 2 and self.points.shape[1] == 3, "points must be (N,3)"
        assert self.radii.shape[0] == self.points.shape[0], "radii must match points count"

    def find_closest(self, p: np.ndarray):
        """Returns (closest_point, radial_normal, radius_at_point, found).

        The radial normal points outward from the centerline toward p.
        """
        if self.points.shape[0] < 2:
            return None, None, self.default_radius, False

        a = self.points[:-1]            # (M,3)
        b = self.points[1:]             # (M,3)
        ab = b - a                      # (M,3)
        ab_len_sq = np.maximum(np.sum(ab * ab, axis=1), 1e-12)

        ap = p - a                      # (M,3)
        t = np.sum(ap * ab, axis=1) / ab_len_sq
        t = np.clip(t, 0.0, 1.0)
        s = a + t[:, None] * ab         # (M,3) closest point per segment
        diff = p - s
        d2 = np.sum(diff * diff, axis=1)

        best = int(np.argmin(d2))
        closest = s[best]
        delta = p - closest

        if np.dot(delta, delta) < 1e-12:
            # Pick any normal perpendicular to segment direction.
            dir_seg = ab[best] / np.sqrt(ab_len_sq[best])
            up = np.array([0.0, 1.0, 0.0]) if abs(dir_seg[1]) < 0.9 else np.array([1.0, 0.0, 0.0])
            normal = np.cross(dir_seg, up)
            normal = normal / max(np.linalg.norm(normal), 1e-12)
        else:
            normal = delta / np.linalg.norm(delta)

        r0 = self.radii[best]
        r1 = self.radii[best + 1]
        radius = float(r0 + t[best] * (r1 - r0))
        return closest, normal, radius, True

    def tangent_at_start(self) -> np.ndarray:
        """Unit tangent vector at the vessel's first point (used to seed the guidewire)."""
        if self.points.shape[0] < 2:
            return np.array([0.0, 0.0, 1.0])
        t = self.points[1] - self.points[0]
        n = np.linalg.norm(t)
        return t / n if n > 1e-12 else np.array([0.0, 0.0, 1.0])


def generate_random_vessel(
    num_control_points: int = 12,
    segment_length: float = 30.0,
    min_radius: float = 8.0,
    max_radius: float = 15.0,
    curvature_scale: float = 0.3,
    rng: Optional[np.random.Generator] = None,
) -> VesselCenterline:
    """Generate a random vessel centerline via a smoothed random walk.

    The walk biases forward along +z but adds correlated random directional noise
    so consecutive segments don't fold back on themselves. Radii are sampled
    smoothly between min_radius and max_radius.
    """
    if rng is None:
        rng = np.random.default_rng()

    points = np.zeros((num_control_points, 3), dtype=np.float64)
    heading = np.array([0.0, 0.0, 1.0])

    for i in range(1, num_control_points):
        noise = rng.standard_normal(3) * curvature_scale
        heading = heading + noise
        heading = heading / np.linalg.norm(heading)
        # Keep a forward bias so the vessel doesn't loop.
        if heading[2] < 0.2:
            heading[2] = 0.2
            heading = heading / np.linalg.norm(heading)
        points[i] = points[i - 1] + heading * segment_length

    # Smooth per-point radii via a correlated random walk in [min_radius, max_radius].
    radii = np.empty(num_control_points, dtype=np.float64)
    r = rng.uniform(min_radius, max_radius)
    for i in range(num_control_points):
        r = r + rng.standard_normal() * 0.5
        r = float(np.clip(r, min_radius, max_radius))
        radii[i] = r

    return VesselCenterline(points=points, radii=radii, default_radius=float(max_radius))
