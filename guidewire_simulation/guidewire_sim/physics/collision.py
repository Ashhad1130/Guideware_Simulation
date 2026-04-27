"""Centerline-based collision solver.

For each sphere, project to the closest point on the vessel polyline, measure
radial penetration, and push the sphere back toward the centerline.
"""

from __future__ import annotations

import numpy as np

from ..guidewire import GuidewireState
from ..vessel import VesselCenterline


def solve_collision_constraints(
    state: GuidewireState,
    vessel: VesselCenterline,
    sphere_radius: float,
    collision_margin: float,
    collision_stiffness: float,
    solver_step: int,
    total_solver_steps: int,
) -> None:
    """One iteration of collision constraint solving.

    `state.last_displacement_vectors` is populated with the full corrective
    vector on the first solver step so it can be used as an ML target.
    """
    positions = state.sphere_position_predictions
    n = state.num_spheres

    if state.last_displacement_vectors is None or state.last_displacement_vectors.shape[0] != n:
        state.last_displacement_vectors = np.zeros((n, 3), dtype=np.float64)

    for i in range(n):
        closest, normal, radius_at_point, found = vessel.find_closest(positions[i])
        if not found:
            state.last_displacement_vectors[i] = 0.0
            continue

        radial_dist = float(np.linalg.norm(positions[i] - closest))
        allowed = max(0.0, radius_at_point - sphere_radius - collision_margin)
        penetration = radial_dist - allowed

        if penetration > 0.0 and np.dot(normal, normal) > 1e-10:
            correction = -penetration * normal
            state.last_displacement_vectors[i] = correction
            positions[i] += collision_stiffness * correction
            if solver_step == total_solver_steps - 1:
                positions[i] += (1.0 - collision_stiffness) * 0.1 * correction
        else:
            state.last_displacement_vectors[i] = 0.0
