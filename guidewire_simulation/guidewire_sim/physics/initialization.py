"""Initialize a fresh GuidewireState from a straight rod of particles."""

from __future__ import annotations

import numpy as np

from ..guidewire import GuidewireState
from ..math_utils import discrete_darboux_vector, quat_identity


def initialize_state(
    sphere_positions: np.ndarray,
    material_density: float,
    material_radius: float,
    rod_element_length: float,
) -> GuidewireState:
    sphere_positions = np.asarray(sphere_positions, dtype=np.float64)
    n = sphere_positions.shape[0]
    assert n >= 2, "need at least two spheres"
    m = n - 1

    cylinder_positions = 0.5 * (sphere_positions[:-1] + sphere_positions[1:])
    cylinder_orientations = np.tile(quat_identity(), (m, 1))
    cylinder_orientation_predictions = cylinder_orientations.copy()

    rest_darboux = np.zeros((m - 1, 3), dtype=np.float64)
    for i in range(m - 1):
        rest_darboux[i] = discrete_darboux_vector(
            cylinder_orientations[i], cylinder_orientations[i + 1], rod_element_length
        )

    # Inertia tensor (CoRdE paper, circular cross-section).
    r2 = material_radius * material_radius
    it = np.zeros((3, 3), dtype=np.float64)
    it[0, 0] = it[1, 1] = material_density * np.pi * r2 / 4.0
    it[2, 2] = material_density * np.pi * r2 / 2.0
    inv_it = np.zeros_like(it)
    inv_it[0, 0] = 1.0 / it[0, 0]
    inv_it[1, 1] = 1.0 / it[1, 1]
    inv_it[2, 2] = 1.0 / it[2, 2]

    # Directors initialized to world-space basis for every cylinder.
    directors = np.zeros((3, m, 3), dtype=np.float64)
    directors[0, :] = [1.0, 0.0, 0.0]
    directors[1, :] = [0.0, 1.0, 0.0]
    directors[2, :] = [0.0, 0.0, 1.0]

    return GuidewireState(
        sphere_positions=sphere_positions.copy(),
        sphere_velocities=np.zeros((n, 3), dtype=np.float64),
        sphere_inverse_masses=np.ones(n, dtype=np.float64),
        sphere_external_forces=np.zeros((n, 3), dtype=np.float64),
        sphere_position_predictions=sphere_positions.copy(),
        cylinder_positions=cylinder_positions,
        cylinder_orientations=cylinder_orientations,
        cylinder_orientation_predictions=cylinder_orientation_predictions,
        cylinder_angular_velocities=np.zeros((m, 3), dtype=np.float64),
        cylinder_scalar_weights=np.ones(m, dtype=np.float64),
        cylinder_external_torques=np.zeros((m, 3), dtype=np.float64),
        discrete_rest_darboux_vectors=rest_darboux,
        inertia_tensor=it,
        inverse_inertia_tensor=inv_it,
        directors=directors,
        last_displacement_vectors=np.zeros((n, 3), dtype=np.float64),
    )


def build_straight_rod(num_spheres: int, rod_length: float, origin=(0.0, 0.0, 0.0), axis=(0.0, 0.0, 1.0)) -> np.ndarray:
    origin = np.asarray(origin, dtype=np.float64)
    axis = np.asarray(axis, dtype=np.float64)
    axis = axis / np.linalg.norm(axis)
    return origin + np.arange(num_spheres)[:, None] * rod_length * axis[None, :]
