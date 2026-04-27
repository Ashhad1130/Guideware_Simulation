"""Update step: commit predictions to the actual state and recompute directors."""

from __future__ import annotations

import numpy as np

from ..guidewire import GuidewireState
from ..math_utils import (
    WORLD_BASIS,
    imaginary_part,
    quat_conjugate,
    quat_mul,
)


def update_state(state: GuidewireState, dt: float, velocity_damping: float) -> None:
    """Commit predictions into state, derive velocities and angular velocities."""
    # Sphere velocities from position delta.
    state.sphere_velocities = (
        (state.sphere_position_predictions - state.sphere_positions) / dt
    ) * velocity_damping

    state.sphere_positions = state.sphere_position_predictions.copy()

    # Angular velocities from quaternion delta: ω = imag( 2/dt * conj(q) * q_pred ).
    factor = 2.0 / dt
    new_angvel = np.empty_like(state.cylinder_angular_velocities)
    for i in range(state.num_cylinders):
        qu = quat_mul(quat_conjugate(state.cylinder_orientations[i]), state.cylinder_orientation_predictions[i])
        new_angvel[i] = factor * imaginary_part(qu)
    state.cylinder_angular_velocities = new_angvel

    state.cylinder_orientations = state.cylinder_orientation_predictions.copy()

    # Refresh directors: d_i = q * e_i * conj(q).
    m = state.num_cylinders
    for axis in range(3):
        e = WORLD_BASIS[axis]
        for i in range(m):
            q = state.cylinder_orientations[i]
            state.directors[axis, i] = imaginary_part(quat_mul(quat_mul(q, e), quat_conjugate(q)))

    # Cylinder positions as midpoints of adjacent spheres.
    state.cylinder_positions = 0.5 * (
        state.sphere_positions[:-1] + state.sphere_positions[1:]
    )
