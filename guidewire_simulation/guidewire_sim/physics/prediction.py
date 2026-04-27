"""Prediction step: integrate forces and torques to produce predicted positions/orientations."""

from __future__ import annotations

import numpy as np

from ..guidewire import GuidewireState
from ..math_utils import embedded_vector, quat_mul, quat_normalize


def predict(state: GuidewireState, dt: float) -> None:
    """Update velocity/orientation predictions in-place."""

    # Sphere velocities += dt * M^-1 * F_ext
    state.sphere_velocities += (
        dt * state.sphere_inverse_masses[:, None] * state.sphere_external_forces
    )

    # Sphere position predictions = current + dt * velocity
    state.sphere_position_predictions = state.sphere_positions + dt * state.sphere_velocities

    # Angular velocities: ω += dt * I^-1 * (τ - ω × (I ω))
    I = state.inertia_tensor
    I_inv = state.inverse_inertia_tensor
    w = state.cylinder_angular_velocities
    Iw = w @ I.T                         # (M,3)
    wXIw = np.cross(w, Iw)
    tau = state.cylinder_external_torques - wXIw
    dw = (tau @ I_inv.T) * dt
    state.cylinder_angular_velocities = w + dw

    # Orientation predictions: q_pred = q + 0.5 * dt * q * embed(ω)
    m = state.num_cylinders
    new_pred = np.empty_like(state.cylinder_orientations)
    for i in range(m):
        qw = quat_mul(state.cylinder_orientations[i], embedded_vector(state.cylinder_angular_velocities[i]))
        q_pred = state.cylinder_orientations[i] + 0.5 * dt * qw
        new_pred[i] = quat_normalize(q_pred)
    state.cylinder_orientation_predictions = new_pred
