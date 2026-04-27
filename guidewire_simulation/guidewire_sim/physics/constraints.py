"""Stretch and bend-twist constraint solvers (one iteration each).

Ports the PBD / Cosserat rod formulation from the paper
"Position and Orientation Based Cosserat Rods" (2016).
"""

from __future__ import annotations

import numpy as np

from ..guidewire import GuidewireState
from ..math_utils import (
    WORLD_BASIS,
    discrete_darboux_vector,
    darboux_sign_factor,
    embedded_vector,
    imaginary_part,
    quat_conjugate,
    quat_mul,
    quat_normalize,
)


# ---------------------------- Stretch constraint ---------------------------- #

def _solve_stretch_one(
    p1: np.ndarray,
    p2: np.ndarray,
    q: np.ndarray,
    e3: np.ndarray,
    l: float,
    w1: float = 1.0,
    w2: float = 1.0,
    inertia_weight: float = 1.0,
):
    """Per-segment stretch correction. Returns (dp1, dp2, dq)."""
    third_director = imaginary_part(quat_mul(quat_mul(q, e3), quat_conjugate(q)))
    denom = w1 + w2 + 4.0 * inertia_weight * l * l

    factor = (1.0 / l) * (p2 - p1) - third_director
    embedded = embedded_vector(factor)

    dp1 = w1 * l * factor / denom
    dp2 = -w2 * l * factor / denom

    q_factor = 2.0 * inertia_weight * l * l / denom
    dq = q_factor * quat_mul(quat_mul(embedded, q), quat_conjugate(e3))
    return dp1, dp2, dq


def solve_stretch_constraints(state: GuidewireState, rod_length: float, stretch_stiffness: float) -> None:
    """One iteration of stretch constraint solving (naive order)."""
    e3 = WORLD_BASIS[2]
    positions = state.sphere_position_predictions
    orientations = state.cylinder_orientation_predictions
    n = state.num_spheres
    w = state.sphere_inverse_masses
    iw = state.cylinder_scalar_weights

    for i in range(n - 1):
        dp1, dp2, dq = _solve_stretch_one(
            positions[i], positions[i + 1], orientations[i], e3, rod_length,
            w1=w[i], w2=w[i + 1], inertia_weight=iw[i],
        )
        positions[i] += stretch_stiffness * dp1
        positions[i + 1] += stretch_stiffness * dp2
        orientations[i] = quat_normalize(orientations[i] + stretch_stiffness * dq)


# ------------------------- Bend-twist constraint --------------------------- #

def _solve_bend_twist_one(
    q1: np.ndarray,
    q2: np.ndarray,
    rest_darboux: np.ndarray,
    rod_length: float,
    iw1: float = 1.0,
    iw2: float = 1.0,
):
    denom = iw1 + iw2
    current = discrete_darboux_vector(q1, q2, rod_length)
    sign = darboux_sign_factor(current, rest_darboux)
    diff = current - sign * rest_darboux
    embedded = embedded_vector(diff)

    dq1 = iw1 * quat_mul(q2, embedded) / denom
    dq2 = -iw2 * quat_mul(q1, embedded) / denom
    return dq1, dq2


def solve_bend_twist_constraints(state: GuidewireState, rod_length: float, bend_stiffness: float) -> None:
    """One iteration of bend-twist constraint solving (naive order)."""
    orientations = state.cylinder_orientation_predictions
    rest = state.discrete_rest_darboux_vectors
    m = state.num_cylinders
    iw = state.cylinder_scalar_weights

    for i in range(m - 1):
        dq1, dq2 = _solve_bend_twist_one(
            orientations[i], orientations[i + 1], rest[i], rod_length,
            iw1=iw[i], iw2=iw[i + 1],
        )
        orientations[i] = quat_normalize(orientations[i] + bend_stiffness * dq1)
        orientations[i + 1] = quat_normalize(orientations[i + 1] + bend_stiffness * dq2)
