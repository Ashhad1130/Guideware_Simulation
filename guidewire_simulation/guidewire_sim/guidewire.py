"""Data container for guidewire simulation state.

All arrays use numpy; quaternions are stored as (x, y, z, w) arrays.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np


@dataclass
class GuidewireState:
    # particles / spheres
    sphere_positions: np.ndarray            # (N, 3)
    sphere_velocities: np.ndarray           # (N, 3)
    sphere_inverse_masses: np.ndarray       # (N,)
    sphere_external_forces: np.ndarray      # (N, 3)
    sphere_position_predictions: np.ndarray # (N, 3)

    # orientation elements / cylinders (M = N - 1)
    cylinder_positions: np.ndarray          # (M, 3)
    cylinder_orientations: np.ndarray       # (M, 4)
    cylinder_orientation_predictions: np.ndarray  # (M, 4)
    cylinder_angular_velocities: np.ndarray # (M, 3)
    cylinder_scalar_weights: np.ndarray     # (M,)
    cylinder_external_torques: np.ndarray   # (M, 3)

    # rod properties
    discrete_rest_darboux_vectors: np.ndarray  # (M-1, 3)
    inertia_tensor: np.ndarray                 # (3, 3)
    inverse_inertia_tensor: np.ndarray         # (3, 3)

    # directors[i] is the (i+1)th director for every cylinder → shape (3, M, 3)
    directors: np.ndarray

    # last-centerline displacement per sphere (used by DataLogger as training target)
    last_displacement_vectors: Optional[np.ndarray] = None  # (N, 3)

    @property
    def num_spheres(self) -> int:
        return self.sphere_positions.shape[0]

    @property
    def num_cylinders(self) -> int:
        return self.cylinder_orientations.shape[0]
