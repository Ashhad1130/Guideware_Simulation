"""Basic sanity test: simulate a guidewire inside a random vessel for N steps."""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guidewire_sim import Simulation, SimulationConfig, generate_random_vessel
from guidewire_sim.math_utils import (
    discrete_darboux_vector,
    quat_identity,
    quat_mul,
    quat_normalize,
    rotate_vector_by_quat,
)


def test_quaternion_identity_roundtrip():
    q = quat_identity()
    v = np.array([1.0, 2.0, 3.0])
    out = rotate_vector_by_quat(q, v)
    assert np.allclose(out, v, atol=1e-9)


def test_quaternion_mul_identity():
    q = quat_normalize(np.array([0.1, -0.2, 0.3, 0.9]))
    I = quat_identity()
    assert np.allclose(quat_mul(q, I), q, atol=1e-9)
    assert np.allclose(quat_mul(I, q), q, atol=1e-9)


def test_darboux_zero_for_identity():
    I = quat_identity()
    assert np.allclose(discrete_darboux_vector(I, I, 10.0), np.zeros(3))


def test_simulation_runs_without_nans():
    rng = np.random.default_rng(42)
    vessel = generate_random_vessel(
        num_control_points=10, segment_length=30.0,
        min_radius=8.0, max_radius=15.0, curvature_scale=0.2, rng=rng,
    )
    cfg = SimulationConfig(num_spheres=15, constraint_solver_steps=10)
    sim = Simulation(cfg, vessel=vessel)
    sim.fix_sphere(0)
    sim.apply_force(sim.state.num_spheres - 1, np.array([0.0, 0.0, 5.0]))

    for _ in range(30):
        sim.step()
        assert np.all(np.isfinite(sim.state.sphere_positions)), "NaNs in positions"
        assert np.all(np.isfinite(sim.state.cylinder_orientations)), "NaNs in orientations"

    # Rod should remain within a reasonable band of the configured length.
    deltas = np.linalg.norm(np.diff(sim.state.sphere_positions, axis=0), axis=1)
    assert np.all(np.abs(deltas - cfg.rod_element_length) < 4.0), \
        f"rod length drifted too far: {deltas}"


if __name__ == "__main__":
    test_quaternion_identity_roundtrip()
    test_quaternion_mul_identity()
    test_darboux_zero_for_identity()
    test_simulation_runs_without_nans()
    print("All smoke tests passed.")
