"""Main simulation loop — the Python analogue of SimulationLoop.cs."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np

from .guidewire import GuidewireState
from .physics import (
    initialize_state,
    predict,
    solve_stretch_constraints,
    solve_bend_twist_constraints,
    solve_collision_constraints,
    update_state,
)
from .physics.initialization import build_straight_rod
from .vessel import VesselCenterline


@dataclass
class SimulationConfig:
    num_spheres: int = 20
    rod_element_length: float = 10.0
    sphere_radius: float = 5.0
    material_density: float = 7860.0
    material_radius: float = 0.001
    time_step: float = 0.016
    constraint_solver_steps: int = 10
    stretch_stiffness: float = 0.2
    bend_stiffness: float = 0.2
    collision_stiffness: float = 0.25
    collision_margin: float = 0.1
    velocity_damping: float = 0.95
    solve_stretch: bool = True
    solve_bend_twist: bool = True
    solve_collision: bool = True
    gravity: tuple = (0.0, 0.0, 0.0)


class Simulation:
    """Owns a GuidewireState + VesselCenterline and advances them each step."""

    def __init__(self, config: SimulationConfig, vessel: Optional[VesselCenterline] = None):
        self.config = config
        self.vessel = vessel

        # Seed the guidewire along the first few vessel segments if one is supplied.
        if vessel is not None and vessel.points.shape[0] >= 2:
            start = vessel.points[0].copy()
            tangent = vessel.tangent_at_start()
        else:
            start = np.array([0.0, 0.0, 0.0])
            tangent = np.array([0.0, 0.0, 1.0])

        positions = build_straight_rod(
            num_spheres=config.num_spheres,
            rod_length=config.rod_element_length,
            origin=start,
            axis=tangent,
        )

        self.state: GuidewireState = initialize_state(
            sphere_positions=positions,
            material_density=config.material_density,
            material_radius=config.material_radius,
            rod_element_length=config.rod_element_length,
        )

        # Gravity (if any) applied each step.
        self._gravity = np.asarray(config.gravity, dtype=np.float64)

        # Record pre-correction predictions to make samples the logger can use.
        self.last_pre_correction = None

    # ------------------------------------------------------------------ #
    def apply_force(self, sphere_index: int, force: np.ndarray) -> None:
        self.state.sphere_external_forces[sphere_index] = np.asarray(force, dtype=np.float64)

    def apply_uniform_force(self, force: np.ndarray) -> None:
        self.state.sphere_external_forces[:] = np.asarray(force, dtype=np.float64)

    def fix_sphere(self, sphere_index: int) -> None:
        """Pin a sphere by zeroing its inverse mass."""
        self.state.sphere_inverse_masses[sphere_index] = 0.0

    # ------------------------------------------------------------------ #
    def step(self) -> None:
        """Advance simulation by one fixed time step (mirrors PerformSimulationLoop)."""
        cfg = self.config

        # Apply gravity uniformly as an external force on top of whatever was set.
        if np.any(self._gravity != 0.0):
            self.state.sphere_external_forces[:] += self._gravity

        # Snapshot predictions before any constraint solving (ML input).
        self.last_pre_correction = self.state.sphere_position_predictions.copy()

        self._constraint_solving_step()
        self._update_step()
        self._prediction_step()

    # ------------------------------------------------------------------ #
    def _constraint_solving_step(self) -> None:
        cfg = self.config
        for s in range(cfg.constraint_solver_steps):
            if cfg.solve_stretch:
                solve_stretch_constraints(self.state, cfg.rod_element_length, cfg.stretch_stiffness)
            if cfg.solve_bend_twist and self.state.num_cylinders >= 2:
                solve_bend_twist_constraints(self.state, cfg.rod_element_length, cfg.bend_stiffness)
            if cfg.solve_collision and self.vessel is not None:
                solve_collision_constraints(
                    self.state, self.vessel,
                    sphere_radius=cfg.sphere_radius,
                    collision_margin=cfg.collision_margin,
                    collision_stiffness=cfg.collision_stiffness,
                    solver_step=s,
                    total_solver_steps=cfg.constraint_solver_steps,
                )

    def _update_step(self) -> None:
        update_state(self.state, self.config.time_step, self.config.velocity_damping)

    def _prediction_step(self) -> None:
        predict(self.state, self.config.time_step)
