"""Generate a training dataset by running the simulation on many random vessels.

Usage:
    python -m scripts.generate_dataset [--config config.yaml]
"""

from __future__ import annotations

import argparse
import os
import sys
from pathlib import Path

import numpy as np
import yaml
from tqdm import tqdm

# Allow running as `python scripts/generate_dataset.py` from the project root.
ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guidewire_sim import (
    DataLogger,
    Simulation,
    SimulationConfig,
    generate_random_vessel,
)


def load_config(path: str) -> dict:
    with open(path, "r") as f:
        return yaml.safe_load(f)


def build_sim_config(cfg: dict) -> SimulationConfig:
    sim_cfg = cfg["simulation"]
    return SimulationConfig(
        num_spheres=sim_cfg["num_spheres"],
        rod_element_length=sim_cfg["rod_element_length"],
        sphere_radius=sim_cfg["sphere_radius"],
        material_density=sim_cfg["material_density"],
        material_radius=sim_cfg["material_radius"],
        time_step=sim_cfg["time_step"],
        constraint_solver_steps=sim_cfg["constraint_solver_steps"],
        stretch_stiffness=sim_cfg["stretch_stiffness"],
        bend_stiffness=sim_cfg["bend_stiffness"],
        collision_stiffness=sim_cfg["collision_stiffness"],
        collision_margin=sim_cfg["collision_margin"],
        velocity_damping=sim_cfg["velocity_damping"],
        solve_stretch=sim_cfg["solve_stretch"],
        solve_bend_twist=sim_cfg["solve_bend_twist"],
        solve_collision=sim_cfg["solve_collision"],
        gravity=tuple(sim_cfg["gravity"]),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(ROOT / "config.yaml"))
    args = parser.parse_args()

    cfg = load_config(args.config)
    sim_cfg = build_sim_config(cfg)

    ds_cfg = cfg["dataset"]
    v_cfg = cfg["vessel"]

    out_path = os.path.join(ROOT, ds_cfg["output_file"])
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    # Overwrite any previous dataset.
    if os.path.exists(out_path):
        os.remove(out_path)

    base_seed = v_cfg.get("seed")
    num_vessels = int(ds_cfg["num_vessels"])
    steps_per_vessel = int(ds_cfg["steps_per_vessel"])
    warmup = int(ds_cfg["warmup_steps"])
    push_force = np.asarray(ds_cfg["push_force"], dtype=np.float64)

    total_written = 0
    with DataLogger(out_path, include_vessel=True) as logger:
        for vessel_idx in tqdm(range(num_vessels), desc="vessels"):
            seed = None if base_seed is None else int(base_seed) + vessel_idx
            rng = np.random.default_rng(seed)
            vessel = generate_random_vessel(
                num_control_points=v_cfg["num_control_points"],
                segment_length=v_cfg["segment_length"],
                min_radius=v_cfg["min_radius"],
                max_radius=v_cfg["max_radius"],
                curvature_scale=v_cfg["curvature_scale"],
                rng=rng,
            )

            sim = Simulation(sim_cfg, vessel=vessel)
            # Pin the first sphere and push the last one forward along the vessel axis.
            sim.fix_sphere(0)
            sim.apply_force(sim.state.num_spheres - 1, push_force)

            for step_idx in range(steps_per_vessel):
                pre = sim.last_pre_correction if sim.last_pre_correction is not None else sim.state.sphere_position_predictions.copy()
                sim.step()

                if step_idx < warmup:
                    continue

                logger.log_step(
                    pre=pre,
                    disp=sim.state.last_displacement_vectors,
                    post=sim.state.sphere_positions,
                    vessel_points=vessel.points,
                    vessel_radii=vessel.radii,
                )
                total_written += 1

    print(f"\nWrote {total_written} samples -> {out_path}")


if __name__ == "__main__":
    main()
