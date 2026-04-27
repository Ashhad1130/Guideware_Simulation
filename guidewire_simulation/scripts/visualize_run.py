"""Run a single simulation on a random vessel and visualize the rollout."""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from guidewire_sim import Simulation, SimulationConfig, generate_random_vessel
from guidewire_sim.visualization import animate_rollout, plot_scene
from scripts.generate_dataset import build_sim_config


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", default=str(ROOT / "config.yaml"))
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--steps", type=int, default=200)
    parser.add_argument("--no-show", action="store_true", help="Render final frame only")
    parser.add_argument("--save-gif", default=None, help="Path to save the animation as a GIF")
    args = parser.parse_args()

    with open(args.config, "r") as f:
        cfg = yaml.safe_load(f)

    sim_cfg = build_sim_config(cfg)
    v_cfg = cfg["vessel"]

    rng = np.random.default_rng(args.seed)
    vessel = generate_random_vessel(
        num_control_points=v_cfg["num_control_points"],
        segment_length=v_cfg["segment_length"],
        min_radius=v_cfg["min_radius"],
        max_radius=v_cfg["max_radius"],
        curvature_scale=v_cfg["curvature_scale"],
        rng=rng,
    )

    sim = Simulation(sim_cfg, vessel=vessel)
    sim.fix_sphere(0)
    sim.apply_force(sim.state.num_spheres - 1, np.array(cfg["dataset"]["push_force"], dtype=float))

    frames = [sim.state.sphere_positions.copy()]
    for _ in range(args.steps):
        sim.step()
        frames.append(sim.state.sphere_positions.copy())

    if args.no_show:
        plot_scene(vessel, frames[-1], title=f"final frame (seed={args.seed})", show=True)
    else:
        animate_rollout(vessel, frames, save_path=args.save_gif)


if __name__ == "__main__":
    main()
