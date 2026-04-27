# Guidewire Simulation (Python)

A Python port of the Unity/C# guidewire simulator built around position-based
Cosserat rod dynamics. The project covers the full pipeline:

1. **Random vessel generation** — random curved 3D polylines with variable radii
2. **Physics simulation** — PBD/Cosserat constraint solver with centerline-based collisions
3. **Dataset generation** — logs (pre-correction, displacement, post-correction) samples to JSONL
4. **Neural network training** — PyTorch MLP that learns to predict collision displacements
5. **Visualization** — matplotlib 3D rollout animation

## Project layout

```
guidewire_simulation/
├── pyproject.toml            # Poetry project + dependencies
├── config.yaml               # all tunable settings in one place
├── guidewire_sim/            # core simulation package
│   ├── math_utils.py         # quaternion / darboux math
│   ├── vessel.py             # VesselCenterline + random generator
│   ├── guidewire.py          # simulation state container
│   ├── physics/              # ported algorithm steps
│   │   ├── initialization.py
│   │   ├── prediction.py
│   │   ├── constraints.py
│   │   ├── collision.py
│   │   └── update.py
│   ├── simulation.py         # Simulation + SimulationConfig (main loop)
│   ├── data_logger.py        # JSONL logger for training samples
│   └── visualization.py      # matplotlib 3D plots / animation
├── ml/                       # PyTorch training code
│   ├── dataset.py
│   ├── model.py
│   └── trainer.py
├── scripts/
│   ├── generate_dataset.py   # run many sims → JSONL dataset
│   ├── train.py              # train the network on the dataset
│   └── visualize_run.py      # watch one simulation roll out
├── tests/test_smoke.py       # basic sanity tests
├── data/                     # (created on first run) datasets
└── outputs/                  # (created on first run) trained checkpoints
```

## Setup

Requires [Poetry](https://python-poetry.org/docs/#installation) (1.5+).

```bash
cd guidewire_simulation
poetry install
```

All following commands run inside the Poetry environment — either prefix them
with `poetry run …` or open a shell with `poetry shell` and run them directly.

## Quick start

```bash
# 1. Sanity-check the physics
poetry run python tests/test_smoke.py
# or: poetry run pytest

# 2. Watch a single simulation inside a random vessel
poetry run python scripts/visualize_run.py --seed 0
# or: poetry run guidewire-visualize --seed 0

# 3. Generate a training dataset (edit config.yaml to change size/parameters)
poetry run python scripts/generate_dataset.py
# or: poetry run guidewire-generate

# 4. Train the displacement network
poetry run python scripts/train.py
# or: poetry run guidewire-train
```

`guidewire-generate`, `guidewire-train`, and `guidewire-visualize` are the
Poetry script entry points declared in `pyproject.toml`.

All hyperparameters — simulation, vessel generation, dataset size, training —
live in `config.yaml`. Override the config path with `--config path/to/cfg.yaml`.

## How the pieces fit together

**Step 1 — random vessel shapes**
`generate_random_vessel()` in `guidewire_sim/vessel.py` builds a smoothed random
walk in +z with per-segment radii sampled from `[min_radius, max_radius]`.

**Step 2 — simulation to generate training data**
`Simulation` in `guidewire_sim/simulation.py` runs the same algorithm as the
original `SimulationLoop.cs`: predict → constraint-solve (stretch / bend-twist /
collision) → update. Each step, `DataLogger` records:

- `pre`  — sphere positions before constraint correction (ML **input**)
- `disp` — per-sphere centerline displacement vector (ML **target**)
- `post` — sphere positions after correction (ground truth output)
- `vessel_points` / `vessel_radii` — geometry context for that sample

**Step 3 — training**
`ml/trainer.py` loads the JSONL dataset, normalizes positions/displacements,
and trains a simple MLP (`DisplacementMLP`) to predict `disp` from `pre`.
Checkpoints write to `outputs/model.pt`, with a loss history in
`outputs/model_history.json`.

## Relationship to the original C# code

| Original C# file | Python port |
|------------------|-------------|
| `SimulationLoop.cs` | `guidewire_sim/simulation.py` |
| `InitializationStep.cs` | `guidewire_sim/physics/initialization.py` |
| `PredictionStep.cs` | `guidewire_sim/physics/prediction.py` |
| `ConstraintSolvingStep.cs` | `guidewire_sim/physics/constraints.py` |
| `CollisionSolvingStep.cs` | `guidewire_sim/physics/collision.py` |
| `UpdateStep.cs` | `guidewire_sim/physics/update.py` |
| `MathHelper.cs` | `guidewire_sim/math_utils.py` |
| `VesselCenterline.cs` | `guidewire_sim/vessel.py` |
| `DataLogger.cs` | `guidewire_sim/data_logger.py` |
| *(none)* | `scripts/generate_dataset.py` — random vessels |
| *(none)* | `ml/*` — PyTorch training |

Unity-specific glue (`ObjectSetter`, `CollisionHandler`, `DebugExtension`,
`DirectorsDrawer`) has no counterpart — those files only synced simulation state
to Unity `GameObject`s.

## Notes / next steps

- The MLP baseline treats all spheres as one flat vector. A **Graph Neural
  Network** or per-node transformer that ingests vessel geometry would be a
  natural next upgrade — the dataset already stores `vessel_points` / `vessel_radii`
  for exactly that purpose.
- The simulation step loops are currently plain Python; batched simulation via
  NVIDIA Warp or JAX would give a 10–100x speedup if needed.
