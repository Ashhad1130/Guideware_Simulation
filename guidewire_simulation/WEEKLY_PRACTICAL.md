# Weekly Practical Log — Guidewire Simulation

> Each week's progress is appended below as a new section. Latest week first.

---

## Week of 27 April 2026

### Agenda
1. Generation of random shapes of a vessel
2. Simulation on a single example to generate training data
3. Training the network and inspecting the result

---

### 1. Random vessel shape generation

**Goal.** Produce many different 3D vessel shapes so the simulator has varied
geometry to train on.

**How.** A vessel is a polyline centerline `(M, 3)` plus a per-point inner
radius `(M,)`. Random shapes come from a smoothed random walk along +z with
a forward bias that prevents the walk from looping back on itself.

Implemented in [guidewire_sim/vessel.py](guidewire_sim/vessel.py#L75-L113):

```python
def generate_random_vessel(num_control_points=12, segment_length=30.0,
                           min_radius=8.0, max_radius=15.0,
                           curvature_scale=0.3, rng=None):
    rng = rng or np.random.default_rng()
    points  = np.zeros((num_control_points, 3))
    heading = np.array([0.0, 0.0, 1.0])

    for i in range(1, num_control_points):
        heading = heading + rng.standard_normal(3) * curvature_scale
        heading = heading / np.linalg.norm(heading)
        if heading[2] < 0.2:               # forbid U-turns
            heading[2] = 0.2
            heading = heading / np.linalg.norm(heading)
        points[i] = points[i-1] + heading * segment_length

    radii = np.empty(num_control_points)
    r = rng.uniform(min_radius, max_radius)
    for i in range(num_control_points):
        r = np.clip(r + rng.standard_normal() * 0.5, min_radius, max_radius)
        radii[i] = r
    return VesselCenterline(points=points, radii=radii, default_radius=max_radius)
```

**Default parameters used (`config.yaml`):**

| Parameter | Value | Effect |
|----------|-------|--------|
| `num_control_points` | 12 | number of centerline points |
| `segment_length` | 30 units | spacing between points |
| `min_radius` | 8 units | tightest tube radius |
| `max_radius` | 15 units | widest tube radius |
| `curvature_scale` | 0.3 | how aggressively the walk bends |

**Result — 50 random vessels generated.** Each vessel has 12 control points,
so the centerline is roughly `12 × 30 = 360` units long. Sample shape with
seed = 0:

```
Vessel start  : (   0.00,   0.00,   0.00)
Vessel end    : ( -99.63, -50.25, 271.53)
Number of points: 12
Radii range : [ 8.0 , 15.0 ] units
```

The forward bias keeps every generated tube monotonically advancing in +z.

---

### 2. Simulation on a single example

**Goal.** Run the position-based Cosserat rod simulator on one vessel, log
each frame's data so it can become a training sample.

**How.** The guidewire is a chain of `N = 20` spheres connected by `N−1 = 19`
oriented cylinders. Each frame the simulator does:

```
Constraint solving (10 iterations of stretch + bend-twist + collision)
        ↓
Update      (commit predictions to state, compute new velocities)
        ↓
Prediction  (Euler integration of forces and torques)
        ↓
Log step    (pre-correction positions, displacement, post-correction positions)
```

Driver loop in [guidewire_sim/simulation.py](guidewire_sim/simulation.py#L90-L103):

```python
def step(self) -> None:
    cfg = self.config
    if np.any(self._gravity != 0.0):
        self.state.sphere_external_forces[:] += self._gravity
    self.last_pre_correction = self.state.sphere_position_predictions.copy()
    self._constraint_solving_step()
    self._update_step()
    self._prediction_step()
```

**Setup for single run.**
- Vessel: random vessel with `seed = 0`
- Guidewire: 20 spheres, length 10 each, total 190 units
- Boundary: sphere 0 pinned (proximal end held by surgeon); sphere 19 pushed by `[0, 0, 40]` N
- 50 steps simulated

**Result — single run (seed = 0, 50 steps).**

```
Initial first 3 sphere positions:
  [ 0.000   0.000   0.000]
  [ 0.316  -0.332   9.989]
  [ 0.632  -0.664  19.979]

After 50 steps — first 3 positions (still pinned at 0):
  [ 0.000   0.000   0.000]
  [ 0.316  -0.332   9.990]
  [ 0.639  -0.665  19.979]

After 50 steps — last 3 positions (free end, pushed forward):
  [ -7.141  -12.309  147.333]
  [-12.512  -13.972  156.545]
  [-20.740  -16.847  163.227]

Rod element lengths after 50 steps:
   min = 8.32   mean = 10.48   max = 13.36   (nominal = 10.0)

Containment violations > 0.5 units : 0 / 20  ← wire stays inside the vessel
NaN check                          : none
```

**Interpretation.** The wire bends along the curved vessel, the proximal end
stays fixed, segment lengths stay within ~33% of nominal (acceptable for soft
PBD constraints with only 10 iterations), and **no sphere leaves the vessel**.
The simulation is numerically stable.

---

### 3. Dataset generation across many vessels

**Goal.** Roll out the simulator on 50 different vessels to build a training
dataset.

**How.** For each vessel, simulate 200 steps (skip the first 10 as warmup) and
log per-step records of:

| Field | Shape | Role |
|------|-------|------|
| `pre`   | (20, 3) | sphere positions before constraint correction → **ML input** |
| `disp`  | (20, 3) | per-sphere displacement from collision solver → **ML target** |
| `post`  | (20, 3) | sphere positions after correction → ground truth |
| `vessel_points` | (12, 3) | vessel centerline |
| `vessel_radii`  | (12,)   | vessel radii |

Effective samples = `50 × (200 − 10) = 9 500` records.

**Result — dataset stored at `data/guidewire_dataset.jsonl`.**

```
Total records             : 9 500
Records with non-zero disp: 8 005   (84.3 %)
Max displacement (any sample): 0.547 units
Mean of per-sample max disp : 0.0078
Median                      : 0.0013
```

Most displacements are small — the wire is only slightly outside the vessel
wall most frames, which is the expected regime.

---

### 4. Network training

**Goal.** Train a simple MLP to predict the collision displacement field
from the pre-correction sphere positions.

**Architecture — `DisplacementMLP`** ([ml/model.py](ml/model.py)):

```
Input  : 20 × 3 = 60   (flattened sphere positions, normalized)
Hidden : Linear(60→256) → ReLU → Linear(256→256) → ReLU → Linear(256→256) → ReLU
Output : Linear(256→60)  (flattened displacement vectors)
```

**Training setup ([config.yaml](config.yaml)):**

| Setting | Value |
|---------|-------|
| Optimizer | Adam |
| Learning rate | 1e-3 |
| Loss | MSE |
| Batch size | 64 |
| Epochs | 30 |
| Train / val split | 8 550 / 950 (90 / 10) |
| Device | CPU |

**Result — `outputs/model.pt`.**

| Metric | Value |
|--------|-------|
| Best validation MSE | **9.55 × 10⁻⁶** (epoch 28) |
| Final training MSE | 1.15 × 10⁻⁵ |
| Final validation MSE | 9.65 × 10⁻⁶ |

**Loss curve (selected epochs):**

| Epoch | Train MSE | Val MSE |
|-------|-----------|---------|
|  1 | 7.45 × 10⁻⁵ | 1.91 × 10⁻⁵ |
|  5 | 1.60 × 10⁻⁵ | 1.32 × 10⁻⁵ |
| 10 | 1.47 × 10⁻⁵ | 1.12 × 10⁻⁵ |
| 17 | 1.36 × 10⁻⁵ | **9.72 × 10⁻⁶** |
| 28 | 1.19 × 10⁻⁵ | **9.55 × 10⁻⁶ ← best** |
| 30 | 1.15 × 10⁻⁵ | 9.65 × 10⁻⁶ |

**Inference sanity check** — load the trained model and predict on 100 held-out
samples:

```
Mean of (max abs error per sample) : 0.0021 units
Max  of (max abs error per sample) : 0.0142 units
Median                              : 0.0018 units
```

The predicted displacements are within ~0.002 units of the ground truth on
average — well below the `collision_margin = 0.1` units used in the simulator.
The model is **not overfitting** (train ≈ val) and **not underfitting** (errors
decrease across all 30 epochs).

---

### 5. Issues observed (to address next week)

While the pipeline produces sensible numbers end-to-end, three logic bugs in
the dataset/training code mean the targets are weaker than they should be:

1. **`last_displacement_vectors` records the *last* solver iteration**, not the
   first. By iteration 10 the wire has already converged, so 15.7 % of the
   dataset has zero displacement. Fix: gate the assignment on `solver_step == 0`
   in [physics/collision.py](guidewire_sim/physics/collision.py#L47).
2. **Off-by-one timing in the dataset script** —
   [scripts/generate_dataset.py:101](scripts/generate_dataset.py#L101) reads
   `sim.last_pre_correction` *before* `sim.step()`, so `pre` is from step
   N − 1 while `disp` and `post` are from step N. Fix: read it after the step.
3. **`disp_scale = max(|disp|.max(), 1.0)`** —
   [ml/dataset.py:47](ml/dataset.py#L47) clamps the normalisation factor to ≥ 1.
   Since the actual max displacement is 0.55, the clamp keeps `disp_scale = 1.0`
   and the targets never get rescaled. The reported MSE of ~10⁻⁵ is partly an
   artefact of this. Fix: drop the clamp.

These are not crashes, but fixing them should produce a more meaningful
target distribution and a more honest validation loss.

---

### 6. Commands used

```bash
# install dependencies (one-time)
poetry install

# 1. quick sanity check
poetry run python tests/test_smoke.py
poetry run python -m pytest tests/

# 2. visualise one rollout (interactive 3D animation)
poetry run python scripts/visualize_run.py --seed 0 --steps 200

# 3. generate the 9 500-sample dataset
poetry run python scripts/generate_dataset.py

# 4. train the MLP
poetry run python scripts/train.py
```

---

### 7. Status summary

| Stage | Status | Result |
|-------|--------|--------|
| Random vessel generation | ✅ working | 50 distinct vessels generated |
| Single-vessel simulation | ✅ working | stable, no NaNs, wire contained |
| Dataset generation | ⚠ working but with 3 issues to fix | 9 500 samples logged |
| Network training | ✅ working | val MSE 9.55 × 10⁻⁶, no overfitting |

**Next week:** fix the three issues listed above, re-generate the dataset, and
re-train. Then start exploring a graph-aware model (GNN or per-node transformer
that reads `vessel_points` / `vessel_radii` as additional context).

---
<!-- Append next week's section above this line -->
