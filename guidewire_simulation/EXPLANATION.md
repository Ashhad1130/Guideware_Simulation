# Guidewire Simulation — Full Technical Explanation

## Table of Contents
1. [What this project does](#1-what-this-project-does)
2. [Physical model — what is a guidewire?](#2-physical-model--what-is-a-guidewire)
3. [Cosserat rod theory (the math)](#3-cosserat-rod-theory-the-math)
4. [Simulation algorithm step by step](#4-simulation-algorithm-step-by-step)
5. [Vessel representation & random generation](#5-vessel-representation--random-generation)
6. [Collision detection](#6-collision-detection)
7. [Data generation — what is logged and why](#7-data-generation--what-is-logged-and-why)
8. [Neural network — architecture and training](#8-neural-network--architecture-and-training)
9. [All assumptions made](#9-all-assumptions-made)
10. [Training results](#10-training-results)
11. [File-by-file reference](#11-file-by-file-reference)
12. [How to run](#12-how-to-run)

---

## 1. What this project does

A **guidewire** is a thin, flexible metal wire threaded through blood vessels during cardiac and vascular surgery. Surgeons steer it manually, which requires years of training and real-time X-ray imaging.

This project builds a **physics simulator** for a guidewire navigating inside a vessel, and then trains a **neural network** to learn the relationship between the guidewire's position and the corrective forces the vessel walls apply to it. The long-term goal is a network that can replace the expensive iterative constraint solver — enabling faster simulation or model-based control.

The three pipeline stages are:

```
Random vessel shapes  →  Physics simulation  →  Neural network training
(vessel.py)              (simulation.py)          (ml/trainer.py)
```

---

## 2. Physical model — what is a guidewire?

The guidewire is modelled as a **discrete elastic rod**: a chain of `N` spherical particles connected by `N−1` orientation elements (cylinders).

```
 sphere[0]──cylinder[0]──sphere[1]──cylinder[1]──sphere[2]── … ──sphere[N-1]
    ●─────────────|──────────●─────────────|──────────●─────── … ──────●
```

| Element | Count | Represents |
|---------|-------|------------|
| Sphere (particle) | N | Position along the rod centreline |
| Cylinder (orientation) | N−1 | Local material frame (twist, bend) |

Each cylinder carries an **orthonormal director basis** `{d₁, d₂, d₃}` which tracks how the rod cross-section is oriented in 3D space. `d₃` always points along the rod's local tangent.

**Default parameter values (from CoRdE paper)**

| Parameter | Value | Meaning |
|-----------|-------|---------|
| `rod_element_length` | 10.0 units | Rest distance between adjacent spheres |
| `sphere_radius` | 5.0 units | Collision radius of each particle |
| `material_density` | 7 860 kg/m³ | Steel (from CoRdE Table 2) |
| `material_radius` | 0.001 m (1 mm) | Physical cross-section radius |
| `time_step` | 0.016 s | 60 Hz fixed timestep |
| `constraint_solver_steps` | 10 | Iterations per frame |
| `velocity_damping` | 0.95 | 5 % of velocity removed per frame |

---

## 3. Cosserat rod theory (the math)

The simulation follows the **2016 paper "Position and Orientation Based Cosserat Rods"** (XPBD variant). The key insight is that a thin rod resists three things:

### 3.1 Stretching
The distance between adjacent spheres must stay at `l` (rod element length).

**Stretch constraint:**
```
C_s(p_i, p_{i+1}, q_i) = (1/l)(p_{i+1} − p_i) − d₃(q_i) = 0
```
where `d₃(q) = q ⊗ e₃ ⊗ q̄` is the third director obtained by rotating the world z-axis by quaternion `q`.

**Correction formulas:**
```
Δp_i     =  w₁·l·factor / denom
Δp_{i+1} = −w₂·l·factor / denom
Δq_i     =  (2·σ·l²/denom) · (factor_embedded ⊗ q_i ⊗ ē₃)

denom  = w₁ + w₂ + 4·σ·l²
factor = (1/l)(p_{i+1}−p_i) − d₃
```
where `w₁, w₂` = inverse masses, `σ` = inertia weight.

### 3.2 Bending and twisting
Adjacent cylinders resist relative rotation. This is measured using the **discrete Darboux vector**:

```
Ω_{i,i+1} = (2/l) · Im( q̄_i ⊗ q_{i+1} )
```

`Im(·)` extracts the imaginary (vector) part of the quaternion. The Darboux vector encodes bend in two directions and twist.

**Bend-twist constraint:**
```
C_bt(q_i, q_{i+1}) = Ω_{i,i+1} − sign · Ω⁰_{i,i+1} = 0
```
where `Ω⁰` is the rest-state Darboux vector (computed at initialisation).

The `sign` factor resolves the double-cover ambiguity of unit quaternions:
```
sign = +1  if  ‖Ω − Ω⁰‖² ≤ ‖Ω + Ω⁰‖²
sign = −1  otherwise
```

**Correction formulas:**
```
Δq_i     =  (σ₁/(σ₁+σ₂)) · q_{i+1} ⊗ embed(Ω − sign·Ω⁰)
Δq_{i+1} = −(σ₂/(σ₁+σ₂)) · q_i    ⊗ embed(Ω − sign·Ω⁰)
```

### 3.3 Quaternion convention

All quaternions are stored as `[x, y, z, w]` (w = scalar part), matching BulletSharp.Math from the original C# code. Operations:

```python
# Quaternion multiply
(aw·bx + ax·bw + ay·bz − az·by,
 aw·by − ax·bz + ay·bw + az·bx,
 aw·bz + ax·by − ay·bx + az·bw,
 aw·bw − ax·bx − ay·by − az·bz)

# Rotate vector:  v' = q ⊗ embed(v) ⊗ q̄
```

### 3.4 Inertia tensor

For a circular cross-section rod (CoRdE paper):
```
I = diag( ρπr²/4,  ρπr²/4,  ρπr²/2 )
```
Transverse moments (x, y) are half the axial moment (z). Off-diagonals are zero. With ρ=7860 kg/m³ and r=0.001 m:
```
I₁₁ = I₂₂ = 6.17 × 10⁻⁶
I₃₃        = 1.23 × 10⁻⁵
```

---

## 4. Simulation algorithm step by step

The loop runs at 60 Hz. Each frame executes four stages in this order:

```
┌──────────────────────────────────────────────────────────┐
│  CONSTRAINT SOLVING  (10 iterations)                     │
│    for each iteration:                                   │
│      1. Solve stretch constraints  (all N−1 segments)    │
│      2. Solve bend-twist constraints  (all N−2 pairs)    │
│      3. Solve collision constraints  (all N spheres)     │
└──────────────────────────────────────────────────────────┘
           ↓
┌──────────────────────────────────────────────────────────┐
│  UPDATE                                                  │
│    sphere_velocity  ←  (pred − pos) / dt  × damping     │
│    sphere_position  ←  sphere_position_prediction       │
│    angular_velocity ←  2/dt · Im( q̄ ⊗ q_pred )         │
│    orientation      ←  orientation_prediction           │
│    directors        ←  q ⊗ eᵢ ⊗ q̄  for each axis       │
└──────────────────────────────────────────────────────────┘
           ↓
┌──────────────────────────────────────────────────────────┐
│  PREDICTION                                              │
│    v      ←  v + dt · M⁻¹ · F_ext                       │
│    p_pred ←  p + dt · v                                 │
│    ω      ←  ω + dt · I⁻¹ · (τ − ω × Iω)               │
│    q_pred ←  q + 0.5·dt · (q ⊗ embed(ω))               │
└──────────────────────────────────────────────────────────┘
           ↓
┌──────────────────────────────────────────────────────────┐
│  DATA LOGGING (if enabled)                               │
│    record: pre / displacement / post  →  JSONL file      │
└──────────────────────────────────────────────────────────┘
```

> **Why prediction before constraint solving?**
> This is XPBD (Extended Position-Based Dynamics). The predictor integrates external forces first; constraints then correct back to physical limits. This decouples force integration from constraint resolution, making the algorithm unconditionally stable at any timestep.

### Constraint stiffness

All corrections are scaled by a stiffness `α ∈ (0,1]` before being applied:
```
p_i ← p_i + α · Δp_i
```
With 10 iterations and `α = 0.2`, the effective correction per frame converges geometrically. Lower stiffness = softer rod, smoother convergence, slower response.

| Constraint | Stiffness |
|-----------|-----------|
| Stretch | 0.2 |
| Bend/Twist | 0.2 |
| Collision | 0.25 |

---

## 5. Vessel representation & random generation

### VesselCenterline

A vessel is stored as:
- `points`: `(M, 3)` ordered 3D positions along the centreline
- `radii`: `(M,)` inner radius at each point

**Closest-point query** (used for collision):

For each sphere position `p`, iterate all `M−1` polyline segments. Project `p` onto each segment and find the nearest point `s`. The **radial normal** points from `s` toward `p` (outward). Radius at the closest point is linearly interpolated between the two segment endpoints.

```python
t = clamp( dot(p−a, b−a) / |b−a|², 0, 1 )
s = a + t·(b−a)
normal = (p − s) / |p − s|
radius = lerp(r_a, r_b, t)
```

### Random vessel generation (`generate_random_vessel`)

A smoothed random walk in 3D with a forward (+z) bias:

```python
heading = [0, 0, 1]
for each control point:
    heading += gaussian_noise × curvature_scale
    heading /= |heading|
    if heading.z < 0.2:          # prevent U-turns
        heading.z = 0.2; normalise
    next_point = prev_point + heading × segment_length
```

Radii are generated as a correlated random walk clamped to `[min_radius, max_radius]`.

**Default vessel parameters:**

| Parameter | Value | Effect |
|-----------|-------|--------|
| `num_control_points` | 12 | How many segments the vessel has |
| `segment_length` | 30 units | Spacing between centreline points |
| `min_radius` | 8 units | Tightest the vessel can be |
| `max_radius` | 15 units | Widest the vessel can be |
| `curvature_scale` | 0.3 | How aggressively it bends |

The forward bias (`heading.z > 0.2`) ensures the vessel never loops back on itself — a pathological case that would produce degenerate training data.

---

## 6. Collision detection

On each solver iteration, for every sphere `i`:

```
1. Find closest centreline point  →  (closest, normal, vessel_radius)
2. radial_dist = |sphere_pos − closest|
3. allowed    = vessel_radius − sphere_radius − collision_margin
4. penetration = radial_dist − allowed
5. if penetration > 0:
       correction = −penetration × normal
       sphere_pos += collision_stiffness × correction
```

On the **last** solver iteration an extra nudge is applied:
```
sphere_pos += (1 − collision_stiffness) × 0.1 × correction
```
This is a stability trick from the original C# code: partial corrections over multiple iterations converge more smoothly than one large correction.

The displacement vector `correction` from the **first** solver step is stored as the **ML training target** for that frame.

**Collision margin** = 0.1 units. Without it, the sphere's surface would rest exactly on the vessel wall and rounding errors would cause jitter.

---

## 7. Data generation — what is logged and why

Each simulation frame produces one JSONL record:

```json
{
  "pre":  [[x,y,z], …, [x,y,z]],   // N sphere positions BEFORE constraint solving
  "disp": [[dx,dy,dz], …],          // per-sphere displacement from collision solver
  "post": [[x,y,z], …],             // N sphere positions AFTER all constraints
  "vessel_points": [[x,y,z], …],    // M centreline points of this vessel
  "vessel_radii":  [r, …]           // M radii
}
```

**Why these three arrays?**

| Field | Role in ML |
|-------|-----------|
| `pre` | Input — what the network sees |
| `disp` | Target — what the network predicts |
| `post` | Ground truth output for verification |

The network learns: **given uncorrected sphere positions, predict how far each sphere needs to move to escape the vessel wall.** If this is learned well, the iterative constraint solver's collision step could be replaced with a single forward pass at inference time.

**Dataset configuration:**

| Setting | Value | Result |
|---------|-------|--------|
| `num_vessels` | 50 | Variety of vessel shapes |
| `steps_per_vessel` | 200 | Frames per vessel |
| `warmup_steps` | 10 | Skipped (let the wire settle first) |
| Effective samples | 50 × 190 = **9 500** | Total records in JSONL |

---

## 8. Neural network — architecture and training

### Architecture: `DisplacementMLP`

```
Input:  flattened pre-correction positions  →  N×3 = 60 values (for N=20 spheres)
        (normalised: subtract mean, divide by std)

Hidden: 4 × [Linear(256) → ReLU]

Output: flattened displacement vectors  →  N×3 = 60 values
        (scale: divided by max |displacement| across training set)
```

This is a **multi-layer perceptron (MLP)** — the simplest possible baseline. It treats all spheres as one flat vector and has no awareness of the rod's graph structure or the vessel geometry.

### Normalisation

Before training, inputs and targets are normalised:
```python
x_norm  = (pre_positions − mean_pos) / std_pos
y_norm  = displacement / max_displacement_in_dataset
```
This puts all values in a similar range and makes gradient descent stable.

### Training setup

| Setting | Value |
|---------|-------|
| Optimiser | Adam |
| Learning rate | 1×10⁻³ |
| Loss function | MSE |
| Batch size | 64 |
| Epochs | 30 |
| Validation split | 10 % (950 samples) |
| Device | CPU |

The best checkpoint (lowest validation loss) is saved to `outputs/model.pt`.

### What the network is learning

The network is learning a **mapping from unconstrained positions to a corrective field**. Intuitively, it is learning the shape of the vessel's influence on the guidewire — which spheres are near the wall and how hard they are being pushed back.

### Limitations of the MLP baseline

1. **No structural awareness** — the rod is a chain graph; an MLP ignores this. A GNN would naturally propagate corrections along the rod.
2. **No vessel context** — the network sees positions but not the vessel geometry. It generalises across shapes only because the dataset covers 50 different vessels.
3. **Fixed N** — the input dimension is hard-coded to `N×3`. A different-length guidewire would need retraining.

These are deliberate design choices to keep the baseline simple. The `vessel_points` / `vessel_radii` fields in each sample exist precisely so a more capable model can use vessel geometry as additional input.

---

## 9. All assumptions made

### Physics assumptions
| Assumption | What it means | Impact if wrong |
|-----------|---------------|-----------------|
| Inextensible rod | Rod element length is constant | Physiologically valid for metal guidewires; soft catheters need a stretch compliance term |
| Circular cross-section | Inertia tensor uses `ρπr²/4` formula | Metal guidewires are circular; minor error for coated wires |
| Steel density (7 860 kg/m³) | Mass properties | Fine for stainless steel guidewires |
| Uniform mass distribution | All spheres have the same inverse mass = 1 | Real guidewires have heavier tips; this can be set per-sphere |
| No gravity | `gravity = [0, 0, 0]` by default | In horizontal vessels gravity matters; enable it in `config.yaml` |
| Velocity damping = 5% / frame | Stabilises the simulation | Equivalent to light viscous damping; physically approximate |
| First sphere is pinned | `inverse_mass[0] = 0` | Simulates the surgeon holding the proximal end |

### Vessel assumptions
| Assumption | What it means |
|-----------|---------------|
| Vessel is a rigid tube | Walls don't deform when the guidewire pushes | Real vessels are compliant; this is standard for simulation |
| Circular cross-section per point | Radii define circles, not ellipses | Arteries are nearly circular; veins can be oval |
| Smooth centreline | Random walk with forward bias | Pathological vessels (sharp bends, bifurcations) are not modelled |
| No fluid dynamics | No blood flow forces on the guidewire | Blood flow creates drag but is small vs wall contact forces |

### ML assumptions
| Assumption | What it means |
|-----------|---------------|
| Displacement is predictable from position | The network can approximate `pre → disp` | True if the vessel geometry is encoded implicitly in the positions |
| IID samples | Each frame is treated independently | Actually frames are correlated (sequential); a recurrent model would be more principled |
| Global normalisation | One mean/std for the entire dataset | Works when vessels share a coordinate frame; would fail for arbitrary origin offsets |

---

## 10. Training results

Results from the run on 9 500 samples (8 550 train / 950 val):

| Metric | Value |
|--------|-------|
| Best validation loss (MSE) | **9.55 × 10⁻⁶** |
| Final train loss | 1.15 × 10⁻⁵ |
| Final val loss | 9.65 × 10⁻⁶ |

**Loss curve (abbreviated):**

| Epoch | Train loss | Val loss |
|-------|-----------|----------|
| 1 | 7.45 × 10⁻⁵ | 1.91 × 10⁻⁵ |
| 5 | 1.60 × 10⁻⁵ | 1.32 × 10⁻⁵ |
| 10 | 1.47 × 10⁻⁵ | 1.12 × 10⁻⁵ |
| 17 | 1.36 × 10⁻⁵ | **9.72 × 10⁻⁶** |
| 28 | 1.19 × 10⁻⁵ | **9.55 × 10⁻⁶** ← best |
| 30 | 1.15 × 10⁻⁵ | 9.65 × 10⁻⁶ |

The loss values are small because displacements are physically small — the guidewire is only slightly outside the vessel wall most of the time. The **train/val gap is narrow**, which means the model is not overfitting to the 50 vessel shapes it saw.

**What a loss of ~10⁻⁵ means physically:**

The MSE is computed on normalised displacements. The maximum raw displacement seen in training was ~0.15 units. So:
```
RMSE (normalised) ≈ sqrt(9.55e-6) ≈ 0.0031
RMSE (physical)   ≈ 0.0031 × 0.15 ≈ 0.00046 units
```
The network predicts collision corrections to within ~0.0005 units on average — well below the `collision_margin` of 0.1 units.

---

## 11. File-by-file reference

```
guidewire_simulation/
│
├── pyproject.toml           Poetry project: deps, scripts, build config
├── config.yaml              All simulation + dataset + training hyperparameters
├── EXPLANATION.md           This file
├── README.md                Quick-start guide
│
├── guidewire_sim/           Core simulation package
│   ├── math_utils.py        Quaternion ops, Darboux vector, random unit quat
│   ├── vessel.py            VesselCenterline (closest-point query) + random generator
│   ├── guidewire.py         GuidewireState dataclass — all arrays for one sim
│   ├── simulation.py        Simulation class — owns state + vessel, runs the loop
│   ├── data_logger.py       DataLogger — writes JSONL records to disk
│   ├── visualization.py     matplotlib 3D scene plot + rollout animation
│   └── physics/
│       ├── initialization.py   Build initial state from sphere positions
│       ├── prediction.py       Velocity/orientation integration (Euler step)
│       ├── constraints.py      Stretch + bend-twist PBD solvers
│       ├── collision.py        Centerline-based collision solver
│       └── update.py           Commit predictions; recompute directors
│
├── ml/
│   ├── dataset.py           GuidewireDataset — loads JSONL, normalises
│   ├── model.py             DisplacementMLP — 4-layer 256-unit MLP
│   └── trainer.py           train_model() — Adam, MSE, checkpointing
│
├── scripts/
│   ├── generate_dataset.py  Run N simulations → JSONL (entry: guidewire-generate)
│   ├── train.py             Load dataset → train MLP (entry: guidewire-train)
│   └── visualize_run.py     Animate one rollout (entry: guidewire-visualize)
│
├── tests/
│   └── test_smoke.py        4 tests: quat identity, quat mul, darboux=0, no-NaN sim
│
├── data/
│   └── guidewire_dataset.jsonl    9 500 training records (generated)
│
└── outputs/
    ├── model.pt                    Best checkpoint (torch.save)
    └── model_history.json          Loss curve + final metrics
```

---

## 12. How to run

### Prerequisites
- Python 3.10–3.12
- [Poetry](https://python-poetry.org/docs/#installation)

```bash
cd guidewire_simulation
poetry install          # creates virtualenv, installs all deps
```

### Run all three pipeline stages

```bash
# Stage 1+2: physics smoke test
poetry run python tests/test_smoke.py

# Stage 1+2: generate dataset (50 random vessels, ~3 min)
poetry run guidewire-generate

# Stage 3: train the network
poetry run guidewire-train

# Visualise a rollout (requires matplotlib window)
poetry run guidewire-visualize --seed 0
```

### Tune via config.yaml

All numbers live in `config.yaml`. Key things to change:

| Goal | Change |
|------|--------|
| Harder vessels (tighter) | Lower `vessel.min_radius` toward `sphere_radius` (5.0) |
| More training data | Increase `dataset.num_vessels` or `dataset.steps_per_vessel` |
| Faster training | Lower `training.epochs`; use `training.device: cuda` if GPU available |
| Bigger network | Increase `training.hidden_dim` or `training.num_layers` |
| Add gravity | Set `simulation.gravity: [0.0, -9.8, 0.0]` |
