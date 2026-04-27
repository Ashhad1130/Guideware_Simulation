# Guidewire Simulation — Algorithm Walkthrough (with code)

This document walks through the **simulation algorithm end-to-end** alongside the
actual Python source. It complements `EXPLANATION.md` (which is more theoretical)
by anchoring every step to the function that implements it.

> Convention: all quaternions are stored as `[x, y, z, w]` (w = scalar part),
> matching `BulletSharp.Math` from the original Unity/C# code.

---

## 0. The big picture

The pipeline has three stages:

```
   ┌──────────────────────┐    ┌────────────────────────┐    ┌─────────────────────┐
   │  Random vessel gen   │ →  │  PBD/Cosserat sim loop │ →  │  Train MLP on logs  │
   │  (vessel.py)         │    │  (simulation.py)       │    │  (ml/trainer.py)    │
   └──────────────────────┘    └────────────────────────┘    └─────────────────────┘
```

For one frame the simulation loop is:

```
              ┌──── snapshot predictions (ML input) ────┐
              │                                          │
              ▼                                          │
  ┌─────────────────────┐                                │
  │ constraint solving  │  10 iterations of               │
  │   • stretch         │  stretch + bend-twist + collision
  │   • bend-twist      │                                │
  │   • collision       │                                │
  └─────────────────────┘                                │
              │                                          │
              ▼                                          │
  ┌─────────────────────┐                                │
  │ update              │  v ← (p_pred − p)/dt · damp    │
  │                     │  p ← p_pred                    │
  │                     │  ω ← Im(2/dt · q̄ · q_pred)    │
  │                     │  q ← q_pred ; refresh directors│
  └─────────────────────┘                                │
              │                                          │
              ▼                                          │
  ┌─────────────────────┐                                │
  │ prediction          │  v ← v + dt·M⁻¹·F              │
  │ (Euler integration) │  p_pred ← p + dt·v             │
  │                     │  ω ← ω + dt·I⁻¹(τ − ω×Iω)     │
  │                     │  q_pred ← q + 0.5·dt·q·embed(ω)│
  └─────────────────────┘                                │
              │                                          │
              └─────────► log (pre, disp, post) ─────────┘
```

The driving function is [`Simulation.step`](guidewire_sim/simulation.py#L90-L103):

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

---

## 1. State container

A guidewire = `N` spheres + `N−1` cylinders. All arrays are stored in
[`GuidewireState`](guidewire_sim/guidewire.py#L14-L48):

```python
@dataclass
class GuidewireState:
    sphere_positions: np.ndarray              # (N, 3)
    sphere_velocities: np.ndarray             # (N, 3)
    sphere_inverse_masses: np.ndarray         # (N,)
    sphere_external_forces: np.ndarray        # (N, 3)
    sphere_position_predictions: np.ndarray   # (N, 3)

    cylinder_positions: np.ndarray            # (M, 3) midpoints, M = N−1
    cylinder_orientations: np.ndarray         # (M, 4) unit quats
    cylinder_orientation_predictions: np.ndarray  # (M, 4)
    cylinder_angular_velocities: np.ndarray   # (M, 3)
    cylinder_scalar_weights: np.ndarray       # (M,) σ — inertia weights
    cylinder_external_torques: np.ndarray     # (M, 3)

    discrete_rest_darboux_vectors: np.ndarray # (M−1, 3)
    inertia_tensor: np.ndarray                # (3, 3)
    inverse_inertia_tensor: np.ndarray        # (3, 3)

    directors: np.ndarray                     # (3, M, 3) — d1, d2, d3 per cylinder
    last_displacement_vectors: np.ndarray     # (N, 3) — collision corrections
```

---

## 2. Initialization — [`physics/initialization.py`](guidewire_sim/physics/initialization.py)

Two helpers build a fresh state:

```python
def build_straight_rod(num_spheres, rod_length, origin=(0,0,0), axis=(0,0,1)):
    axis = axis / np.linalg.norm(axis)
    return origin + np.arange(num_spheres)[:, None] * rod_length * axis[None, :]

def initialize_state(sphere_positions, material_density, material_radius, rod_element_length):
    n = sphere_positions.shape[0]
    m = n - 1
    cylinder_positions = 0.5 * (sphere_positions[:-1] + sphere_positions[1:])
    cylinder_orientations = np.tile(quat_identity(), (m, 1))     # all q = (0,0,0,1)
    rest_darboux = np.zeros((m - 1, 3))                          # straight → Ω⁰ = 0

    # CoRdE inertia tensor for a circular cross-section
    r2 = material_radius ** 2
    it = np.diag([material_density*np.pi*r2/4,                    # I₁₁
                  material_density*np.pi*r2/4,                    # I₂₂
                  material_density*np.pi*r2/2])                   # I₃₃

    directors = np.zeros((3, m, 3))
    directors[0,:] = [1,0,0]; directors[1,:] = [0,1,0]; directors[2,:] = [0,0,1]
    ...
```

Key choices:

| Field | Initial value | Reason |
|------|---------------|--------|
| `cylinder_orientations` | identity quat for all M | rod starts straight along world z |
| `discrete_rest_darboux_vectors` | all zeros | a straight rod has no curvature |
| `inertia_tensor` | `diag(ρπr²/4, ρπr²/4, ρπr²/2)` | CoRdE paper, circular cross-section |
| `directors` | `(e₁, e₂, e₃)` per cylinder | reset to world basis |

---

## 3. Prediction — [`physics/prediction.py`](guidewire_sim/physics/prediction.py)

Symplectic Euler step that produces *predicted* positions and orientations.
External forces and torques are integrated; constraints come later.

```python
def predict(state: GuidewireState, dt: float) -> None:
    # Translational
    state.sphere_velocities += dt * state.sphere_inverse_masses[:, None] * state.sphere_external_forces
    state.sphere_position_predictions = state.sphere_positions + dt * state.sphere_velocities

    # Rotational: ω ← ω + dt · I⁻¹·(τ − ω × Iω)
    Iw  = state.cylinder_angular_velocities @ state.inertia_tensor.T
    wXIw = np.cross(state.cylinder_angular_velocities, Iw)
    tau  = state.cylinder_external_torques - wXIw
    dw   = (tau @ state.inverse_inertia_tensor.T) * dt
    state.cylinder_angular_velocities += dw

    # Quaternion integration: q_pred ← normalize( q + 0.5·dt · q ⊗ embed(ω) )
    for i in range(state.num_cylinders):
        qw = quat_mul(state.cylinder_orientations[i],
                      embedded_vector(state.cylinder_angular_velocities[i]))
        state.cylinder_orientation_predictions[i] = quat_normalize(
            state.cylinder_orientations[i] + 0.5 * dt * qw
        )
```

Why predict *before* solving constraints? This is the **XPBD pattern**: integrate
forces freely, then project the unconstrained predictions back onto the constraint
manifold. This decouples the integrator from the solver and is unconditionally
stable.

---

## 4. Constraint solving (10 iterations per frame)

For each of `constraint_solver_steps` iterations the loop runs three solvers in
order:

```python
# Simulation._constraint_solving_step
for s in range(cfg.constraint_solver_steps):
    if cfg.solve_stretch:        solve_stretch_constraints(...)
    if cfg.solve_bend_twist:     solve_bend_twist_constraints(...)
    if cfg.solve_collision:      solve_collision_constraints(..., solver_step=s,
                                                              total_solver_steps=cfg.constraint_solver_steps)
```

### 4a. Stretch constraint — [`physics/constraints.py`](guidewire_sim/physics/constraints.py)

Constraint: `(1/l)·(p_{i+1} − p_i) − d₃(q_i) = 0`. The third director `d₃` of the
cylinder must align with the unit segment vector.

```python
def _solve_stretch_one(p1, p2, q, e3, l, w1=1.0, w2=1.0, inertia_weight=1.0):
    third_director = imaginary_part(quat_mul(quat_mul(q, e3), quat_conjugate(q)))
    denom  = w1 + w2 + 4.0 * inertia_weight * l * l
    factor = (1.0 / l) * (p2 - p1) - third_director
    embedded = embedded_vector(factor)

    dp1 =  w1 * l * factor / denom
    dp2 = -w2 * l * factor / denom
    q_factor = 2.0 * inertia_weight * l * l / denom
    dq  = q_factor * quat_mul(quat_mul(embedded, q), quat_conjugate(e3))
    return dp1, dp2, dq
```

Each segment writes:

```python
positions[i]      += stretch_stiffness * dp1
positions[i + 1]  += stretch_stiffness * dp2
orientations[i]    = quat_normalize(orientations[i] + stretch_stiffness * dq)
```

### 4b. Bend–twist constraint

Constraint: `Ω_{i,i+1} − sign·Ω⁰_{i,i+1} = 0`, where `Ω = (2/l)·Im(q̄_i · q_{i+1})`
is the **discrete Darboux vector** (encodes bend in two directions + twist).

```python
def _solve_bend_twist_one(q1, q2, rest_darboux, rod_length, iw1=1.0, iw2=1.0):
    denom   = iw1 + iw2
    current = discrete_darboux_vector(q1, q2, rod_length)
    sign    = darboux_sign_factor(current, rest_darboux)
    diff    = current - sign * rest_darboux
    embedded = embedded_vector(diff)

    dq1 =  iw1 * quat_mul(q2, embedded) / denom
    dq2 = -iw2 * quat_mul(q1, embedded) / denom
    return dq1, dq2
```

The `sign` factor (computed in [`darboux_sign_factor`](guidewire_sim/math_utils.py#L64-L68))
resolves the double-cover ambiguity of unit quaternions:

```python
def darboux_sign_factor(current, rest):
    diff = float(np.dot(current - rest, current - rest))
    summ = float(np.dot(current + rest, current + rest))
    return 1.0 if diff <= summ else -1.0
```

### 4c. Collision constraint — [`physics/collision.py`](guidewire_sim/physics/collision.py)

For each sphere project onto the closest centerline segment, compute radial
penetration, push back along the radial normal:

```python
for i in range(n):
    closest, normal, radius_at_point, found = vessel.find_closest(positions[i])
    if not found:
        state.last_displacement_vectors[i] = 0.0
        continue
    radial_dist = float(np.linalg.norm(positions[i] - closest))
    allowed     = max(0.0, radius_at_point - sphere_radius - collision_margin)
    penetration = radial_dist - allowed
    if penetration > 0.0:
        correction = -penetration * normal
        state.last_displacement_vectors[i] = correction
        positions[i] += collision_stiffness * correction
        if solver_step == total_solver_steps - 1:                       # last-iter nudge
            positions[i] += (1.0 - collision_stiffness) * 0.1 * correction
    else:
        state.last_displacement_vectors[i] = 0.0
```

The closest-point query lives on the vessel object —
[`VesselCenterline.find_closest`](guidewire_sim/vessel.py#L28-L64) does the standard
"project onto each polyline segment, take the segment with smallest distance":

```python
a = self.points[:-1]; b = self.points[1:]; ab = b - a
ab_len_sq = np.maximum(np.sum(ab*ab, axis=1), 1e-12)
ap = p - a
t  = np.clip(np.sum(ap*ab, axis=1) / ab_len_sq, 0.0, 1.0)
s  = a + t[:, None] * ab
best = int(np.argmin(np.sum((p - s)**2, axis=1)))
closest = s[best]
normal  = (p - closest) / np.linalg.norm(p - closest)            # outward radial
radius  = self.radii[best] + t[best] * (self.radii[best+1] - self.radii[best])
```

---

## 5. Update — [`physics/update.py`](guidewire_sim/physics/update.py)

After 10 iterations the predictions are physical. Commit them, derive
velocities from the position delta, and rebuild the per-cylinder director basis.

```python
def update_state(state, dt, velocity_damping):
    # Translational velocity from position delta (with damping)
    state.sphere_velocities = (
        (state.sphere_position_predictions - state.sphere_positions) / dt
    ) * velocity_damping
    state.sphere_positions = state.sphere_position_predictions.copy()

    # Angular velocity from quaternion delta:  ω = (2/dt) · Im( q̄ · q_pred )
    factor = 2.0 / dt
    for i in range(state.num_cylinders):
        qu = quat_mul(quat_conjugate(state.cylinder_orientations[i]),
                      state.cylinder_orientation_predictions[i])
        state.cylinder_angular_velocities[i] = factor * imaginary_part(qu)
    state.cylinder_orientations = state.cylinder_orientation_predictions.copy()

    # Refresh material directors  d_a = q · e_a · q̄
    for axis in range(3):
        e = WORLD_BASIS[axis]
        for i in range(state.num_cylinders):
            q = state.cylinder_orientations[i]
            state.directors[axis, i] = imaginary_part(quat_mul(quat_mul(q, e), quat_conjugate(q)))

    state.cylinder_positions = 0.5 * (state.sphere_positions[:-1] + state.sphere_positions[1:])
```

---

## 6. Random vessel generator — [`vessel.py`](guidewire_sim/vessel.py#L75-L113)

Produces a smoothly bending tube with a forward (+z) bias.

```python
def generate_random_vessel(num_control_points=12, segment_length=30.0,
                           min_radius=8.0, max_radius=15.0,
                           curvature_scale=0.3, rng=None):
    rng = rng or np.random.default_rng()
    points = np.zeros((num_control_points, 3))
    heading = np.array([0.0, 0.0, 1.0])
    for i in range(1, num_control_points):
        heading = heading + rng.standard_normal(3) * curvature_scale
        heading = heading / np.linalg.norm(heading)
        if heading[2] < 0.2:                            # forbid U-turns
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

The forward-bias hack (`heading.z >= 0.2`) prevents the random walk from looping
back on itself — a pathological case that would produce degenerate training data.

---

## 7. Data logging — [`data_logger.py`](guidewire_sim/data_logger.py)

Each step the dataset writer records one JSON object:

```python
record = {
    "pre":  pre_positions.tolist(),       # input  (N, 3)
    "disp": disp_vectors.tolist(),        # target (N, 3)  ← collision correction
    "post": final_positions.tolist(),     # ground truth   (N, 3)
    "vessel_points": vessel.points.tolist(),
    "vessel_radii":  vessel.radii.tolist(),
}
```

The driver loop in [`scripts/generate_dataset.py`](scripts/generate_dataset.py#L100-L114):

```python
for step_idx in range(steps_per_vessel):
    pre = sim.last_pre_correction if sim.last_pre_correction is not None \
          else sim.state.sphere_position_predictions.copy()
    sim.step()
    if step_idx < warmup:           # let the wire settle first
        continue
    logger.log_step(
        pre=pre,
        disp=sim.state.last_displacement_vectors,
        post=sim.state.sphere_positions,
        vessel_points=vessel.points,
        vessel_radii=vessel.radii,
    )
```

---

## 8. Neural network training — [`ml/`](ml/)

### Dataset normalization — [`ml/dataset.py`](ml/dataset.py)

```python
self._pos_mean   = self.pre.mean(axis=(0, 1))                     # global mean (3,)
self._pos_std    = self.pre.std(axis=(0, 1)) + 1e-6                # global std  (3,)
self._disp_scale = max(float(np.abs(self.disp).max()), 1.0)        # scalar

def __getitem__(self, idx):
    pre  = (self.pre[idx]  - self._pos_mean) / self._pos_std
    disp =  self.disp[idx] / self._disp_scale
    return torch.tensor(pre.reshape(-1)).float(), torch.tensor(disp.reshape(-1)).float()
```

### Model — [`ml/model.py`](ml/model.py)

Plain MLP: `Linear → ReLU → Linear → ReLU → … → Linear`.

```python
class DisplacementMLP(nn.Module):
    def __init__(self, input_dim, output_dim, hidden_dim=256, num_layers=4):
        super().__init__()
        layers = [nn.Linear(input_dim, hidden_dim), nn.ReLU()]
        for _ in range(num_layers - 2):
            layers += [nn.Linear(hidden_dim, hidden_dim), nn.ReLU()]
        layers += [nn.Linear(hidden_dim, output_dim)]
        self.net = nn.Sequential(*layers)
```

### Training loop — [`ml/trainer.py`](ml/trainer.py)

Adam + MSE, best-checkpoint-by-val-loss. `_run_epoch` doubles as both training
and validation pass (just toggle `opt`):

```python
for epoch in range(1, cfg.epochs + 1):
    model.train();   train_loss = _run_epoch(model, train_loader, loss_fn, device, opt)
    model.eval()
    with torch.no_grad():
        val_loss = _run_epoch(model, val_loader,   loss_fn, device, None)
    if val_loss < best_val:
        best_val = val_loss
        torch.save({"model_state": model.state_dict(),
                    "config": cfg.__dict__,
                    "dataset_stats": dataset.stats,
                    "input_dim": dataset.input_dim,
                    "output_dim": dataset.output_dim}, cfg.checkpoint)
```

---

## 9. End-to-end run

The full pipeline as run in this session:

| Stage | Command | Result |
|-------|---------|--------|
| smoke tests | `python tests/test_smoke.py` | ✅ 4/4 pass |
| pytest | `python -m pytest tests/` | ✅ 4/4 pass |
| existing dataset | `data/guidewire_dataset.jsonl` | 9 500 records, max disp ≈ 0.55, 84 % nonzero |
| existing model | `outputs/model.pt` | best val MSE = 9.55 × 10⁻⁶ (30 epochs) |
| inference check | 100 samples, predict displacement | mean abs err ≈ 0.002, max ≈ 0.014 |

Single-vessel sanity (seed=0, 50 steps, push +z 40 N):

```
Rod element lengths after 50 steps:
  min/mean/max: 8.32 / 10.48 / 13.36   (nominal 10.0)
Containment violations >0.5 units: 0 / 20
Any NaNs: False
```

So the simulator is numerically stable, stays inside the vessel, and the trained
model reconstructs displacements at sub-centimetre accuracy.

---

## 10. Issues found while reviewing the code

These don't break the pipeline but they materially affect the *quality* of the
ML target. Each is in scope to fix.

### 10.1 `last_displacement_vectors` records the **last** solver iteration, not the first

[`collision.py:47`](guidewire_sim/physics/collision.py#L47) overwrites
`state.last_displacement_vectors[i]` on every solver iteration. By iteration 10
the wire has already mostly converged, so `disp` is near zero — that's why the
existing dataset has **15 % of samples with disp = 0** and a mean per-sample
max of only ~0.008.

The docstring even says "populated with the full corrective vector on the
**first** solver step" — but the code doesn't gate on `solver_step == 0`.
**Fix:** only assign when `solver_step == 0`.

### 10.2 Off-by-one timing in `generate_dataset.py`

[`scripts/generate_dataset.py:101`](scripts/generate_dataset.py#L101) reads
`sim.last_pre_correction` **before** calling `sim.step()`. But `sim.step()`
sets `last_pre_correction` *at the start* of the step. Result:

- `pre` = predictions from step **N − 1**
- `disp` and `post` = corrections from step **N**

So input/target are off by one frame. **Fix:** capture `pre` *after* `sim.step()`
returns.

### 10.3 `disp_scale = max(np.abs(disp).max(), 1.0)` clamps normalisation away

In [`ml/dataset.py:47`](ml/dataset.py#L47), if the dataset's max displacement is
< 1.0 (it currently is — about 0.55), the `max(…, 1.0)` clamp returns 1.0 and
the targets are **not** actually normalised. The trained checkpoint already shows
`dataset_stats.disp_scale = 1.0`. The reported MSE of ~10⁻⁵ is misleadingly
small because of this. **Fix:** drop the `max(…, 1.0)` and use a tiny epsilon
floor (`max(disp_max, 1e-6)`).

### 10.4 Initial directors don't match the seeded rod tangent

[`initialization.py:43-46`](guidewire_sim/physics/initialization.py#L43-L46)
hard-codes the directors to the world basis (`d₃ = (0,0,1)`), but
[`Simulation.__init__`](guidewire_sim/simulation.py#L51-L63) seeds the rod along
the **vessel's start tangent**, which is generally not exactly +z. On the first
constraint pass the stretch term has to fight that mismatch. **Fix:** build the
initial cylinder quaternions from the rod tangent (e.g. quaternion that rotates
`e₃` onto the seed direction) and rebuild rest darboux + directors from those.

### 10.5 Gravity accumulates each step

[`simulation.py:95-96`](guidewire_sim/simulation.py#L95-L96):

```python
if np.any(self._gravity != 0.0):
    self.state.sphere_external_forces[:] += self._gravity
```

Adds gravity to existing forces every step — so after K steps the gravity
contribution is K × g. (Not triggered today because the default `gravity` is
zero.) **Fix:** apply gravity inside `predict()` as an instantaneous acceleration,
or zero `external_forces` at the top of the step before adding gravity and
re-applying user forces.

### 10.6 Minor / cosmetic
- [`collision.py:45`](guidewire_sim/physics/collision.py#L45): `np.dot(normal, normal) > 1e-10` is dead code — `find_closest` always returns a unit normal.
- [`simulation.py:5`](guidewire_sim/simulation.py#L5): unused `field` and `Optional` imports.
- [`data_logger.py:3-4`](guidewire_sim/data_logger.py#L3-L4): unused `Optional` import (it *is* used, so this one is fine).

---

## 11. TL;DR

The simulator runs end-to-end without crashing, the smoke tests pass, the wire
is stable inside the vessel, and the trained MLP fits the targets it was given.
But three logic bugs (10.1, 10.2, 10.3) mean the *targets* themselves under-
represent the real per-frame collision response — the published 9.55 × 10⁻⁶ val
loss is partly an artefact of `disp_scale = 1.0` and a mostly-zero target field,
not a faithful measurement of how well the network learned collision physics.
Fixing those three is the highest-leverage next step before adding a GNN or
larger network.
