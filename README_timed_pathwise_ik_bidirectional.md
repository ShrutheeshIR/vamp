# Branch `timed-pathwise-ik-bidirectional`

The timed pathwise-IK planner (`TaskSpaceRRTC` in
`src/impl/vamp/planning/planners/task_space_rrtc.hh`) with one joint metric, a
backward tree (RRT-Connect), and the timing fixes found on the RB-Y1 Nymeria
windows.

**Base:** branch `so2-rby1-timed` at `d5c2b56` ("added sphere tsr", on top of
`c16ad23` "Timed planner: ..."). Everything below is relative to that commit.
That includes the uncommitted work that was in the `so2-rby1-timed` checkout
on 2026-12-23, when this tree was copied: the regenerated `rby1_tool.hh`,
`resolve_passes` and the step box.

**Python wrapper:** it is not in this repo. It is
`diffik-benchmark/src/diffik_benchmark/methods/vamp_curve_rrtc_unified.py`
(method `vamp_curve_rrtc_unified`), and it raises if a removed option is set.

`REMOVED.md` lists every option that was taken out, why, and where its code
still lives.

## What changed

### One joint metric W

- `TaskSpaceRRTCSettings::joint_weights` is the run's single metric. It is
  normally w_j = 1 / v_j, the joint's speed limit, so a distance is the time a
  move takes at full speed.
- The nearest-neighbour search, the step length (`range`) and the walk all
  measure in W. `nn_joint_weights` is removed.
- The projection uses the same W through `ConstraintSettings::metric_weights`,
  which the wrapper sets to the same values. Both the drift guards and the
  stacked step use it.
- The stacked step solves min |dq|_W, with column scale
  s_j = (1 / w_j) / rms(1 / w). This replaces `proj_step_scale`.
- No joint is guessed to be the base from its weight. The old
  `weight < 0.5` fallback is gone.

### Base

- `base_joints` (was `base_step_joints`) names the planar base's x and y.
- These joints have no real bounds, so a random sample carries no base and
  they are left out of the nearest-neighbour metric.
- The base takes its own step:
  - each node keeps a radius, starting at `base_step_min`;
  - a failed projection multiplies it by `base_step_grow`, up to
    `base_step_max`.
- The log-uniform base-step mode is removed.

### Choosing which node to grow from

- **Band** (`band_r0`, `band_T`, `band_cap`, `band_cands`, `band_bin_uniform`;
  restored):
  - the nn extend parent is the nearest of up to `band_cands` tree nodes within
    a t radius behind the frontier;
  - the radius is r = min(band_cap, band_r0 · 2^(stall / band_T)), where stall
    is the number of iterations since the frontier last advanced; it resets
    when the frontier advances;
  - the pick uses the tree's own metric (W without the base, plus the t
    weight).

  The radius formula is a placeholder and is to be replaced.
- **`nn_lateness`** (new): a node's lateness, in seconds, is added to its
  nearest-neighbour distance (in the kd-tree and in the band's pick). Lateness
  is the node's time minus its window's early edge, so a late parent, which
  has little time left for its next step, is picked less.
- **kd-tree** (`nn/kdtree.hh`): `insert` takes an optional per-point penalty,
  which is added to the point's distance. Pruning stays exact, and with 0 the
  results are bit-identical.
- **`slack_frontier`** (was part of `unified_time_metric`): the frontier
  extend starts from the highest-t node whose lateness is below
  0.5 · time_tol.

### Backward tree (`backward_tree`, new)

The second tree of RRT-Connect, grown backward in time from t = 1. It is a
second `Tree` instance that runs the forward tree's operations on a negated
clock, with one connect step for both directions.

- **Roots** (on the `ik_rate` fraction of iterations, while there are fewer
  than `ik_pool_size`; the wrapper's `backward_ik_rate` sets `ik_rate`): a random sample at t = 1, with its base at
  `backward_base_xy`, projected onto the curve and the CoM constraint. It is
  kept if it is in bounds and collision-free.
- **Backward clock:** each node keeps the latest arrival that still reaches
  its root in time: tau = min(due + limit, tau_parent − travel). A node is
  refused below the window's early edge.
- **Connect:** after every walk, follow the other tree's nearest chain toward
  t = 1, one step per chain node, with the joints moving at most `range` (in W)
  toward the chain's posture. The trees join when a step reaches a chain node
  no later than that node's latest arrival.
- **Retiming on a join:** the backward part is retimed forward, using each
  edge's stored travel time (`Tree::travel`).
- `backward_log` prints one line per connect attempt.

### Walk

- **Walk arrival** (`walk_travel_arrival`; now always on, no setting): a walk
  node arrives at max(early edge, min(offset time, parent time + travel)).
- **`walk_aim_fraction` and `walk_aim_decay`** (new):
  - every walk step after an extend also moves the non-base joints part of the
    way toward that extend's random sample;
  - at walk step n the fraction is walk_aim_fraction · exp(−n / walk_aim_decay),
    and each (cos, sin) yaw pair is renormalized;
  - walks without an extend before them are not aimed;
  - 0, the default, turns it off.

### Timing

- **Travel time of a step:** a step's travel time is measured along the path
  the local planner actually traced, its projected lanes. The straight
  distance between the step's two ends is a lower bound. This needs
  `LocalPlanner::last_trace` (new in `constraints/local_planner.hh`). It is
  used for walk times and earliest arrivals.
- **Late cap:** a node's time is capped at due + `time_clamp_limit`.
- **`time_early_margin`:** a node is placed no earlier than
  due − time_tol + time_early_margin.

### Projection

- **`ConstraintSettings::resolve_passes`:** with the stacked step, joints that
  hit a limit or the step box are clamped, held, and the step is solved again
  for the free joints.
- **Step box:** set with `ConstraintSet::set_step_box`.
- The steer accepts a time budget (`set_time_budget`) for timed planning.

### Python bindings (`bindings/python/`)

- `curve_steer(..., time_budget=-1)`.
- The steer's info includes the winning lane's `endpoint` and `travel_start`.
- `walk_aim_fraction`, `walk_aim_decay`, `backward_tree`, `nn_lateness`,
  `slack_frontier` and the band settings are exposed on
  `TaskSpaceRRTCSettings`.
- Diagnostics tail: marker 7777772, then 81 counts.

### Removed

See `REMOVED.md`. In short:
- arm-reach heuristics;
- the base guide;
- choose-parent and rewire;
- `nn_nonearly_penalty`, `nn_late_gate`, `reparent_attempts`,
  `frontier_skip_late`, `time_offset_cap`, `time_step_fit`;
- `band_log_uniform`, `speed_box`, `walk_dt`;
- the hardcoded base weight (`kBaseWeight`) projection kernels;
- `drift_scale`, `drift_floor`, `proj_step_scale`;
- RB-Y1-only diagnostics.

## Results so far

All runs use one seed and the planner only, with no scorer unless noted.
Timing is checked at ±0.1 s per waypoint on the window's own clock.

These settings are the ones the wrapper passes:

| Setting | Value |
|---|---|
| `range` | 0.15 |
| `walk_aim_fraction` / `walk_aim_decay` | 0.1 / 10 |
| `band_r0` / `band_T` | 0.005 / 50 |
| `backward_tree`, `nn_lateness`, `slack_frontier` | on |
| `time_clamp_limit` | 0.09 |

| Set | `band_cap` | Iterations / samples | Solved |
|---|---|---|---|
| 250 certified windows | 0.2 | 80k / default | 206 / 250 |
| 250 certified windows | 0.1 | 150k / 500k | 219 / 250 |
| 1269 windows the greedy certifier could not certify | 0.1 | 100k / 200k | 401 / 1269 |

In every run, all solved plans are within ±0.1 s except one waypoint in one
window of the 1269 set.

## Known issues

- **Lost solutions after planning.** The wrapper fills in points between
  planner nodes with `interpolate_curve_path`, which rebuilds each gap by
  bisection and projection, not along the path the planner traced. In some
  solved windows the rebuilt points hit a collision in one gap. In the 1269
  set, 34 windows ended with this error; the 3 windows checked failed this
  way. The planner times are then dropped and the wrapper
  raises "timed plan without usable planner times".
- **Planner output.** The planner does not return the traced points of its
  edges, only the node states.
- **Band formula.** r = r0 · 2^(stall / T) is a placeholder.
