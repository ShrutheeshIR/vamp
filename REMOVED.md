# vamp-unified: one joint metric W, and what was removed

`vamp-unified` is a plain copy of `../vamp` (branch `so2-rby1-timed`, with its
uncommitted changes, 2026-12-23), without `.git` and build folders. The
original tree is untouched: every removed feature below is still there.
Python wrapper for this build:
`diffik-benchmark/src/diffik_benchmark/methods/vamp_curve_rrtc_unified.py`
(method `vamp_curve_rrtc_unified`; it raises if a removed option is set).

## What changed

- **One joint metric W** (normally w_j = 1 / v_j, the joint's speed limit):
  - planner: `TaskSpaceRRTCSettings.joint_weights` is the nearest-neighbour
    metric too (`nn_joint_weights` removed), the step length and the walk;
  - projection: `ConstraintSettings.metric_weights` (same values, set by the
    wrapper) drives the drift guards and the stacked step, whose column
    scale is derived from it: s_j = (1 / w_j) / rms(1 / w)
    (`proj_step_scale` removed; the rms keeps the damping where it was).
- **The base has no real bounds, so a sample carries no base.**
  `base_joints` (was `base_step_joints`) names base x, y; they are left out of
  the nearest-neighbour metric, and the base takes its own step: per-node
  radius r, starting at `base_step_min`, x `base_step_grow` on a failed
  projection, capped at `base_step_max` (dynamic-domain style). Needs
  `t_step_cap > 0`. The step length handed to the steer (drift guard) now
  counts the base's move in W.
- No joint is ever guessed to be the base from its weight (the old
  `joint_weight < 0.5` fallback flipped under 1 / v weights).
- `slack_frontier` (was part of `unified_time_metric`): the frontier
  attempt starts from the highest-t node with lateness < 0.5 time_tol.
- Diagnostics tail: marker 7777772, then 81 counts (reach counters gone).

Deferred: the projection damping (fixed 1e-4 in the kernels) stays on the
rms-normalised scale; revisit if the rms is dropped or rows are normalised.
Kept on purpose: `parameter_weight` / `nn_parameter_weight` (t weight,
unchanged), `walk_advance_t_only`, `time_early_margin`, discretisation
(trace, collision resolution, stall check) in raw joint units.

## Removed

**First to bring back if the clean planner does not work:**

| What | Where the code is |
|---|---|
| Base guide: `guide_t/x/y/joints/gain`, `guide_yaw(_joint)`, `guide_explore(_fraction)`, `guide_walk_fraction`, `guide_explore_radius` | `diffik-benchmark/cluster/vamp_patches/base-guide.patch` ("the patch that helped"; it also holds `time_step_fit`, `time_early_margin`) |
| `parent_k`, `rewire` (choose parent / rewire by arrival time) | `cluster/vamp_patches/planner-study.patch` |
| `nn_nonearly_penalty` | only in `../vamp` (current tree), no patch file |

**Also removed:**

| What | Why |
|---|---|
| `reach_t/xy/radius/joints/margin`, `reach_reject`, `dead_speed`, `reach_sample_fraction`, `reach_sample_radius` | arm-reach heuristics (`sampling-bias.patch`) |
| `nn_late_gate`, `reparent_attempts`, `frontier_skip_late`, `time_offset_cap`, `time_step_fit` | lineage / timing experiments |
| `band_log_uniform` | band radius drawn log-uniformly; not used (the rest of the band was restored 2026-12-24, below) |
| `speed_box`, `speed_box_scale`, `walk_dt` | planner-study P1 / P2 (`planner-study.patch`) |
| base step log-uniform mode (`base_step_grow <= 1`) | superseded by the per-node radius |
| `nn_joint_weights`, `unified_time_metric` (additive time score in NN, base dropped from NN only with the base step) | superseded by the one metric W |
| `ProjMethod.InnerLMBaseWeighted`, `BoundedLSBaseWeighted` (cricket `kBaseWeight` kernels; the generated `*_basew` kernels were also deleted from `rby1_tool.hh` on 2026-12-25; cricket's `codegen.cc` still emits them on regeneration), `scripts/cpp/base_weight_projection_test.cc` | hardcoded base weight |
| `ConstraintSettings.drift_scale`, `drift_floor`, `proj_step_scale` | experiments / derived from W now |
| RB-Y1 torso-cell census, `j < 4` base/arm NN split, wrist-joint (16, 23) refusal log | RB-Y1-specific diagnostics |

## Restored (2026-12-23)

- `walk_travel_arrival`: restored as the planner's only behaviour (no setting). A walk node arrives at
  max(due - time_tol + time_early_margin, min(offset time, parent's time + travel)), then the usual clamp / refusal.
  Why: on s471 the old build without it stalls at waypoint 695 (43,336 clock refusals); with it, it solves. In the
  new build without it, walk nodes sat at a median +0.079 s later than their earliest arrival (1.2% at earliest).

## Restored (2026-12-24)

- The band (`band_r0`, `band_T`, `band_cap`, `band_cands`, `band_bin_uniform`): the nearest-node attempt picks its parent among
  the tree nodes within a t radius behind the frontier, the radius growing as band_r0 * 2^(stall / band_T) (the placeholder
  formula, still to be replaced) up to band_cap; its sample's t is drawn in [t_front - radius, t_front + band_r0]. The pick uses
  the nearest-neighbor tree's own metric (W joints without the base, plus the t weight), not the old additive time score.
  Relative t (t_step_cap) still sets the step's target t. Why: on s681 without it, nearest-node parents sat as far back
  before the stall as during it (median 28 vs 24 waypoints behind), side branches 20-140 waypoints back got 96 growth
  iterations in 20,000, and the tree never held the posture the pre-check chain uses past the wall.
