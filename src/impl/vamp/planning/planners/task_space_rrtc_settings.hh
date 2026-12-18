#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <vamp/planning/planners/rrtc_settings.hh>

namespace vamp::planning
{
    // The settings of the task-space RRT-Connect: those of RRTC (the longest extension `range`, which bounds both an exploration
    // step toward a random sample and a goal-directed step toward the region; max_iterations; max_samples; nn_epsilon) and
    // what is specific to planning toward a region. RRTC's settings for the two trees it grows from a start and a goal
    // configuration (dynamic_domain, radius, alpha, min_radius, balance, tree_ratio, start_tree_first) are not used.
    struct TaskSpaceRRTCSettings : RRTCSettings
    {
        // RRTC's dynamic domain, off by default here (RRTCSettings turns it on): a node whose extensions toward samples
        // failed only accepts samples within its own radius (`radius` after the first failure, shrinking by (1 - alpha)
        // per failure down to `min_radius`, growing by (1 + alpha) per success), in the planner's metric.
        TaskSpaceRRTCSettings()
        {
            dynamic_domain = false;
        }

        // Steps taken by the goal-directed walk that follows each exploration step.
        std::size_t max_greedy_steps = 20;

        // Optional, off by default: the longest step of the goal-directed walk, if it should differ from the
        // exploration `range`. 0 uses `range`. Near obstacles a long walk step can jump over the narrow way to the
        // region (the straight segment of a step is checked, not the way between steps), so a smaller walk step
        // follows it more closely.
        float walk_range = 0.;

        // Optional, off by default: interleave IK with planning. On this fraction of the iterations (0 turns it
        // off; 0.01 is every hundredth), a random sample is projected onto the region (a full projection, with the
        // region's own method and iteration limit: a bounded least-squares method and 100+ iterations work well),
        // and a collision-free result becomes the root of a goal tree, up to `ik_pool_size` roots. On the same
        // iterations the goal tree is extended toward a random sample, and new nodes of either tree are connected to
        // the nearest node of the other, as in RRT-Connect. Meeting solves the problem. This helps when the region is
        // hard to walk into, e.g. a pose in a tight space.
        float ik_rate = 0.F;
        std::size_t ik_pool_size = 100;

        // Project every random sample onto the manifold (lp.project) before the nearest-neighbor query and the
        // extension toward it, instead of leaving it for the extension's projection. A sample that does not project
        // costs its iteration. For planning in a Space whose states carry a curve parameter (CurveSpace), where a
        // sample has to be on the curve at its own parameter for "nearest" to mean "nearest on the curve". Only
        // constrained (projecting) local planners project.
        bool project_samples = false;

        // For a Space with a curve parameter t: the weight of t in the metric of the run, in rad per unit of t (the
        // joints' distance is in rad). The nearest-neighbor tree measures distances as sqrt(|dq|^2 + (w dt)^2), and
        // `range` bounds a step in that metric. With the goal-directed walk heading for t = 1, a larger weight makes t
        // advance more slowly per step (about range / w when far from the goal), a smaller one faster. 0 (the default)
        // is 1 / the number of joints: the whole curve costs as much as one joint's rad on average.
        float parameter_weight = 0.;

        // For a Space with a curve parameter t: the weight of t in the nearest-neighbor query alone, in rad per unit of t.
        // Negative (the default) is the same as parameter_weight. The step length and the goal walk always measure with
        // parameter_weight, so a large parameter_weight keeps a step close to the curve while a small nn_parameter_weight lets a
        // random sample pick the node with the most similar joints at any t, not the node nearest in t (with a large weight,
        // samples ahead of the tree all extend its frontier).
        float nn_parameter_weight = -1.F;

        // For a Space with a curve parameter t: if positive, an exploration step is decoupled. The joints move toward the sample by
        // at most `range` (measured in the joints alone, the joint weights but no t), and t moves toward the sample's t by at most
        // this much, instead of every coordinate moving the same fraction of the way (range / distance). 0 (the default) keeps
        // the shared fraction. The goal-directed walk is unchanged.
        float t_step_cap = 0.F;
        // Off by default: when the plan does not solve, return the path to the node with the highest t in the result (solved stays false)
        bool return_partial = false;

        // Off by default (empty): the sorted t of the reference waypoints; no extension and no walk step then advances t past the next one: a step that would cross
        // it is cut at exactly that t, so every chain of nodes has a node (on the band) at each waypoint it passes. The goal then counts as reached only at the end
        // of the curve (t >= 1 - 1e-5).
        std::vector<float> stop_waypoints;

        // Timing, off when joint_speed is empty. Every node gets an arrival time tau (s). A new node's tau is
        // due(t) + offset, with due() the piecewise-linear schedule through (due_t[k], due_s[k]) and offset in
        // [-time_tol, +time_tol]: one offset is drawn per exploration step (shared by its two attempts), and a
        // goal-directed walk keeps the offset of the node it starts from. A node is added only if the robot can
        // travel from its parent in tau - tau_parent: the joint_speed[j] (per state joint; the yaw of a (cos, sin)
        // pair at joint_speed[offset] in its angle) times (1 + time_margin) bounds the travel.
        std::vector<float> joint_speed;
        std::vector<float> due_t;   // sorted curve parameters of the schedule's knots (start 0, end 1)
        std::vector<float> due_s;   // the schedule's times at due_t (s)
        float time_tol = 0.F;
        float time_margin = 0.F;
        std::uint32_t time_seed = 3266489917U;
        // The offsets start at the early edge, -time_tol, and the range [-time_tol, -time_tol + w] widens toward +time_tol with
        // the iterations the frontier's t has stalled: w = 2 time_tol min(1, stall / time_T). Early nodes leave their
        // children slack, so the frontier starts early.
        float time_T = 200.F;
        // Diagnostics: print one line to stderr ("TIMELOG ...") for every edge refused for time, with the parent's t, its lag
        // L_p = tau_parent - due(t_parent), the schedule's gap due(t_c) - due(t_parent), the travel and the child's t.
        bool time_log = false;
        // Diagnostics: a node whose arrival would be clamped up to the parent's earliest time is refused instead (time_clamp false).
        bool time_clamp = true;
        // A node whose earliest arrival is past due(t_c) + this is refused; a node within it is clamped up to that arrival.
        // Negative (the default) is time_tol. 0 clamps only within the child's own due time.
        float time_clamp_limit = -1.F;
        // The joints of the planar base's x and y (indices into the state) for the base's own step. Empty: the joints with a metric weight below 0.5.
        std::vector<std::size_t> base_step_joints;

        // Off by default (1 keeps every node): the goal-directed walk adds every node it creates to the path
        // structure (so a solution path stays continuous), but only this fraction of them to the nearest-neighbor tree, which
        // is the part `max_samples` bounds. After a walk ends, node k of its n nodes is kept with probability
        // min(1, 2 f k / (n + 1)) (later nodes more likely) and the last is always kept. The buffer holds every node
        // (up to 2 / f x max_samples).
        float walk_keep_fraction = 1.F;

        // Off by default: every iteration makes two extension attempts toward the same random sample. The first
        // starts at the frontier (the node with the highest t, no nearest-neighbor query), the second at the nearest node
        // as usual (set nn_parameter_weight small for the nearest in the joints alone). Needs t_step_cap > 0 (the decoupled
        // step), since the frontier's distance to the sample is not measured. Each successful attempt is followed by a walk.
        bool frontier_attempt = false;

        // Off by default (1). Timed only: the nearest-node attempt compares candidates by their squared metric distance, times
        // this factor when the candidate is not early by the schedule (late by > -0.01 s). A factor above 1 makes an early
        // candidate win unless a non-early one is much closer. Off reproduces the plain metric choice.
        float nn_nonearly_penalty = 1.F;

        // Off by default (1e30). Timed only: the nearest-node attempt skips any candidate whose parent is late by more than this
        // (seconds; 0 = parents must be on time or early). If no candidate passes, the frontier node is used as before.
        float nn_late_gate = 1e30F;

        // Off by default. Timed only: a walk node (a continuation of an accepted attempt) arrives at the earlier of its
        // offset-based time and the parent's time plus travel, floored at due - time_tol (the window's lower edge), instead of
        // inheriting the parent's offset.
        bool walk_travel_arrival = false;

        // Off by default (1e30). Timed only: the time offset drawn per iteration is capped from above at this value (seconds), so a
        // node cannot be placed later than due(t) + cap. The window widens upward while the frontier stalls, so this stops late nodes.
        float time_offset_cap = 1e30F;

        // Diagnostics (lineage analysis, 0 = off). Timed only: TIMELOGQ prints every non-walk refused edge in iterations
        // [tree_dump_iter - 1000, tree_dump_iter) with its parent index and tree size, and at iteration tree_dump_iter the
        // whole tree is printed (TREENODE idx parent t tau due cfg..., then TREEEND).
        std::size_t tree_dump_iter = 0;

        // Experiment (lineage, 0 = off). Timed only: when the time window cuts a refused step's chain, the extension is retried
        // from ancestors of its start at depths 1, 2, 3, 5, 8, 13, 21, 32 (nearest first), at most this many attempts. The
        // first attempt that reaches the target on time is kept; the cut chain's nodes stay in the tree as before.
        std::size_t reparent_attempts = 0;

        // Off by default (1e30). Timed only: the frontier attempt is skipped on an iteration whose frontier node is late by at
        // least this many seconds. Saves the attempt; the tree is unchanged by the skip itself.
        float frontier_skip_late = 1e30F;

        // Off by default (0): an adaptive t window for the nearest-node attempt. It starts from the tree nodes within `band_r0` of t behind the
        // highest t (the nearest of up to `band_cands` random ones to the sample, no redraw); the window grows as band_r0 * 2^(stalled iterations / band_T) while the
        // highest t does not improve and resets when it does; once it covers all of t the pick is the plain nearest node. Capped at band_cap.
        float band_r0 = 0.F;
        float band_T = 30.F;
        float band_cap = 2.F;
        std::size_t band_cands = 1500;
        // Off by default: subsample band_cands uniformly over non-empty t-bins instead of uniformly over nodes.
        bool band_bin_uniform = false;
        // Off by default: draw bw_radius log-uniformly in [band_r0, min(band_cap, t_front, r0 * 2^(stall/band_T))] per iteration.
        bool band_log_uniform = false;

        // With t_step_cap (the decoupled step), off by default (0): the planar x and y of a mobile base (the joints with a metric
        // weight below 0.5) take a step of their own in an exploration step: a random direction in the plane and a length drawn
        // log-uniformly in [base_step_min, base_step_max] (metres), so most steps are short (about the distance the hands move for
        // the t step) and some are long enough to reorient. These joints are left out of the step's distance.
        float base_step_min = 0.F;
        float base_step_max = 0.F;

        // Off by default (0): the per-node base radius. With base_step_grow > 1 (needs the own base step), each node keeps its
        // own radius r, starting at base_step_min (r0). An exploration step from the node samples its base xy uniformly in the
        // disk of radius r. The radius is multiplied by base_step_grow (capped at base_step_max) when the step's projection
        // fails (NoLaneProjected). A failed grow step is not added to the tree; the node's radius is kept on success.
        float base_step_grow = 0.F;

        // For planning in a CurveSpace (the Python task_space_rrtc_curve): after a solve, insert states until consecutive
        // ones are at most this far apart in the joints (infinity norm, rad), each interpolated in (q, t), projected back
        // onto every constraint of the manifold (the curves of every end-effector, and a center-of-mass constraint if there
        // is one), and every new edge revalidated. If anything fails the planner's path is returned unchanged (the
        // result's `interpolated` is false). 0 (the default) disables it. A linear interpolation of a planned path
        // leaves the curves between its states, by centimetres for a path of few states; this keeps the dense path on them.
        float interpolate_step = 0.;

        // For a Space with a curve parameter t: keep t non-decreasing along every path the planner returns, so a path
        // never retreats along the curve (a scorer that wants the curve followed in order reads a retreat as leaving
        // the tube). An exploration step toward a sample whose t is below its nearest node's is steered toward the
        // sample's joints at the node's t instead (the sample's t is raised to the node's), and an extension whose
        // chain of waypoints still has t decreasing (a segment-form constraint solves for t) is rejected, in the walk
        // too. A node can still move at constant t (the joints change at one point of the curve). On by default, as a
        // path that retreats is rarely wanted; false gives the unconstrained behaviour. It has no effect in the
        // robot's own space.
        bool monotone_t = true;

        // For a Space with a curve parameter t: per-joint weights of the metric (the robot's joints, in order; empty
        // means every weight is 1). The metric becomes sqrt(sum (w_j dq_j)^2 + (parameter_weight dt)^2): the
        // nearest-neighbor tree, the step length (`range`), the goal walk's step and the drift guards of the projection
        // and of the steer all measure in it. It makes joints of different units comparable (a planar base's metres
        // against the arms' radians): the straight lines, and so the direction of a step, do not change, only how far
        // along it a step of `range` goes and what counts as drift. Must have one entry per joint to take effect.
        std::vector<float> joint_weights;

        // For a Space with a curve parameter t: per-joint weights of the nearest-neighbor metric alone (the band pick and
        // the tree's nearest), one entry per joint; empty means joint_weights. The step length, the steer's drift guards and
        // the goal walk keep joint_weights, so only which node is picked changes. Variants of the NN choice (2026-12-04).
        std::vector<float> nn_joint_weights;

        // For a Space with a curve parameter t: the goal walk accepts a step if it advances t (progress along the
        // curve), instead of if the squared error to the region at the end of the curve decreases. On a curve whose hands
        // first move away from their final pose, the error rises along the curve and the default rule stops the walk
        // there, though every step along the curve is progress. Off by default (the error rule).
        bool walk_by_parameter = false;

        // For a Space with a curve parameter t: the goal walk takes its step in t alone, the joints stay at the current
        // node's values. Off by default (the joint step as before).
        bool walk_advance_t_only = false;

        // Base guide (opt-in; empty guide_t = off). For a Space with a curve parameter t: a planned path of the base's
        // planar position, guide_x / guide_y at the curve parameters guide_t (increasing; piecewise linear between them,
        // held beyond the ends), for the joints guide_joints (two state indices: base x, then base y). Each goal-walk step
        // moves those joints of its target toward the guide at the step's new t before the projection, so the base moves
        // ahead of the hands instead of only as far as the step's projection needs. When timed (joint_speed set), the move
        // of joint j is capped at joint_speed[j] x (due(t_new) - due(t)) / (1 + time_margin), so it never makes the step
        // late by itself; guide_gain (0..1) is the fraction of the remaining gap taken per step.
        std::vector<float> guide_t;
        std::vector<float> guide_x;
        std::vector<float> guide_y;
        std::vector<std::size_t> guide_joints;
        float guide_gain = 1.F;
        // Base yaw guide (opt-in; empty = off): the base yaw (rad, unwrapped) at the curve parameters guide_t, for the
        // continuous joint whose (cos, sin) pair starts at state index guide_yaw_joint. Each guided walk step turns the
        // target's yaw toward it, by guide_gain of the angle left, capped by joint_speed[guide_yaw_joint] as above.
        std::vector<float> guide_yaw;
        std::size_t guide_yaw_joint = 0;

        // Timed only, with the decoupled step (t_step_cap > 0); off by default (0). The exploration step's joint move is
        // shrunk (every joint by one factor, t kept) so that its travel at the joint speeds fits time_step_fit x the time
        // the window still allows: due(t_target) + time_tol - tau(nearest). Without it a step of `range` toward a random
        // sample needs more time than the window leaves on most steps, and the node is refused.
        float time_step_fit = 0.F;

        // With a base guide and the decoupled step's own base step (base_step_max > 0): off by default. The exploration step's
        // base x / y move toward the guide at the step's new t (plus the own base step's random move, as without it), and its
        // yaw toward the yaw guide when there is one, each capped by the joint speed over the step's scheduled time when timed.
        bool guide_explore = false;
        // The fraction of exploration steps guided (the rest keep their random base step alone), so the exploration's
        // base stays unbiased on some steps. 1 (the default): every step.
        float guide_explore_fraction = 1.F;

        // Timed only; 0 by default. The early edge of every node's window moves in by this much (s): a node is placed no
        // earlier than due - time_tol + time_early_margin. A waypoint between two nodes gets its time by interpolation,
        // which can fall a few ms before the edge where the schedule bends; the late edge (due + time_tol) is unchanged.
        float time_early_margin = 0.F;

        // Guide as a sampling bias (the guide never overrides the base on every step). guide_walk_fraction: the probability
        // that a goal-walk step is pulled toward the guide (1, the default: every step, as before; 0: the walk ignores the
        // guide). guide_explore_radius (m): a guided exploration step heads for the guide point moved by a uniform random
        // offset in a disk of this radius, so the guided samples spread around the guide instead of lying on it (0: none).
        float guide_walk_fraction = 1.F;
        float guide_explore_radius = 0.F;

        // Early rejection of states that cannot be on a plan (opt-in; empty reach_t = off). The end effectors' planar
        // targets: reach_xy[(k * E + e) * 2 + {0, 1}] at the curve parameters reach_t[k] (increasing; linear between them,
        // as the curve's positions are), E = reach_radius.size(). reach_radius[e]: an upper bound on the planar distance
        // from the base point (the state joints reach_joints: base x, base y) to end effector e over every configuration,
        // plus reach_margin. reach_reject: an exploration target whose base is farther than that from some end effector's
        // target at the target's t is dropped before its steer (no projection, no collision checks). dead_speed (m/s, > 0;
        // timed only): a new node is refused when, for some later knot k, the base cannot come within reach of an end
        // effector's target there by due(reach_t[k]) + the window's late edge at this planar speed (an upper bound on the
        // base's speed in any direction), from the node's arrival time.
        std::vector<float> reach_t;
        std::vector<float> reach_xy;
        std::vector<float> reach_radius;
        std::vector<std::size_t> reach_joints;
        float reach_margin = 0.F;
        bool reach_reject = false;
        float dead_speed = 0.F;
        // Reach-conditioned exploration (needs reach_t and the own base step): with this probability an exploration step's
        // base x / y target is drawn uniformly from the bases within reach of every end effector's target at the step's
        // new t (the intersection of the disks of radius reach_radius[e] + reach_margin; rejection sampling in the smallest,
        // 64 tries, the own base step kept when none lands) instead of the node's base plus the own random step. 0: off.
        float reach_sample_fraction = 0.F;
        // The disks' radius for the reach-conditioned draw alone (m; > 0), in place of reach_radius[e] + reach_margin: a
        // tighter, empirical reach biases the draw without pruning anything (reach_reject and dead_speed keep reach_radius).
        float reach_sample_radius = 0.F;

        // P1, bounded projection (timed only, with a projecting local planner; 0 = off, the default). Before every exploration
        // and goal-walk steer, the projection gets a step box around the node it starts from (ConstraintSet::set_step_box):
        // joint j may move at most joint_speed[j] x dt x speed_box_scale / (1 + time_margin) (the yaw by its angle), so the
        // steer looks for an endpoint the robot can reach in time instead of one add_node refuses. dt is, by speed_box:
        // 1, the schedule's time for the step, due(t_target) - due(t_node); 2, the time the window still allows,
        // due(t_target) + the clamp limit (time_clamp_limit, or time_tol) - tau(node). With ConstraintSettings::resolve_passes
        // the clamped joints are held and the step solved again on the free joints (clamp-and-resolve).
        int speed_box = 0;
        float speed_box_scale = 1.F;

        // P2, clock-sized walk step (timed only, with walk_advance_t_only; 0 = off, the default). Each goal-walk step's t is
        // set so that due(t_new) - tau(node) = walk_dt (s), the largest such t (through a pause of the schedule), instead of a
        // step of walk_range in the metric; when the node is so early that this t would not advance, due(t_new) - due(t_node)
        // = walk_dt instead. stop_waypoints still cut the step, and the step's length is not capped by `range`.
        float walk_dt = 0.F;

        // P3, RRT*-lite by arrival time (timed only; 0 = off, the default). When a node is added, its parent is the one among
        // the parent_k nearest tree nodes (and the proposed parent) that gives the earliest arrival, tau_parent + travel,
        // among those whose edge to the node passes lp.validate (the constrained trace and its collision checks), whose t is
        // not above the node's and with no stop waypoint strictly between; the node then arrives at that earliest time,
        // floored at its window's early edge (due - time_tol + time_early_margin), instead of at due + the drawn offset.
        // rewire (needs monotone_t): afterwards each of those neighbours with a higher t whose arrival through the new node
        // is earlier by more than 1e-4 s takes the new node as its parent (edge validated); its subtree keeps its times,
        // which stay feasible since the parent only arrives earlier. Nodes now sit at their window's early edge, so a waypoint
        // between two nodes (interpolated time) can fall early when the schedule bends: use it with stop_waypoints (a node at
        // every waypoint) and time_early_margin > 0 (a short local check without them failed the scorer's TIMING rule).
        std::size_t parent_k = 0;
        bool rewire = false;
    };
}  // namespace vamp::planning
