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
        // The planar base's x and y joints (two indices into the state), empty by default. The base has no real bounds, so a
        // random sample carries no base: these joints are left out of the nearest-neighbor metric, and the base takes its own
        // step (base_step_min / base_step_grow / base_step_max, which then must be set).
        std::vector<std::size_t> base_joints;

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

        // Off by default (0): the band, an adaptive t window for the nearest-node attempt (restored 2026-12-24 from the old
        // build). The nearest-node attempt picks its parent among the nearest-neighbor tree's nodes within band_r0 of t
        // behind the frontier (the nearest of up to band_cands of them, in the tree's own metric), and its sample's t is
        // drawn in [t_front - radius, t_front + band_r0]. The radius grows as band_r0 * 2^(stalled iterations / band_T),
        // capped at band_cap, while the frontier's t does not advance, and resets when it does; once it covers all of t
        // the pick is the plain nearest node.
        float band_r0 = 0.F;
        float band_T = 30.F;
        float band_cap = 2.F;
        std::size_t band_cands = 1500;
        // Off by default: draw the band_cands candidates uniformly over the band's non-empty t-bins (1000 bins over t)
        // instead of uniformly over its nodes, so a pile-up of nodes in part of the band does not take most picks.
        bool band_bin_uniform = false;
        // Off by default (0): the share of nearest-neighbor attempts that ignore the band: the sample's t is drawn over all of t
        // and the parent is the nearest node of the whole tree (plain RRT), so every part of the tree stays extendable and the
        // search keeps the probabilistic completeness of RRT while the band speeds up the rest.
        float plain_fraction = 0.F;
        // Off by default: print to stderr one STARREP line per parent-choice re-parent and one REWIRE line per rewire
        // (t of parent and child, times, travel), to compare the planner's edge times with the retimed trajectory.
        bool star_log = false;
        // Timed planning: a node's lateness is added to the nearest-neighbor distance (nn extend's parent pick, the kd-tree
        // and the band's pick), both in seconds (the joint metric W = 1/v): tau - (due(t) - time_tol +
        // time_early_margin), 0 at the window's early edge. A late parent has little time budget left for its next step.
        bool nn_lateness = false;


        // Diagnostics (0 = off). Timed only: TIMELOGQ prints every non-walk refused edge in iterations
        // [tree_dump_iter - 1000, tree_dump_iter) with its parent index and tree size, and at iteration tree_dump_iter the
        // whole tree is printed (TREENODE idx parent t tau due cfg..., then TREEEND).
        std::size_t tree_dump_iter = 0;

        // The base's own step (dynamic-domain style), off by default (0). Needs the decoupled step (t_step_cap > 0) and
        // base_joints. Each node keeps its own radius r, starting at base_step_min (r0): an exploration step from the node
        // samples its base xy uniformly in the disk of radius r around the node's base, and the radius is multiplied by
        // base_step_grow (> 1, capped at base_step_max) when the step's projection fails (NoLaneProjected); a failed grow
        // step is not added to the tree, and a node keeps its radius on success. Units: those of the base joints (m).
        float base_step_min = 0.F;
        float base_step_max = 0.F;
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

        // For a Space with a curve parameter t: the one joint metric W of the run, one weight per joint (the robot's joints, in
        // order; empty means every weight is 1), normally 1 / the joint's speed limit, so a distance is the time a move takes at
        // full speed. The metric is sqrt(sum (w_j dq_j)^2 + (parameter_weight dt)^2): the nearest-neighbor tree (without
        // base_joints), the step length (`range`) and the goal walk's step measure in it; the projection's step and drift guard
        // use the same W through ConstraintSettings::metric_weights, which the caller sets to the same values.
        std::vector<float> joint_weights;


        // For a Space with a curve parameter t: the goal walk accepts a step if it advances t (progress along the
        // curve), instead of if the squared error to the region at the end of the curve decreases. On a curve whose hands
        // first move away from their final pose, the error rises along the curve and the default rule stops the walk
        // there, though every step along the curve is progress. Off by default (the error rule).
        bool walk_by_parameter = false;

        // For a Space with a curve parameter t: the goal walk takes its step in t alone, the joints stay at the current
        // node's values. Off by default (the joint step as before).
        bool walk_advance_t_only = false;

        // For a Space with a curve parameter t: every goal-walk step after an extend also moves the joints this fraction of
        // the way toward that extend's random sample (all joints but the base joints; a (cos, sin) pair is renormalized), so the
        // sample keeps steering the posture along the walk; walks without an extend before them are not aimed. 0 (default):
        // off, the walk as before. The fraction fades along the walk: at walk step n it is
        // walk_aim_fraction * exp(-n / walk_aim_decay) (walk_aim_decay in walk steps; <= 0: constant).
        float walk_aim_fraction = 0.F;
        float walk_aim_decay = 10.F;



        // Timed only; 0 by default. The early edge of every node's window moves in by this much (s): a node is placed no
        // earlier than due - time_tol + time_early_margin. A waypoint between two nodes gets its time by interpolation,
        // which can fall a few ms before the edge where the schedule bends; the late edge (due + time_tol) is unchanged.
        float time_early_margin = 0.F;



        // Timed only, off by default: the frontier attempt starts from the highest-t node that still has timing slack (lateness
        // tau - due < 0.5 time_tol), falling back to the highest-t node when no node has slack, so the attempt does not lock onto
        // a node too late for any child.
        bool slack_frontier = false;

        // Timed curve planning only, off by default: RRT-Connect's second tree, grown backward in time from the end of the
        // curve. On the ik_rate fraction of iterations: while fewer than ik_pool_size roots exist, one root draw (a random
        // sample at t = 1 with its planar base at backward_base_xy, projected onto the curve + CoM there, kept if in bounds
        // and collision-free; its time is the latest arrival due(1) + time_clamp_limit), else one backward extension (the
        // decoupled step mirrored: joints <= range toward a sample in W without the base, t back by <= t_step_cap, stopping at
        // the previous waypoint) and a backward walk (joints held, t back one waypoint per step, max_greedy_steps). The
        // backward clock keeps for every node the latest arrival that still reaches its root in time:
        // tau = min(due + limit, tau_parent - travel), refused below due - time_tol + time_early_margin. After every forward
        // walk (and every backward walk), a connect follows the other tree's nearest node's chain toward t = 1: one step per
        // chain node, the joints moving at most `range` (W) toward the chain's posture at that node's t; it joins when it
        // reaches a chain node exactly, no later than that node's latest arrival.
        bool backward_tree = false;
        std::vector<float> backward_base_xy;   // the planar base x, y the root samples start from (the planner's frame)
        bool backward_log = false;             // print a BTLOG line per connect attempt (stderr)

        // Base guide (opt-in; empty guide_t = off), from planner-study.patch. For a Space with a curve parameter t: a planned
        // path of the base's planar position, guide_x / guide_y at the curve parameters guide_t (increasing; piecewise linear
        // between them, held beyond the ends), for the joints guide_joints (two state indices: base x, then base y). A guided
        // goal-walk step moves those joints of its target toward the guide at the step's new t before the projection, so the
        // base moves ahead of the hands instead of only as far as the step's projection needs. When timed, the move of joint
        // j is capped at joint_speed[j] x |due(t_new) - due(t)| / (1 + time_margin); guide_gain (0..1) is the fraction of
        // the remaining gap taken per step. guide_walk_fraction: the probability that a walk step is guided (1: every step).
        std::vector<float> guide_t;
        std::vector<float> guide_x;
        std::vector<float> guide_y;
        std::vector<std::size_t> guide_joints;
        float guide_gain = 1.F;
        float guide_walk_fraction = 1.F;
        // Base yaw guide (opt-in; empty = off): the base yaw (rad, unwrapped) at guide_t, for the continuous joint whose
        // (cos, sin) pair starts at state index guide_yaw_joint; turned toward by guide_gain, capped as above.
        std::vector<float> guide_yaw;
        std::size_t guide_yaw_joint = 0;
        // With the own base step (per-node base radius): the exploration step's base also moves toward the guide at the
        // step's new t (on top of its random own step), and its yaw toward the yaw guide, capped as above; on the
        // guide_explore_fraction of steps; the guide point moved by a uniform offset in a disk of guide_explore_radius (m).
        bool guide_explore = false;
        float guide_explore_fraction = 1.F;
        float guide_explore_radius = 0.F;

        // RRT*-lite by arrival time (planner-study P3, timed only; 0 = off). Forward tree only. When a node is added, its parent
        // is the one among the parent_k nearest tree nodes (and the proposed parent) that gives the earliest arrival
        // (tau_parent + traced travel), among those whose edge passes lp.validate, whose t is not above the node's and with no
        // stop waypoint strictly between; the node then arrives at that earliest time, floored at its window's early edge
        // (due - time_tol + time_early_margin). rewire (needs parent_k and monotone_t): afterwards each of those neighbours with
        // a higher t whose arrival through the new node is earlier by more than 1e-4 s takes the new node as its parent (edge
        // validated); its subtree keeps its times, which stay feasible since the parent only arrives earlier.
        std::size_t parent_k = 0;
        bool rewire = false;

        // Reach data (planner-study, opt-in; empty reach_t = off): the end effectors' planar targets reach_xy[(k * E + e) * 2
        // + {0, 1}] at the curve parameters reach_t[k] (linear between them), E = reach_radius.size(); reach_radius[e]: an upper
        // bound on the planar distance from the base point (state joints reach_joints: base x, base y) to end effector e over
        // every configuration, plus reach_margin. dead_speed (m/s, > 0; timed, forward tree only): a new node is refused when,
        // for some later knot k, the base cannot come within reach of an end effector's target there by due(reach_t[k]) + the
        // window's late edge at this planar speed, from the node's arrival time. reach_reject: an exploration target whose base
        // is out of reach of some end effector's target at the target's t is dropped before its steer (forward tree only).
        std::vector<float> reach_t;
        std::vector<float> reach_xy;
        std::vector<float> reach_radius;
        std::vector<std::size_t> reach_joints;
        float reach_margin = 0.F;
        float dead_speed = 0.F;
        bool reach_reject = false;

        // Timed only, forward tree, with the decoupled step (t_step_cap > 0); off by default (0). The exploration step's joint
        // move is shrunk (every joint by one factor, t kept) so that its travel at the joint speeds fits time_step_fit x the
        // time the window still allows: due(t_target) + time_tol - tau(nearest).
        float time_step_fit = 0.F;
    };
}  // namespace vamp::planning
