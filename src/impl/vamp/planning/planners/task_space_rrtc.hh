#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <unordered_map>
#include <unordered_set>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <optional>
#include <vector>

#include <vamp/collision/environment.hh>
#include <vamp/planning/constraints/manifold/constraint_set.hh>
#include <vamp/planning/constraints/utils.hh>
#include <vamp/planning/local_planner.hh>
#include <vamp/planning/nn/nn.hh>
#include <vamp/planning/plan.hh>
#include <vamp/planning/validate.hh>
#include <vamp/planning/planners/task_space_rrtc_settings.hh>
#include <vamp/random/rng.hh>
#include <vamp/planning/space.hh>
#include <vamp/utils.hh>
#include <vamp/vector.hh>

namespace vamp::planning
{
    // RRT-Connect toward a task-space goal region instead of a goal configuration. No goal
    // configuration is ever computed (no IK): the region is a ConstraintSet (e.g. a TSR) and
    // a single tree is grown from the start.
    //
    // Each iteration extends the nearest node toward a random sample with the local planner
    // (as RRTC does), then "connects": from the node just added, a greedy walk takes
    // Levenberg-Marquardt steps on the constraint error, each clamped to `range`, adding a
    // node per step, until a step fails to lower the error, hits a joint limit or a
    // collision, or the region is reached. This plays the role of RRTC's connect step toward
    // the goal tree, with the region's error gradient in place of the straight line to a goal
    // configuration.
    //
    // The planner succeeds when a node satisfies the region (error within the set's
    // tolerance). Edges are straight lines checked by the local planner; only the
    // goal-directed steps look at the constraint.
    //
    // The tree's nodes are states of `Space` (the robot's configurations when it is its own Space). A Space with an
    // extra coordinate (CurveSpace's curve parameter t) is planned in as a whole: samples, extensions and nodes carry
    // it, while the region and collision checking see the ambient configuration (the first Robot::dimension
    // coordinates). The metric of the run is the joints' with t weighted, sqrt(|dq|^2 + (w dt)^2), w =
    // settings.parameter_weight (by default 1 / the number of joints): the nearest-neighbor tree measures in it, and `range` bounds a step in it. The region
    // is held at the end of the curve (t = 1), and a goal-directed step heads for (the region's LM point, t = 1),
    // clamped to `range` in that metric, so the joints and t advance together. With a projecting local planner the
    // step is then projected onto the manifold at its new t (which the local planner holds fixed while it projects the
    // joints).
    template <typename Robot, std::size_t rake, std::size_t resolution, typename Space = Robot>
    struct TaskSpaceRRTC
    {
        using Traits = space::SpaceTraits<Robot, Space>;
        using Configuration = typename Traits::State;
        static constexpr auto dimension = Traits::dimension;
        static constexpr auto ambient_dimension = Robot::dimension;
        using RNG = typename vamp::rng::RNG<Robot, Space>;
        using Region = constraint::ConstraintSet<Robot, rake>;
        using Block = typename Robot::template ConfigurationBlock<rake>;

        template <typename LocalPlanner = UnconstrainedLocalPlanner<Robot, rake, resolution>>
        inline static auto solve(
            const Configuration &start,
            const Region &region,
            const collision::Environment<FloatVector<rake>> &environment,
            const TaskSpaceRRTCSettings &settings,
            typename RNG::Ptr rng,
            const LocalPlanner &lp = LocalPlanner()) noexcept -> PlanningResult<Robot, Space>
        {
            size_t extend_counter_failed = 0;
            size_t extend_counter_succeeded = 0;
            size_t explore_calls = 0;
            std::array<std::size_t, 12> explore_failures{};  // diagnostics: by SteerFailure (index 11: ok)
            std::array<std::size_t, 12> walk_failures{};
            size_t monotone_rejects = 0;
            size_t walk_steps = 0;
            std::array<std::size_t, 9> dt_ahead{};   // diagnostics: |t(sample) - t(nearest node)|, sample ahead of the node; log bins <1e-4,3e-4,1e-3,3e-3,0.01,0.03,0.1,0.3,>=0.3
            std::array<std::size_t, 9> dt_behind{};  // same, sample behind the node
            size_t sample_project_failures = 0;
            std::array<std::size_t, 21> pick_bins{};  // diagnostics: t of the node picked as nearest, 0.01 wide bins up to 0.2

            PlanningResult<Robot, Space> result;
            const auto start_time = std::chrono::steady_clock::now();

            // the weight of the curve parameter in the metric of the run: the setting, or by default 1 / the joints
            const float parameter_weight = settings.parameter_weight > 0.F
                                               ? settings.parameter_weight
                                               : 1.F / static_cast<float>(ambient_dimension);

            NN<Space> tree;
            tree.reserve(settings.max_samples);
            tree.set_epsilon(settings.nn_epsilon);
            const bool thinning = settings.walk_keep_fraction > 0.F and settings.walk_keep_fraction < 1.F;
            const std::size_t capacity =
                thinning ? settings.max_samples * static_cast<std::size_t>(std::ceil(2.F / settings.walk_keep_fraction))
                         : settings.max_samples;
            std::vector<float> radii(capacity + 1, std::numeric_limits<float>::max());
            // per-node base radius (base_step_grow): starts at r0 = base_step_min for every node, grows on failed steps
            const bool adaptive_base_enabled = settings.base_step_grow > 1.F and settings.base_step_max > 0.F and
                                               settings.base_step_joints.size() == 2;
            std::vector<float> base_r(adaptive_base_enabled ? capacity + 1 : 0, std::max(settings.base_step_min, 1e-4F));
            std::size_t grow_projection = 0;   // diagnostics: radius grown after a projection failure
            std::array<std::size_t, 4> proj_exit{};   // diagnostics: how the projection ended in steers that failed with NoLaneProjected (Converged, MaxIterations, Stalled, Drifted)
            std::array<std::size_t, 9> proj_err{};    // and sqrt(best squared error) of those: log bins <1e-3,3e-3,0.01,0.03,0.1,0.3,1,3,>=3
            std::array<std::size_t, 2> drift_kind{};   // diagnostics: Drifted projections that tripped on the move from the previous iterate / from the start
            std::array<std::size_t, 10> t_all{};      // node t (0.1 bins) of every steer
            std::array<std::size_t, 10> t_noproj{};   // node t of steers that failed with NoLaneProjected
            std::array<std::size_t, 9> base_noproj{}; // largest move (m) of the base-xy joints (metric weight < 0.5) in the step: NoLaneProjected steers, log bins <0.01,0.03,0.1,0.3,1,3,10,30,>=30
            std::array<std::size_t, 9> base_ok{};     // the same for steers that worked
            std::array<std::size_t, 6> drift_thr{};    // threshold of Drifted projections, bins <0.1,0.3,1,2,3,>=3 (weighted joint distance)
            std::array<std::size_t, 7> drift_ratio_prev{};   // (move of the last iteration) / threshold at the trip: bins <1.1,<1.5,<2,<5,<20,<100,>=100
            std::array<std::size_t, 2> att_calls{}, att_ok{}, att_walks{}, att_walks_past{};  // by attempt kind: 0 nearest-neighbor, 1 frontier
            std::size_t cur_mode = 0;
            static constexpr std::size_t state_dim_cap = Traits::extra > 0 ? ambient_dimension + 1 : ambient_dimension;
            std::array<std::size_t, 8> walk_np_exit_limit{}, explore_np_exit_limit{};   // NoLaneProjected steers: [projection exit (Converged, MaxIter, Stalled, Drifted)][no joint at a limit / some joint at a limit]
            std::array<std::size_t, 2> walk_ok_limit{}, explore_ok_limit{};            // the same flag for steers that worked: [no joint at a limit / some joint at a limit]
            std::array<std::size_t, 32> walk_ok_joint{}, explore_ok_joint{};
            std::array<std::size_t, 32> walk_np_joint{}, explore_np_joint{};          // and how often each joint was at a limit in them
            std::array<std::array<std::size_t, 12>, 2> fail_mode{};   // explore outcomes by SteerFailure (11 ok), per attempt kind
            std::array<std::array<std::size_t, 5>, 2> drift_step{};   // step length at Drift failures, per attempt kind: <1/32,<0.1,<0.3,<range,>=range
            std::size_t frontier_index = 0;       // the node with the highest t so far
            std::size_t walks_total = 0, walks_past = 0, walks_cap = 0, walks_ok = 0;   // walks_ok: walks with at least one accepted step  // walks run, ended with t past the frontier at their start, used all max_greedy_steps attempts
            std::array<std::size_t, 8> walk_gap{}, walk_gap_past{};      // (frontier t at start) - (start node t), same bins as pick_gap; and those that passed the frontier
            std::array<std::size_t, 8> pick_gap{};    // diagnostics: (highest t in the tree) - (t of the picked node); log bins <1e-3,3e-3,.01,.03,.1,.3,.6,>=.6
            float t_front = 0.F;                      // the highest t of any node so far
            std::array<std::size_t, 7> drift_ratio_start{};  // (distance from the start) / threshold, same bins
            std::size_t proj_iters = 0;               // sum of their projection iterations
            std::size_t dd_rejects = 0;  // diagnostics: samples dropped because they lie outside the nearest node's domain
            const bool separate_nn_weight = Traits::extra > 0 and settings.nn_parameter_weight >= 0.F;
            tree.set_parameter_weight(separate_nn_weight ? settings.nn_parameter_weight : parameter_weight);

            // per-joint weights of the metric (settings.joint_weights): only in a Space with a curve parameter
            const bool weighted_joints =
                Traits::extra > 0 and settings.joint_weights.size() == static_cast<std::size_t>(ambient_dimension);
            std::array<float, ambient_dimension> joint_weight;
            std::array<float, ambient_dimension> joint_weight2;
            for (auto j = 0U; j < ambient_dimension; ++j)
            {
                joint_weight[j] = (weighted_joints) ? settings.joint_weights[j] : 1.F;
                joint_weight2[j] = joint_weight[j] * joint_weight[j];
            }

            // the nearest-neighbor metric (settings.nn_joint_weights, one entry per joint): the band pick and the tree's nearest.
            // Empty = joint_weights, so the default planner is unchanged.
            const bool nn_weighted = Traits::extra > 0 and settings.nn_joint_weights.size() == static_cast<std::size_t>(ambient_dimension);
            std::array<float, ambient_dimension> nn_weight;
            std::array<float, ambient_dimension> nn_weight2;
            for (auto j = 0U; j < ambient_dimension; ++j)
            {
                nn_weight[j] = nn_weighted ? settings.nn_joint_weights[j] : joint_weight[j];
                nn_weight2[j] = nn_weight[j] * nn_weight[j];
            }

            if constexpr (Traits::extra > 0)
            {
                if (weighted_joints or nn_weighted)
                {
                    tree.set_joint_weights(nn_weight.data());
                }
            }

            if constexpr (Traits::extra > 0)
            {
                // the goal region is the constraint at the end of the curve
                region.set_parameter(FloatVector<rake, 1>::fill(1.F));
            }

            auto buffer = vamp::utils::buffer_alloc<float, FloatVectorAlignment>(
                capacity * Configuration::num_scalars_rounded);
            auto parents =
                vamp::utils::buffer_alloc<std::size_t, FloatVectorAlignment>(capacity);

            const auto buffer_index = [&buffer](std::size_t index) -> float *
            { return buffer.get() + index * Configuration::num_scalars_rounded; };

            const float tolerance = region.settings().tolerance;
            std::size_t iter = 0;
            const float walk_range = (settings.walk_range > 0.F) ? settings.walk_range : settings.range;

            // diagnostics: why a steer failed (the constraint local planner's SteerFailure; 11: it did not)
            const auto failure_index = [&](const auto &ext) -> std::size_t
            {
                if (ext.status != SteerStatus::Trapped and ext.status != SteerStatus::Rejected)
                {
                    return 11;
                }

                if constexpr (LocalPlanner::projecting)
                {
                    return static_cast<std::size_t>(lp.diagnostics().failure);
                }
                else
                {
                    return 0;
                }
            };

            std::size_t free_index = 0;
            std::size_t tree_count = 0;       // nodes in the nearest-neighbor tree (all nodes unless the walk thins them)
            bool deferring = false;           // while a walk runs under thinning, its nodes wait for the tree decision
            std::vector<std::size_t> pending;
            std::uint32_t thin_state = 2463534242U;
            std::uint32_t base_state = 1812433253U;
            const auto xorshift01 = [](std::uint32_t &st)
            {
                st ^= st << 13;
                st ^= st >> 17;
                st ^= st << 5;
                return static_cast<float>(st >> 8) / 16777216.F;
            };
            const auto has_room = [&]() { return free_index < capacity and tree_count < settings.max_samples; };
            // adaptive t window (settings.band_r0): tree nodes by t (finer bins than t_bins, tree nodes only)
            static constexpr std::size_t bw_nb = 1000;
            std::vector<std::vector<std::size_t>> bw_bins(settings.band_r0 > 0.F ? bw_nb : 0);
            const auto bw_bin_of = [](float t) { return std::min<std::size_t>(bw_nb - 1, static_cast<std::size_t>(std::max(0.F, t) * static_cast<float>(bw_nb))); };
            // Timing (TaskSpaceRRTCSettings::joint_speed): the arrival time tau of every node, the offset of the nodes being
            // added (time_offset), the offset drawn for the iteration's frontier attempt (shared_offset, reused by its nearest
            // attempt), and the rejections of nodes the robot cannot reach in time.
            const bool timed = not settings.joint_speed.empty();
            std::vector<float> times(timed ? capacity : 0, 0.F);
            float time_offset = 0.F;
            float shared_offset = 0.F;
            bool time_in_walk = false;  // diagnostics: the offset in use belongs to a goal-directed walk
            double late_sum = 0.;       // diagnostics: sum and count of the lateness (tau - due) of the nodes added since the last report
            std::size_t late_n = 0;
            std::uint32_t tau_state = settings.time_seed;
            std::size_t time_rejects = 0;
            // Timed diagnostics (appended at the end of result.size): nodes refused because the parent cannot reach their window,
            // nodes whose arrival was clamped up to the earliest reachable time, and the refused nodes by the ratio of their
            // travel to the time the window still allows (bins: <= 0 s, < 1x, < 2x, < 5x, >= 5x)
            std::size_t time_clamped = 0;
            std::array<std::size_t, 5> time_refused_ratio{};
            float time_last_front = -1.F;   // the frontier's t when the offset range last reset
            std::size_t time_stall = 0;     // iterations since the frontier's t last advanced
            float time_w = 0.F;             // the current half width of the offset range
            constexpr auto so2 = robots::so2_offsets_v<Robot>;
            const auto is_so2_cos = [&](std::size_t j) { return std::find(so2.begin(), so2.end(), j) != so2.end(); };
            const auto is_so2_sin = [&](std::size_t j)
            { return j > 0 and std::find(so2.begin(), so2.end(), j - 1) != so2.end(); };
            // The schedule's time at curve parameter t (piecewise linear through the knots)
            const auto due_at = [&](float t) -> float
            {
                const auto &x = settings.due_t;
                const auto &y = settings.due_s;
                if (t <= x.front()) { return y.front(); }
                if (t >= x.back()) { return y.back(); }
                const auto k = static_cast<std::size_t>(std::upper_bound(x.begin(), x.end(), t) - x.begin());
                const float w = (t - x[k - 1]) / (x[k] - x[k - 1]);
                return y[k - 1] + w * (y[k] - y[k - 1]);
            };
            // The time the robot needs from configuration a to b: the largest joint travel over its speed limit (a yaw is the
            // angle between its (cos, sin) pair), with the margin
            const auto travel_time = [&](const auto &a, const auto &b) -> float
            {
                float worst = 0.F;
                for (auto j = 0U; j < ambient_dimension; ++j)
                {
                    const float v = settings.joint_speed[j];
                    if (is_so2_sin(j) or v <= 0.F) { continue; }
                    float d = 0.F;
                    if (is_so2_cos(j))
                    {
                        d = std::abs(std::remainder(std::atan2(b[j + 1], b[j]) - std::atan2(a[j + 1], a[j]), 6.2831853F));
                    }
                    else
                    {
                        d = std::abs(b[j] - a[j]);
                    }

                    worst = std::max(worst, d / v);
                }

                return worst * (1.F + settings.time_margin);
            };
            // diagnostics: the joint whose travel sets the time (the largest joint travel over its limit)
            const auto travel_joint = [&](const auto &a, const auto &b) -> std::size_t
            {
                float worst = -1.F;
                std::size_t arg = 0;
                for (auto j = 0U; j < ambient_dimension; ++j)
                {
                    const float v = settings.joint_speed[j];
                    if (is_so2_sin(j) or v <= 0.F) { continue; }
                    float d = 0.F;
                    if (is_so2_cos(j))
                    {
                        d = std::abs(std::remainder(std::atan2(b[j + 1], b[j]) - std::atan2(a[j + 1], a[j]), 6.2831853F));
                    }
                    else
                    {
                        d = std::abs(b[j] - a[j]);
                    }

                    if (d / v > worst) { worst = d / v; arg = j; }
                }

                return arg;
            };

            // Early rejection (TaskSpaceRRTCSettings::reach_t): how far the base point (bx, by) is out of reach of the farthest
            // end effector target at curve parameter t (<= 0: every target within its reach_radius + reach_margin)
            const bool reaching = Traits::extra > 0 and not settings.reach_t.empty();
            const std::size_t reach_E = settings.reach_radius.size();
            if (reaching and (reach_E == 0 or settings.reach_xy.size() != settings.reach_t.size() * reach_E * 2 or
                              settings.reach_joints.size() != 2 or settings.reach_joints[0] >= ambient_dimension or
                              settings.reach_joints[1] >= ambient_dimension))
            {
                throw std::invalid_argument("reach: reach_xy must hold reach_t.size() x reach_radius.size() planar points, and "
                                            "reach_joints two joint indices");
            }
            if ((settings.reach_reject or settings.dead_speed > 0.F or settings.reach_sample_fraction > 0.F) and not reaching)
            {
                throw std::invalid_argument("reach_reject / dead_speed / reach_sample_fraction need reach_t");
            }
            if (settings.dead_speed > 0.F and not timed)
            {
                throw std::invalid_argument("dead_speed needs timing (joint_speed)");
            }
            std::size_t reach_rejects = 0;   // diagnostics: exploration targets dropped by reach_reject
            std::size_t dead_rejects = 0;    // diagnostics: nodes refused by dead_speed
            std::size_t reach_samples = 0;   // diagnostics: exploration bases drawn in reach (reach_sample_fraction)
            std::size_t reach_sample_empty = 0;   // and the draws where no try landed in every disk
            std::size_t proj_iters_all = 0;  // diagnostics: projection iterations of every exploration steer that projected or
            std::size_t proj_n_all = 0;      // failed to (None or NoLaneProjected), and how many
            // the planar target of end effector e at curve parameter t (linear between the knots)
            const auto reach_center = [&](std::size_t e, float t) -> std::array<float, 2>
            {
                const auto &x = settings.reach_t;
                std::size_t k0 = 0, k1 = 0;
                float w = 0.F;
                if (t >= x.back()) { k0 = k1 = x.size() - 1; }
                else if (t > x.front())
                {
                    k1 = static_cast<std::size_t>(std::upper_bound(x.begin(), x.end(), t) - x.begin());
                    k0 = k1 - 1;
                    w = (t - x[k0]) / (x[k1] - x[k0]);
                }
                const float *p0 = &settings.reach_xy[(k0 * reach_E + e) * 2];
                const float *p1 = &settings.reach_xy[(k1 * reach_E + e) * 2];
                return {p0[0] + w * (p1[0] - p0[0]), p0[1] + w * (p1[1] - p0[1])};
            };
            const auto reach_excess_at = [&](float bx, float by, std::size_t k0, std::size_t k1, float w) -> float
            {
                float worst = -1e30F;
                for (std::size_t e = 0; e < reach_E; ++e)
                {
                    const float *p0 = &settings.reach_xy[(k0 * reach_E + e) * 2];
                    const float *p1 = &settings.reach_xy[(k1 * reach_E + e) * 2];
                    const float dx = bx - (p0[0] + w * (p1[0] - p0[0]));
                    const float dy = by - (p0[1] + w * (p1[1] - p0[1]));
                    worst = std::max(worst, std::sqrt(dx * dx + dy * dy) - settings.reach_radius[e] - settings.reach_margin);
                }

                return worst;
            };
            const auto reach_excess = [&](float bx, float by, float t) -> float
            {
                const auto &x = settings.reach_t;
                if (t <= x.front()) { return reach_excess_at(bx, by, 0, 0, 0.F); }
                if (t >= x.back()) { return reach_excess_at(bx, by, x.size() - 1, x.size() - 1, 0.F); }
                const auto k = static_cast<std::size_t>(std::upper_bound(x.begin(), x.end(), t) - x.begin());
                return reach_excess_at(bx, by, k - 1, k, (t - x[k - 1]) / (x[k] - x[k - 1]));
            };
            // dead_speed: some knot after t the base point cannot bring within reach by its window's late edge, leaving at tau
            const float late_edge = std::max(settings.time_tol, settings.time_clamp_limit);
            const auto dead_at = [&](float bx, float by, float t, float tau) -> bool
            {
                const auto &x = settings.reach_t;
                for (std::size_t k = static_cast<std::size_t>(std::upper_bound(x.begin(), x.end(), t) - x.begin()); k < x.size(); ++k)
                {
                    const float excess = reach_excess_at(bx, by, k, k, 0.F);
                    if (excess > 0.F and excess > settings.dead_speed * (due_at(x[k]) + late_edge - tau)) { return true; }
                }

                return false;
            };
            // diagnostics: the joint whose travel set each refused node's earliest arrival (time_rejects by joint)
            std::array<std::size_t, 32> refused_joint{};

            float bw_radius = settings.band_r0, bw_last_front = -1.F;
            std::size_t bw_stall = 0, bw_picks = 0, bw_whole = 0, bw_nocand = 0;
            std::uint32_t bw_state = 2463534242U;
            std::vector<std::size_t> bw_cum;
            const auto tree_insert_impl = [&](std::size_t index, const float *ptr)
            {
                if constexpr (Traits::extra > 0)
                {
                    if (settings.band_r0 > 0.F) { bw_bins[bw_bin_of(ptr[ambient_dimension])].push_back(index); }
                }

                tree.insert(index, ptr);
            };
            const auto tree_nearest = [&](const float *q) -> std::optional<std::pair<std::size_t, float>>
            { return tree.nearest(q); };
            // diagnostics (time_log): the planar base x, y of the last exploration step's sampled target, read by the refused-edge log
            float sampled_base_xy[2] = {0.F, 0.F};
            // diagnostics (time_log): how many refused non-walk full configurations have been printed (TIMELOGQ, first 5000)
            std::size_t refused_full_logged = 0;
            // lineage retry (opt-in): set when the last add_node call was refused by the time window; counters for the log
            bool time_refused_last = false;
            std::size_t reparent_tried = 0;
            std::size_t reparent_ok = 0;
            // P3 (settings.parent_k): the k nearest tree nodes of a new node, its best parent by arrival time, and rewiring
            const bool star = settings.parent_k > 0;
            if (star and not timed)
            {
                throw std::invalid_argument("parent_k needs timing (joint_speed)");
            }
            if (settings.rewire and (not star or not settings.monotone_t))
            {
                throw std::invalid_argument("rewire needs parent_k > 0 and monotone_t");
            }
            std::vector<std::pair<std::size_t, float>> star_near;
            std::vector<std::pair<float, std::size_t>> star_order;
            std::size_t star_queries = 0;     // diagnostics: nodes whose parent was searched
            std::size_t star_validates = 0;   // edges validated for a better parent
            std::size_t star_reparented = 0;  // nodes that took a parent other than the proposed one
            std::size_t star_rescued = 0;     // and of those, nodes the proposed parent could not have reached in the window
            std::size_t rewire_validates = 0; // edges validated for rewiring
            std::size_t rewired = 0;          // neighbours rewired through a new node
            // no stop waypoint strictly between curve parameters a <= b (the chain from a to b would skip it)
            const auto no_waypoint_between = [&](float a, float b) -> bool
            {
                if constexpr (Traits::extra > 0)
                {
                    const auto &sw = settings.stop_waypoints;
                    if (sw.empty()) { return true; }
                    const auto it = std::upper_bound(sw.begin(), sw.end(), a + 1e-6F);
                    return it == sw.end() or *it >= b - 1e-6F;
                }
                else
                {
                    return true;
                }
            };

            const auto add_node = [&](const Configuration &c, std::size_t parent) -> std::optional<std::size_t>
            {
                time_refused_last = false;
                if (free_index >= capacity or (not deferring and tree_count >= settings.max_samples))
                {
                    return std::nullopt;
                }

                // A timed node gets tau = due(t) + time_offset, and is refused (cutting its chain, as a collision does) when the
                // robot cannot travel from the parent in tau - tau_parent. The root's tau is the schedule's at its t.
                float tau = 0.F;
                bool clamped_now = false;
                if (timed)
                {
                    const auto c_array = c.to_array();
                    if (free_index == 0)
                    {
                        tau = due_at(c_array[ambient_dimension]);
                    }
                    else
                    {
                        const float due_c = due_at(c_array[ambient_dimension]);
                        tau = due_c + time_offset;
                        if constexpr (Traits::extra > 0)
                        {
                            if (star)
                            {
                                // P3: the parent with the earliest arrival among the k nearest (validated), and the earliest
                                // arrival itself (the clamp below raises tau to it, floored at the window's early edge)
                                star_queries++;
                                const float t_c = c_array[ambient_dimension];
                                const auto proposed = Configuration(buffer_index(parent)).to_array();
                                const float arrive0 = times[parent] + travel_time(proposed, c_array);
                                tree.nearest(star_near, c_array.data(), settings.parent_k);
                                star_order.clear();
                                for (const auto &[idx, d] : star_near)
                                {
                                    if (idx == parent) { continue; }
                                    const float *ip = buffer_index(idx);
                                    if (ip[ambient_dimension] > t_c + 1e-6F or not no_waypoint_between(ip[ambient_dimension], t_c)) { continue; }
                                    const float arrive = times[idx] + travel_time(Configuration(ip).to_array(), c_array);
                                    if (arrive < arrive0 - 1e-4F) { star_order.emplace_back(arrive, idx); }
                                }

                                std::sort(star_order.begin(), star_order.end());
                                for (const auto &[arrive, idx] : star_order)
                                {
                                    star_validates++;
                                    if (lp.validate(Configuration(buffer_index(idx)), c, environment))
                                    {
                                        const float limit = settings.time_clamp_limit < 0.F ? settings.time_tol : settings.time_clamp_limit;
                                        if (arrive0 - due_c > limit and arrive - due_c <= limit) { star_rescued++; }
                                        star_reparented++;
                                        parent = idx;
                                        break;
                                    }
                                }

                                tau = due_c - settings.time_tol + settings.time_early_margin;
                            }
                        }

                        const auto p_array = Configuration(buffer_index(parent)).to_array();
                        if (settings.walk_travel_arrival and time_in_walk)
                        {
                            // walk node: the earlier of the offset-based time and the parent's time plus travel, never below the
                            // window's lower edge (due - time_tol)
                            const float travel_w = travel_time(p_array, c_array);
                            tau = std::max(due_c - settings.time_tol + settings.time_early_margin,
                                           std::min(tau, times[parent] + travel_w));
                        }
                        // clamp the arrival to the earliest time the parent can reach (never before the parent's time plus the
                        // travel); refused only when that time is beyond the window
                        const float earliest = times[parent] + travel_time(p_array, c_array);
                        if (tau < earliest)
                        {
                            const float clamp_limit = settings.time_clamp_limit < 0.F ? settings.time_tol : settings.time_clamp_limit;
                            if (earliest - due_c > clamp_limit)
                            {
                                time_rejects++;
                                refused_joint[std::min<std::size_t>(31, travel_joint(p_array, c_array))]++;
                                const float window_end = due_c + settings.time_tol - times[parent];
                                const float travel = earliest - times[parent];
                                const std::size_t bin = window_end <= 0.F ? 0 : (travel < window_end ? 1 : (travel < 2.F * window_end ? 2 : (travel < 5.F * window_end ? 3 : 4)));
                                time_refused_ratio[bin]++;
                                if (settings.time_log)
                                {
                                    const float t_p = buffer_index(parent)[ambient_dimension];
                                    const float due_p = due_at(t_p);
                                    std::fprintf(stderr,
                                                 "TIMELOG refused t_parent=%.6f L_p=%.6f gap=%.6f travel=%.6f t_child=%.6f walk=%d joint=%zu offset=%.6f iter=%zu mode=%zu\n",
                                                 static_cast<double>(t_p), static_cast<double>(times[parent] - due_p),
                                                 static_cast<double>(due_c - due_p), static_cast<double>(travel),
                                                 static_cast<double>(c_array[ambient_dimension]), time_in_walk ? 1 : 0,
                                                 travel_joint(p_array, c_array), static_cast<double>(time_offset), iter, cur_mode);
                                    if (settings.base_step_joints.size() == 2)
                                    {
                                        std::fprintf(stderr,
                                                     "TIMELOGXY refused walk=%d parent=%.6f,%.6f cand=%.6f,%.6f sampled=%.6f,%.6f t_child=%.6f\n",
                                                     time_in_walk ? 1 : 0, static_cast<double>(p_array[0]), static_cast<double>(p_array[1]),
                                                     static_cast<double>(c_array[0]), static_cast<double>(c_array[1]),
                                                     static_cast<double>(sampled_base_xy[0]), static_cast<double>(sampled_base_xy[1]),
                                                     static_cast<double>(c_array[ambient_dimension]));
                                        // diagnostic for the wrist-refusal viewer: every early NN refusal (parent late by <= -0.01) whose binding
                                        // joint is a wrist (16 = left arm 7, 23 = right arm 7), in every iteration
                                        const std::size_t binding_joint = travel_joint(p_array, c_array);
                                        const bool wrist_case = cur_mode == 0 and (binding_joint == 16 or binding_joint == 23) and
                                                                times[parent] - due_p <= -0.01F;
                                        const bool in_dump_window = settings.tree_dump_iter > 0 and iter + 1000 >= settings.tree_dump_iter and iter < settings.tree_dump_iter;
                                        if (not time_in_walk and (refused_full_logged < 5000 or wrist_case or in_dump_window))
                                        {
                                            refused_full_logged++;
                                            std::fprintf(stderr, "TIMELOGQ refused k=%zu iter=%zu mode=%zu joint=%zu late=%.6f pidx=%zu tsize=%zu parent", refused_full_logged, iter, cur_mode,
                                                         binding_joint, static_cast<double>(times[parent] - due_p), static_cast<std::size_t>(parent), free_index);
                                            for (auto j = 0U; j < ambient_dimension; ++j) { std::fprintf(stderr, " %.6f", static_cast<double>(p_array[j])); }
                                            std::fprintf(stderr, " cand");
                                            for (auto j = 0U; j < ambient_dimension; ++j) { std::fprintf(stderr, " %.6f", static_cast<double>(c_array[j])); }
                                            std::fprintf(stderr, "\n");
                                        }
                                    }
                                }

                                time_refused_last = true;
                                return std::nullopt;
                            }

                            if (not settings.time_clamp)
                            {
                                time_rejects++;
                                if (settings.time_log)
                                {
                                    std::fprintf(stderr, "TIMELOG noclamp_refused t_child=%.6f realized=%.6f\n",
                                                 static_cast<double>(c_array[ambient_dimension]),
                                                 static_cast<double>(earliest - due_c));
                                }

                                time_refused_last = true;
                                return std::nullopt;
                            }

                            time_clamped++;
                            clamped_now = true;
                            tau = earliest;
                        }
                    }
                }

                if constexpr (Traits::extra > 0)
                {
                    if (settings.dead_speed > 0.F and free_index > 0)
                    {
                        const auto c_array = c.to_array();
                        if (dead_at(c_array[settings.reach_joints[0]], c_array[settings.reach_joints[1]], c_array[ambient_dimension], tau))
                        {
                            dead_rejects++;
                            return std::nullopt;
                        }
                    }
                }

                float *ptr = buffer_index(free_index);
                c.to_array(ptr);
                if (deferring)
                {
                    pending.push_back(free_index);
                }
                else
                {
                    tree_insert_impl(free_index, ptr);
                    tree_count++;
                }

                parents[free_index] = (free_index == 0) ? 0 : parent;
                if (timed)
                {
                    times[free_index] = tau;
                    late_sum += static_cast<double>(tau - due_at(c.to_array()[ambient_dimension]));
                    late_n++;
                    if (settings.time_log and free_index > 0)
                    {
                        const float t_c = c.to_array()[ambient_dimension];
                        const auto p_acc = Configuration(buffer_index(parent)).to_array();
                        const float t_p_acc = buffer_index(parent)[ambient_dimension];
                        const float due_p_acc = due_at(t_p_acc);
                        std::fprintf(stderr, "TIMELOG accepted offset=%.6f realized=%.6f clamped=%d t_child=%.6f walk=%d joint=%zu travel=%.6f parent_late=%.6f gap=%.6f iter=%zu mode=%zu\n",
                                     static_cast<double>(time_offset), static_cast<double>(tau - due_at(t_c)),
                                     clamped_now ? 1 : 0, static_cast<double>(t_c), time_in_walk ? 1 : 0,
                                     travel_joint(p_acc, c.to_array()),
                                     static_cast<double>(travel_time(p_acc, c.to_array())),
                                     static_cast<double>(times[parent] - due_p_acc), static_cast<double>(due_at(t_c) - due_p_acc), iter, cur_mode);
                    }
                }

                if constexpr (Traits::extra > 0)
                {
                    if (settings.rewire and free_index > 0)
                    {
                        // P3 rewire: neighbours ahead in t that arrive earlier through the new node (star_near: its k nearest,
                        // queried before it was inserted)
                        const float t_c = ptr[ambient_dimension];
                        const auto c_arr = c.to_array();
                        for (const auto &[n, d] : star_near)
                        {
                            if (n == 0 or n == parent) { continue; }
                            const float *np = buffer_index(n);
                            const float t_n = np[ambient_dimension];
                            if (not(t_n > t_c + 1e-4F) or not no_waypoint_between(t_c, t_n)) { continue; }
                            const auto n_arr = Configuration(np).to_array();
                            const float early_n = due_at(t_n) - settings.time_tol + settings.time_early_margin;
                            const float new_tau = std::max(early_n, tau + travel_time(c_arr, n_arr));
                            if (not(new_tau < times[n] - 1e-4F)) { continue; }
                            // never make an ancestor of the new node its child (t is non-decreasing along the tree's edges
                            // up to the steer's tolerance, so the walk up stops well below t_n)
                            bool ancestor = false;
                            for (std::size_t a = parent; ; a = parents[a])
                            {
                                if (a == n) { ancestor = true; break; }
                                if (a == 0 or buffer_index(a)[ambient_dimension] < t_n - 0.01F) { break; }
                            }

                            if (ancestor) { continue; }
                            rewire_validates++;
                            if (not lp.validate(Configuration(ptr), Configuration(np), environment)) { continue; }
                            parents[n] = free_index;
                            times[n] = new_tau;
                            rewired++;
                            if (std::abs(t_n - t_front) <= 1e-4F and new_tau < times[frontier_index]) { frontier_index = n; }
                        }
                    }

                    if (ptr[ambient_dimension] > t_front or free_index == 0)
                    {
                        t_front = ptr[ambient_dimension];
                        frontier_index = free_index;
                    }
                    else if (timed and std::abs(ptr[ambient_dimension] - t_front) <= 1e-4F and tau < times[frontier_index])
                    {
                        // timed: among nodes at the highest t, the one reached earliest (the most slack for its children)
                        frontier_index = free_index;
                    }
                }

                return free_index++;
            };

            // P1 (settings.speed_box): the step box of the next steer from node `from_index` toward curve parameter t_target
            if (settings.speed_box != 0 and (not timed or settings.speed_box < 0 or settings.speed_box > 2))
            {
                throw std::invalid_argument("speed_box: 1 (scheduled dt) or 2 (window dt), and needs timing (joint_speed)");
            }
            // P2 (settings.walk_dt): the largest curve parameter whose scheduled time is at most s
            const bool clock_walk = settings.walk_dt > 0.F;
            if (clock_walk and not(timed and Traits::extra > 0 and settings.walk_advance_t_only))
            {
                throw std::invalid_argument("walk_dt needs timing (joint_speed) and walk_advance_t_only");
            }
            const auto due_inverse = [&](float s) -> float
            {
                const auto &x = settings.due_t;
                const auto &y = settings.due_s;
                const auto k = static_cast<std::size_t>(std::upper_bound(y.begin(), y.end(), s) - y.begin());
                if (k == 0) { return x.front(); }
                if (k >= y.size()) { return x.back(); }
                const float w = (s - y[k - 1]) / (y[k] - y[k - 1]);
                return x[k - 1] + w * (x[k] - x[k - 1]);
            };
            std::size_t clock_steps = 0;       // diagnostics: walk steps sized by the clock
            std::size_t clock_early = 0;       // and those whose node was so early that the step was sized from due(t_node)
            std::size_t box_steers = 0;        // diagnostics: steers run with a step box
            std::size_t box_zero = 0;          // and those whose dt was <= 0 (a box of zero width)
            const auto set_box = [&](std::size_t from_index, float t_target)
            {
                if constexpr (LocalPlanner::projecting and Traits::extra > 0)
                {
                    if (settings.speed_box == 0)
                    {
                        return;
                    }

                    const float *from = buffer_index(from_index);
                    const float clamp_limit = settings.time_clamp_limit < 0.F ? settings.time_tol : settings.time_clamp_limit;
                    float dt = (settings.speed_box == 1) ? due_at(t_target) - due_at(from[ambient_dimension])
                                                         : due_at(t_target) + clamp_limit - times[from_index];
                    if (not(dt > 0.F)) { dt = 0.F; box_zero++; }
                    dt *= settings.speed_box_scale / (1.F + settings.time_margin);
                    std::array<float, ambient_dimension> center, half;
                    for (auto j = 0U; j < ambient_dimension; ++j)
                    {
                        center[j] = from[j];
                        const float v = settings.joint_speed[j];
                        half[j] = (v > 0.F) ? v * dt : -1.F;
                    }

                    lp.constraints.set_step_box(center.data(), half.data());
                    box_steers++;
                }
            };
            const auto clear_box = [&]()
            {
                if constexpr (LocalPlanner::projecting and Traits::extra > 0)
                {
                    if (settings.speed_box != 0) { lp.constraints.clear_step_box(); }
                }
            };

            using Lane = std::array<float, dimension>;
            const auto load = [&buffer_index](std::size_t index) -> Lane
            {
                Lane lane;
                const float *ptr = buffer_index(index);
                for (auto j = 0U; j < dimension; ++j)
                {
                    lane[j] = ptr[j];
                }

                return lane;
            };

            const auto lane_of = [](const Configuration &c) -> Lane
            {
                Lane lane;
                const auto array = c.to_array();
                for (auto j = 0U; j < dimension; ++j)
                {
                    lane[j] = array[j];
                }

                return lane;
            };

            // The constraint kernels evaluate `rake` lanes at once; the walk has a single
            // configuration, so every lane holds a copy of its joints.
            const auto broadcast = [](const Lane &q) -> Block
            {
                Block block;
                for (auto j = 0U; j < ambient_dimension; ++j)
                {
                    block[j] = FloatVector<rake>::fill(q[j]);
                }

                return block;
            };

            std::optional<std::size_t> solution;

            // monotone_t: whether t stays non-decreasing from `t_from` along a chain of waypoints
            [[maybe_unused]] const auto monotone_chain = [&](float t_from, const auto &waypoints) -> bool
            {
                if constexpr (Traits::extra > 0)
                {
                    for (const auto &waypoint : waypoints)
                    {
                        const float t = waypoint.to_array()[ambient_dimension];
                        if (t < t_from - 1e-6F)
                        {
                            return false;
                        }

                        t_from = t;
                    }
                }

                return true;
            };

            // Base guide (TaskSpaceRRTCSettings::guide_t): the guide's planar base position at curve parameter t
            const bool guided = Traits::extra > 0 and not settings.guide_t.empty();
            if (guided and (settings.guide_x.size() != settings.guide_t.size() or settings.guide_y.size() != settings.guide_t.size() or
                            settings.guide_joints.size() != 2 or settings.guide_joints[0] >= ambient_dimension or
                            settings.guide_joints[1] >= ambient_dimension))
            {
                throw std::invalid_argument("base guide: guide_x / guide_y must match guide_t, and guide_joints must be two joint indices");
            }
            const bool yaw_guided = guided and not settings.guide_yaw.empty();
            if (yaw_guided and (settings.guide_yaw.size() != settings.guide_t.size() or
                                settings.guide_yaw_joint + 1 >= ambient_dimension or not is_so2_cos(settings.guide_yaw_joint)))
            {
                throw std::invalid_argument("base guide: guide_yaw must match guide_t, and guide_yaw_joint must be the cos index of a continuous joint");
            }
            const auto guide_yaw_at = [&](float t) -> float
            {
                const auto &x = settings.guide_t;
                const auto &y = settings.guide_yaw;
                if (t <= x.front()) { return y.front(); }
                if (t >= x.back()) { return y.back(); }
                const auto k = static_cast<std::size_t>(std::upper_bound(x.begin(), x.end(), t) - x.begin());
                const float w = (t - x[k - 1]) / (x[k] - x[k - 1]);
                return y[k - 1] + w * (y[k] - y[k - 1]);
            };
            const auto guide_at = [&](float t) -> std::array<float, 2>
            {
                const auto &x = settings.guide_t;
                if (t <= x.front()) { return {settings.guide_x.front(), settings.guide_y.front()}; }
                if (t >= x.back()) { return {settings.guide_x.back(), settings.guide_y.back()}; }
                const auto k = static_cast<std::size_t>(std::upper_bound(x.begin(), x.end(), t) - x.begin());
                const float w = (t - x[k - 1]) / (x[k] - x[k - 1]);
                return {settings.guide_x[k - 1] + w * (settings.guide_x[k] - settings.guide_x[k - 1]),
                        settings.guide_y[k - 1] + w * (settings.guide_y[k] - settings.guide_y[k - 1])};
            };
            std::size_t guide_steps = 0;     // diagnostics: walk steps whose target the guide moved
            std::size_t fit_shrunk = 0;      // diagnostics: exploration steps shrunk to fit the window (time_step_fit)
            std::size_t guide_explores = 0;  // diagnostics: exploration steps whose base the guide moved (guide_explore)
            float guided_length = 0.F;       // the length of the current guided walk step (joints, guide move and t)
            bool guided_step = false;        // the current walk step was pulled toward the guide (guide_walk_fraction)

            // Greedy walk from `node` toward the region: one clamped LM step per added node.
            const auto walk_impl = [&](std::size_t node)
            {
                std::size_t current = node;
                Lane q = load(current);
                Block block = broadcast(q);
                float error = region.squared_error(block)[{0, 0}];

                // With stop_waypoints, the goal region (the last waypoint's pose) counts as reached only at the end of the curve (t = 1): a reference that dwells near its final pose would
                // otherwise end the plan at the first waypoint of the dwell
                const auto at_curve_end = [&](const Lane &lane) -> bool
                {
                    if constexpr (Traits::extra > 0) { return settings.stop_waypoints.empty() or lane[ambient_dimension] >= 1.F - 1e-5F; }
                    else { return true; }
                };

                for (std::size_t step = 0; step < settings.max_greedy_steps; ++step)
                {
                    if (error <= tolerance and at_curve_end(q))
                    {
                        break;
                    }

                    Lane next = q;
                    [[maybe_unused]] float clock_len = 0.F;   // P2: the step's length in t (weighted), set with the step's t
                    float norm2 = 0.F;
                    if (not(Traits::extra > 0 and settings.walk_advance_t_only))
                    {
                        // The kernel cache holds the Jacobian at `block`: take the LM step from it.
                        Block proposed = block;
                        if (star) { region.squared_error(block); }   // P3: a validate in add_node may have used the caches
                        region.step_in_place(proposed);
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            next[j] = proposed[{j, 0}] - q[j];
                            norm2 += next[j] * next[j] * joint_weight2[j];
                        }
                    }

                    // The step heads for (the region's LM point, the end of the curve): t is carried toward 1 along with
                    // the joints, and counts in the length of the step with its weight
                    [[maybe_unused]] float parameter_delta = 0.F;
                    if constexpr (Traits::extra > 0)
                    {
                        parameter_delta = 1.F - q[ambient_dimension];
                        const float weighted = parameter_weight * parameter_delta;
                        norm2 += weighted * weighted;
                    }

                    const float norm = std::sqrt(norm2);
                    if (not(norm > 1e-9F))
                    {
                        return;
                    }

                    const float clamp = std::min(1.F, walk_range / norm);
                    if (not(Traits::extra > 0 and settings.walk_advance_t_only))
                    {
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            next[j] = q[j] + next[j] * clamp;
                        }
                    }

                    if constexpr (Traits::extra > 0)
                    {
                        // the same fraction of the way to the end of the curve
                        next[ambient_dimension] = q[ambient_dimension] + parameter_delta * clamp;
                        if (clock_walk)
                        {
                            // P2: the step's t is where the schedule reaches the node's arrival plus walk_dt
                            float t_new = due_inverse(times[current] + settings.walk_dt);
                            if (not(t_new > q[ambient_dimension] + 1e-6F))
                            {
                                t_new = due_inverse(due_at(q[ambient_dimension]) + settings.walk_dt);
                                clock_early++;
                            }

                            next[ambient_dimension] = std::min(1.F, std::max(q[ambient_dimension], t_new));
                            clock_steps++;
                        }

                        if (not settings.stop_waypoints.empty())
                        {
                            const auto &sw = settings.stop_waypoints;
                            const auto it = std::upper_bound(sw.begin(), sw.end(), q[ambient_dimension] + 1e-6F);
                            if (it != sw.end() and next[ambient_dimension] > *it) { next[ambient_dimension] = *it; }
                        }

                        clock_len = parameter_weight * (next[ambient_dimension] - q[ambient_dimension]);

                        const bool pull = guided and (settings.guide_walk_fraction >= 1.F or
                                                      (settings.guide_walk_fraction > 0.F and
                                                       xorshift01(base_state) < settings.guide_walk_fraction));
                        guided_step = pull;
                        if (pull)
                        {
                            // base guide: the base joints of the target move toward the guide at the new t (capped by
                            // the joint speed over the step's scheduled time when timed), and the step grows by that move
                            const float t_new = next[ambient_dimension];
                            const float due_dt = timed ? std::max(0.F, due_at(t_new) - due_at(q[ambient_dimension])) : 0.F;
                            const std::array<float, 2> g = guide_at(t_new);
                            float extra2 = 0.F;
                            for (std::size_t a = 0; a < 2; ++a)
                            {
                                const std::size_t j = settings.guide_joints[a];
                                float d = settings.guide_gain * (g[a] - q[j]);
                                if (timed)
                                {
                                    const float cap = settings.joint_speed[j] * due_dt / (1.F + settings.time_margin);
                                    d = std::max(-cap, std::min(cap, d));
                                }

                                next[j] = q[j] + d;
                                extra2 += d * d * joint_weight2[j];
                            }

                            if (yaw_guided)
                            {
                                const std::size_t j = settings.guide_yaw_joint;
                                const float a = std::atan2(q[j + 1], q[j]);
                                float d = settings.guide_gain * std::remainder(guide_yaw_at(t_new) - a, 6.2831853F);
                                if (timed)
                                {
                                    const float cap = settings.joint_speed[j] * due_dt / (1.F + settings.time_margin);
                                    d = std::max(-cap, std::min(cap, d));
                                }

                                next[j] = std::cos(a + d);
                                next[j + 1] = std::sin(a + d);
                                // the chord of the (cos, sin) pair, in the planner's metric
                                const float dc = next[j] - q[j], ds = next[j + 1] - q[j + 1];
                                extra2 += dc * dc * joint_weight2[j] + ds * ds * joint_weight2[j + 1];
                            }

                            guide_steps++;
                            const float stepped = clock_walk ? clock_len : std::min(norm, walk_range);
                            guided_length = std::sqrt(stepped * stepped + extra2);
                        }
                    }

                    if constexpr (LocalPlanner::projecting and Traits::extra > 0)
                    {
                        // On a curve manifold the LM point is only a target: it heads straight for the region and
                        // leaves the manifold. lp.steer takes the step toward it and projects onto the manifold, as
                        // every extension of a constrained RRT does (with the continuity and collision checks), and
                        // returns the chain of on-manifold waypoints. The walk then judges the chain's endpoint.
                        const Configuration target(next);
                        float step_length = guided_step ? std::min(guided_length, settings.range) : std::min(norm, settings.range);
                        float steer_range = settings.range;
                        if (clock_walk)
                        {
                            // P2: the whole clock-sized step (no cap by range): the steer reaches for the target itself
                            step_length = std::max(1e-6F, guided_step ? guided_length : clock_len);
                            steer_range = std::max(settings.range, 2.F * step_length);
                        }

                        set_box(current, next[ambient_dimension]);
                        const auto extension = lp.steer(
                            Configuration(buffer_index(current)), target, step_length, steer_range, true, environment);
                        clear_box();
                        walk_steps++;
                        walk_failures[failure_index(extension)]++;
                        if (static_cast<std::size_t>(lp.diagnostics().failure) == 0 and extension.status != SteerStatus::Trapped and
                            extension.status != SteerStatus::Rejected)
                        {
                            const auto &pd = lp.diagnostics().projection;
                            walk_ok_limit[pd.limit_mask != 0 ? 1 : 0]++;
                            for (std::size_t j = 0; j < 32; ++j) { if ((pd.limit_mask >> j) & 1U) { walk_ok_joint[j]++; } }
                        }
                        if (static_cast<std::size_t>(lp.diagnostics().failure) == 2 and
                            (extension.status == SteerStatus::Trapped or extension.status == SteerStatus::Rejected))
                        {
                            const auto &pd = lp.diagnostics().projection;
                            walk_np_exit_limit[2 * std::min<std::size_t>(3, static_cast<std::size_t>(pd.exit)) + (pd.limit_mask != 0 ? 1 : 0)]++;
                            for (std::size_t j = 0; j < 32; ++j) { if ((pd.limit_mask >> j) & 1U) { walk_np_joint[j]++; } }
                        }
                        if (extension.status == SteerStatus::Trapped or extension.status == SteerStatus::Rejected)
                        {
                            return;
                        }

                        if (settings.monotone_t and not monotone_chain(q[ambient_dimension], extension.waypoints))
                        {
                            return;
                        }

                        const Lane endpoint = lane_of(extension.endpoint());
                        const Block endpoint_block = broadcast(endpoint);
                        const float endpoint_error = region.squared_error(endpoint_block)[{0, 0}];
                        bool progressed = endpoint_error < error;
                        if (settings.walk_by_parameter)
                        {
                            // progress along the curve: t advances
                            progressed = endpoint[ambient_dimension] > q[ambient_dimension] + 1e-6F;
                        }

                        if (not progressed)
                        {
                            return;
                        }

                        const auto [last, truncated] = insert_chain<Robot, Space>(
                            extension.waypoints,
                            current,
                            [&](const Configuration &c, std::size_t parent) { return add_node(c, parent); });
                        if (truncated or last == current)
                        {
                            return;
                        }

                        current = last;
                        q = endpoint;
                        block = endpoint_block;  // the region's Jacobian cache now holds this block, for the next step
                        error = endpoint_error;
                        continue;
                    }

                    Block candidate = broadcast(next);
                    constraint::renormalize_so3<Robot, rake>(candidate);
                    const float next_error = region.squared_error(candidate)[{0, 0}];

                    if (not(next_error < error))
                    {
                        return;
                    }

                    const Configuration c(next);
                    if (not Traits::in_bounds(c))
                    {
                        return;
                    }

                    if (not lp.validate(Configuration(buffer_index(current)), c, environment))
                    {
                        return;
                    }

                    const auto added = add_node(c, current);
                    if (not added)
                    {
                        return;
                    }

                    current = *added;
                    q = next;
                    block = candidate;
                    error = next_error;
                }

                if (error <= tolerance and at_curve_end(q))
                {
                    solution = current;
                }
            };

            const auto walk = [&](std::size_t node)
            {
                const float front0 = t_front;
                const std::size_t steps0 = walk_steps;
                const std::size_t ok0 = walk_failures[11];   // accepted walk steps before this walk
                const float gap = front0 - buffer_index(node)[ambient_dimension];
                if (thinning)
                {
                    deferring = true;
                    pending.clear();
                }

                // timed: the walk keeps the offset of the node it starts from (a fixed lag behind or ahead of the schedule)
                if (timed)
                {
                    time_offset = times[node] - due_at(buffer_index(node)[ambient_dimension]);
                    time_in_walk = true;
                }

                walk_impl(node);
                if (thinning)
                {
                    deferring = false;
                    const std::size_t n = pending.size();
                    for (std::size_t k = 0; k < n; ++k)
                    {
                        thin_state ^= thin_state << 13;
                        thin_state ^= thin_state >> 17;
                        thin_state ^= thin_state << 5;
                        const float u = static_cast<float>(thin_state >> 8) / 16777216.F;
                        const float p = std::min(1.F, 2.F * settings.walk_keep_fraction * static_cast<float>(k + 1) / static_cast<float>(n + 1));
                        if ((k + 1 == n or u < p) and tree_count < settings.max_samples)
                        {
                            tree_insert_impl(pending[k], buffer_index(pending[k]));
                            tree_count++;
                        }
                    }
                }

                walks_total++;
                if (walk_failures[11] > ok0) { walks_ok++; }
                static constexpr std::array<float, 7> wedges{1e-3F, 3e-3F, 0.01F, 0.03F, 0.1F, 0.3F, 0.6F};
                std::size_t wb = 7;
                for (std::size_t e = 0; e < 7; ++e) { if (gap < wedges[e]) { wb = e; break; } }
                walk_gap[wb]++;
                att_walks[cur_mode]++;
                if (t_front > front0 + 1e-6F) { walks_past++; walk_gap_past[wb]++; att_walks_past[cur_mode]++; }
                if (walk_steps - steps0 >= settings.max_greedy_steps) { walks_cap++; }
            };

            // the start of a frontier attempt: the node with the highest t so far
            const auto sample_frontier = [&]() -> std::size_t { return frontier_index; };

            using SampleType = std::decay_t<decltype(rng->next())>;
            std::optional<SampleType> shared_sample;
            const auto explore = [&](std::size_t mode) -> std::optional<std::size_t>
            {
                explore_calls++;
                cur_mode = std::min<std::size_t>(mode, 1);
                const bool reuse = (mode == 0 and shared_sample.has_value());
                auto sample = reuse ? *shared_sample : rng->next();
                if (mode == 0)
                {
                    shared_sample.reset();
                }

                // timed: one offset in [-time_tol, time_tol] per iteration, drawn with the sample and shared like it
                if (timed)
                {
                    if (not reuse)
                    {
                        const float u = xorshift01(tau_state);
                        shared_offset = std::min(-settings.time_tol + settings.time_early_margin + time_w * u, settings.time_offset_cap);
                    }

                    time_offset = shared_offset;
                    time_in_walk = false;
                }

                if constexpr (LocalPlanner::projecting)
                {
                    // A sample on the manifold (at its own parameter), so the nearest node is the nearest on it
                    if (settings.project_samples and not lp.project(sample))
                    {
                        sample_project_failures++;
                        return std::nullopt;
                    }
                }

                if (mode == 1)
                {
                    shared_sample = sample;
                }

                typename Traits::StateBuffer sample_array;
                sample.to_array(sample_array.data());

                std::size_t nearest_index = (mode == 1) ? sample_frontier() : frontier_index;
                float nearest_distance = 0.F;
                if (mode == 0 and settings.band_r0 > 0.F and bw_radius < t_front)
                {
                    // the nearest, in the planner's joint metric, of the tree nodes within bw_radius of t behind the frontier (a random subset when there are many);
                    // the frontier node itself is the fallback
                    const auto dist2 = [&](std::size_t idx)
                    {
                        const float *node = buffer_index(idx);
                        float d2 = 0.F;
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            const float diff = sample_array[j] - node[j];
                            d2 += diff * diff * nn_weight2[j];
                        }

                        return d2;
                    };
                    const float tlo = t_front - bw_radius;
                    const std::size_t b_hi = bw_bin_of(t_front), b_lo = bw_bin_of(tlo);
                    bw_cum.clear();
                    std::size_t total = 0;
                    for (std::size_t b = b_hi + 1; b-- > b_lo;)
                    {
                        total += bw_bins[b].size();
                        bw_cum.push_back(total);
                    }

                    // timed + nn_nonearly_penalty: the factor on a node's squared distance when its parent is not early by the schedule
                    const auto penalty_of = [&](std::size_t idx) -> float
                    {
                        if (not timed or settings.nn_nonearly_penalty == 1.F) { return 1.F; }
                        const float late = times[idx] - due_at(buffer_index(idx)[ambient_dimension]);
                        return late <= -0.01F ? 1.F : settings.nn_nonearly_penalty;
                    };
                    // timed + nn_late_gate (lineage experiment): a candidate whose parent is late by more than the gate is skipped; the
                    // frontier stays the fallback when no candidate passes
                    const auto gated_out = [&](std::size_t idx)
                    {
                        return timed and settings.nn_late_gate < 1e29F and
                               times[idx] - due_at(buffer_index(idx)[ambient_dimension]) > settings.nn_late_gate;
                    };
                    std::size_t best_i = frontier_index;
                    float best = dist2(frontier_index);
                    float best_score = gated_out(frontier_index) ? 1e30F : best * penalty_of(frontier_index);
                    // diagnostic: the runner-up (sentinel 1e30 until a second candidate is considered)
                    std::size_t second_i = frontier_index;
                    float second = 1e30F;
                    const auto consider = [&](std::size_t idx)
                    {
                        if (buffer_index(idx)[ambient_dimension] < tlo) { return; }
                        if (gated_out(idx)) { return; }
                        const float d2 = dist2(idx);
                        const float score = d2 * penalty_of(idx);
                        if (score < best_score)
                        {
                            second = best; second_i = best_i; best = d2; best_i = idx; best_score = score;
                        }
                        else if (d2 < second) { second = d2; second_i = idx; }
                    };
                    if (total == 0)
                    {
                        bw_nocand++;
                    }
                    else if (total <= settings.band_cands)
                    {
                        for (std::size_t b = b_hi + 1; b-- > b_lo;)
                        {
                            for (const auto idx : bw_bins[b]) { consider(idx); }
                        }
                    }
                    else if (settings.band_bin_uniform)
                    {
                        std::vector<std::size_t> nonempty;
                        nonempty.reserve(b_hi - b_lo + 1);
                        for (std::size_t b = b_hi + 1; b-- > b_lo;)
                        {
                            if (not bw_bins[b].empty()) { nonempty.push_back(b); }
                        }
                        const std::size_t nb = nonempty.size();
                        for (std::size_t c = 0; c < settings.band_cands and nb > 0; ++c)
                        {
                            const std::size_t b = nonempty[static_cast<std::size_t>(xorshift01(bw_state) * static_cast<float>(nb)) % nb];
                            const auto &bin = bw_bins[b];
                            const std::size_t off = static_cast<std::size_t>(xorshift01(bw_state) * static_cast<float>(bin.size())) % bin.size();
                            consider(bin[off]);
                        }
                    }
                    else
                    {
                        for (std::size_t c = 0; c < settings.band_cands; ++c)
                        {
                            const std::size_t r = static_cast<std::size_t>(xorshift01(bw_state) * static_cast<float>(total)) % total;
                            const std::size_t k = static_cast<std::size_t>(std::upper_bound(bw_cum.begin(), bw_cum.end(), r) - bw_cum.begin());
                            const std::size_t off = r - (k == 0 ? 0 : bw_cum[k - 1]);
                            consider(bw_bins[b_hi - k][off]);
                        }
                    }

                    if (settings.nn_late_gate < 1e29F and total > 0 and best_score >= 1e30F)
                    {
                        return std::nullopt;  // the gate rejected every candidate in the window: skip this iteration
                    }
                    nearest_index = best_i;
                    nearest_distance = std::sqrt(best);
                    bw_picks++;
                    if (settings.time_log)
                    {
                        // diagnostic (this run): the NN choice in every iteration. The metric's split into the base (x, y, yaw:
                        // state indices 0-3) and torso + arms (4 and up), for the chosen node and the runner-up, with the sample and the chosen node
                        const auto split = [&](std::size_t idx, float &base_part, float &arm_part)
                        {
                            const float *node = buffer_index(idx);
                            base_part = 0.F;
                            arm_part = 0.F;
                            for (auto j = 0U; j < ambient_dimension; ++j)
                            {
                                const float diff = sample_array[j] - node[j];
                                (j < 4 ? base_part : arm_part) += diff * diff * nn_weight2[j];
                            }
                        };
                        float b_best = 0.F, a_best = 0.F, b_second = 0.F, a_second = 0.F;
                        split(best_i, b_best, a_best);
                        split(second_i, b_second, a_second);
                        std::fprintf(stderr,
                                     "TIMELOGNN iter=%zu total=%zu subsampled=%d band_R=%.6f t_front=%.6f best_t=%.6f best_d=%.6f best_base=%.6f best_arm=%.6f "
                                     "second_t=%.6f second_d=%.6f second_base=%.6f second_arm=%.6f\n",
                                     iter, total, total > settings.band_cands ? 1 : 0, static_cast<double>(bw_radius), static_cast<double>(t_front),
                                     static_cast<double>(buffer_index(best_i)[ambient_dimension]), static_cast<double>(std::sqrt(best)),
                                     static_cast<double>(std::sqrt(b_best)), static_cast<double>(std::sqrt(a_best)),
                                     static_cast<double>(buffer_index(second_i)[ambient_dimension]), static_cast<double>(std::sqrt(second)),
                                     static_cast<double>(std::sqrt(b_second)), static_cast<double>(std::sqrt(a_second)));
                        std::fprintf(stderr, "TIMELOGNNS sample");
                        for (auto j = 0U; j < ambient_dimension; ++j) { std::fprintf(stderr, " %.6f", static_cast<double>(sample_array[j])); }
                        std::fprintf(stderr, " t=%.6f\nTIMELOGNNS best", static_cast<double>(sample_array[ambient_dimension]));
                        for (auto j = 0U; j < ambient_dimension; ++j) { std::fprintf(stderr, " %.6f", static_cast<double>(buffer_index(best_i)[j])); }
                        std::fprintf(stderr, " t=%.6f\n", static_cast<double>(buffer_index(best_i)[ambient_dimension]));
                    }
                }
                else if (mode == 0)
                {
                    if (timed and settings.nn_late_gate < 1e29F)
                    {
                        // lineage experiment (dirty): plain nearest over all nodes, skipping parents late by more than the gate; when
                        // no node passes, the iteration is skipped (no frontier fallback)
                        const auto d2_of = [&](std::size_t idx)
                        {
                            const float *node = buffer_index(idx);
                            float d2 = 0.F;
                            for (auto j = 0U; j < ambient_dimension; ++j)
                            {
                                const float diff = sample_array[j] - node[j];
                                d2 += diff * diff * nn_weight2[j];
                            }

                            return d2;
                        };
                        float best_d2 = 1e30F;
                        std::size_t gi = frontier_index;
                        for (std::size_t idx = 0; idx < free_index; ++idx)
                        {
                            if (times[idx] - due_at(buffer_index(idx)[ambient_dimension]) > settings.nn_late_gate) { continue; }
                            const float d2 = d2_of(idx);
                            if (d2 < best_d2) { best_d2 = d2; gi = idx; }
                        }
                        if (best_d2 >= 1e29F) { return std::nullopt; }  // the gate rejected every node: skip this iteration
                        nearest_index = gi;
                        nearest_distance = std::sqrt(best_d2);
                    }
                    else
                    {
                        auto nearest = tree_nearest(sample_array.data());
                        if (not nearest)
                        {
                            return std::nullopt;
                        }

                        nearest_index = nearest->first;
                        nearest_distance = nearest->second;
                    }
                }

                if (settings.dynamic_domain and radii[nearest_index] < nearest_distance)
                {
                    dd_rejects++;
                    return std::nullopt;
                }

                if constexpr (Traits::extra > 0)
                {
                    const float pick_t = buffer_index(nearest_index)[ambient_dimension];
                    pick_bins[std::min<std::size_t>(20, static_cast<std::size_t>(std::max(0.F, pick_t) * 100.F))]++;
                    {
                        const float gap = t_front - pick_t;
                        static constexpr std::array<float, 7> gedges{1e-3F, 3e-3F, 0.01F, 0.03F, 0.1F, 0.3F, 0.6F};
                        std::size_t gb = 7;
                        for (std::size_t e = 0; e < 7; ++e) { if (gap < gedges[e]) { gb = e; break; } }
                        pick_gap[gb]++;
                    }
                    {
                        const float dts = sample_array[ambient_dimension] - pick_t;
                        const float a = std::fabs(dts);
                        static constexpr std::array<float, 8> edges{1e-4F, 3e-4F, 1e-3F, 3e-3F, 0.01F, 0.03F, 0.1F, 0.3F};
                        std::size_t bin = 8;
                        for (std::size_t e = 0; e < 8; ++e) { if (a < edges[e]) { bin = e; break; } }
                        (dts >= 0.F ? dt_ahead : dt_behind)[bin]++;
                    }
                }

                auto target = sample;
                float target_distance = nearest_distance;
                if constexpr (Traits::extra > 0)
                {
                    // the tree measured with its own weight of t: the step is measured with the run's
                    const auto step_distance = [&](const auto &to)
                    {
                        const auto node_array = Configuration(buffer_index(nearest_index)).to_array();
                        const auto to_array = to.to_array();
                        float d2 = 0.F;
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            const float diff = to_array[j] - node_array[j];
                            d2 += diff * diff * joint_weight2[j];
                        }

                        const float dt = parameter_weight * (to_array[ambient_dimension] - node_array[ambient_dimension]);
                        return std::sqrt(d2 + dt * dt);
                    };

                    // the step is measured in the run's metric: the NN metric (nn_weighted) may differ from it
                    if (separate_nn_weight or nn_weighted)
                    {
                        target_distance = step_distance(sample);
                    }

                    // monotone_t: a sample behind the nearest node in t is steered toward at the node's t
                    if (settings.monotone_t)
                    {
                        const float t_nearest = buffer_index(nearest_index)[ambient_dimension];
                        if (Space::parameter(sample) < t_nearest)
                        {
                            target = Space::make_state(Space::to_ambient(sample), t_nearest);
                            if (separate_nn_weight or nn_weighted)
                            {
                                target_distance = step_distance(target);
                            }
                            else if (weighted_joints)
                            {
                                const auto node_array = Configuration(buffer_index(nearest_index)).to_array();
                                const auto target_array = target.to_array();
                                float d2 = 0.F;
                                for (auto j = 0U; j < ambient_dimension; ++j)
                                {
                                    const float diff = target_array[j] - node_array[j];
                                    d2 += diff * diff * joint_weight2[j];
                                }

                                const float dt = parameter_weight * (target_array[ambient_dimension] - node_array[ambient_dimension]);
                                target_distance = std::sqrt(d2 + dt * dt);
                            }
                            else
                            {
                                target_distance = Traits::distance(Configuration(buffer_index(nearest_index)), target);
                            }
                        }
                    }
                }

                bool adaptive_base = false;   // this step's base xy was sampled in the node's disk of radius adaptive_r
                float adaptive_r = 0.F;
                if constexpr (Traits::extra > 0)
                {
                    if (settings.t_step_cap > 0.F)
                    {
                        // decoupled step: the joints move by at most `range` toward the sample (joint metric alone), t by at most t_step_cap
                        const auto node_array = Configuration(buffer_index(nearest_index)).to_array();
                        auto target_array = target.to_array();
                        const bool own_base_step = settings.base_step_max > 0.F;
                        const auto is_base = [&](std::size_t j)
                        {
                            if (settings.base_step_joints.empty()) { return joint_weight[j] < 0.5F; }
                            return std::find(settings.base_step_joints.begin(), settings.base_step_joints.end(), j) != settings.base_step_joints.end();
                        };
                        const auto fixed = [&](std::size_t j)
                        { return own_base_step and is_base(j); };
                        float d2 = 0.F;
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            if (fixed(j)) { continue; }
                            const float diff = target_array[j] - node_array[j];
                            d2 += diff * diff * joint_weight2[j];
                        }

                        const float dq = std::sqrt(d2);
                        const float fraction = (dq > settings.range) ? settings.range / dq : 1.F;
                        const float dt = target_array[ambient_dimension] - node_array[ambient_dimension];
                        float t_move = std::max(-settings.t_step_cap, std::min(settings.t_step_cap, dt));
                        if (not settings.stop_waypoints.empty() and t_move > 0.F)
                        {
                            // stop at the next waypoint's t: a step that would cross it ends exactly there
                            const auto &sw = settings.stop_waypoints;
                            const auto it = std::upper_bound(sw.begin(), sw.end(), node_array[ambient_dimension] + 1e-6F);
                            if (it != sw.end() and node_array[ambient_dimension] + t_move > *it)
                            {
                                t_move = *it - node_array[ambient_dimension];
                            }
                        }
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            if (fixed(j)) { target_array[j] = node_array[j]; continue; }
                            target_array[j] = node_array[j] + (target_array[j] - node_array[j]) * fraction;
                        }

                        if (own_base_step and adaptive_base_enabled)
                        {
                            // per-node radius: the base xy uniform in the disk of radius r around the node's base xy
                            adaptive_base = true;
                            adaptive_r = base_r[nearest_index];
                            const float len = adaptive_r * std::sqrt(xorshift01(base_state));
                            const float angle = 6.2831853F * xorshift01(base_state);
                            for (auto k = 0U; k < 2; ++k)
                            {
                                const std::size_t j = settings.base_step_joints[k];
                                target_array[j] = node_array[j] + len * (k == 0 ? std::cos(angle) : std::sin(angle));
                            }
                        }
                        else if (own_base_step)
                        {
                            // a step of the base of its own: random direction, length log-uniform in [base_step_min, base_step_max]
                            const float lo_len = std::max(settings.base_step_min, 1e-4F);
                            const float len = lo_len * std::pow(settings.base_step_max / lo_len, xorshift01(base_state));
                            const float angle = 6.2831853F * xorshift01(base_state);
                            std::size_t seen = 0;
                            for (auto j = 0U; j < ambient_dimension and seen < 2; ++j)
                            {
                                if (is_base(j))
                                {
                                    target_array[j] = node_array[j] + len * (seen == 0 ? std::cos(angle) : std::sin(angle));
                                    seen++;
                                }
                            }
                        }

                        target_array[ambient_dimension] = node_array[ambient_dimension] + t_move;
                        bool reach_drawn = false;
                        if (reaching and own_base_step and settings.reach_sample_fraction > 0.F and
                            (settings.reach_sample_fraction >= 1.F or xorshift01(base_state) < settings.reach_sample_fraction))
                        {
                            // the base uniform over the bases within reach of every end effector's target at the new t
                            const float t_new = target_array[ambient_dimension];
                            std::size_t smallest = 0;
                            for (std::size_t e = 1; e < reach_E; ++e)
                            {
                                if (settings.reach_radius[e] < settings.reach_radius[smallest]) { smallest = e; }
                            }
                            const auto c0 = reach_center(smallest, t_new);
                            const auto draw_radius = [&](std::size_t e)
                            {
                                return settings.reach_sample_radius > 0.F ? settings.reach_sample_radius
                                                                          : settings.reach_radius[e] + settings.reach_margin;
                            };
                            const float r0 = draw_radius(smallest);
                            for (std::size_t attempt = 0; attempt < 64 and not reach_drawn; ++attempt)
                            {
                                const float rr = r0 * std::sqrt(xorshift01(base_state));
                                const float ang = 6.2831853F * xorshift01(base_state);
                                const float bx = c0[0] + rr * std::cos(ang), by = c0[1] + rr * std::sin(ang);
                                bool inside = true;
                                for (std::size_t e = 0; e < reach_E and inside; ++e)
                                {
                                    const auto c = reach_center(e, t_new);
                                    const float r = draw_radius(e);
                                    inside = (bx - c[0]) * (bx - c[0]) + (by - c[1]) * (by - c[1]) <= r * r;
                                }
                                if (inside)
                                {
                                    target_array[settings.reach_joints[0]] = bx;
                                    target_array[settings.reach_joints[1]] = by;
                                    reach_drawn = true;
                                }
                            }
                            if (reach_drawn) { reach_samples++; } else { reach_sample_empty++; }
                        }

                        if (not reach_drawn and guided and settings.guide_explore and own_base_step and
                            (settings.guide_explore_fraction >= 1.F or xorshift01(base_state) < settings.guide_explore_fraction))
                        {
                            // the base heads for the guide at the new t (on top of its random own step), yaw for the yaw guide
                            const float t_new = target_array[ambient_dimension];
                            const float due_dt = timed ? std::max(0.F, due_at(t_new) - due_at(node_array[ambient_dimension])) : 1e30F;
                            std::array<float, 2> g = guide_at(t_new);
                            if (settings.guide_explore_radius > 0.F)
                            {
                                const float rr = settings.guide_explore_radius * std::sqrt(xorshift01(base_state));
                                const float ang = 6.2831853F * xorshift01(base_state);
                                g[0] += rr * std::cos(ang);
                                g[1] += rr * std::sin(ang);
                            }
                            for (std::size_t a = 0; a < 2; ++a)
                            {
                                const std::size_t j = settings.guide_joints[a];
                                const float cap = timed ? settings.joint_speed[j] * due_dt / (1.F + settings.time_margin) : 1e30F;
                                const float d = std::max(-cap, std::min(cap, settings.guide_gain * (g[a] - node_array[j])));
                                target_array[j] += d;
                            }

                            if (yaw_guided)
                            {
                                const std::size_t j = settings.guide_yaw_joint;
                                const float a0 = std::atan2(target_array[j + 1], target_array[j]);
                                const float cap = timed ? settings.joint_speed[j] * due_dt / (1.F + settings.time_margin) : 1e30F;
                                const float d = std::max(-cap, std::min(cap, settings.guide_gain *
                                                                               std::remainder(guide_yaw_at(t_new) - a0, 6.2831853F)));
                                target_array[j] = std::cos(a0 + d);
                                target_array[j + 1] = std::sin(a0 + d);
                            }

                            guide_explores++;
                        }

                        float fit = 1.F;
                        if (timed and settings.time_step_fit > 0.F)
                        {
                            // shrink the joint move to what the window still allows at the joint speeds
                            const float avail = settings.time_step_fit *
                                                (due_at(target_array[ambient_dimension]) + settings.time_tol - times[nearest_index]);
                            const float need = travel_time(node_array, target_array);
                            if (need > avail)
                            {
                                fit = (avail > 0.F and need > 0.F) ? avail / need : 0.F;
                                for (auto j = 0U; j < ambient_dimension; ++j)
                                {
                                    target_array[j] = node_array[j] + (target_array[j] - node_array[j]) * fit;
                                }
                                fit_shrunk++;
                            }
                        }

                        if (settings.reach_reject and
                            reach_excess(target_array[settings.reach_joints[0]], target_array[settings.reach_joints[1]],
                                         target_array[ambient_dimension]) > 0.F)
                        {
                            reach_rejects++;
                            return std::nullopt;
                        }

                        target = Configuration(target_array.data());   // the array is padded to the SIMD width: read its first dimension values
                        target_distance = std::max(1e-4F, std::min(dq, settings.range) * fit);
                    }
                }

                const auto extension = [&]
                {
                    if constexpr (Traits::extra > 0) { set_box(nearest_index, target.to_array()[ambient_dimension]); }
                    auto ext = lp.steer(
                        Configuration(buffer_index(nearest_index)),
                        target,
                        target_distance,
                        settings.range,
                        true,
                        environment);
                    clear_box();
                    return ext;
                }();
                explore_failures[failure_index(extension)]++;
                if constexpr (Traits::extra > 0)
                {
                    if (settings.time_log)
                    {
                        // diagnostics: the planar base's sampled move (the target after the base's own step) against its realized
                        // move (the projected endpoint), and the yaw of each, with the arm step length, the status and the failure
                        const auto na = Configuration(buffer_index(nearest_index)).to_array();
                        const auto ta = target.to_array();
                        // a trapped steer may return no waypoints: its endpoint is the node itself
                        const auto ea = extension.waypoints.empty() ? na : extension.endpoint().to_array();
                        const float xy_s = std::hypot(ta[0] - na[0], ta[1] - na[1]);
                        sampled_base_xy[0] = ta[0];
                        sampled_base_xy[1] = ta[1];
                        const float xy_r = std::hypot(ea[0] - na[0], ea[1] - na[1]);
                        const float yaw_s = std::remainder(std::atan2(ta[3], ta[2]) - std::atan2(na[3], na[2]), 6.2831853F);
                        const float yaw_r = std::remainder(std::atan2(ea[3], ea[2]) - std::atan2(na[3], na[2]), 6.2831853F);
                        std::fprintf(stderr, "TIMELOG step xy_sampled=%.6f xy_realized=%.6f yaw_sampled=%.6f yaw_realized=%.6f dq=%.6f status=%d failure=%d iter=%zu mode=%zu\n",
                                     static_cast<double>(xy_s), static_cast<double>(xy_r), static_cast<double>(yaw_s),
                                     static_cast<double>(yaw_r), static_cast<double>(target_distance),
                                     static_cast<int>(extension.status), static_cast<int>(failure_index(extension)), iter, cur_mode);
                    }
                }
                if constexpr (LocalPlanner::projecting)
                {
                    if (static_cast<std::size_t>(lp.diagnostics().failure) == 0 and extension.status != SteerStatus::Trapped and
                        extension.status != SteerStatus::Rejected)
                    {
                        const auto &pd = lp.diagnostics().projection;
                        explore_ok_limit[pd.limit_mask != 0 ? 1 : 0]++;
                        for (std::size_t j = 0; j < 32; ++j) { if ((pd.limit_mask >> j) & 1U) { explore_ok_joint[j]++; } }
                    }
                }
                fail_mode[cur_mode][failure_index(extension)]++;
                if constexpr (LocalPlanner::projecting)
                {
                    if (failure_index(extension) == 3)
                    {
                        const float sl = lp.diagnostics().step_length;
                        drift_step[cur_mode][(sl < 0.03125F) ? 0 : (sl < 0.1F) ? 1 : (sl < 0.3F) ? 2 : (sl < settings.range * 0.999F) ? 3 : 4]++;
                    }
                }
                if constexpr (Traits::extra > 0)
                {
                    const auto na = Configuration(buffer_index(nearest_index)).to_array();
                    const auto ta = target.to_array();
                    const float sc = (target_distance > settings.range) ? settings.range / target_distance : 1.F;
                    float disp = 0.F;
                    for (auto j = 0U; j < ambient_dimension; ++j)
                    {
                        if (joint_weight[j] < 0.5F) { disp = std::max(disp, std::fabs(ta[j] - na[j]) * sc); }
                    }

                    static constexpr std::array<float, 8> bedges{0.01F, 0.03F, 0.1F, 0.3F, 1.F, 3.F, 10.F, 30.F};
                    std::size_t bb = 8;
                    for (std::size_t k = 0; k < 8; ++k) { if (disp < bedges[k]) { bb = k; break; } }
                    const auto tb = std::min<std::size_t>(9, static_cast<std::size_t>(std::max(0.F, na[ambient_dimension]) * 10.F));
                    t_all[tb]++;
                    const bool failed = extension.status == SteerStatus::Trapped or extension.status == SteerStatus::Rejected;
                    if (not failed) { base_ok[bb]++; }
                    if constexpr (LocalPlanner::projecting)
                    {
                        if (failed and static_cast<std::size_t>(lp.diagnostics().failure) == 2)
                        {
                            base_noproj[bb]++;
                            t_noproj[tb]++;
                        }
                    }
                }

                if constexpr (LocalPlanner::projecting)
                {
                    if (const auto fk = static_cast<std::size_t>(lp.diagnostics().failure); fk == 0 or fk == 2)
                    {
                        proj_iters_all += lp.diagnostics().projection.iterations;
                        proj_n_all++;
                    }

                    if ((extension.status == SteerStatus::Trapped or extension.status == SteerStatus::Rejected) and
                        static_cast<std::size_t>(lp.diagnostics().failure) == 2)
                    {
                        const auto &pd = lp.diagnostics().projection;
                        explore_np_exit_limit[2 * std::min<std::size_t>(3, static_cast<std::size_t>(pd.exit)) + (pd.limit_mask != 0 ? 1 : 0)]++;
                        for (std::size_t j = 0; j < 32; ++j) { if ((pd.limit_mask >> j) & 1U) { explore_np_joint[j]++; } }
                        proj_exit[std::min<std::size_t>(3, static_cast<std::size_t>(pd.exit))]++;
                        proj_iters += pd.iterations;
                        if (pd.exit == constraint::ProjectionExit::Drifted) { drift_kind[pd.drift_from_start ? 1 : 0]++; }
                        if (pd.exit == constraint::ProjectionExit::Drifted)
                        {
                            static constexpr std::array<float, 5> tedges{0.1F, 0.3F, 1.F, 2.F, 3.F};
                            std::size_t tb2 = 5;
                            for (std::size_t k = 0; k < 5; ++k) { if (pd.drift_threshold < tedges[k]) { tb2 = k; break; } }
                            drift_thr[tb2]++;
                            static constexpr std::array<float, 6> redges{1.1F, 1.5F, 2.F, 5.F, 20.F, 100.F};
                            const float th = std::max(pd.drift_threshold, 1e-9F);
                            std::size_t rb = 6;
                            for (std::size_t k = 0; k < 6; ++k) { if (pd.drift_move_prev / th < redges[k]) { rb = k; break; } }
                            drift_ratio_prev[rb]++;
                            rb = 6;
                            for (std::size_t k = 0; k < 6; ++k) { if (pd.drift_move_start / th < redges[k]) { rb = k; break; } }
                            drift_ratio_start[rb]++;
                        }
                        static constexpr std::array<float, 8> pedges{1e-3F, 3e-3F, 0.01F, 0.03F, 0.1F, 0.3F, 1.F, 3.F};
                        const float e = std::sqrt(std::max(0.F, pd.best_error));
                        std::size_t b = 8;
                        for (std::size_t k = 0; k < 8; ++k) { if (e < pedges[k]) { b = k; break; } }
                        proj_err[b]++;
                    }
                }


                if (adaptive_base)
                {
                    // per-node base radius: a failed projection grows the node's radius (below the cap) and the step is not added
                    const bool failed = extension.status == SteerStatus::Trapped or extension.status == SteerStatus::Rejected;
                    if constexpr (LocalPlanner::projecting)
                    {
                        if (failed and static_cast<std::size_t>(lp.diagnostics().failure) == 2 and adaptive_r < settings.base_step_max)
                        {
                            base_r[nearest_index] = std::min(adaptive_r * settings.base_step_grow, settings.base_step_max);
                            grow_projection++;
                            extend_counter_failed++;
                            return std::nullopt;
                        }
                    }
                }

                if (extension.status == SteerStatus::Trapped or extension.status == SteerStatus::Rejected)
                {
                    if (settings.dynamic_domain)
                    {
                        radii[nearest_index] = (radii[nearest_index] == std::numeric_limits<float>::max())
                                                   ? settings.radius
                                                   : std::max(radii[nearest_index] * (1.F - settings.alpha), settings.min_radius);
                    }

                    extend_counter_failed++;
                    // std::cout << extend_counter_failed << ": Steer failed: " << static_cast<int>(extension.status) << " for config "
                            //   << Configuration(buffer_index(nearest_index)) << " toward " << sample
                            //   << std::endl;
                    return std::nullopt;
                }

                if constexpr (Traits::extra > 0)
                {
                    if (settings.monotone_t and
                        not monotone_chain(buffer_index(nearest_index)[ambient_dimension], extension.waypoints))
                    {
                        monotone_rejects++;
                        return std::nullopt;
                    }
                }

                extend_counter_succeeded++;
                if (settings.dynamic_domain and radii[nearest_index] != std::numeric_limits<float>::max())
                {
                    radii[nearest_index] *= (1.F + settings.alpha);
                }

                // std::cout << extend_counter_succeeded << ": Steer succeeded: " << static_cast<int>(extension.status) << " for config "
                        //   << Configuration(buffer_index(nearest_index)) << " toward " << sample
                        //   << std::endl;

                time_refused_last = false;
                const auto [last, truncated] = insert_chain<Robot, Space>(
                    extension.waypoints,
                    nearest_index,
                    [&](const Configuration &c, std::size_t parent) { return add_node(c, parent); });
                if (not truncated and last != nearest_index)
                {
                    return last;
                }

                // lineage retry (opt-in, timed): the time window cut this chain, so extend from ancestors of its start instead.
                // Depths 1, 2, 3, 5, 8, 13, 21, 32 along the parent pointers, nearest first, at most reparent_attempts tries; the
                // steer and the chain are the same as the first attempt's, with the time checks of add_node.
                if (timed and settings.reparent_attempts > 0 and time_refused_last)
                {
                    static constexpr std::array<std::size_t, 8> reparent_ladder{1, 2, 3, 5, 8, 13, 21, 32};
                    std::size_t anc = nearest_index;
                    std::size_t depth = 0;
                    std::size_t attempts = 0;
                    for (const std::size_t want : reparent_ladder)
                    {
                        while (depth < want and parents[anc] != anc)
                        {
                            anc = parents[anc];
                            depth++;
                        }
                        if (depth < want or attempts >= settings.reparent_attempts)
                        {
                            break;
                        }
                        attempts++;
                        reparent_tried++;
                        if constexpr (Traits::extra > 0) { set_box(anc, target.to_array()[ambient_dimension]); }
                        const auto alt = lp.steer(
                            Configuration(buffer_index(anc)),
                            target,
                            target_distance,
                            settings.range,
                            true,
                            environment);
                        clear_box();
                        if (alt.status == SteerStatus::Trapped or alt.status == SteerStatus::Rejected)
                        {
                            continue;
                        }
                        const auto [alt_last, alt_cut] = insert_chain<Robot, Space>(
                            alt.waypoints,
                            anc,
                            [&](const Configuration &c, std::size_t parent) { return add_node(c, parent); });
                        if (settings.time_log)
                        {
                            std::fprintf(stderr, "TIMELOG reparent iter=%zu depth=%zu tried=%zu ok=%d\n", iter, want, reparent_tried,
                                         (not alt_cut and alt_last != anc) ? 1 : 0);
                        }
                        if (not alt_cut and alt_last != anc)
                        {
                            reparent_ok++;
                            return alt_last;
                        }
                    }
                }

                return std::nullopt;
            };


            // Optional (settings.ik_rate > 0): a second tree grown from goal configurations found by projecting
            // random samples onto the region. It is grown like the other tree of RRT-Connect: the start tree
            // extends toward a sample, the goal tree extends toward a sample on the IK iterations, and each new node
            // of one tree is connected to the nearest node of the other. Joining the two solves the problem.
            // The interleaved IK goal tree is for planning in the robot's own space: the region of a curve is held at its end
            const bool ik_on = Traits::extra == 0 and settings.ik_rate > 0.F;
            const std::size_t goal_capacity = ik_on ? settings.max_samples : 1;
            NN<Space> goal_tree;
            goal_tree.reserve(goal_capacity);
            goal_tree.set_epsilon(settings.nn_epsilon);
            auto goal_buffer = vamp::utils::buffer_alloc<float, FloatVectorAlignment>(
                goal_capacity * Configuration::num_scalars_rounded);
            auto goal_parents = vamp::utils::buffer_alloc<std::size_t, FloatVectorAlignment>(goal_capacity);
            std::size_t goal_free = 0;
            std::size_t goal_roots = 0;
            std::size_t goal_join = 0;
            bool joined = false;
            float ik_credit = 0.F;
            const auto goal_at = [&goal_buffer](std::size_t index) -> float *
            { return goal_buffer.get() + index * Configuration::num_scalars_rounded; };

            const auto add_goal_node = [&](const Configuration &c, std::size_t parent) -> std::optional<std::size_t>
            {
                if (goal_free >= goal_capacity)
                {
                    return std::nullopt;
                }

                float *ptr = goal_at(goal_free);
                c.to_array(ptr);
                goal_tree.insert(goal_free, ptr);
                goal_parents[goal_free] = parent;
                return goal_free++;
            };

            // Extends the start tree from `from_index` toward `target` until it is reached or blocked, returning the
            // last node of the start tree if the target was reached.
            const auto connect_start_to = [&](std::size_t from_index,
                                              const Configuration &target,
                                              float distance) -> std::optional<std::size_t>
            {
                const std::size_t n_extensions = std::ceil(lp.connect_slack * distance / settings.range);
                Configuration prior(buffer_index(from_index));
                std::size_t prior_index = from_index;
                for (std::size_t i = 0; i < n_extensions and has_room(); ++i)
                {
                    const float remaining = Traits::distance(prior, target);
                    const bool final_step = (i == n_extensions - 1) or (remaining <= settings.range);
                    const auto step = lp.steer(
                        prior,
                        target,
                        remaining,
                        final_step ? std::numeric_limits<float>::max() : settings.range,
                        true,
                        environment);

                    if (step.status == SteerStatus::Trapped or step.status == SteerStatus::Rejected)
                    {
                        return std::nullopt;
                    }

                    const auto [step_index, step_truncated] = insert_chain<Robot, Space>(
                        step.waypoints,
                        prior_index,
                        [&](const Configuration &c, std::size_t parent) { return add_node(c, parent); });
                    if (step_truncated or step_index == prior_index)
                    {
                        return std::nullopt;
                    }

                    if (step.status == SteerStatus::Reached)
                    {
                        return step_index;
                    }

                    prior = step.endpoint();
                    prior_index = step_index;
                }

                return std::nullopt;
            };

            // Tries to join the start tree to goal node `g`, from the nearest start-tree node.
            const auto join_goal_node = [&](std::size_t g)
            {
                const Configuration target(goal_at(g));
                typename Traits::StateBuffer array;
                target.to_array(array.data());
                if (const auto nearest = tree.nearest(array.data()))
                {
                    if (const auto reached = connect_start_to(nearest->first, target, nearest->second))
                    {
                        solution = *reached;
                        goal_join = g;
                        joined = true;
                    }
                }
            };

            // Tries to join the new start-tree node `n` to the nearest goal-tree node.
            const auto join_start_node = [&](std::size_t n)
            {
                typename Traits::StateBuffer array;
                Configuration(buffer_index(n)).to_array(array.data());
                if (const auto nearest = goal_tree.nearest(array.data()))
                {
                    const Configuration target(goal_at(nearest->first));
                    if (const auto reached = connect_start_to(n, target, nearest->second))
                    {
                        solution = *reached;
                        goal_join = nearest->first;
                        joined = true;
                    }
                }
            };

            // One IK iteration: find a goal root if the budget allows, then extend the goal tree toward a sample
            // and try to join its new node to the start tree.
            const auto ik_iteration = [&]()
            {
                if constexpr (Traits::extra == 0)
                {
                    auto seed = rng->next();
                    if (goal_roots < settings.ik_pool_size and region.project(seed) and Robot::in_bounds(seed) and
                        validate_configuration<Robot, rake>(seed, environment))
                    {
                        if (const auto root = add_goal_node(seed, goal_free))
                        {
                            ++goal_roots;
                            goal_parents[*root] = *root;
                            join_goal_node(*root);
                            return;
                        }
                    }
                }

                if (goal_free == 0)
                {
                    return;
                }

                const auto sample = rng->next();
                typename Traits::StateBuffer sample_array;
                sample.to_array(sample_array.data());
                const auto nearest = goal_tree.nearest(sample_array.data());
                const auto extension = lp.steer(
                    Configuration(goal_at(nearest->first)),
                    sample,
                    nearest->second,
                    settings.range,
                    false,
                    environment);

                if (extension.status == SteerStatus::Trapped or extension.status == SteerStatus::Rejected)
                {
                    return;
                }

                const auto [last, truncated] = insert_chain<Robot, Space>(
                    extension.waypoints,
                    nearest->first,
                    [&](const Configuration &c, std::size_t parent) { return add_goal_node(c, parent); });
                if (truncated or last == nearest->first)
                {
                    return;
                }

                join_goal_node(last);
            };

            add_node(start, 0);
            walk(0);

            while (not solution and iter++ < settings.max_iterations and has_room())
            {
                if (timed and settings.tree_dump_iter > 0 and iter == settings.tree_dump_iter)
                {
                    for (std::size_t i = 0; i < free_index; ++i)
                    {
                        const auto cfg = Configuration(buffer_index(i)).to_array();
                        const double t_node = static_cast<double>(buffer_index(i)[ambient_dimension]);
                        std::fprintf(stderr, "TREENODE %zu %zu %.6f %.6f %.6f", i, static_cast<std::size_t>(parents[i]), t_node,
                                     static_cast<double>(times[i]), static_cast<double>(due_at(static_cast<float>(t_node))));
                        for (auto j = 0U; j < ambient_dimension; ++j) { std::fprintf(stderr, " %.6f", static_cast<double>(cfg[j])); }
                        std::fprintf(stderr, "\n");
                    }
                    std::fprintf(stderr, "TREEEND n=%zu iter=%zu\n", free_index, static_cast<std::size_t>(iter));
                }
                if (timed and settings.time_log and iter % 500 == 0)
                {
                    const double fl = static_cast<double>(times[frontier_index] - due_at(t_front));
                    std::fprintf(stderr, "TIMELOG iter=%zu frontier_late=%.6f frontier_t=%.6f recent_mean_late=%.6f recent_n=%zu\n",
                                 static_cast<std::size_t>(iter), fl, static_cast<double>(t_front),
                                 late_n ? late_sum / static_cast<double>(late_n) : 0., late_n);
                    late_sum = 0.;
                    late_n = 0;
                }

                // timed + frontier_skip_late: the frontier attempt is skipped when the frontier node is late by at least the threshold
                const bool frontier_skipped = timed and times[frontier_index] - due_at(t_front) >= settings.frontier_skip_late;
                if (frontier_skipped and settings.time_log)
                {
                    std::fprintf(stderr, "TIMELOG frontier_skip iter=%zu frontier_late=%.6f\n", static_cast<std::size_t>(iter),
                                 static_cast<double>(times[frontier_index] - due_at(t_front)));
                }
                if (settings.frontier_attempt and not frontier_skipped)
                {
                    att_calls[1]++;
                    if (const auto front = explore(1))
                    {
                        att_ok[1]++;
                        walk(*front);
                        if (not solution and goal_free > 0)
                        {
                            join_start_node(*front);
                        }
                    }
                }

                att_calls[0]++;
                if (not solution and has_room())
                {
                    if (timed)
                    {
                        if (t_front > time_last_front + 1e-4F) { time_last_front = t_front; time_stall = 0; } else { time_stall++; }
                        time_w = 2.F * settings.time_tol * std::min(1.F, static_cast<float>(time_stall) / std::max(settings.time_T, 1e-3F));
                    }

                    if (settings.band_r0 > 0.F)
                    {
                        if (t_front > bw_last_front + 1e-4F) { bw_last_front = t_front; bw_stall = 0; } else { bw_stall++; }
                        const float r_grow = std::min(settings.band_cap, settings.band_r0 * std::exp2(static_cast<float>(bw_stall) / std::max(settings.band_T, 1e-3F)));
                        if (settings.band_log_uniform)
                        {
                            const float r_hi = std::min(r_grow, std::max(settings.band_r0, t_front - 1e-6F));
                            if (r_hi > settings.band_r0)
                            {
                                const float u = xorshift01(bw_state);
                                bw_radius = settings.band_r0 * std::pow(r_hi / settings.band_r0, u);
                            }
                            else
                            {
                                bw_radius = r_hi;
                            }
                        }
                        else
                        {
                            bw_radius = r_grow;
                        }
                        if (bw_radius >= t_front) { bw_whole++; }
                    }

                    if (const auto added = explore(0))
                    {
                        att_ok[0]++;
                        walk(*added);
                        if (not solution and goal_free > 0)
                        {
                            join_start_node(*added);
                        }
                    }
                }

                if (ik_on and not solution)
                {
                    ik_credit += settings.ik_rate;
                    if (ik_credit >= 1.F)
                    {
                        ik_credit -= 1.F;
                        ik_iteration();
                    }
                }
            }

            if (solution)
            {
                auto current = *solution;
                result.path.emplace_back(buffer_index(current));
                if (timed) { result.times.push_back(times[current]); }
                while (parents[current] != current)
                {
                    const auto parent = parents[current];
                    result.path.emplace_back(buffer_index(parent));
                    if (timed) { result.times.push_back(times[parent]); }
                    result.cost += Traits::distance(
                        result.path[result.path.size() - 1], result.path[result.path.size() - 2]);
                    current = parent;
                }

                std::reverse(result.path.begin(), result.path.end());
                if (timed) { std::reverse(result.times.begin(), result.times.end()); }

                // Joined the goal tree: continue from the joined goal node down to its root.
                if (joined)
                {
                    auto g = goal_join;
                    while (goal_parents[g] != g)
                    {
                        g = goal_parents[g];
                        result.path.emplace_back(goal_at(g));
                        if (timed) { result.times.push_back(std::numeric_limits<float>::quiet_NaN()); }
                        result.cost += Traits::distance(
                            result.path[result.path.size() - 1], result.path[result.path.size() - 2]);
                    }
                }

                result.solved = true;
            }
            else if (settings.return_partial and free_index > 0)
            {
                // Not solved: the path to the node with the highest t (result.solved stays false), for a caller that can use a plan
                // that stops short, as a receding horizon that only executes the first part of the plan can
                auto current = frontier_index;
                result.path.emplace_back(buffer_index(current));
                if (timed) { result.times.push_back(times[current]); }
                while (parents[current] != current)
                {
                    current = parents[current];
                    result.path.emplace_back(buffer_index(current));
                    if (timed) { result.times.push_back(times[current]); }
                }

                std::reverse(result.path.begin(), result.path.end());
                if (timed) { std::reverse(result.times.begin(), result.times.end()); }
            }

            result.nanoseconds = vamp::utils::get_elapsed_nanoseconds(start_time);
            result.iterations = iter;
            result.size.emplace_back(tree.size());

            // diagnostics: successful and failed extensions toward samples, and (for a curve Space) how many nodes lie in each
            // twentieth of the curve (t in [0, 1])
            result.size.emplace_back(extend_counter_succeeded);
            result.size.emplace_back(extend_counter_failed);
            result.size.emplace_back(explore_calls);
            result.size.emplace_back(sample_project_failures);
            for (const auto b : pick_bins)
            {
                result.size.emplace_back(b);
            }
            if constexpr (Traits::extra > 0)
            {
                std::array<std::size_t, 20> bins{};
                for (std::size_t i = 0; i < free_index; ++i)
                {
                    const float t = buffer_index(i)[ambient_dimension];
                    bins[std::min<std::size_t>(19, static_cast<std::size_t>(std::max(0.F, t) * 20.F))]++;
                }

                for (const auto b : bins)
                {
                    result.size.emplace_back(b);
                }

                // diagnostics for the RB-Y1 (torso joints 3 to 8 of the ambient configuration): for each 0.05 of t up to 0.4,
                // the number of distinct cells (0.3 rad grid) the nodes' torso values fall in, and each torso joint's min and
                // max, as (value + 10) * 1e5
                constexpr std::size_t first_torso = 3;
                constexpr std::size_t n_torso = 6;
                if constexpr (ambient_dimension >= first_torso + n_torso)
                {
                    for (std::size_t band = 0; band < 8; ++band)
                    {
                        std::unordered_set<std::uint64_t> cells;
                        std::array<float, n_torso> lo;
                        std::array<float, n_torso> hi;
                        lo.fill(1e9F);
                        hi.fill(-1e9F);
                        for (std::size_t i = 0; i < free_index; ++i)
                        {
                            const float *node = buffer_index(i);
                            const float t = node[ambient_dimension];
                            if (t < 0.05F * static_cast<float>(band) or t >= 0.05F * static_cast<float>(band + 1))
                            {
                                continue;
                            }

                            std::uint64_t key = 1469598103934665603ULL;
                            for (std::size_t j = 0; j < n_torso; ++j)
                            {
                                const float v = node[first_torso + j];
                                lo[j] = std::min(lo[j], v);
                                hi[j] = std::max(hi[j], v);
                                key = (key ^ static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / 0.3F)) + 1000)) *
                                      1099511628211ULL;
                            }

                            cells.insert(key);
                        }

                        result.size.emplace_back(cells.size());
                        for (std::size_t j = 0; j < n_torso; ++j)
                        {
                            result.size.emplace_back(
                                lo[j] > hi[j] ? 0 : static_cast<std::size_t>((lo[j] + 10.F) * 1e5F));
                            result.size.emplace_back(
                                lo[j] > hi[j] ? 0 : static_cast<std::size_t>((hi[j] + 10.F) * 1e5F));
                        }
                    }
                }
            }

            for (const auto c : explore_failures)
            {
                result.size.emplace_back(c);
            }

            result.size.emplace_back(monotone_rejects);
            for (const auto c : walk_failures)
            {
                result.size.emplace_back(c);
            }

            // diagnostics (every run): extensions and walks that succeeded, and the base radius growth (0 unless base_step_grow)
            std::fprintf(stderr, "COUNTS extends_ok=%zu extends_failed=%zu walks=%zu walks_ok=%zu walk_steps=%zu walk_steps_ok=%zu grow_projection=%zu guide_steps=%zu fit_shrunk=%zu guide_explores=%zu reach_rejects=%zu dead_rejects=%zu reach_samples=%zu reach_sample_empty=%zu proj_iters_all=%zu proj_n_all=%zu\n",
                         extend_counter_succeeded, extend_counter_failed, walks_total, walks_ok, walk_steps, walk_failures[11], grow_projection, guide_steps,
                         fit_shrunk, guide_explores, reach_rejects, dead_rejects, reach_samples, reach_sample_empty, proj_iters_all, proj_n_all);
            if (settings.speed_box != 0 or clock_walk or star)
            {
                // planner-study counters (printed only when one of its settings is on, so the default output is unchanged)
                std::fprintf(stderr, "STUDY box_steers=%zu box_zero=%zu clock_steps=%zu clock_early=%zu star_queries=%zu star_validates=%zu "
                             "star_reparented=%zu star_rescued=%zu rewire_validates=%zu rewired=%zu\n", box_steers, box_zero,
                             clock_steps, clock_early, star_queries, star_validates, star_reparented, star_rescued, rewire_validates, rewired);
            }
            result.size.emplace_back(walk_steps);
            for (const auto c : dt_ahead) { result.size.emplace_back(c); }
            for (const auto c : dt_behind) { result.size.emplace_back(c); }
            result.size.emplace_back(dd_rejects);
            for (const auto c : proj_exit) { result.size.emplace_back(c); }
            for (const auto c : proj_err) { result.size.emplace_back(c); }
            result.size.emplace_back(proj_iters);
            for (const auto c : drift_kind) { result.size.emplace_back(c); }
            for (const auto c : t_all) { result.size.emplace_back(c); }
            for (const auto c : t_noproj) { result.size.emplace_back(c); }
            for (const auto c : base_noproj) { result.size.emplace_back(c); }
            for (const auto c : base_ok) { result.size.emplace_back(c); }
            for (const auto c : drift_thr) { result.size.emplace_back(c); }
            for (const auto c : drift_ratio_prev) { result.size.emplace_back(c); }
            for (const auto c : drift_ratio_start) { result.size.emplace_back(c); }
            for (const auto c : pick_gap) { result.size.emplace_back(c); }
            result.size.emplace_back(static_cast<std::size_t>(t_front * 1e6F));
            result.size.emplace_back(walks_total);
            result.size.emplace_back(walks_past);
            result.size.emplace_back(walks_cap);
            for (const auto c : walk_gap) { result.size.emplace_back(c); }
            for (const auto c : walk_gap_past) { result.size.emplace_back(c); }
            result.size.emplace_back(tree_count);
            for (const auto c : att_calls) { result.size.emplace_back(c); }
            for (const auto c : att_ok) { result.size.emplace_back(c); }
            for (const auto c : att_walks) { result.size.emplace_back(c); }
            for (const auto c : att_walks_past) { result.size.emplace_back(c); }
            for (const auto &m : fail_mode) { for (const auto c : m) { result.size.emplace_back(c); } }
            for (const auto &m : drift_step) { for (const auto c : m) { result.size.emplace_back(c); } }
            result.size.emplace_back(state_dim_cap);
            result.size.emplace_back(static_cast<std::size_t>(result.nanoseconds));
            result.size.emplace_back(6666668);   // marker: adaptive window: picks from the window, iterations with the window covering all of t, empty windows, final radius x1e6
            result.size.emplace_back(bw_picks);
            result.size.emplace_back(bw_whole);
            result.size.emplace_back(bw_nocand);
            result.size.emplace_back(static_cast<std::size_t>(bw_radius * 1e6F));
            result.size.emplace_back(9999999);   // marker: NoLaneProjected steers by projection exit x joint at a limit, and per-joint limit hits (walk, then explore)
            for (const auto c : walk_np_exit_limit) { result.size.emplace_back(c); }
            for (const auto c : walk_np_joint) { result.size.emplace_back(c); }
            for (const auto c : explore_np_exit_limit) { result.size.emplace_back(c); }
            for (const auto c : explore_np_joint) { result.size.emplace_back(c); }
            result.size.emplace_back(9999998);   // marker: the same flag for steers that worked: walk [2], walk per joint [32], explore [2], explore per joint [32]
            for (const auto c : walk_ok_limit) { result.size.emplace_back(c); }
            for (const auto c : walk_ok_joint) { result.size.emplace_back(c); }
            for (const auto c : explore_ok_limit) { result.size.emplace_back(c); }
            for (const auto c : explore_ok_joint) { result.size.emplace_back(c); }
            if (timed)
            {
                result.size.emplace_back(time_rejects);
                result.size.emplace_back(time_clamped);
                for (const auto c : time_refused_ratio) { result.size.emplace_back(c); }
            }

            // marker 7777771, then 85 counts, always last: reach_rejects, dead_rejects, exploration steers by SteerFailure
            // [12] (11: ok), walk steps by SteerFailure [12], and the time-refused nodes by the joint whose travel set their
            // earliest arrival [32]
            result.size.emplace_back(7777771);
            result.size.emplace_back(reach_rejects);
            result.size.emplace_back(dead_rejects);
            for (const auto c : explore_failures) { result.size.emplace_back(c); }
            for (const auto c : walk_failures) { result.size.emplace_back(c); }
            for (const auto c : refused_joint) { result.size.emplace_back(c); }
            // then the projections: exits of the exploration steers that found no projected lane [4] (Converged, MaxIterations,
            // Stalled, Drifted) and their iterations, the base move of the exploration steps by log bins [9] that failed
            // that way and [9] that worked, the iterations and count of every exploration steer's projection, and the
            // reach-conditioned draws (landed, none landed): 83 + 2 = 85 counts after the marker
            for (const auto c : proj_exit) { result.size.emplace_back(c); }
            result.size.emplace_back(proj_iters);
            for (const auto c : base_noproj) { result.size.emplace_back(c); }
            for (const auto c : base_ok) { result.size.emplace_back(c); }
            result.size.emplace_back(proj_iters_all);
            result.size.emplace_back(proj_n_all);
            result.size.emplace_back(reach_samples);
            result.size.emplace_back(reach_sample_empty);

            return result;
        }
    };
}  // namespace vamp::planning
