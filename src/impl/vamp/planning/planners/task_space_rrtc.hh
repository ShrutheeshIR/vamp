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

            const bool thinning = settings.walk_keep_fraction > 0.F and settings.walk_keep_fraction < 1.F;
            const std::size_t capacity =
                thinning ? settings.max_samples * static_cast<std::size_t>(std::ceil(2.F / settings.walk_keep_fraction))
                         : settings.max_samples;

            // One tree's state. The forward tree (F) grows from the start toward t = 1; a backward tree grows from the end
            // toward t = 0 by the same operations mirrored: t moves the other way, and its clock runs in negated time (times
            // holds -tau and its schedule is -due(t)), so the forward timing rules read as the backward ones unchanged.
            using SampleType = std::decay_t<decltype(rng->next())>;
            struct Tree
            {
                Tree(std::size_t cap, bool forward)
                  : fwd(forward)
                  , sgn(forward ? 1.F : -1.F)
                  , buffer(vamp::utils::buffer_alloc<float, FloatVectorAlignment>(cap * Configuration::num_scalars_rounded))
                  , parents(vamp::utils::buffer_alloc<std::size_t, FloatVectorAlignment>(cap))
                {
                }
                bool fwd;
                float sgn;
                NN<Space> nn;
                vamp::utils::buffer_ptr<float> buffer;
                vamp::utils::buffer_ptr<std::size_t> parents;
                std::vector<float> times, radii, base_r;
                std::vector<float> travel;  // timed: each node's travel time from its parent along the traced step (0 at a root)
                std::size_t free_index{0}, tree_count{0};
                bool deferring{false};
                std::vector<std::size_t> pending;
                std::uint32_t thin_state{2463534242U}, base_state{1812433253U}, relt_state{2654435761U}, bw_state{2463534242U}, plain_state{3141592653U};
                std::uint32_t tau_state{0};
                std::size_t frontier_index{0};
                float t_front{0.F};
                float t_slack_front{-1.F};
                std::size_t slack_frontier_index{0};
                bool has_slack_frontier{false};
                std::vector<std::vector<std::size_t>> bw_bins;
                float bw_radius{0.F}, bw_last_front{-1.F};
                std::size_t bw_stall{0};
                float time_last_front{-1.F};
                std::size_t time_stall{0};
                float time_w{0.F}, shared_offset{0.F};
                std::optional<SampleType> shared_sample;
                std::vector<float> walk_aim;  // walk_aim_fraction: the last extend's sample, taken (and cleared) by the next walk
            };
            Tree F(capacity, true);
            auto &tree = F.nn;
            tree.reserve(settings.max_samples);
            tree.set_epsilon(settings.nn_epsilon);
            F.radii.clear();   // per-node arrays grow with the tree (grow_node_arrays), not to capacity up front
            auto &radii = F.radii;
            // per-node base radius (base_step_grow): starts at r0 = base_step_min for every node, grows on failed steps; the base's own
            // step needs the decoupled step (t_step_cap) and the two planar base joints (base_joints)
            const bool adaptive_base_enabled = Traits::extra > 0 and settings.base_step_grow > 1.F and settings.base_step_max > 0.F and
                                               settings.base_joints.size() == 2 and settings.t_step_cap > 0.F;
            if (not settings.base_joints.empty() and not adaptive_base_enabled)
            {
                throw std::invalid_argument("base_joints: the base is left out of the nearest-neighbor metric, so it needs its own step: "
                                            "two joints, t_step_cap > 0, base_step_grow > 1 and base_step_max > 0");
            }
            F.base_r.clear();
            auto &base_r = F.base_r;
            std::size_t grow_projection = 0;
            // diagnostics: wall time per phase (inclusive of nested phases), printed as the PTIME line
            std::array<double, 8> ptime{};
            std::array<std::size_t, 8> pcount{};
            struct PhaseTimer
            {
                double &acc; std::size_t &n; std::chrono::steady_clock::time_point t0{std::chrono::steady_clock::now()};
                PhaseTimer(double &a, std::size_t &c) : acc(a), n(c) {}
                ~PhaseTimer() { acc += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(); ++n; }
            };
            const auto ptime_start = std::chrono::steady_clock::now();   // diagnostics: radius grown after a projection failure
            std::array<std::size_t, 4> proj_exit{};   // diagnostics: how the projection ended in steers that failed with NoLaneProjected (Converged, MaxIterations, Stalled, Drifted)
            std::array<std::size_t, 9> proj_err{};    // and sqrt(best squared error) of those: log bins <1e-3,3e-3,0.01,0.03,0.1,0.3,1,3,>=3
            std::array<std::size_t, 2> drift_kind{};   // diagnostics: Drifted projections that tripped on the move from the previous iterate / from the start
            std::array<std::size_t, 10> t_all{};      // node t (0.1 bins) of every steer
            std::array<std::size_t, 10> t_noproj{};   // node t of steers that failed with NoLaneProjected
            std::array<std::size_t, 9> base_noproj{}; // largest move (m) of the base-xy joints (settings.base_joints) in the step: NoLaneProjected steers, log bins <0.01,0.03,0.1,0.3,1,3,10,30,>=30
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
            auto &frontier_index = F.frontier_index;       // the node with the highest t so far
            auto &t_slack_front = F.t_slack_front;         // highest t among nodes with lateness < 0.5 * time_tol
            auto &slack_frontier_index = F.slack_frontier_index;
            auto &has_slack_frontier = F.has_slack_frontier;
            std::size_t walks_total = 0, walks_past = 0, walks_cap = 0, walks_ok = 0;   // walks_ok: walks with at least one accepted step  // walks run, ended with t past the frontier at their start, used all max_greedy_steps attempts
            std::array<std::size_t, 8> walk_gap{}, walk_gap_past{};      // (frontier t at start) - (start node t), same bins as pick_gap; and those that passed the frontier
            std::array<std::size_t, 8> pick_gap{};    // diagnostics: (highest t in the tree) - (t of the picked node); log bins <1e-3,3e-3,.01,.03,.1,.3,.6,>=.6
            auto &t_front = F.t_front;                // the highest t of any node so far
            std::array<std::size_t, 7> drift_ratio_start{};  // (distance from the start) / threshold, same bins
            std::size_t proj_iters = 0;               // sum of their projection iterations
            std::size_t dd_rejects = 0;  // diagnostics: samples dropped because they lie outside the nearest node's domain
            const bool separate_nn_weight = Traits::extra > 0 and settings.nn_parameter_weight >= 0.F;
            tree.set_parameter_weight(separate_nn_weight ? settings.nn_parameter_weight : parameter_weight);
            const float nn_t_weight = separate_nn_weight ? settings.nn_parameter_weight : parameter_weight;  // the band's pick uses the tree's metric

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

            // the nearest-neighbor metric: the run's one joint metric W (settings.joint_weights), the same W as the steer, the
            // local planner's drift guard and the projection step (ConstraintSettings::metric_weights), without the planar base
            // (settings.base_joints) when the base takes its own step: a sample has no base (the base has no real bounds)
            const auto is_base = [&](std::size_t j)
            { return std::find(settings.base_joints.begin(), settings.base_joints.end(), j) != settings.base_joints.end(); };
            const bool nn_weighted = Traits::extra > 0 and not settings.base_joints.empty();
            std::array<float, ambient_dimension> nn_weight;
            std::array<float, ambient_dimension> nn_weight2;
            for (auto j = 0U; j < ambient_dimension; ++j)
            {
                nn_weight[j] = is_base(j) ? 0.F : joint_weight[j];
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

            auto &buffer = F.buffer;
            auto &parents = F.parents;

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

            auto &free_index = F.free_index;
            auto &tree_count = F.tree_count;   // nodes in the nearest-neighbor tree (all nodes unless the walk thins them)
            [[maybe_unused]] auto &deferring = F.deferring;     // while a walk runs under thinning, its nodes wait for the tree decision
            [[maybe_unused]] auto &pending = F.pending;
            const auto xorshift01 = [](std::uint32_t &st)
            {
                st ^= st << 13;
                st ^= st >> 17;
                st ^= st << 5;
                return static_cast<float>(st >> 8) / 16777216.F;
            };
            const auto has_room_t = [&](const Tree &T) { return T.free_index < capacity and T.tree_count < settings.max_samples; };
            const auto has_room = [&]() { return has_room_t(F); };
            // Timing (TaskSpaceRRTCSettings::joint_speed): the arrival time tau of every node, the offset of the nodes being
            // added (time_offset), the offset drawn for the iteration's frontier attempt (shared_offset, reused by its nearest
            // attempt), and the rejections of nodes the robot cannot reach in time.
            const bool timed = not settings.joint_speed.empty();
            F.times.clear();
            F.travel.clear();
            auto &times = F.times;
            float time_offset = 0.F;
            bool time_in_walk = false;  // the offset in use belongs to a goal-directed walk (its nodes take the earliest arrival, add_node)
            double late_sum = 0.;       // diagnostics: sum and count of the lateness (tau - due) of the nodes added since the last report
            std::size_t late_n = 0;
            F.tau_state = settings.time_seed;
            std::size_t time_rejects = 0;
            // Timed diagnostics (appended at the end of result.size): nodes refused because the parent cannot reach their window,
            // nodes whose arrival was clamped up to the earliest reachable time, and the refused nodes by the ratio of their
            // travel to the time the window still allows (bins: <= 0 s, < 1x, < 2x, < 5x, >= 5x)
            std::size_t time_clamped = 0;
            std::array<std::size_t, 5> time_refused_ratio{};
            auto &time_last_front = F.time_last_front;   // the frontier's t when the offset range last reset
            auto &time_stall = F.time_stall;             // iterations since the frontier's t last advanced
            auto &time_w = F.time_w;                     // the current half width of the offset range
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
            // timed: the time a step from t_from to t_to covers on the schedule (seconds, >= 0). Under W = 1/v a step's length
            // is in seconds too, so a step's drift-guard length is the larger of its joint length and this (a step that only moves
            // t still allows the joints the motion its time permits)
            const auto time_covered = [&](float t_from, float t_to) -> float
            { return (timed and t_to > t_from) ? std::max(0.F, due_at(t_to) - due_at(t_from)) : 0.F; };
            // timed: the time the joints have for a step from a node (arrived at tau_from) to curve parameter t_to: until the
            // latest arrival the clock accepts there, due(t_to) + time_clamp_limit (time_tol when negative). The projection's
            // drift guard uses it (ConstraintSet::set_time_budget): a move is allowed exactly when the robot can make it in time.
            const auto time_budget_for = [&](float tau_from, float t_to) -> float
            {
                const float limit = settings.time_clamp_limit < 0.F ? settings.time_tol : settings.time_clamp_limit;
                return std::max(1e-6F, due_at(t_to) + limit - tau_from);
            };
            // the same two in a tree's own clock (a backward tree's runs in negated time; t moves the other way)
            const auto tcovered = [&](const Tree &T, float t_from, float t_to) -> float
            {
                return (timed and (T.fwd ? t_to > t_from : t_to < t_from))
                           ? std::max(0.F, T.sgn * due_at(t_to) - T.sgn * due_at(t_from))
                           : 0.F;
            };
            const auto tbudget = [&](const Tree &T, float tau_from, float t_to) -> float
            {
                const float limit = settings.time_clamp_limit < 0.F ? settings.time_tol : settings.time_clamp_limit;
                return std::max(1e-6F, T.sgn * due_at(t_to) + limit - tau_from);
            };
            // the waypoint a step from t may not pass: the next one ahead in the tree's direction (none: -1)
            const auto next_stop = [&](const Tree &T, float t) -> float
            {
                const auto &sw = settings.stop_waypoints;
                if (sw.empty()) { return -1.F; }
                if (T.fwd)
                {
                    const auto it = std::upper_bound(sw.begin(), sw.end(), t + 1e-6F);
                    return it != sw.end() ? *it : -1.F;
                }
                const auto it = std::lower_bound(sw.begin(), sw.end(), t - 1e-6F);
                return it != sw.begin() ? *(it - 1) : -1.F;
            };
            // diagnostics (time_log): one line per explore (kind 0) or walk (kind 1) steer with its projection's anatomy
            const auto log_proj = [&](const auto &planner, int kind, std::size_t parent, float t_from, float t_to, float budget, const auto &ext)
            {
                const auto &dg = planner.diagnostics();
                const auto &pd = dg.projection;
                std::fprintf(stderr,
                             "TIMELOG proj kind=%d iter=%zu mode=%zu parent=%zu t_from=%.6f t_to=%.6f budget=%.6f status=%d failure=%d exit=%d "
                             "err=%.3e e0=%.3e e1=%.3e e2=%.3e nc=%d travel=%.6f old_inner=%d old_outer=%d drift_l2=%.6f "
                             "step_len=%.6f limits=%u\n",
                             kind, iter, cur_mode, parent, static_cast<double>(t_from), static_cast<double>(t_to),
                             static_cast<double>(budget), static_cast<int>(ext.status), static_cast<int>(dg.failure),
                             static_cast<int>(pd.exit), static_cast<double>(pd.best_error),
                             static_cast<double>(pd.err_by_constraint[0]), static_cast<double>(pd.err_by_constraint[1]),
                             static_cast<double>(pd.err_by_constraint[2]), static_cast<int>(pd.n_constraints),
                             static_cast<double>(pd.travel_start), pd.old_guard_trip ? 1 : 0, dg.old_outer_trip ? 1 : 0,
                             static_cast<double>(dg.drift), static_cast<double>(dg.step_length), pd.limit_mask);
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
            // The time the robot needs from parent a to child b along the path the step traced: when the local planner's last
            // successful steer went from a to b, the sum of travel_time over its projected lanes (the path bends, so this can
            // exceed the straight line's time); otherwise the straight line's travel_time
            const auto path_travel_time = [&](const auto &a, const auto &b) -> float
            {
                if constexpr (LocalPlanner::projecting)
                {
                    Configuration from;
                    typename LocalPlanner::Waypoints lanes;
                    if (lp.last_trace(from, lanes) and from.to_array() == a and lanes.back().to_array() == b)
                    {
                        float total = 0.F;
                        auto prev = a;
                        for (const auto &w : lanes)
                        {
                            const auto cur = w.to_array();
                            total += travel_time(prev, cur);
                            prev = cur;
                        }
                        return std::max(total, travel_time(a, b));
                    }
                    // an edge checked by validate (parent choice, rewiring): the path that validate traced
                    if (lp.last_validate_trace(from, lanes) and from.to_array() == a and lanes.back().to_array() == b)
                    {
                        float total = 0.F;
                        auto prev = a;
                        for (const auto &w : lanes)
                        {
                            const auto cur = w.to_array();
                            total += travel_time(prev, cur);
                            prev = cur;
                        }
                        return std::max(total, travel_time(a, b));
                    }
                }
                return travel_time(a, b);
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

            std::size_t proj_iters_all = 0;  // diagnostics: projection iterations of every exploration steer that projected or
            std::size_t proj_n_all = 0;      // failed to (None or NoLaneProjected), and how many
            // diagnostics: the joint whose travel set each refused node's earliest arrival (time_rejects by joint)
            std::array<std::size_t, 32> refused_joint{};

            // the band (settings.band_r0): the nearest-neighbor tree's nodes by t (1000 bins), its radius and stall count
            static constexpr std::size_t bw_nb = 1000;
            const bool band_on = Traits::extra > 0 and settings.band_r0 > 0.F;
            F.bw_bins.assign(band_on ? bw_nb : 0, {});
            auto &bw_bins = F.bw_bins;
            const auto bw_bin_of = [](float t)
            { return std::min<std::size_t>(bw_nb - 1, static_cast<std::size_t>(std::max(0.F, t) * static_cast<float>(bw_nb))); };
            F.bw_radius = settings.band_r0;
            auto &bw_radius = F.bw_radius;
            auto &bw_last_front = F.bw_last_front;
            auto &bw_stall = F.bw_stall;
            std::size_t bw_picks = 0, bw_whole = 0, bw_nocand = 0;
            std::size_t bw_plain = 0;   // nearest-neighbor attempts made plain (settings.plain_fraction)
            std::vector<std::size_t> bw_cum;
            // settings.nn_lateness: the node's lateness past the window's early edge (s), its extra nearest-neighbor term
            const bool nn_late_on = timed and settings.nn_lateness;
            const auto nn_late_of_t = [&](const Tree &T, std::size_t index) -> float
            {
                if (not nn_late_on) { return 0.F; }
                const float t_i = (T.buffer.get() + index * Configuration::num_scalars_rounded)[ambient_dimension];
                return std::max(0.F, T.times[index] - (T.sgn * due_at(t_i) - settings.time_tol + settings.time_early_margin));
            };
            const auto nn_late_of = [&](std::size_t index) -> float { return nn_late_of_t(F, index); };
            const auto tree_insert_impl_t = [&](Tree &T, std::size_t index, const float *ptr)
            {
                const PhaseTimer pt_3_(ptime[3], pcount[3]);   // diagnostics: time per phase (PTIME line)
                T.nn.insert(index, ptr, nn_late_of_t(T, index));
                if (settings.time_log)
                {
                    // diagnostics: the node is now in the nearest-neighbor tree (walk nodes may be kept out, walk_keep_fraction)
                    std::fprintf(stderr, "TIMELOG nninsert idx=%zu pen=%.5f\n", index, static_cast<double>(nn_late_of_t(T, index)));
                }
                if (band_on) { T.bw_bins[bw_bin_of(ptr[ambient_dimension])].push_back(index); }
            };
            // diagnostics (time_log): the planar base x, y of the last exploration step's sampled target, read by the refused-edge log
            float sampled_base_xy[2] = {0.F, 0.F};
            // diagnostics (time_log): how many refused non-walk full configurations have been printed (TIMELOGQ, first 5000)
            std::size_t refused_full_logged = 0;

            // Reach data (TaskSpaceRRTCSettings::reach_t): how far the base point (bx, by) is out of reach of the farthest end
            // effector target at curve parameter t (<= 0: every target within its reach_radius + reach_margin)
            const bool reaching = Traits::extra > 0 and not settings.reach_t.empty();
            const std::size_t reach_E = settings.reach_radius.size();
            if (reaching and (reach_E == 0 or settings.reach_xy.size() != settings.reach_t.size() * reach_E * 2 or
                              settings.reach_joints.size() != 2 or settings.reach_joints[0] >= ambient_dimension or
                              settings.reach_joints[1] >= ambient_dimension))
            {
                throw std::invalid_argument("reach: reach_xy must hold reach_t.size() x reach_radius.size() planar points, and "
                                            "reach_joints two joint indices");
            }
            if ((settings.reach_reject or settings.dead_speed > 0.F) and not reaching)
            {
                throw std::invalid_argument("reach_reject / dead_speed need reach_t");
            }
            if (settings.dead_speed > 0.F and not timed)
            {
                throw std::invalid_argument("dead_speed needs timing (joint_speed)");
            }
            std::size_t reach_rejects = 0;   // diagnostics: exploration targets dropped by reach_reject
            std::size_t fit_shrunk = 0;      // diagnostics: exploration steps shrunk to fit the window (time_step_fit)
            std::size_t dead_rejects = 0;    // diagnostics: nodes refused by dead_speed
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
            [[maybe_unused]] const auto reach_excess = [&](float bx, float by, float t) -> float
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

            // the per-node arrays of a tree, sized as it grows (doubling) instead of to capacity at the start: with walk thinning
            // capacity is max_samples * ceil(2 / walk_keep_fraction) (4e6 nodes at 0.1), and filling four such arrays per tree
            // on every call cost more than many plans' whole search. New entries take the values the up-front fill gave them.
            const auto grow_node_arrays = [&](Tree &T, std::size_t index)
            {
                if (index < T.radii.size()) { return; }
                const std::size_t n = std::min<std::size_t>(capacity + 1, std::max<std::size_t>(index + 1, 2 * T.radii.size() + 1024));
                T.radii.resize(n, std::numeric_limits<float>::max());
                if (adaptive_base_enabled) { T.base_r.resize(n, std::max(settings.base_step_min, 1e-4F)); }
                if (timed) { T.times.resize(n, 0.F); T.travel.resize(n, 0.F); }
            };
            const auto add_node_t = [&](Tree &T, const Configuration &c, std::size_t parent, bool root) -> std::optional<std::size_t>
            {
                const PhaseTimer pt_2_(ptime[2], pcount[2]);   // diagnostics: time per phase (PTIME line)
                auto &free_index = T.free_index;
                auto &tree_count = T.tree_count;
                auto &deferring = T.deferring;
                auto &pending = T.pending;
                auto &times = T.times;
                auto &parents = T.parents;
                auto &t_front = T.t_front;
                auto &frontier_index = T.frontier_index;
                auto &t_slack_front = T.t_slack_front;
                auto &slack_frontier_index = T.slack_frontier_index;
                auto &has_slack_frontier = T.has_slack_frontier;
                const auto buffer_index = [&T](std::size_t i) -> float * { return T.buffer.get() + i * Configuration::num_scalars_rounded; };
                const auto tdue = [&T, &due_at](float t) -> float { return T.sgn * due_at(t); };
                (void)free_index; (void)tree_count; (void)deferring; (void)pending; (void)times; (void)parents; (void)t_front;
                (void)frontier_index; (void)t_slack_front; (void)slack_frontier_index; (void)has_slack_frontier; (void)tdue;
                const auto tree_insert_impl = [&](std::size_t index, const float *ptr) { tree_insert_impl_t(T, index, ptr); };
                if (free_index >= capacity or (not deferring and tree_count >= settings.max_samples))
                {
                    return std::nullopt;
                }

                // A timed node gets tau = due(t) + time_offset, and is refused (cutting its chain, as a collision does) when the
                // robot cannot travel from the parent in tau - tau_parent. The root's tau is the schedule's at its t.
                float tau = 0.F;
                float edge_travel = 0.F;
                bool clamped_now = false;
                bool star_ran = false;             // P3: star_near holds this node's neighbours (for the rewire below)
                std::optional<float> star_travel;  // P3: the traced travel of the chosen parent's edge
                if (timed)
                {
                    const auto c_array = c.to_array();
                    if (free_index == 0 or root)
                    {
                        // a root: the start on schedule; a backward root at the latest arrival the window allows
                        const float root_limit = settings.time_clamp_limit < 0.F ? settings.time_tol : settings.time_clamp_limit;
                        tau = (root and not T.fwd) ? tdue(c_array[ambient_dimension]) - root_limit : tdue(c_array[ambient_dimension]);
                    }
                    else
                    {
                        const float due_c = tdue(c_array[ambient_dimension]);
                        tau = due_c + time_offset;
                        {
                            // never later than the clock accepts: the offset range reaches due + time_tol + time_early_margin
                            // when stalled, past the limit that the clamp below enforces only when the travel needs more time
                            const float late_cap = settings.time_clamp_limit < 0.F ? settings.time_tol : settings.time_clamp_limit;
                            tau = std::min(tau, due_c + late_cap);
                        }

                        if constexpr (Traits::extra > 0)
                        {
                            if (star and T.fwd)
                            {
                                // P3: the parent with the earliest arrival among the k nearest (validated); the node then
                                // takes the earliest arrival (the clamp below raises tau to it, floored at the early edge)
                                star_queries++;
                                star_ran = true;
                                const float t_c = c_array[ambient_dimension];
                                const auto proposed = Configuration(buffer_index(parent)).to_array();
                                // the proposed edge's traced travel, read before a validate replaces the steer's trace
                                const float travel0 = path_travel_time(proposed, c_array);
                                const float arrive0 = times[parent] + travel0;
                                star_travel = travel0;
                                T.nn.nearest(star_near, c_array.data(), settings.parent_k);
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
                                        const auto ia = Configuration(buffer_index(idx)).to_array();
                                        const float tr = path_travel_time(ia, c_array);   // the trace of this validate
                                        if (times[idx] + tr < arrive0 - 1e-4F)
                                        {
                                            star_reparented++;
                                            if (settings.star_log)
                                            {
                                                std::fprintf(stderr, "STARREP t_old=%.6f t_new=%.6f t_child=%.6f tau_old=%.6f tau_new=%.6f arrive0=%.6f arrive=%.6f travel=%.6f\n",
                                                             buffer_index(parent)[ambient_dimension], buffer_index(idx)[ambient_dimension], t_c,
                                                             times[parent], times[idx], arrive0, times[idx] + tr, tr);
                                            }
                                            parent = idx;
                                            star_travel = tr;
                                            break;
                                        }
                                    }
                                }

                                tau = due_c - settings.time_tol + settings.time_early_margin;
                            }
                        }

                        const auto p_array = Configuration(buffer_index(parent)).to_array();
                        if (time_in_walk)
                        {
                            // walk node: the earlier of the offset-based time and the parent's time plus travel, never below the
                            // window's lower edge (due - time_tol + time_early_margin): a walk does not carry its start's lateness along
                            tau = std::max(due_c - settings.time_tol + settings.time_early_margin,
                                           std::min(tau, times[parent] + (star_travel ? *star_travel : path_travel_time(p_array, c_array))));
                        }

                        // clamp the arrival to the earliest time the parent can reach (never before the parent's time plus the
                        // travel); refused only when that time is beyond the window
                        edge_travel = star_travel ? *star_travel : path_travel_time(p_array, c_array);
                        const float earliest = times[parent] + edge_travel;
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
                                    const float due_p = tdue(t_p);
                                    std::fprintf(stderr,
                                                 "TIMELOG refused parent=%zu t_parent=%.6f L_p=%.6f gap=%.6f travel=%.6f t_child=%.6f walk=%d joint=%zu offset=%.6f iter=%zu mode=%zu\n",
                                                 parent, static_cast<double>(t_p), static_cast<double>(times[parent] - due_p),
                                                 static_cast<double>(due_c - due_p), static_cast<double>(travel),
                                                 static_cast<double>(c_array[ambient_dimension]), time_in_walk ? 1 : 0,
                                                 travel_joint(p_array, c_array), static_cast<double>(time_offset), iter, cur_mode);
                                    if (settings.base_joints.size() == 2)
                                    {
                                        std::fprintf(stderr,
                                                     "TIMELOGXY refused walk=%d parent=%.6f,%.6f cand=%.6f,%.6f sampled=%.6f,%.6f t_child=%.6f\n",
                                                     time_in_walk ? 1 : 0, static_cast<double>(p_array[0]), static_cast<double>(p_array[1]),
                                                     static_cast<double>(c_array[0]), static_cast<double>(c_array[1]),
                                                     static_cast<double>(sampled_base_xy[0]), static_cast<double>(sampled_base_xy[1]),
                                                     static_cast<double>(c_array[ambient_dimension]));
                                        const std::size_t binding_joint = travel_joint(p_array, c_array);
                                        const bool in_dump_window = settings.tree_dump_iter > 0 and iter + 1000 >= settings.tree_dump_iter and iter < settings.tree_dump_iter;
                                        if (not time_in_walk and (refused_full_logged < 5000 or in_dump_window))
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
                    if (settings.dead_speed > 0.F and T.fwd and free_index > 0 and not root)
                    {
                        const auto c_array = c.to_array();
                        if (dead_at(c_array[settings.reach_joints[0]], c_array[settings.reach_joints[1]], c_array[ambient_dimension], tau))
                        {
                            dead_rejects++;
                            return std::nullopt;
                        }
                    }
                }

                grow_node_arrays(T, free_index);
                float *ptr = buffer_index(free_index);
                c.to_array(ptr);
                if (timed) { times[free_index] = tau; T.travel[free_index] = edge_travel; }  // before the tree insert, which reads it (nn_lateness)
                if (deferring)
                {
                    pending.push_back(free_index);
                }
                else
                {
                    tree_insert_impl(free_index, ptr);
                    tree_count++;
                }

                parents[free_index] = (free_index == 0 or root) ? free_index : parent;
                if (timed)
                {
                    times[free_index] = tau;
                    late_sum += static_cast<double>(tau - tdue(c.to_array()[ambient_dimension]));
                    late_n++;
                    if (settings.time_log and free_index > 0)
                    {
                        const float t_c = c.to_array()[ambient_dimension];
                        const auto p_acc = Configuration(buffer_index(parent)).to_array();
                        const float t_p_acc = buffer_index(parent)[ambient_dimension];
                        const float due_p_acc = tdue(t_p_acc);
                        std::fprintf(stderr, "TIMELOG accepted offset=%.6f realized=%.6f clamped=%d t_child=%.6f walk=%d joint=%zu travel=%.6f parent_late=%.6f gap=%.6f iter=%zu mode=%zu\n",
                                     static_cast<double>(time_offset), static_cast<double>(tau - tdue(t_c)),
                                     clamped_now ? 1 : 0, static_cast<double>(t_c), time_in_walk ? 1 : 0,
                                     travel_joint(p_acc, c.to_array()),
                                     static_cast<double>(travel_time(p_acc, c.to_array())),
                                     static_cast<double>(times[parent] - due_p_acc), static_cast<double>(tdue(t_c) - due_p_acc), iter, cur_mode);
                    }
                }

                if constexpr (Traits::extra > 0)
                {
                    if (settings.rewire and star_ran and free_index > 0)
                    {
                        // P3 rewire: neighbours ahead in t that arrive earlier through the new node (star_near: its k nearest,
                        // queried before it was inserted)
                        const float t_c = ptr[ambient_dimension];
                        const auto c_arr = c.to_array();
                        for (const auto &[n, d] : star_near)
                        {
                            if (n == 0 or n == parents[free_index]) { continue; }
                            const float *np = buffer_index(n);
                            const float t_n = np[ambient_dimension];
                            if (not(t_n > t_c + 1e-4F) or not no_waypoint_between(t_c, t_n)) { continue; }
                            const auto n_arr = Configuration(np).to_array();
                            const float early_n = due_at(t_n) - settings.time_tol + settings.time_early_margin;
                            if (not(std::max(early_n, tau + travel_time(c_arr, n_arr)) < times[n] - 1e-4F)) { continue; }
                            // never make an ancestor of the new node its child (t is non-decreasing along the tree's edges
                            // under monotone_t, so the walk up stops well below t_n)
                            bool ancestor = false;
                            for (std::size_t a = parents[free_index]; ; a = parents[a])
                            {
                                if (a == n) { ancestor = true; break; }
                                if (a == 0 or buffer_index(a)[ambient_dimension] < t_n - 0.01F) { break; }
                            }

                            if (ancestor) { continue; }
                            rewire_validates++;
                            if (not lp.validate(Configuration(ptr), Configuration(np), environment)) { continue; }
                            const float tr = path_travel_time(c_arr, n_arr);
                            const float new_tau = std::max(early_n, tau + tr);
                            if (not(new_tau < times[n] - 1e-4F)) { continue; }
                            if (settings.star_log)
                            {
                                std::fprintf(stderr, "REWIRE t_new=%.6f t_child=%.6f tau_parent=%.6f old_tau=%.6f new_tau=%.6f travel=%.6f\n",
                                             t_c, t_n, tau, times[n], new_tau, tr);
                            }
                            parents[n] = free_index;
                            times[n] = new_tau;
                            T.travel[n] = tr;
                            rewired++;
                            if (std::abs(t_n - t_front) <= 1e-4F and new_tau < times[frontier_index]) { frontier_index = n; }
                        }
                    }

                    if ((T.fwd ? ptr[ambient_dimension] > t_front : ptr[ambient_dimension] < t_front) or free_index == 0)
                    {
                        t_front = ptr[ambient_dimension];
                        frontier_index = free_index;
                    }
                    else if (timed and std::abs(ptr[ambient_dimension] - t_front) <= 1e-4F and tau < times[frontier_index])
                    {
                        // timed: among nodes at the highest t, the one reached earliest (the most slack for its children)
                        frontier_index = free_index;
                    }

                    if (timed and (tau - tdue(ptr[ambient_dimension])) < 0.5F * settings.time_tol)
                    {
                        if (not has_slack_frontier or (T.fwd ? ptr[ambient_dimension] > t_slack_front : ptr[ambient_dimension] < t_slack_front))
                        {
                            t_slack_front = ptr[ambient_dimension];
                            slack_frontier_index = free_index;
                            has_slack_frontier = true;
                        }
                        else if (std::abs(ptr[ambient_dimension] - t_slack_front) <= 1e-4F and tau < times[slack_frontier_index])
                        {
                            slack_frontier_index = free_index;
                        }
                    }
                }

                return free_index++;
            };


            const auto add_node = [&](const Configuration &c, std::size_t parent) -> std::optional<std::size_t>
            { return add_node_t(F, c, parent, false); };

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


            // the same in a tree's direction (a backward tree: t non-increasing)
            [[maybe_unused]] const auto monotone_chain_t = [&](const Tree &T, float t_from, const auto &waypoints) -> bool
            {
                if (T.fwd) { return monotone_chain(t_from, waypoints); }
                if constexpr (Traits::extra > 0)
                {
                    for (const auto &waypoint : waypoints)
                    {
                        const float t = waypoint.to_array()[ambient_dimension];
                        if (t > t_from + 1e-6F) { return false; }
                        t_from = t;
                    }
                }
                return true;
            };

            // Greedy walk from `node` toward the region: one clamped LM step per added node.
            // Base guide (TaskSpaceRRTCSettings::guide_t, opt-in): the guide's planar base position and yaw at curve parameter t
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
            const auto guide_lerp = [&](const std::vector<float> &y, float t) -> float
            {
                const auto &x = settings.guide_t;
                if (t <= x.front()) { return y.front(); }
                if (t >= x.back()) { return y.back(); }
                const auto k = static_cast<std::size_t>(std::upper_bound(x.begin(), x.end(), t) - x.begin());
                const float w = (t - x[k - 1]) / (x[k] - x[k - 1]);
                return y[k - 1] + w * (y[k] - y[k - 1]);
            };
            // Move the base joints (and yaw) of `target` toward the guide at t_new, from `from`: guide_gain of the gap, each
            // capped by its joint speed over |due(t_new) - due(t_from)| / (1 + time_margin) when timed. `jitter` (m) moves
            // the guide point by a uniform offset in a disk (exploration). Returns nothing; writes target's base entries.
            std::size_t guide_walk_steps = 0, guide_explore_steps = 0;   // diagnostics
            const auto guide_pull = [&](const float *from, float *target, float t_from, float t_new, float jitter, std::uint32_t &st)
            {
                const float due_dt = timed ? std::abs(due_at(t_new) - due_at(t_from)) : 0.F;
                const auto cap_of = [&](std::size_t j)
                { return timed ? settings.joint_speed[j] * due_dt / (1.F + settings.time_margin) : 1e30F; };
                float g[2] = {guide_lerp(settings.guide_x, t_new), guide_lerp(settings.guide_y, t_new)};
                if (jitter > 0.F)
                {
                    const float rr = jitter * std::sqrt(xorshift01(st));
                    const float ang = 6.2831853F * xorshift01(st);
                    g[0] += rr * std::cos(ang);
                    g[1] += rr * std::sin(ang);
                }
                for (std::size_t a = 0; a < 2; ++a)
                {
                    const std::size_t j = settings.guide_joints[a];
                    const float cap = cap_of(j);
                    target[j] += std::max(-cap, std::min(cap, settings.guide_gain * (g[a] - from[j])));
                }
                if (yaw_guided)
                {
                    const std::size_t j = settings.guide_yaw_joint;
                    const float a0 = std::atan2(target[j + 1], target[j]);
                    const float cap = cap_of(j);
                    const float d = std::max(-cap, std::min(cap, settings.guide_gain *
                                                                   std::remainder(guide_lerp(settings.guide_yaw, t_new) - a0, 6.2831853F)));
                    target[j] = std::cos(a0 + d);
                    target[j + 1] = std::sin(a0 + d);
                }
            };

            const auto walk_impl_t = [&](Tree &T, std::size_t node)
            {
                const PhaseTimer pt_1_(ptime[1], pcount[1]);   // diagnostics: time per phase (PTIME line)
                auto &free_index = T.free_index;
                auto &tree_count = T.tree_count;
                auto &deferring = T.deferring;
                auto &pending = T.pending;
                auto &times = T.times;
                auto &parents = T.parents;
                auto &t_front = T.t_front;
                auto &frontier_index = T.frontier_index;
                auto &t_slack_front = T.t_slack_front;
                auto &slack_frontier_index = T.slack_frontier_index;
                auto &has_slack_frontier = T.has_slack_frontier;
                const auto buffer_index = [&T](std::size_t i) -> float * { return T.buffer.get() + i * Configuration::num_scalars_rounded; };
                const auto tdue = [&T, &due_at](float t) -> float { return T.sgn * due_at(t); };
                (void)free_index; (void)tree_count; (void)deferring; (void)pending; (void)times; (void)parents; (void)t_front;
                (void)frontier_index; (void)t_slack_front; (void)slack_frontier_index; (void)has_slack_frontier; (void)tdue;
                const auto load = [&buffer_index](std::size_t index) -> Lane
                {
                    Lane lane;
                    const float *ptr = buffer_index(index);
                    for (auto j = 0U; j < dimension; ++j) { lane[j] = ptr[j]; }
                    return lane;
                };
                const auto add_node = [&](const Configuration &c, std::size_t parent) { return add_node_t(T, c, parent, false); };
                std::size_t current = node;
                Lane q = load(current);
                Block block = broadcast(q);
                // walk_aim_fraction: the aim of this walk (the extend's sample), cleared so a later walk without an extend is not aimed
                const std::vector<float> aim = std::move(T.walk_aim);
                T.walk_aim.clear();
                // (the region is the forward tree's goal: a backward walk only moves t)
                float error = T.fwd ? region.squared_error(block)[{0, 0}] : 0.F;

                // With stop_waypoints, the goal region (the last waypoint's pose) counts as reached only at the end of the curve (t = 1): a reference that dwells near its final pose would
                // otherwise end the plan at the first waypoint of the dwell
                const auto at_curve_end = [&](const Lane &lane) -> bool
                {
                    if (not T.fwd) { return false; }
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
                        parameter_delta = (T.fwd ? 1.F : 0.F) - q[ambient_dimension];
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

                        if (not settings.stop_waypoints.empty() and T.fwd)
                        {
                            const auto &sw = settings.stop_waypoints;
                            const auto it = std::upper_bound(sw.begin(), sw.end(), q[ambient_dimension] + 1e-6F);
                            if (it != sw.end() and next[ambient_dimension] > *it) { next[ambient_dimension] = *it; }
                        }
                        else if (not settings.stop_waypoints.empty())
                        {
                            const float stop = next_stop(T, q[ambient_dimension]);
                            if (stop >= 0.F and next[ambient_dimension] < stop) { next[ambient_dimension] = stop; }
                        }

                    }

                    // base guide: the target's base moves toward the guide at the step's new t (forward tree only)
                    bool guided_step = false;
                    if constexpr (Traits::extra > 0)
                    {
                        guided_step = guided and T.fwd and
                                      (settings.guide_walk_fraction >= 1.F or
                                       (settings.guide_walk_fraction > 0.F and xorshift01(T.base_state) < settings.guide_walk_fraction));
                        if (guided_step)
                        {
                            const float t_new = next[ambient_dimension];
                            guide_pull(q.data(), next.data(), q[ambient_dimension], t_new, 0.F, T.base_state);
                            guide_walk_steps++;
                        }
                    }

                    if constexpr (LocalPlanner::projecting and Traits::extra > 0)
                    {
                        // On a curve manifold the LM point is only a target: it heads straight for the region and
                        // leaves the manifold. lp.steer takes the step toward it and projects onto the manifold, as
                        // every extension of a constrained RRT does (with the continuity and collision checks), and
                        // returns the chain of on-manifold waypoints. The walk then judges the chain's endpoint.
                        float aimed_norm = norm;
                        if (not aim.empty() or guided_step)
                        {
                            // the joints (not the base joints) move the fraction of the way toward the aim; a (cos, sin) pair is
                            // renormalized; the step length then counts the joint move with the t step
                            // fading along the walk (walk_aim_decay walk steps per e-fold; <= 0: constant)
                            const float f = aim.empty() ? 0.F : settings.walk_aim_fraction *
                                            (settings.walk_aim_decay > 0.F ? std::exp(-static_cast<float>(step) / settings.walk_aim_decay) : 1.F);
                            for (auto j = 0U; j < ambient_dimension; ++j)
                            {
                                if (not is_base(j) and not aim.empty()) { next[j] += f * (aim[j] - next[j]); }
                            }
                            for (auto j = 0U; j + 1 < ambient_dimension; ++j)
                            {
                                if (is_so2_cos(j))
                                {
                                    const float r = std::sqrt(next[j] * next[j] + next[j + 1] * next[j + 1]);
                                    if (r > 1e-6F) { next[j] /= r; next[j + 1] /= r; }
                                }
                            }
                            float n2 = parameter_weight * (next[ambient_dimension] - q[ambient_dimension]);
                            n2 *= n2;
                            for (auto j = 0U; j < ambient_dimension; ++j)
                            {
                                const float d = next[j] - q[j];
                                n2 += d * d * joint_weight2[j];
                            }
                            aimed_norm = std::sqrt(n2);
                        }
                        const Configuration target(next);
                        const float step_length =
                            std::max(std::min(aimed_norm, settings.range), tcovered(T, q[ambient_dimension], next[ambient_dimension]));

                        const float walk_budget = timed ? tbudget(T, times[current], next[ambient_dimension]) : -1.F;
                        lp.constraints.set_time_budget(walk_budget);
                        const auto extension = lp.steer(Configuration(buffer_index(current)), target, step_length,
                                                        std::max(settings.range, step_length), true, environment);
                        lp.constraints.set_time_budget(-1.F);
                        if (settings.time_log)
                        {
                            log_proj(lp, 1, current, q[ambient_dimension], next[ambient_dimension], walk_budget, extension);
                        }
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

                        if (settings.monotone_t and not monotone_chain_t(T, q[ambient_dimension], extension.waypoints))
                        {
                            return;
                        }

                        const Lane endpoint = lane_of(extension.endpoint());
                        const Block endpoint_block = broadcast(endpoint);
                        const float endpoint_error = T.fwd ? region.squared_error(endpoint_block)[{0, 0}] : 0.F;
                        bool progressed = endpoint_error < error;
                        if (settings.walk_by_parameter)
                        {
                            // progress along the curve: t advances
                            progressed = T.fwd ? endpoint[ambient_dimension] > q[ambient_dimension] + 1e-6F
                                               : endpoint[ambient_dimension] < q[ambient_dimension] - 1e-6F;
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

                if (T.fwd and error <= tolerance and at_curve_end(q))
                {
                    solution = current;
                }
            };

            // thinning (walk_keep_fraction): the deferred chain's nodes enter the nearest-neighbor tree with probability
            // min(1, 2 keep (k + 1) / (n + 1)), rising along the chain, the last always
            const auto flush_pending_t = [&](Tree &T)
            {
                T.deferring = false;
                const std::size_t n = T.pending.size();
                for (std::size_t k = 0; k < n; ++k)
                {
                    T.thin_state ^= T.thin_state << 13;
                    T.thin_state ^= T.thin_state >> 17;
                    T.thin_state ^= T.thin_state << 5;
                    const float u = static_cast<float>(T.thin_state >> 8) / 16777216.F;
                    const float p = std::min(1.F, 2.F * settings.walk_keep_fraction * static_cast<float>(k + 1) / static_cast<float>(n + 1));
                    if ((k + 1 == n or u < p) and T.tree_count < settings.max_samples)
                    {
                        tree_insert_impl_t(T, T.pending[k], T.buffer.get() + T.pending[k] * Configuration::num_scalars_rounded);
                        T.tree_count++;
                    }
                }
                T.pending.clear();
            };
            [[maybe_unused]] const auto flush_pending = [&]() { flush_pending_t(F); };

            const auto walk_t = [&](Tree &T, std::size_t node)
            {
                auto &free_index = T.free_index;
                auto &tree_count = T.tree_count;
                auto &deferring = T.deferring;
                auto &pending = T.pending;
                auto &times = T.times;
                auto &parents = T.parents;
                auto &t_front = T.t_front;
                auto &frontier_index = T.frontier_index;
                auto &t_slack_front = T.t_slack_front;
                auto &slack_frontier_index = T.slack_frontier_index;
                auto &has_slack_frontier = T.has_slack_frontier;
                const auto buffer_index = [&T](std::size_t i) -> float * { return T.buffer.get() + i * Configuration::num_scalars_rounded; };
                const auto tdue = [&T, &due_at](float t) -> float { return T.sgn * due_at(t); };
                (void)free_index; (void)tree_count; (void)deferring; (void)pending; (void)times; (void)parents; (void)t_front;
                (void)frontier_index; (void)t_slack_front; (void)slack_frontier_index; (void)has_slack_frontier; (void)tdue;
                const float front0 = t_front;
                const std::size_t steps0 = walk_steps;
                const std::size_t ok0 = walk_failures[11];   // accepted walk steps before this walk
                const float gap = T.sgn * (front0 - buffer_index(node)[ambient_dimension]);
                if (thinning)
                {
                    deferring = true;
                    pending.clear();
                }

                // timed: the walk keeps the offset of the node it starts from (a fixed lag behind or ahead of the schedule)
                if (timed)
                {
                    time_offset = times[node] - tdue(buffer_index(node)[ambient_dimension]);
                    time_in_walk = true;
                }

                walk_impl_t(T, node);
                if (thinning) { flush_pending_t(T); }

                walks_total++;
                if (walk_failures[11] > ok0) { walks_ok++; }
                static constexpr std::array<float, 7> wedges{1e-3F, 3e-3F, 0.01F, 0.03F, 0.1F, 0.3F, 0.6F};
                std::size_t wb = 7;
                for (std::size_t e = 0; e < 7; ++e) { if (gap < wedges[e]) { wb = e; break; } }
                walk_gap[wb]++;
                att_walks[cur_mode]++;
                if (T.fwd ? t_front > front0 + 1e-6F : t_front < front0 - 1e-6F) { walks_past++; walk_gap_past[wb]++; att_walks_past[cur_mode]++; }
                if (walk_steps - steps0 >= settings.max_greedy_steps) { walks_cap++; }
            };

            const auto walk = [&](std::size_t node) { walk_t(F, node); };

            // the start of a frontier attempt: the node with the highest t so far
            const auto sample_frontier_t = [&](const Tree &T) -> std::size_t
            {
                const PhaseTimer pt_6_(ptime[6], pcount[6]);   // diagnostics: time per phase (PTIME line)
                if (settings.slack_frontier and timed and T.has_slack_frontier)
                {
                    return T.slack_frontier_index;
                }
                return T.frontier_index;
            };
            [[maybe_unused]] const auto sample_frontier = [&]() -> std::size_t { return sample_frontier_t(F); };

            const auto explore_t = [&](Tree &T, std::size_t mode) -> std::optional<std::size_t>
            {
                const PhaseTimer pt_0_(ptime[0], pcount[0]);   // diagnostics: time per phase (PTIME line)
                auto &free_index = T.free_index;
                auto &tree_count = T.tree_count;
                auto &deferring = T.deferring;
                auto &pending = T.pending;
                auto &times = T.times;
                auto &parents = T.parents;
                auto &t_front = T.t_front;
                auto &frontier_index = T.frontier_index;
                auto &t_slack_front = T.t_slack_front;
                auto &slack_frontier_index = T.slack_frontier_index;
                auto &has_slack_frontier = T.has_slack_frontier;
                const auto buffer_index = [&T](std::size_t i) -> float * { return T.buffer.get() + i * Configuration::num_scalars_rounded; };
                const auto tdue = [&T, &due_at](float t) -> float { return T.sgn * due_at(t); };
                (void)free_index; (void)tree_count; (void)deferring; (void)pending; (void)times; (void)parents; (void)t_front;
                (void)frontier_index; (void)t_slack_front; (void)slack_frontier_index; (void)has_slack_frontier; (void)tdue;
                auto &shared_sample = T.shared_sample;
                auto &shared_offset = T.shared_offset;
                auto &tau_state = T.tau_state;
                auto &time_w = T.time_w;
                auto &bw_radius = T.bw_radius;
                auto &bw_bins = T.bw_bins;
                auto &bw_state = T.bw_state;
                auto &plain_state = T.plain_state;
                auto &base_r = T.base_r;
                auto &radii = T.radii;
                auto &relt_state = T.relt_state;
                auto &base_state = T.base_state;
                const auto add_node = [&](const Configuration &c, std::size_t parent) { return add_node_t(T, c, parent, false); };
                const auto sample_frontier = [&]() -> std::size_t { return sample_frontier_t(T); };
                const auto nn_late_of = [&](std::size_t index) -> float { return nn_late_of_t(T, index); };
                const auto tree_nearest = [&](const float *q) -> std::optional<std::pair<std::size_t, float>> { return T.nn.nearest(q); };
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
                        shared_offset = -settings.time_tol + settings.time_early_margin + time_w * u;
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
                if (settings.walk_aim_fraction > 0.F)
                {
                    T.walk_aim.assign(sample_array.begin(), sample_array.begin() + ambient_dimension);
                }

                std::size_t nearest_index = (mode == 1) ? sample_frontier() : frontier_index;
                float nearest_distance = 0.F;
                // settings.plain_fraction: this nearest-neighbor attempt ignores the band (plain RRT over all of t)
                const bool plain_attempt = mode == 0 and band_on and settings.plain_fraction > 0.F and xorshift01(plain_state) < settings.plain_fraction;
                if (plain_attempt) { bw_plain++; }
                if (mode == 0 and band_on and not plain_attempt and bw_radius < (T.fwd ? t_front : 1.F - t_front))
                {
                    // the band: the sample's t in [t_front - radius, t_front + band_r0], and the parent the nearest (in the tree's
                    // metric) of the tree nodes within the radius of t behind the frontier (of up to band_cands random ones when
                    // there are more); the frontier node is the fallback
                    // (a backward tree: the radius above its frontier, the sample's t in [t_front - band_r0, t_front + radius])
                    const float tlo = T.fwd ? t_front - bw_radius : std::max(0.F, t_front - settings.band_r0);
                    const float thi = T.fwd ? std::min(1.F, t_front + settings.band_r0) : t_front + bw_radius;
                    sample_array[ambient_dimension] = tlo + xorshift01(bw_state) * std::max(0.F, thi - tlo);
                    sample = Configuration(sample_array.data());
                    const auto dist2 = [&](std::size_t idx)
                    {
                        const float *node = buffer_index(idx);
                        float d2 = 0.F;
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            const float diff = sample_array[j] - node[j];
                            d2 += diff * diff * nn_weight2[j];
                        }
                        const float dt = nn_t_weight * (sample_array[ambient_dimension] - node[ambient_dimension]);
                        const float pen = nn_late_of(idx);
                        const float base2 = d2 + dt * dt;
                        return pen > 0.F ? (std::sqrt(base2) + pen) * (std::sqrt(base2) + pen) : base2;  // distance + lateness
                    };
                    // the band's bins, the frontier's first (forward: t_front down to tlo; backward: t_front up to thi)
                    const std::size_t b_hi = T.fwd ? bw_bin_of(t_front) : bw_bin_of(thi), b_lo = T.fwd ? bw_bin_of(tlo) : bw_bin_of(t_front);
                    const auto band_bin = [&](std::size_t k) { return T.fwd ? b_hi - k : b_lo + k; };
                    bw_cum.clear();
                    std::size_t total = 0;
                    for (std::size_t k = 0; k < b_hi - b_lo + 1; ++k)
                    {
                        total += bw_bins[band_bin(k)].size();
                        bw_cum.push_back(total);
                    }
                    std::size_t best_i = sample_frontier();
                    float best = dist2(best_i);
                    const auto consider = [&](std::size_t idx)
                    {
                        if (T.fwd ? buffer_index(idx)[ambient_dimension] < tlo : buffer_index(idx)[ambient_dimension] > thi) { return; }
                        const float d2 = dist2(idx);
                        if (d2 < best) { best = d2; best_i = idx; }
                    };
                    if (total == 0)
                    {
                        bw_nocand++;
                    }
                    else if (total <= settings.band_cands)
                    {
                        for (std::size_t k = 0; k < b_hi - b_lo + 1; ++k)
                        {
                            for (const auto idx : bw_bins[band_bin(k)]) { consider(idx); }
                        }
                    }
                    else if (settings.band_bin_uniform)
                    {
                        std::vector<std::size_t> nonempty;
                        nonempty.reserve(b_hi - b_lo + 1);
                        for (std::size_t k = 0; k < b_hi - b_lo + 1; ++k)
                        {
                            if (not bw_bins[band_bin(k)].empty()) { nonempty.push_back(band_bin(k)); }
                        }
                        const std::size_t nb = nonempty.size();
                        for (std::size_t c = 0; c < settings.band_cands and nb > 0; ++c)
                        {
                            const std::size_t b = nonempty[static_cast<std::size_t>(xorshift01(bw_state) * static_cast<float>(nb)) % nb];
                            const auto &bin = bw_bins[b];
                            consider(bin[static_cast<std::size_t>(xorshift01(bw_state) * static_cast<float>(bin.size())) % bin.size()]);
                        }
                    }
                    else
                    {
                        for (std::size_t c = 0; c < settings.band_cands; ++c)
                        {
                            const std::size_t r = static_cast<std::size_t>(xorshift01(bw_state) * static_cast<float>(total)) % total;
                            const std::size_t k = static_cast<std::size_t>(std::upper_bound(bw_cum.begin(), bw_cum.end(), r) - bw_cum.begin());
                            consider(bw_bins[band_bin(k)][r - (k == 0 ? 0 : bw_cum[k - 1])]);
                        }
                    }
                    nearest_index = best_i;
                    nearest_distance = std::sqrt(best);
                    bw_picks++;
                }
                else if (mode == 0)
                {
                    auto nearest = tree_nearest(sample_array.data());
                    if (not nearest)
                    {
                        return std::nullopt;
                    }

                    nearest_index = nearest->first;
                    nearest_distance = nearest->second;
                }

                if (settings.time_log)
                {
                    // diagnostics: every attempt's parent, before anything can reject it (mode 1 frontier, mode 0 nearest)
                    std::fprintf(stderr, "TIMELOG pick iter=%zu mode=%zu parent=%zu t=%.6f", iter, mode, nearest_index,
                                 static_cast<double>(buffer_index(nearest_index)[ambient_dimension]));
                    if (mode == 0)
                    {
                        // the sample the nearest-neighbor pick was made for (joints, then t) and the distance it reported
                        std::fprintf(stderr, " d=%.6f sample=", static_cast<double>(nearest_distance));
                        for (auto j = 0U; j <= ambient_dimension; ++j)
                        {
                            std::fprintf(stderr, j ? ",%.5f" : "%.5f", static_cast<double>(sample_array[j]));
                        }
                    }
                    std::fprintf(stderr, "\n");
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
                        const float gap = T.sgn * (t_front - pick_t);
                        static constexpr std::array<float, 7> gedges{1e-3F, 3e-3F, 0.01F, 0.03F, 0.1F, 0.3F, 0.6F};
                        std::size_t gb = 7;
                        for (std::size_t e = 0; e < 7; ++e) { if (gap < gedges[e]) { gb = e; break; } }
                        pick_gap[gb]++;
                    }
                    {
                        const float dts = T.sgn * (sample_array[ambient_dimension] - pick_t);
                        const float a = std::fabs(dts);
                        static constexpr std::array<float, 8> edges{1e-4F, 3e-4F, 1e-3F, 3e-3F, 0.01F, 0.03F, 0.1F, 0.3F};
                        std::size_t bin = 8;
                        for (std::size_t e = 0; e < 8; ++e) { if (a < edges[e]) { bin = e; break; } }
                        (dts >= 0.F ? dt_ahead : dt_behind)[bin]++;
                    }
                }

                auto target = sample;
                float target_distance = nearest_distance;
                float steer_range = settings.range;   // the steer's longest step (the decoupled step takes all of its own bounded step)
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

                    // relative t: the step's t is drawn around the picked node, t_node + u * t_step_cap with u ~ U[-1, 1],
                    // not the sample's own t, so every node advances with the same chance wherever it sits on the curve;
                    // under monotone_t a draw behind the node is held at the node's t below (a step with dt = 0)
                    if (settings.t_step_cap > 0.F)
                    {
                        const float t_node = buffer_index(nearest_index)[ambient_dimension];
                        const float u = 2.F * xorshift01(relt_state) - 1.F;
                        target = Space::make_state(
                            Space::to_ambient(sample), std::clamp(t_node + (T.sgn * u) * settings.t_step_cap, 0.F, 1.F));
                    }

                    // the step is measured in the run's metric: the NN metric (nn_weighted) may differ from it
                    if (separate_nn_weight or nn_weighted)
                    {
                        target_distance = step_distance(target);
                    }

                    // monotone_t: a sample behind the nearest node in t is steered toward at the node's t
                    if (settings.monotone_t)
                    {
                        const float t_nearest = buffer_index(nearest_index)[ambient_dimension];
                        if (T.fwd ? Space::parameter(target) < t_nearest : Space::parameter(target) > t_nearest)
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
                        // decoupled step: the joints move by at most `range` toward the sample (in W, without the base), t by at most
                        // t_step_cap; with the per-node base radius the base takes its own step in the node's disk instead
                        const auto node_array = Configuration(buffer_index(nearest_index)).to_array();
                        auto target_array = target.to_array();
                        const bool own_base_step = adaptive_base_enabled;
                        const auto fixed = [&](std::size_t j) { return own_base_step and is_base(j); };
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
                        if (not settings.stop_waypoints.empty() and t_move > 0.F and T.fwd)
                        {
                            // stop at the next waypoint's t: a step that would cross it ends exactly there
                            const auto &sw = settings.stop_waypoints;
                            const auto it = std::upper_bound(sw.begin(), sw.end(), node_array[ambient_dimension] + 1e-6F);
                            if (it != sw.end() and node_array[ambient_dimension] + t_move > *it)
                            {
                                t_move = *it - node_array[ambient_dimension];
                            }
                        }
                        else if (not settings.stop_waypoints.empty() and t_move < 0.F and not T.fwd)
                        {
                            const float stop = next_stop(T, node_array[ambient_dimension]);
                            if (stop >= 0.F and node_array[ambient_dimension] + t_move < stop) { t_move = stop - node_array[ambient_dimension]; }
                        }
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            if (fixed(j)) { target_array[j] = node_array[j]; continue; }
                            target_array[j] = node_array[j] + (target_array[j] - node_array[j]) * fraction;
                        }

                        if (own_base_step)
                        {
                            // per-node radius: the base xy uniform in the disk of radius r around the node's base xy
                            adaptive_base = true;
                            adaptive_r = base_r[nearest_index];
                            const float len = adaptive_r * std::sqrt(xorshift01(base_state));
                            const float angle = 6.2831853F * xorshift01(base_state);
                            for (auto k = 0U; k < 2; ++k)
                            {
                                const std::size_t j = settings.base_joints[k];
                                target_array[j] = node_array[j] + len * (k == 0 ? std::cos(angle) : std::sin(angle));
                            }
                        }

                        if (guided and settings.guide_explore and own_base_step and T.fwd and
                            (settings.guide_explore_fraction >= 1.F or xorshift01(base_state) < settings.guide_explore_fraction))
                        {
                            // base guide: the base heads for the guide at the new t, on top of its random own step
                            guide_pull(node_array.data(), target_array.data(), node_array[ambient_dimension],
                                       node_array[ambient_dimension] + t_move, settings.guide_explore_radius, base_state);
                            guide_explore_steps++;
                        }

                        if (timed and settings.time_step_fit > 0.F and T.fwd)
                        {
                            // time_step_fit: shrink the joint move (every joint by one factor, t kept) to time_step_fit x the
                            // time the window still allows at the joint speeds: due(t_target) + time_tol - tau(nearest)
                            target_array[ambient_dimension] = node_array[ambient_dimension] + t_move;
                            const float avail = settings.time_step_fit *
                                                (due_at(target_array[ambient_dimension]) + settings.time_tol - times[nearest_index]);
                            const float need = travel_time(node_array, target_array);
                            if (need > avail)
                            {
                                const float fit = (avail > 0.F and need > 0.F) ? avail / need : 0.F;
                                for (auto j = 0U; j < ambient_dimension; ++j)
                                {
                                    target_array[j] = node_array[j] + (target_array[j] - node_array[j]) * fit;
                                }
                                for (auto j = 0U; j + 1 < ambient_dimension; ++j)
                                {
                                    if (is_so2_cos(j))
                                    {
                                        const float r = std::sqrt(target_array[j] * target_array[j] + target_array[j + 1] * target_array[j + 1]);
                                        if (r > 1e-6F) { target_array[j] /= r; target_array[j + 1] /= r; }
                                    }
                                }
                                fit_shrunk++;
                            }
                        }

                        if (settings.reach_reject and T.fwd and
                            reach_excess(target_array[settings.reach_joints[0]], target_array[settings.reach_joints[1]],
                                         node_array[ambient_dimension] + t_move) > 0.F)
                        {
                            // reach_reject: the target's base is out of reach of some end effector's target at its t
                            reach_rejects++;
                            return std::nullopt;
                        }

                        target_array[ambient_dimension] = node_array[ambient_dimension] + t_move;
                        target = Configuration(target_array.data());   // the array is padded to the SIMD width: read its first dimension values
                        // the step's length in W over every joint, the base's own step included: the steer's drift guard measures in
                        // the same W (ConstraintSettings::metric_weights)
                        float step2 = 0.F;
                        for (auto j = 0U; j < ambient_dimension; ++j)
                        {
                            const float diff = target_array[j] - node_array[j];
                            step2 += diff * diff * joint_weight2[j];
                        }
                        target_distance = std::max({1e-4F, std::sqrt(step2),
                                                    tcovered(T, node_array[ambient_dimension], target_array[ambient_dimension])});
                        steer_range = std::max(settings.range, target_distance);   // the step is already bounded: the steer takes all of it
                    }
                }

                const float explore_t_from = buffer_index(nearest_index)[ambient_dimension];
                const float explore_t_to = target.to_array()[ambient_dimension];
                const float explore_budget = timed ? tbudget(T, times[nearest_index], explore_t_to) : -1.F;
                const auto extension = [&]
                {
                    const PhaseTimer pt_7_(ptime[7], pcount[7]);   // diagnostics: time per phase (PTIME line)
                    if constexpr (LocalPlanner::projecting) { lp.constraints.set_time_budget(explore_budget); }
                    auto ext = lp.steer(
                        Configuration(buffer_index(nearest_index)),
                        target,
                        target_distance,
                        steer_range,
                        true,
                        environment);
                    if constexpr (LocalPlanner::projecting) { lp.constraints.set_time_budget(-1.F); }
                    return ext;
                }();
                if constexpr (LocalPlanner::projecting)
                {
                    if (settings.time_log)
                    {
                        log_proj(lp, 0, nearest_index, explore_t_from, explore_t_to, explore_budget, extension);
                    }
                }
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
                        if (is_base(j)) { disp = std::max(disp, std::fabs(ta[j] - na[j]) * sc); }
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
                        not monotone_chain_t(T, buffer_index(nearest_index)[ambient_dimension], extension.waypoints))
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

                const auto [last, truncated] = insert_chain<Robot, Space>(
                    extension.waypoints,
                    nearest_index,
                    [&](const Configuration &c, std::size_t parent) { return add_node(c, parent); });
                if (not truncated and last != nearest_index)
                {
                    return last;
                }


                return std::nullopt;
            };


            const auto explore = [&](std::size_t mode) -> std::optional<std::size_t> { return explore_t(F, mode); };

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

            // ---- the backward tree (settings.backward_tree): RRT-Connect's second tree, the forward tree mirrored. It grows from
            // poses at t = 1 toward t = 0 by the forward tree's own operations (frontier and nn extends, walks, the band,
            // thinning, the per-node base radius, the timing offset), t moving the other way and its clock in negated time
            // (Tree). Roots: random poses with the base at backward_base_xy, projected at t = 1, at the latest arrival. ----
            const bool bt_on = Traits::extra > 0 and LocalPlanner::projecting and timed and settings.backward_tree and settings.ik_rate > 0.F;
            if (bt_on and (settings.backward_base_xy.size() != 2 or settings.base_joints.size() != 2))
            {
                throw std::invalid_argument("backward_tree: needs backward_base_xy (x, y) and base_joints (the two planar base joints)");
            }
            if (bt_on and not(settings.walk_advance_t_only and settings.walk_by_parameter))
            {
                throw std::invalid_argument("backward_tree: the mirrored walk needs walk_advance_t_only and walk_by_parameter");
            }
            Tree B(bt_on ? capacity : 1, false);
            if (bt_on)
            {
                B.nn.reserve(settings.max_samples);
                B.nn.set_epsilon(settings.nn_epsilon);
                B.nn.set_parameter_weight(separate_nn_weight ? settings.nn_parameter_weight : parameter_weight);
                if constexpr (Traits::extra > 0)
                {
                    if (weighted_joints or nn_weighted) { B.nn.set_joint_weights(nn_weight.data()); }
                }
                B.radii.clear();   // grown with the tree (grow_node_arrays)
                B.base_r.clear();
                B.times.clear();
                B.travel.clear();
                B.bw_bins.assign(band_on ? bw_nb : 0, {});
                B.bw_radius = settings.band_r0;
                B.tau_state = settings.time_seed ^ 0x9E3779B9U;
                B.thin_state = 3141592653U;
                B.base_state = 2718281829U;
                B.relt_state = 1618033989U;
                B.bw_state = 1414213563U;
                B.t_front = 1.F;
                B.time_last_front = 2.F;   // (the backward frontier's t falls: the stall counters start above any t)
                B.bw_last_front = 2.F;
            }
            const auto at_t = [](const Tree &T, std::size_t i) -> float * { return T.buffer.get() + i * Configuration::num_scalars_rounded; };
            const auto real_tau = [](const Tree &T, std::size_t i) -> float { return T.sgn * T.times[i]; };   // tau in real time
            std::optional<std::size_t> bt_join;   // the backward node the solution continues from
            float bt_credit = 0.F;
            std::uint32_t bt_state = 3141592653U;
            [[maybe_unused]] const float bt_limit = settings.time_clamp_limit < 0.F ? settings.time_tol : settings.time_clamp_limit;
            // diagnostics: root draws and why they failed; backward frontier / nn extends tried and added; band iterations that
            // covered all of the tree's t
            std::size_t bt_roots = 0, bt_root_try = 0, bt_root_noproj = 0, bt_root_nott1 = 0, bt_root_bounds = 0, bt_root_coll = 0;
            std::size_t bt_front_try = 0, bt_front_ok = 0, bt_nn_try = 0, bt_nn_ok = 0, bb_whole = 0;
            // connects from a forward node (cn_*) and from a backward node (mc_*): tries, steps, joins, chain nodes reached too
            // late, endings (0..10 SteerFailure, 11 the clock refused a node, 13 the chain ended, 14 step cap / tree full,
            // 15 non-monotone t, 16 joined); the t of forward connects' starts and furthest nodes (0.1 bins)
            std::size_t cn_try = 0, cn_steps = 0, cn_joined = 0, cn_late_at_node = 0;
            std::array<std::size_t, 17> cn_end{};
            std::array<std::size_t, 10> cn_from_t{}, cn_to_t{};
            std::size_t mc_try = 0, mc_steps = 0, mc_joined = 0, mc_early_at_node = 0;
            std::array<std::size_t, 17> mc_end{};

            // the connect: from node a of tree A along tree C's chain from node c toward C's root, one step per waypoint in A's
            // direction (the joints at most `range` in W toward the chain's posture, t to the chain node's or the next waypoint
            // before it), under A's walk clock. Joins on reaching a chain node exactly with the forward arrival no later than the
            // backward one's latest (A.times + C.times <= 0: one tree holds tau, the other -tau).
            const auto connect_t = [&](Tree &A, std::size_t a, Tree &C, std::size_t c)
            {
                const PhaseTimer pt_4_(ptime[4], pcount[4]);   // diagnostics: time per phase (PTIME line)
                if constexpr (Traits::extra > 0 and LocalPlanner::projecting)
                {
                    const bool fw = A.fwd;
                    (fw ? cn_try : mc_try)++;
                    const float t_a = at_t(A, a)[ambient_dimension];
                    while ((fw ? at_t(C, c)[ambient_dimension] < t_a - 1e-7F : at_t(C, c)[ambient_dimension] > t_a + 1e-7F) and C.parents[c] != c)
                    {
                        c = C.parents[c];
                    }
                    const std::size_t c0 = c;
                    float d0 = 0.F;
                    {
                        const auto qa = Configuration(at_t(A, a)).to_array();
                        const auto ka = Configuration(at_t(C, c)).to_array();
                        for (auto j = 0U; j < ambient_dimension; ++j) { const float d = ka[j] - qa[j]; d0 += d * d * joint_weight2[j]; }
                        d0 = std::sqrt(d0);
                    }
                    time_offset = A.times[a] - A.sgn * due_at(t_a);
                    time_in_walk = true;
                    if (thinning) { A.deferring = true; A.pending.clear(); }
                    std::size_t cur = a, k = c, steps = 0, end = 13;
                    while (true)
                    {
                        if (steps >= settings.max_greedy_steps or not has_room_t(A)) { end = 14; break; }
                        const auto qa = Configuration(at_t(A, cur)).to_array();
                        const auto ka = Configuration(at_t(C, k)).to_array();
                        if (fw ? ka[ambient_dimension] <= qa[ambient_dimension] + 1e-7F : ka[ambient_dimension] >= qa[ambient_dimension] - 1e-7F)
                        {
                            if (C.parents[k] == k) { end = 13; break; }
                            k = C.parents[k];
                            continue;
                        }
                        float t_to = ka[ambient_dimension];
                        const float stop = next_stop(A, qa[ambient_dimension]);
                        if (stop >= 0.F and (fw ? stop < t_to - 1e-7F : stop > t_to + 1e-7F)) { t_to = stop; }
                        float d2 = 0.F;
                        for (auto j = 0U; j < ambient_dimension; ++j) { const float d = ka[j] - qa[j]; d2 += d * d * joint_weight2[j]; }
                        const float d = std::sqrt(d2);
                        const bool exact = d <= settings.range and (fw ? t_to >= ka[ambient_dimension] - 1e-7F : t_to <= ka[ambient_dimension] + 1e-7F);
                        auto ta = ka;
                        {
                            const float f = (d > settings.range) ? settings.range / d : 1.F;
                            for (auto j = 0U; j < ambient_dimension; ++j) { ta[j] = qa[j] + (ka[j] - qa[j]) * f; }
                            ta[ambient_dimension] = t_to;
                        }
                        const Configuration target = exact ? Configuration(at_t(C, k)) : Configuration(ta.data());
                        const float step = std::max({1e-4F, std::min(d, settings.range), tcovered(A, qa[ambient_dimension], t_to)});
                        lp.constraints.set_time_budget(tbudget(A, A.times[cur], t_to));
                        const auto ext = lp.steer(Configuration(at_t(A, cur)), target, step,
                                                  std::max(settings.range, step) * 1.01F + 1e-6F, true, environment);
                        lp.constraints.set_time_budget(-1.F);
                        steps++;
                        (fw ? cn_steps : mc_steps)++;
                        if (ext.status == SteerStatus::Trapped or ext.status == SteerStatus::Rejected)
                        {
                            end = failure_index(ext);
                            if (settings.backward_log)
                            {
                                // diagnostics: the failing connect step (start node, chain node, target, and the projected endpoint if a lane won)
                                const auto &dg = lp.diagnostics();
                                std::fprintf(stderr, "BTFAIL dir=%d iter=%zu cur=%zu k=%zu t_cur=%.6f t_to=%.6f exact=%d fail=%zu step=%.5f lane=%d trace_lane=%u tgt",
                                             fw ? 1 : -1, iter, cur, k, static_cast<double>(qa[ambient_dimension]), static_cast<double>(t_to), exact ? 1 : 0,
                                             end, static_cast<double>(step), dg.winner_lane, dg.trace_lane);
                                const auto tg = target.to_array();
                                for (auto j = 0U; j <= ambient_dimension; ++j) { std::fprintf(stderr, " %.6f", static_cast<double>(tg[j])); }
                                std::fprintf(stderr, " ep");
                                for (auto j = 0U; j <= ambient_dimension; ++j) { std::fprintf(stderr, " %.6f", static_cast<double>(dg.winner_lane >= 0 ? dg.endpoint[j] : 0.F)); }
                                std::fprintf(stderr, "\n");
                            }
                            break;
                        }
                        if (settings.monotone_t and not monotone_chain_t(A, qa[ambient_dimension], ext.waypoints)) { end = 15; break; }
                        const auto [last, truncated] = insert_chain<Robot, Space>(
                            ext.waypoints, cur, [&](const Configuration &cc, std::size_t parent) { return add_node_t(A, cc, parent, false); });
                        if (truncated or last == cur) { end = 11; break; }
                        cur = last;
                        if (exact and ext.status == SteerStatus::Reached)
                        {
                            if (A.times[cur] + C.times[k] <= 1e-6F)
                            {
                                solution = fw ? cur : k;
                                bt_join = fw ? k : cur;
                                (fw ? cn_joined : mc_joined)++;
                                end = 16;
                                break;
                            }
                            (fw ? cn_late_at_node : mc_early_at_node)++;
                        }
                    }
                    if (thinning) { flush_pending_t(A); }
                    (fw ? cn_end : mc_end)[end]++;
                    const float t_end = at_t(A, cur)[ambient_dimension];
                    if (fw)
                    {
                        cn_from_t[std::min<std::size_t>(9, static_cast<std::size_t>(std::max(0.F, t_a) * 10.F))]++;
                        cn_to_t[std::min<std::size_t>(9, static_cast<std::size_t>(std::max(0.F, t_end) * 10.F))]++;
                    }
                    if (settings.backward_log)
                    {
                        // lateness in real time (tau - due) of the start, of the chain node's (forward: latest) arrival, and of the end
                        const float t_c0 = at_t(C, c0)[ambient_dimension];
                        std::fprintf(stderr, "BTLOG %s iter=%zu a=%zu t_a=%.6f late_a=%.4f c=%zu t_c=%.6f late_c_max=%.4f d0=%.4f steps=%zu t_end=%.6f late_end=%.4f end=%zu bt_n=%zu bt_tmin=%.6f\n",
                                     fw ? "connect" : "mirror", iter, a, static_cast<double>(t_a), static_cast<double>(real_tau(A, a) - due_at(t_a)), c0,
                                     static_cast<double>(t_c0), static_cast<double>(real_tau(C, c0) - due_at(t_c0)), static_cast<double>(d0), steps,
                                     static_cast<double>(t_end), static_cast<double>(real_tau(A, cur) - due_at(t_end)), end, B.free_index,
                                     static_cast<double>(B.t_front));
                    }
                }
            };

            // after forward growth: connect from forward node a along the nearest backward node's chain
            const auto bt_connect_forward = [&](std::size_t a)
            {
                if (B.free_index == 0 or solution) { return; }
                typename Traits::StateBuffer arr;
                Configuration(at_t(F, a)).to_array(arr.data());
                if (const auto nearest = B.nn.nearest(arr.data())) { connect_t(F, a, B, nearest->first); }
            };
            // after backward growth: connect from backward node n along the nearest forward node's chain
            const auto bt_connect_backward = [&](std::size_t n)
            {
                if (solution) { return; }
                typename Traits::StateBuffer arr;
                Configuration(at_t(B, n)).to_array(arr.data());
                if (const auto nearest = F.nn.nearest(arr.data())) { connect_t(B, n, F, nearest->first); }
            };
            // a backward node was added: walk from it, then connect from the walk's last node
            const auto bt_grow = [&](std::size_t node)
            {
                const std::size_t before = B.free_index;
                walk_t(B, node);
                if (not solution) { bt_connect_backward(B.free_index > before ? B.free_index - 1 : node); }
            };

            // one backward iteration, the forward one mirrored: a root draw while the pool is short (a root is walked and connected);
            // else the frontier extend + walk + connect, the stall counters, the nn extend + walk + connect
            const auto bt_iteration = [&]()
            {
                const PhaseTimer pt_5_(ptime[5], pcount[5]);   // diagnostics: time per phase (PTIME line)
                if constexpr (Traits::extra > 0 and LocalPlanner::projecting)
                {
                    if (not has_room_t(B)) { return; }
                    if (bt_roots < settings.ik_pool_size)
                    {
                        bt_root_try++;
                        auto sample = rng->next();
                        typename Traits::StateBuffer sa;
                        sample.to_array(sa.data());
                        sa[settings.base_joints[0]] = settings.backward_base_xy[0];
                        sa[settings.base_joints[1]] = settings.backward_base_xy[1];
                        sa[ambient_dimension] = 1.F;
                        Configuration c(sa.data());
                        bool ok = false;
                        if (not lp.project(c)) { bt_root_noproj++; }
                        else if (Space::parameter(c) < 1.F - 1e-5F) { bt_root_nott1++; }
                        else if (not Traits::in_bounds(c)) { bt_root_bounds++; }
                        else if (not validate_configuration<Robot, rake, Space>(c, environment)) { bt_root_coll++; }
                        else { ok = true; }
                        if (ok)
                        {
                            if (const auto r = add_node_t(B, c, 0, true))
                            {
                                bt_roots++;
                                bt_grow(*r);
                                return;
                            }
                        }
                    }
                    if (B.free_index == 0) { return; }
                    if (settings.frontier_attempt)
                    {
                        bt_front_try++;
                        if (const auto front = explore_t(B, 1))
                        {
                            bt_front_ok++;
                            bt_grow(*front);
                            if (solution) { return; }
                        }
                    }
                    if (not has_room_t(B)) { return; }
                    if (timed)
                    {
                        if (B.t_front < B.time_last_front - 1e-4F) { B.time_last_front = B.t_front; B.time_stall = 0; } else { B.time_stall++; }
                        B.time_w = 2.F * settings.time_tol * std::min(1.F, static_cast<float>(B.time_stall) / std::max(settings.time_T, 1e-3F));
                    }
                    if (band_on)
                    {
                        if (B.t_front < B.bw_last_front - 1e-4F) { B.bw_last_front = B.t_front; B.bw_stall = 0; } else { B.bw_stall++; }
                        B.bw_radius = std::min(settings.band_cap,
                                               settings.band_r0 * std::exp2(static_cast<float>(B.bw_stall) / std::max(settings.band_T, 1e-3F)));
                        if (B.bw_radius >= 1.F - B.t_front) { bb_whole++; }
                    }
                    bt_nn_try++;
                    if (const auto added = explore_t(B, 0))
                    {
                        bt_nn_ok++;
                        bt_grow(*added);
                    }
                }
            };
            (void)bt_state;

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
                    for (std::size_t i = 0; bt_on and i < B.free_index; ++i)
                    {
                        const auto cfg = Configuration(at_t(B, i)).to_array();
                        const double t_node = static_cast<double>(at_t(B, i)[ambient_dimension]);
                        std::fprintf(stderr, "BTNODE %zu %zu %.6f %.6f %.6f", i, static_cast<std::size_t>(B.parents[i]), t_node,
                                     static_cast<double>(real_tau(B, i)), static_cast<double>(due_at(static_cast<float>(t_node))));
                        for (auto j = 0U; j < ambient_dimension; ++j) { std::fprintf(stderr, " %.6f", static_cast<double>(cfg[j])); }
                        std::fprintf(stderr, "\n");
                    }
                    if (bt_on) { std::fprintf(stderr, "BTEND n=%zu\n", B.free_index); }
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

                if (settings.frontier_attempt)
                {
                    att_calls[1]++;
                    if (const auto front = explore(1))
                    {
                        att_ok[1]++;
                        const std::size_t before_walk = free_index;
                        walk(*front);
                        if (bt_on and not solution) { bt_connect_forward(free_index > before_walk ? free_index - 1 : *front); }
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
                    if (band_on)
                    {
                        if (t_front > bw_last_front + 1e-4F) { bw_last_front = t_front; bw_stall = 0; } else { bw_stall++; }
                        bw_radius = std::min(settings.band_cap,
                                             settings.band_r0 * std::exp2(static_cast<float>(bw_stall) / std::max(settings.band_T, 1e-3F)));
                        if (bw_radius >= t_front) { bw_whole++; }
                    }


                    if (const auto added = explore(0))
                    {
                        att_ok[0]++;
                        const std::size_t before_walk = free_index;
                        walk(*added);
                        if (bt_on and not solution) { bt_connect_forward(free_index > before_walk ? free_index - 1 : *added); }
                        if (not solution and goal_free > 0)
                        {
                            join_start_node(*added);
                        }
                    }
                }

                if (bt_on and not solution)
                {
                    bt_credit += settings.ik_rate;
                    if (bt_credit >= 1.F)
                    {
                        bt_credit -= 1.F;
                        bt_iteration();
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

                // Joined the backward tree: continue from the joined backward node up its chain to its root (t = 1), the times by
                // the forward clock (the earliest arrival, never below the window), which stay within each node's latest arrival
                if (bt_join)
                {
                    std::size_t g = *bt_join;
                    while (B.parents[g] != g)
                    {
                        const std::size_t g_child = g;
                        g = B.parents[g];
                        const auto prev = result.path.back().to_array();
                        result.path.emplace_back(at_t(B, g));
                        if (timed)
                        {
                            const auto ga = result.path.back().to_array();
                            const float lo = due_at(ga[ambient_dimension]) - settings.time_tol + settings.time_early_margin;
                            result.times.push_back(std::max(lo, result.times.back() + std::max(travel_time(prev, ga), B.travel[g_child])));
                        }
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
            std::fprintf(stderr, "PTIME total=%.6f explore=%.6f/%zu walk=%.6f/%zu add_node=%.6f/%zu nn_insert=%.6f/%zu connect=%.6f/%zu bt_iter=%.6f/%zu frontier_pick=%.6f/%zu explore_steer=%.6f/%zu\n",
                         std::chrono::duration<double>(std::chrono::steady_clock::now() - ptime_start).count(),
                         ptime[0], pcount[0], ptime[1], pcount[1], ptime[2], pcount[2], ptime[3], pcount[3],
                         ptime[4], pcount[4], ptime[5], pcount[5], ptime[6], pcount[6], ptime[7], pcount[7]);
            std::fprintf(stderr, "COUNTS extends_ok=%zu extends_failed=%zu walks=%zu walks_ok=%zu walk_steps=%zu walk_steps_ok=%zu grow_projection=%zu proj_iters_all=%zu proj_n_all=%zu\n",
                         extend_counter_succeeded, extend_counter_failed, walks_total, walks_ok, walk_steps, walk_failures[11], grow_projection,
                         proj_iters_all, proj_n_all);
            if (reaching)
            {
                std::fprintf(stderr, "REACH dead_rejects=%zu reach_rejects=%zu fit_shrunk=%zu\n", dead_rejects, reach_rejects, fit_shrunk);
            }
            if (star)
            {
                std::fprintf(stderr, "STAR queries=%zu validates=%zu reparented=%zu rewire_validates=%zu rewired=%zu\n",
                             star_queries, star_validates, star_reparented, rewire_validates, rewired);
            }
            if (guided)
            {
                std::fprintf(stderr, "GUIDE walk_steps=%zu explore_steps=%zu\n", guide_walk_steps, guide_explore_steps);
            }
            if (bt_on)
            {
                // the backward tree: root draws and why they failed, its nodes (buffer, nearest-neighbor index) and lowest t,
                // frontier / nn extends tried and added; the connects (see connect_t); its band and timing stall at the end
                std::fprintf(stderr, "BACKTREE roots=%zu root_try=%zu root_noproj=%zu root_nott1=%zu root_bounds=%zu root_coll=%zu nodes=%zu index=%zu tmin=%.6f "
                                     "front_try=%zu front_ok=%zu nn_try=%zu nn_ok=%zu\n",
                             bt_roots, bt_root_try, bt_root_noproj, bt_root_nott1, bt_root_bounds, bt_root_coll, B.free_index, B.tree_count,
                             static_cast<double>(B.t_front), bt_front_try, bt_front_ok, bt_nn_try, bt_nn_ok);
                std::fprintf(stderr, "BACKTREE connect try=%zu steps=%zu joined=%zu late_at_node=%zu end", cn_try, cn_steps, cn_joined, cn_late_at_node);
                for (const auto c : cn_end) { std::fprintf(stderr, " %zu", c); }
                std::fprintf(stderr, " mirror try=%zu steps=%zu joined=%zu early_at_node=%zu end", mc_try, mc_steps, mc_joined, mc_early_at_node);
                for (const auto c : mc_end) { std::fprintf(stderr, " %zu", c); }
                std::fprintf(stderr, " from_t");
                for (const auto c : cn_from_t) { std::fprintf(stderr, " %zu", c); }
                std::fprintf(stderr, " to_t");
                for (const auto c : cn_to_t) { std::fprintf(stderr, " %zu", c); }
                std::fprintf(stderr, "\n");
                std::fprintf(stderr, "BACKTREE band radius_end=%.6f stall_end=%zu whole=%zu time_stall_end=%zu slack_t=%.6f\n",
                             static_cast<double>(B.bw_radius), B.bw_stall, bb_whole, B.time_stall,
                             static_cast<double>(B.has_slack_frontier ? B.t_slack_front : -1.F));
            }
            if (band_on)
            {
                // the band: nearest-node picks made in it, iterations whose radius covered all of t, picks with no node in it
                std::fprintf(stderr, "BAND picks=%zu whole=%zu nocand=%zu plain=%zu radius_end=%.6f stall_end=%zu\n", bw_picks, bw_whole, bw_nocand, bw_plain,
                             static_cast<double>(bw_radius), bw_stall);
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

            // marker 7777772, then 81 counts, always last: exploration steers by SteerFailure [12] (11: ok), walk steps by
            // SteerFailure [12], the time-refused nodes by the joint whose travel set their earliest arrival [32], then the
            // projections: exits of the exploration steers that found no projected lane [4] (Converged, MaxIterations, Stalled,
            // Drifted) and their iterations, the base move of the exploration steps by log bins [9] that failed that way and [9]
            // that worked, and the iterations and count of every exploration steer's projection
            result.size.emplace_back(7777772);
            for (const auto c : explore_failures) { result.size.emplace_back(c); }
            for (const auto c : walk_failures) { result.size.emplace_back(c); }
            for (const auto c : refused_joint) { result.size.emplace_back(c); }
            for (const auto c : proj_exit) { result.size.emplace_back(c); }
            result.size.emplace_back(proj_iters);
            for (const auto c : base_noproj) { result.size.emplace_back(c); }
            for (const auto c : base_ok) { result.size.emplace_back(c); }
            result.size.emplace_back(proj_iters_all);
            result.size.emplace_back(proj_n_all);

            return result;
        }
    };
}  // namespace vamp::planning
