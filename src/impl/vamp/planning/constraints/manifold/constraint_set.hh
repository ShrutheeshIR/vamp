#pragma once


#include <type_traits>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include <Eigen/Dense>

#include <vamp/planning/constraints/manifold/constraint.hh>
#include <vamp/planning/constraints/settings.hh>
#include <vamp/planning/constraints/utils.hh>
#include <vamp/vector.hh>

namespace vamp::planning::constraint
{
    // How the last projection loop (ConstraintSet::descend) ended, for debugging.
    enum struct ProjectionExit : std::uint8_t
    {
        Converged,      // a lane (any-mode) or every lane (all-mode) is within the tolerance
        MaxIterations,  // the iteration cap was reached without converging
        Stalled,        // every lane's step was below the stall threshold
        Drifted,        // the drift guard tripped (a lane, in all-mode; every lane, in any-mode)
    };

    struct ProjectionDiagnostics
    {
        ProjectionExit exit{ProjectionExit::Converged};
        std::size_t iterations{0};  // steps taken
        float best_error{0.F};      // the smallest squared error over the lanes at the end
        float drift_threshold{0.F};    // Drifted: the guard's threshold (weighted joint distance)
        float drift_move_prev{0.F};    // Drifted: the smallest over the lanes of the weighted joint move of the last iteration
        float drift_move_start{0.F};   // Drifted: the smallest over the lanes of the weighted joint distance from the projection's start
        bool drift_from_start{false};  // Drifted: the guard tripped on the distance from the projection's start (else from the previous iterate)
        std::uint32_t limit_mask{0};   // joints of the best-error lane at a joint limit when the projection ended (bit i = joint i)
        float time_budget{-1.F};       // the time budget the projection ran with (s; < 0: none, the L2 guard of 2 x max_distance)
        float travel_start{0.F};       // the best-error lane's travel time from the projection's start (s, slowest joint; 0 unweighted)
        bool old_guard_trip{false};    // the L2 guard (2 x max_distance, from the start or the previous iterate) tripped at some
                                       // iteration (diagnostic: with a time budget it no longer stops the projection)
        std::uint8_t n_constraints{0};
        std::array<float, 4> err_by_constraint{};   // the best-error lane's squared error per constraint (first 4) at the end
    };

    // Runtime collection of constraints defining a manifold, with the iterative-projection
    // loops planners use. An empty set is valid and satisfied everywhere. Not thread-safe
    // (constraints cache per-evaluation state): use one set (with unshared constraints) per
    // thread.
    template <typename Robot, std::size_t rake>
    class ConstraintSet
    {
    public:
        using Block = typename Robot::template ConfigurationBlock<rake>;
        using Configuration = typename Robot::Configuration;
        using Row = FloatVector<rake, 1>;
        using Ptr = std::shared_ptr<const Constraint<Robot, rake>>;

        ConstraintSet() = default;

        explicit ConstraintSet(std::vector<Ptr> constraints, ConstraintSettings settings = {}) noexcept
          : constraints_(std::move(constraints)), settings_(settings)
        {
            if (settings_.metric_weights.size() == Robot::dimension)
            {
                weighted_ = true;
                float mean_inv2 = 0.F;
                for (auto i = 0U; i < Robot::dimension; ++i)
                {
                    weights2_[i] = settings_.metric_weights[i] * settings_.metric_weights[i];
                    step_scale_[i] = 1.F / settings_.metric_weights[i];
                    mean_inv2 += step_scale_[i] * step_scale_[i];
                }

                // the stacked step's column scale: s_j = (1 / w_j) / rms(1 / w)
                const float rms = std::sqrt(mean_inv2 / static_cast<float>(Robot::dimension));
                for (auto i = 0U; i < Robot::dimension; ++i)
                {
                    step_scale_[i] /= rms;
                }
            }

            // The flag lives in the (shared) constraint objects, like their evaluation caches:
            // do not share one constraint between sets with different settings.
            for (const auto &constraint : constraints_)
            {
                constraint->set_hold_satisfied_rows(settings_.hold_satisfied_rows);
            }
        }

        auto empty() const noexcept -> bool
        {
            return constraints_.empty();
        }

        auto settings() const noexcept -> const ConstraintSettings &
        {
            return settings_;
        }

        // How the most recent project_all / project_any / project ended (mutable, like the constraints' caches).
        auto last_projection() const noexcept -> const ProjectionDiagnostics &
        {
            return last_projection_;
        }

        // Step box (opt-in, off until set): every projection step keeps joint j within half[j] of center[j] (a negative
        // half leaves the joint free), by clamping after the step (and, with ConstraintSettings::resolve_passes and the
        // stacked step, solving again on the free joints). For a yaw (cos, sin) pair, half at the cos index bounds the
        // angle from the center's and the sin entry is ignored. Mutable like the caches: one set per thread.
        void set_step_box(const float *center, const float *half) const noexcept
        {
            std::copy_n(center, Robot::dimension, box_center_.begin());
            std::copy_n(half, Robot::dimension, box_half_.begin());
            box_on_ = true;
        }

        void clear_step_box() const noexcept
        {
            box_on_ = false;
        }

        auto step_box_on() const noexcept -> bool
        {
            return box_on_;
        }

        // Hand the constraints the per-lane curve parameter of the states about to be projected or checked (see
        // Constraint::set_parameter), until the next set_parameter or clear_parameter(). Constraints that do not depend
        // on a parameter ignore it.
        void set_parameter(const Row &parameter) const noexcept
        {
            for (const auto &constraint : constraints_)
            {
                constraint->set_parameter(parameter);
            }
        }

        void clear_parameter() const noexcept
        {
            for (const auto &constraint : constraints_)
            {
                constraint->clear_parameter();
            }
        }

        // The parameter each lane ended at, after a projection that started from the values given to set_parameter (see
        // Constraint::projected_parameter): only a constraint that solves for the parameter changes it.
        auto projected_parameter(const Row &given) const noexcept -> Row
        {
            auto parameter = given;
            for (const auto &constraint : constraints_)
            {
                parameter = constraint->projected_parameter(parameter);
            }

            return parameter;
        }

        // Per-lane squared violation error summed over all constraints. Caches each
        // constraint's Jacobian and error for step_in_place(). An empty set has zero
        // error everywhere.
        auto squared_error(const Block &q) const noexcept -> Row
        {
            if (empty())
            {
                return Row::fill(0.F);
            }

            auto d = constraints_.front()->squared_error(q);
            for (auto it = std::next(constraints_.begin()); it != constraints_.end(); ++it)
            {
                d = d + (*it)->squared_error(q);
            }

            return d;
        }

        // Total scalar rows across all constraints in a stacked error/Jacobian.
        auto total_rows() const noexcept -> std::size_t
        {
            std::size_t n = 0;
            for (const auto &c : constraints_)
            {
                n += c->n_rows();
            }

            return n;
        }

        // Concatenated manifold-defining row flags (total_rows() entries), in constraint
        // order.
        void active_rows(bool *rows) const noexcept
        {
            for (const auto &c : constraints_)
            {
                c->active_rows(rows);
                rows += c->n_rows();
            }
        }

        // Concatenated Pfaffian row flags (total_rows() entries), in constraint order.
        void pfaffian_rows(bool *rows) const noexcept
        {
            for (const auto &c : constraints_)
            {
                c->pfaffian_rows(rows);
                rows += c->n_rows();
            }
        }

        // Stacked violation error (total_rows() entries) and raw-error Jacobian (total_rows()
        // x Robot::dimension, row-major) of one lane of q, in constraint order. The stacked
        // Jacobian's null space is the tangent space of the manifold the whole set defines.
        // Overwrites the constraints' squared_error() caches.
        void error_jacobian(const Block &q, std::size_t lane, float *err, float *jac) const noexcept
        {
            evaluate_error_jacobian(q);
            extract_error_jacobian(lane, err, jac);
        }

        // Run every constraint's error/Jacobian kernel on the whole block, caching all
        // lanes for extract_error_jacobian(): batch callers pay each kernel once instead
        // of per lane. Overwrites the constraints' squared_error() caches.
        void evaluate_error_jacobian(const Block &q) const noexcept
        {
            for (const auto &c : constraints_)
            {
                c->evaluate_error_jacobian(q);
            }
        }

        // Stacked per-lane error and Jacobian (layout as error_jacobian()) from the caches
        // of the last evaluate_error_jacobian() call.
        void extract_error_jacobian(std::size_t lane, float *err, float *jac) const noexcept
        {
            for (const auto &c : constraints_)
            {
                c->extract_error_jacobian(lane, err, jac);
                err += c->n_rows();
                jac += c->n_rows() * Robot::dimension;
            }
        }

        // One simultaneous (Jacobi-style) descent step across all constraints, consuming the
        // caches of the last squared_error() call on the same q.
        void step_in_place(Block &q) const noexcept
        {
            if (settings_.stacked and constraints_.size() > 1 and total_rows() <= max_stacked_rows)
            {
                stacked_step(q);
                return;
            }

            for (const auto &c : constraints_)
            {
                c->step(q, settings_.method, settings_.descend_rate);
            }

            apply_box(q);
        }

        // Iteratively project every lane of q onto the manifold. Returns false if any lane
        // fails to converge within the iteration cap, stalls, or drifts more than
        // 2 * max_distance from where it started.
        auto project_all(Block &q, float max_distance = no_max_distance) const noexcept -> bool
        {
            if (empty())
            {
                return true;
            }

            return descend<true>(q, max_distance).test_all_less_equal(Row::fill(settings_.tolerance));
        }

        // Project lanes of q until any lane lands on the manifold. Returns the first
        // converged lane, or -1 if none converged. Lanes only abort collectively: the loop
        // bails when every lane stalls or every lane drifts beyond 2 * max_distance.
        auto project_any(Block &q, float max_distance = no_max_distance) const noexcept -> int
        {
            if (empty())
            {
                return 0;
            }

            const auto dist = descend<false>(q, max_distance);
            for (auto lane = 0U; lane < rake; ++lane)
            {
                if (dist[{0, lane}] <= settings_.tolerance)
                {
                    return static_cast<int>(lane);
                }
            }

            return -1;
        }

        // Project a single configuration onto the manifold (broadcast across lanes, so all
        // lanes are identical and the result is deterministic).
        auto project(Configuration &q) const noexcept -> bool
        {
            if (empty())
            {
                return true;
            }

            Block block;
            broadcast(q, block);
            if (not project_all(block))
            {
                return false;
            }

            std::array<float, Robot::dimension> array;
            for (auto i = 0U; i < Robot::dimension; ++i)
            {
                array[i] = block[{i, 0}];
            }

            q = Configuration(array);
            return true;
        }

        // Whether a configuration satisfies every constraint within tolerance.
        auto satisfied(const Configuration &q) const noexcept -> bool
        {
            if (empty())
            {
                return true;
            }

            Block block;
            broadcast(q, block);
            return squared_error(block)[{0, 0}] <= settings_.tolerance;
        }

        static auto squared_distance(const Block &a, const Block &b) noexcept -> Row
        {
            auto d = (a[0] - b[0]) * (a[0] - b[0]);
            for (auto i = 1U; i < Robot::dimension; ++i)
            {
                d = d + (a[i] - b[i]) * (a[i] - b[i]);
            }

            return d;
        }

        // The squared distance in the metric of the run (ConstraintSettings::metric_weights, the raw distance without
        // them), which the drift guards measure in.
        auto metric_squared_distance(const Block &a, const Block &b) const noexcept -> Row
        {
            if (not weighted_)
            {
                return squared_distance(a, b);
            }

            auto d = Row::fill(weights2_[0]) * ((a[0] - b[0]) * (a[0] - b[0]));
            for (auto i = 1U; i < Robot::dimension; ++i)
            {
                d = d + Row::fill(weights2_[i]) * ((a[i] - b[i]) * (a[i] - b[i]));
            }

            return d;
        }

        // Timed planning: the time the joints may take for the next projection (s), set by the planner around a steer and
        // cleared after it (< 0: none). With a budget the drift guard is physical: a lane drifts when its travel time from
        // the projection's start (the slowest joint's move over its speed, metric_weights = 1 / v, a yaw by its angle)
        // exceeds the budget; the per-iteration and L2 guards no longer stop it.
        void set_time_budget(float budget) const noexcept { time_budget_ = budget; }
        auto time_budget() const noexcept -> float { return time_budget_; }

        // Per lane: the travel time from a to b in seconds (needs metric_weights = 1 / v; 0 without them)
        auto travel_time(const Block &a, const Block &b) const noexcept -> Row
        {
            if (not weighted_)
            {
                return Row::fill(0.F);
            }

            std::array<float, rake> out{};

            constexpr auto so2 = robots::so2_offsets_v<Robot>;
            for (auto lane = 0U; lane < rake; ++lane)
            {
                float worst = 0.F;
                for (auto j = 0U; j < Robot::dimension; ++j)
                {
                    const bool is_cos = std::find(so2.begin(), so2.end(), j) != so2.end();
                    const bool is_sin = j > 0 and std::find(so2.begin(), so2.end(), j - 1) != so2.end();
                    if (is_sin) { continue; }
                    float d = 0.F;
                    if (is_cos)
                    {
                        d = std::abs(std::remainder(std::atan2(b[j + 1][{0, lane}], b[j][{0, lane}]) -
                                                        std::atan2(a[j + 1][{0, lane}], a[j][{0, lane}]),
                                                    6.2831853F));
                    }
                    else
                    {
                        d = std::abs(b[j][{0, lane}] - a[j][{0, lane}]);
                    }

                    worst = std::max(worst, d * std::sqrt(weights2_[j]));
                }

                out[lane] = worst;
            }

            return Row(out);
        }

    private:
        // Most rows of the stacked step (settings().stacked), on the stack; larger sets take the step per constraint
        static constexpr std::size_t max_stacked_rows = 32;

        // One damped least-squares step on the stacked rows of all constraints, J^T (J J^T + lambda I)^-1 e per lane: the
        // manifold-defining rows, and the others (the hinges) only while their error is not zero. The joint limits are
        // taken by clamping (integrate_step).
        // Whether the robot's header has the generated stacked kernel (Robot::stacked_rows, solve_stacked_error_lm_inner)
        template <typename R, typename = void>
        struct has_stacked_kernel : std::false_type
        {
        };

        template <typename R>
        struct has_stacked_kernel<R, std::void_t<decltype(R::stacked_rows)>> : std::true_type
        {
        };

        // The stacked step as one generated SIMD kernel, for a set whose rows are exactly those the kernel was generated for (the
        // multi-end-effector curve and the CoM). Rows of a constraint that is not manifold-defining (the CoM hinge) count only
        // while violated, as in the general step: their Jacobian rows are zeroed per lane otherwise. False (nothing done) if a
        // constraint cannot give its rows in SIMD form.
        auto stacked_kernel_step(Block &q) const noexcept -> bool
        {
            if constexpr (has_stacked_kernel<Robot>::value)
            {
                constexpr std::size_t n = Robot::dimension;
                constexpr std::size_t rows = Robot::stacked_rows;
                if (total_rows() != rows or rows > max_stacked_rows)
                {
                    return false;
                }

                // the error and Jacobian of q are cached by the squared_error() call the descent made at q (the per-constraint steps
                // use the same cache), so they are not evaluated again here

                struct Input
                {
                    std::array<Row, rows * n> jac;
                    std::array<Row, rows> err;

                    auto operator[](std::size_t index) const noexcept -> Row
                    {
                        return (index < rows * n) ? jac[index] : err[index - rows * n];
                    }
                } input;

                std::size_t first = 0;
                for (const auto &c : constraints_)
                {
                    if (not c->copy_error_jacobian(input.err.data() + first, input.jac.data() + first * n))
                    {
                        return false;
                    }

                    first += c->n_rows();
                }

                std::array<bool, max_stacked_rows> active{};
                active_rows(active.data());
                for (auto r = 0U; r < rows; ++r)
                {
                    if (not active[r])
                    {
                        const auto violated = (input.err[r] * input.err[r]) > 0.F;
                        for (auto j = 0U; j < n; ++j)
                        {
                            input.jac[r * n + j] = violated & input.jac[r * n + j];
                        }
                    }
                }

                const bool step_weighted = weighted_;
                if (settings_.resolve_passes > 0)
                {
                    resolved_kernel_step(q, input);
                    return true;
                }

                if (step_weighted)
                {
                    for (auto j = 0U; j < n; ++j)
                    {
                        const auto sj = Row::fill(step_scale_[j]);
                        for (auto r = 0U; r < rows; ++r)
                        {
                            input.jac[r * n + j] = input.jac[r * n + j] * sj;
                        }
                    }
                }

                Block gradient;
                Robot::template solve_stacked_error_lm_inner<rake>(input, gradient);
                if (step_weighted)
                {
                    for (auto j = 0U; j < n; ++j)
                    {
                        gradient[j] = gradient[j] * Row::fill(step_scale_[j]);
                    }
                }
                integrate_step<Robot, rake>(q, gradient, settings_.descend_rate);
                apply_box(q);
                return true;
            }
            else
            {
                return false;
            }
        }

        void stacked_step(Block &q) const noexcept
        {
            if (stacked_kernel_step(q))
            {
                return;
            }

            constexpr std::size_t n = Robot::dimension;
            constexpr float damping = 1e-4F;

            const auto rows = total_rows();
            std::array<bool, max_stacked_rows> active{};
            active_rows(active.data());

            evaluate_error_jacobian(q);

            std::array<float, max_stacked_rows> err{};
            std::array<float, max_stacked_rows * n> jac{};
            std::array<std::array<float, rake>, n> step{};
            for (auto lane = 0U; lane < rake; ++lane)
            {
                extract_error_jacobian(lane, err.data(), jac.data());

                std::array<std::size_t, max_stacked_rows> used{};
                std::size_t count = 0;
                for (auto i = 0U; i < rows; ++i)
                {
                    if (active[i] or err[i] != 0.F)
                    {
                        used[count++] = i;
                    }
                }

                if (count == 0)
                {
                    continue;
                }

                const bool step_weighted = weighted_;
                Eigen::MatrixXf a(count, n);
                Eigen::VectorXf e(count);
                for (auto r = 0U; r < count; ++r)
                {
                    e[r] = err[used[r]];
                    for (auto j = 0U; j < n; ++j)
                    {
                        a(r, j) = jac[used[r] * n + j] * (step_weighted ? step_scale_[j] : 1.F);
                    }
                }

                Eigen::MatrixXf gram = a * a.transpose();
                gram.diagonal().array() += damping;
                const Eigen::VectorXf delta = a.transpose() * gram.ldlt().solve(e);
                for (auto j = 0U; j < n; ++j)
                {
                    step[j][lane] = delta[j] * (step_weighted ? step_scale_[j] : 1.F);
                }
            }

            Block gradient;
            for (auto j = 0U; j < n; ++j)
            {
                gradient[j] = Row(step[j]);
            }

            integrate_step<Robot, rake>(q, gradient, settings_.descend_rate);
            apply_box(q);
        }

        static constexpr bool is_so2_joint(std::size_t j) noexcept
        {
            for (const auto c : robots::so2_offsets_v<Robot>)
            {
                if (j == c or j == c + 1) { return true; }
            }

            return false;
        }

        // Clamp q into the step box (set_step_box), lane by lane for the yaw pairs
        void apply_box(Block &q) const noexcept
        {
            if (not box_on_)
            {
                return;
            }

            for (auto j = 0U; j < Robot::dimension; ++j)
            {
                if (is_so2_joint(j) or box_half_[j] < 0.F)
                {
                    continue;
                }

                q[j] = q[j].clamp(box_center_[j] - box_half_[j], box_center_[j] + box_half_[j]);
            }

            for (const auto c : robots::so2_offsets_v<Robot>)
            {
                if (box_half_[c] < 0.F)
                {
                    continue;
                }

                const float a0 = std::atan2(box_center_[c + 1], box_center_[c]);
                std::array<float, rake> cs, sn;
                for (auto lane = 0U; lane < rake; ++lane)
                {
                    const float x = q[c][{0, lane}];
                    const float y = q[c + 1][{0, lane}];
                    float d = std::remainder(std::atan2(y, x) - a0, 6.2831853F);
                    d = std::max(-box_half_[c], std::min(box_half_[c], d));
                    cs[lane] = std::cos(a0 + d);
                    sn[lane] = std::sin(a0 + d);
                }

                q[c] = Row(cs);
                q[c + 1] = Row(sn);
            }
        }

        // The stacked kernel step with clamp-and-resolve (ConstraintSettings::resolve_passes): take the step, clamp it to the
        // joint limits and the box; the joints (not yaw pairs) the clamp moved are held at their clamped values, the error
        // their held move leaves (e - J_held g_held) goes to the free joints, and the step is solved again; repeated while
        // new joints clamp, at most resolve_passes times. The error and Jacobian come in `input` (hinge rows masked).
        template <typename Input>
        void resolved_kernel_step(Block &q, const Input &input) const noexcept
        {
            constexpr std::size_t n = Robot::dimension;
            constexpr std::size_t rows = Robot::stacked_rows;
            const float rate = settings_.descend_rate;
            const bool step_weighted = weighted_;
            const Block q0 = q;
            std::array<std::array<float, rake>, n> held{};   // 1: the joint is held in that lane
            std::array<std::array<float, rake>, n> g_held{}; // the held joint's step (q0 - clamped) / rate
            for (std::size_t pass = 0;; ++pass)
            {
                Input in = input;
                for (auto j = 0U; j < n; ++j)
                {
                    const Row gj(g_held[j]);
                    std::array<float, rake> free_scale;
                    for (auto lane = 0U; lane < rake; ++lane)
                    {
                        free_scale[lane] = (held[j][lane] > 0.F ? 0.F : 1.F) *
                                           (step_weighted ? step_scale_[j] : 1.F);
                    }

                    const Row sj(free_scale);
                    for (auto r = 0U; r < rows; ++r)
                    {
                        in.err[r] = in.err[r] - input.jac[r * n + j] * gj;
                        in.jac[r * n + j] = input.jac[r * n + j] * sj;
                    }
                }

                Block gradient;
                Robot::template solve_stacked_error_lm_inner<rake>(in, gradient);
                Block raw;
                for (auto j = 0U; j < n; ++j)
                {
                    std::array<float, rake> scale;
                    for (auto lane = 0U; lane < rake; ++lane)
                    {
                        scale[lane] = (held[j][lane] > 0.F ? 0.F : 1.F) * (step_weighted ? step_scale_[j] : 1.F);
                    }

                    gradient[j] = gradient[j] * Row(scale) + Row(g_held[j]);
                    raw[j] = q0[j] - gradient[j] * rate;
                }

                q = q0;
                integrate_step<Robot, rake>(q, gradient, rate);
                apply_box(q);
                if (pass >= settings_.resolve_passes)
                {
                    break;
                }

                bool more = false;
                for (auto j = 0U; j < n; ++j)
                {
                    if (is_so2_joint(j))
                    {
                        continue;
                    }

                    for (auto lane = 0U; lane < rake; ++lane)
                    {
                        if (held[j][lane] > 0.F)
                        {
                            continue;
                        }

                        const float v = q[j][{0, lane}];
                        if (std::abs(v - raw[j][{0, lane}]) > 1e-6F * (1.F + std::abs(v)))
                        {
                            held[j][lane] = 1.F;
                            g_held[j][lane] = (q0[j][{0, lane}] - v) / rate;
                            more = true;
                        }
                    }
                }

                if (not more)
                {
                    break;
                }
            }
        }

        // Effectively unbounded drift: the deviation threshold check never trips.
        static constexpr float no_max_distance = 1e9F;

        // Squared step size below which a lane counts as stalled. This must sit well below
        // the error tolerance: near the tolerance boundary a converging descent takes steps
        // of roughly sqrt(tolerance) / |J|, so judging stall by the error tolerance itself
        // aborts runs that are still making progress.
        static constexpr float stall_epsilon2 = 1e-12F;

        static void broadcast(const Configuration &q, Block &block) noexcept
        {
            for (auto i = 0U; i < Robot::dimension; ++i)
            {
                block[i] = q.broadcast(i);
            }
        }

        // Shared descent loop of project_all()/project_any(), returning the final per-lane
        // squared errors. Iterates until the convergence test passes (`all` lanes vs. any
        // lane within tolerance), every lane stalls, or the drift guard trips -- any lane
        // for all-mode (one runaway lane already fails it), every lane for any-mode (one
        // live lane may still converge; its threshold is padded so the tiny step lengths
        // steer passes as max_distance don't trip the guard on the first iteration).
        template <bool all>
        auto descend(Block &q, float max_distance) const noexcept -> Row
        {
            const auto tolerance = Row::fill(settings_.tolerance);
            const auto stall = Row::fill(stall_epsilon2);

            float threshold2 = 4.F * max_distance * max_distance;
            if constexpr (not all)
            {
                threshold2 += 1e-6F;
            }
            const auto threshold = Row::fill(threshold2);

            const auto converged = [&tolerance](const Row &d)
            {
                if constexpr (all)
                {
                    return d.test_all_less_equal(tolerance);
                }
                else
                {
                    return d.test_any_less_equal(tolerance);
                }
            };

            const auto drifted = [&threshold](const Row &d2)
            {
                if constexpr (all)
                {
                    return d2.test_any_greater_equal(threshold);
                }
                else
                {
                    return d2.test_all_greater_equal(threshold);
                }
            };

            const bool budgeted = time_budget_ > 0.F and weighted_;
            const auto budget = Row::fill(time_budget_);
            bool old_trip = false;

            apply_box(q);   // the step box (if set) holds from the first iterate on
            const auto start = q;
            Block prev;

            auto exit = ProjectionExit::MaxIterations;
            bool from_start = false;
            std::array<float, 3> drift_info{0.F, 0.F, 0.F};
            std::size_t iterations = 0;
            auto dist = squared_error(q);
            for (std::size_t i = 0; i < settings_.max_iterations and not converged(dist); ++i)
            {
                prev = q;
                step_in_place(q);
                dist = squared_error(q);
                iterations = i + 1;

                const auto step_dist = squared_distance(q, prev);
                if (step_dist.test_all_less_equal(stall))  // every lane stalled
                {
                    exit = ProjectionExit::Stalled;
                    break;
                }

                const auto d2_prev = metric_squared_distance(q, prev);
                const auto d2_start = metric_squared_distance(q, start);
                bool drift_prev = settings_.drift_check_prev and drifted(d2_prev);
                bool drift_start = settings_.drift_check_start and drifted(d2_start);
                if (budgeted)
                {
                    // physical guard: a lane drifts when its travel time from the start exceeds the budget
                    old_trip = old_trip or drift_prev or drift_start;
                    const auto travel = travel_time(q, start);
                    drift_prev = false;
                    drift_start = all ? travel.test_any_greater_equal(budget) : travel.test_all_greater_equal(budget);
                }

                if (drift_prev or drift_start)
                {
                    exit = ProjectionExit::Drifted;
                    from_start = drift_start and not drift_prev;
                    float mp = d2_prev[{0, 0}];
                    float ms = d2_start[{0, 0}];
                    for (auto lane = 1U; lane < rake; ++lane)
                    {
                        mp = std::min(mp, d2_prev[{0, lane}]);
                        ms = std::min(ms, d2_start[{0, lane}]);
                    }

                    drift_info = {budgeted ? time_budget_ : std::sqrt(threshold2), std::sqrt(mp), std::sqrt(ms)};
                    break;
                }
            }

            if (converged(dist))
            {
                exit = ProjectionExit::Converged;
            }

            float best = dist[{0, 0}];
            for (auto lane = 1U; lane < rake; ++lane)
            {
                best = std::min(best, dist[{0, lane}]);
            }

            last_projection_ = {exit, iterations, best, drift_info[0], drift_info[1], drift_info[2], from_start};
            {
                // which joints of the best lane sit on a joint limit (the projection clamps to the limits)
                std::size_t best_lane = 0;
                for (auto lane = 1U; lane < rake; ++lane)
                {
                    if (dist[{0, lane}] < dist[{0, best_lane}]) { best_lane = lane; }
                }

                Block u = q;
                Robot::descale_configuration_block(u);
                std::uint32_t mask = 0;
                for (auto i = 0U; i < Robot::dimension and i < 32U; ++i)
                {
                    const float v = u[i][{0, best_lane}];
                    if (v <= 1e-4F or v >= 1.F - 1e-4F) { mask |= (1U << i); }
                }

                last_projection_.limit_mask = mask;
                last_projection_.time_budget = budgeted ? time_budget_ : -1.F;
                last_projection_.old_guard_trip = old_trip;
                last_projection_.travel_start = travel_time(q, start)[{0, best_lane}];
                last_projection_.n_constraints = static_cast<std::uint8_t>(std::min<std::size_t>(255, constraints_.size()));
                for (std::size_t k = 0; k < constraints_.size() and k < 4; ++k)
                {
                    last_projection_.err_by_constraint[k] = constraints_[k]->squared_error(q)[{0, best_lane}];
                }
            }
            return dist;
        }

        std::vector<Ptr> constraints_;
        ConstraintSettings settings_;
        mutable ProjectionDiagnostics last_projection_;
        mutable float time_budget_{-1.F};   // set_time_budget: < 0 none
        mutable bool box_on_{false};
        mutable std::array<float, Robot::dimension> box_center_{};
        mutable std::array<float, Robot::dimension> box_half_{};
        bool weighted_{false};
        std::array<float, Robot::dimension> weights2_{};
        std::array<float, Robot::dimension> step_scale_{};   // the stacked step's column scale from metric_weights
    };
}  // namespace vamp::planning::constraint
