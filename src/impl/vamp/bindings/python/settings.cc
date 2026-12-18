#include <vamp_python_init.hh>

#include <vamp/planning/planners/roadmap.hh>
#include <vamp/planning/planners/rrtc_settings.hh>
#include <vamp/planning/planners/aorrtc_settings.hh>
#include <vamp/planning/planners/grrtstar_settings.hh>
#include <vamp/planning/planners/task_space_rrtc_settings.hh>
#include <vamp/planning/simplify_settings.hh>
#include <vamp/planning/constraints/settings.hh>

#include <nanobind/stl/vector.h>

namespace nb = nanobind;
namespace vp = vamp::planning;
namespace vc = vamp::planning::constraint;

void vamp::binding::init_settings(nanobind::module_ &pymodule)
{
    nb::class_<vp::RRTCSettings>(pymodule, "RRTCSettings")
        .def(nb::init<>())
        .def_rw("range", &vp::RRTCSettings::range)
        .def_rw("dynamic_domain", &vp::RRTCSettings::dynamic_domain)
        .def_rw("radius", &vp::RRTCSettings::radius)
        .def_rw("alpha", &vp::RRTCSettings::alpha)
        .def_rw("min_radius", &vp::RRTCSettings::min_radius)
        .def_rw("balance", &vp::RRTCSettings::balance)
        .def_rw("tree_ratio", &vp::RRTCSettings::tree_ratio)
        .def_rw("max_iterations", &vp::RRTCSettings::max_iterations)
        .def_rw("max_samples", &vp::RRTCSettings::max_samples)
        .def_rw("start_tree_first", &vp::RRTCSettings::start_tree_first)
        .def_rw("nn_epsilon", &vp::RRTCSettings::nn_epsilon);

    nb::class_<vp::TaskSpaceRRTCSettings, vp::RRTCSettings>(pymodule, "TaskSpaceRRTCSettings")
        .def(nb::init<>())
        .def_rw("max_greedy_steps", &vp::TaskSpaceRRTCSettings::max_greedy_steps)
        .def_rw("walk_range", &vp::TaskSpaceRRTCSettings::walk_range)
        .def_rw("ik_rate", &vp::TaskSpaceRRTCSettings::ik_rate)
        .def_rw("ik_pool_size", &vp::TaskSpaceRRTCSettings::ik_pool_size)
        .def_rw("project_samples", &vp::TaskSpaceRRTCSettings::project_samples)
        .def_rw("parameter_weight", &vp::TaskSpaceRRTCSettings::parameter_weight)
        .def_rw("nn_parameter_weight", &vp::TaskSpaceRRTCSettings::nn_parameter_weight)
        .def_rw("t_step_cap", &vp::TaskSpaceRRTCSettings::t_step_cap)
        .def_rw("return_partial", &vp::TaskSpaceRRTCSettings::return_partial)
        .def_rw("stop_waypoints", &vp::TaskSpaceRRTCSettings::stop_waypoints)
        .def_rw("joint_speed", &vp::TaskSpaceRRTCSettings::joint_speed)
        .def_rw("due_t", &vp::TaskSpaceRRTCSettings::due_t)
        .def_rw("due_s", &vp::TaskSpaceRRTCSettings::due_s)
        .def_rw("time_tol", &vp::TaskSpaceRRTCSettings::time_tol)
        .def_rw("time_margin", &vp::TaskSpaceRRTCSettings::time_margin)
        .def_rw("time_seed", &vp::TaskSpaceRRTCSettings::time_seed)
        .def_rw("time_T", &vp::TaskSpaceRRTCSettings::time_T)
        .def_rw("time_log", &vp::TaskSpaceRRTCSettings::time_log)
        .def_rw("time_clamp", &vp::TaskSpaceRRTCSettings::time_clamp)
        .def_rw("time_clamp_limit", &vp::TaskSpaceRRTCSettings::time_clamp_limit)
        .def_rw("base_step_joints", &vp::TaskSpaceRRTCSettings::base_step_joints)
        .def_rw("walk_keep_fraction", &vp::TaskSpaceRRTCSettings::walk_keep_fraction)
        .def_rw("frontier_attempt", &vp::TaskSpaceRRTCSettings::frontier_attempt)
        .def_rw("nn_nonearly_penalty", &vp::TaskSpaceRRTCSettings::nn_nonearly_penalty)
        .def_rw("time_offset_cap", &vp::TaskSpaceRRTCSettings::time_offset_cap)
        .def_rw("tree_dump_iter", &vp::TaskSpaceRRTCSettings::tree_dump_iter)
        .def_rw("reparent_attempts", &vp::TaskSpaceRRTCSettings::reparent_attempts)
        .def_rw("nn_late_gate", &vp::TaskSpaceRRTCSettings::nn_late_gate)
        .def_rw("walk_travel_arrival", &vp::TaskSpaceRRTCSettings::walk_travel_arrival)
        .def_rw("walk_advance_t_only", &vp::TaskSpaceRRTCSettings::walk_advance_t_only)
        .def_rw("frontier_skip_late", &vp::TaskSpaceRRTCSettings::frontier_skip_late)
        .def_rw("band_r0", &vp::TaskSpaceRRTCSettings::band_r0)
        .def_rw("band_T", &vp::TaskSpaceRRTCSettings::band_T)
        .def_rw("band_cap", &vp::TaskSpaceRRTCSettings::band_cap)
        .def_rw("band_cands", &vp::TaskSpaceRRTCSettings::band_cands)
        .def_rw("band_bin_uniform", &vp::TaskSpaceRRTCSettings::band_bin_uniform)
        .def_rw("band_log_uniform", &vp::TaskSpaceRRTCSettings::band_log_uniform)
        .def_rw("base_step_min", &vp::TaskSpaceRRTCSettings::base_step_min)
        .def_rw("base_step_max", &vp::TaskSpaceRRTCSettings::base_step_max)
        .def_rw("base_step_grow", &vp::TaskSpaceRRTCSettings::base_step_grow)
        .def_rw("interpolate_step", &vp::TaskSpaceRRTCSettings::interpolate_step)
        .def_rw("monotone_t", &vp::TaskSpaceRRTCSettings::monotone_t)
        .def_rw("joint_weights", &vp::TaskSpaceRRTCSettings::joint_weights)
        .def_rw("walk_by_parameter", &vp::TaskSpaceRRTCSettings::walk_by_parameter)
        .def_rw("nn_joint_weights", &vp::TaskSpaceRRTCSettings::nn_joint_weights)
        .def_rw("walk_advance_t_only", &vp::TaskSpaceRRTCSettings::walk_advance_t_only)
        .def_rw("guide_t", &vp::TaskSpaceRRTCSettings::guide_t)
        .def_rw("guide_x", &vp::TaskSpaceRRTCSettings::guide_x)
        .def_rw("guide_y", &vp::TaskSpaceRRTCSettings::guide_y)
        .def_rw("guide_joints", &vp::TaskSpaceRRTCSettings::guide_joints)
        .def_rw("guide_gain", &vp::TaskSpaceRRTCSettings::guide_gain)
        .def_rw("guide_yaw", &vp::TaskSpaceRRTCSettings::guide_yaw)
        .def_rw("guide_yaw_joint", &vp::TaskSpaceRRTCSettings::guide_yaw_joint)
        .def_rw("time_step_fit", &vp::TaskSpaceRRTCSettings::time_step_fit)
        .def_rw("guide_explore", &vp::TaskSpaceRRTCSettings::guide_explore)
        .def_rw("time_early_margin", &vp::TaskSpaceRRTCSettings::time_early_margin)
        .def_rw("guide_explore_fraction", &vp::TaskSpaceRRTCSettings::guide_explore_fraction)
        .def_rw("guide_walk_fraction", &vp::TaskSpaceRRTCSettings::guide_walk_fraction)
        .def_rw("guide_explore_radius", &vp::TaskSpaceRRTCSettings::guide_explore_radius)
        .def_rw("reach_t", &vp::TaskSpaceRRTCSettings::reach_t)
        .def_rw("reach_xy", &vp::TaskSpaceRRTCSettings::reach_xy)
        .def_rw("reach_radius", &vp::TaskSpaceRRTCSettings::reach_radius)
        .def_rw("reach_joints", &vp::TaskSpaceRRTCSettings::reach_joints)
        .def_rw("reach_margin", &vp::TaskSpaceRRTCSettings::reach_margin)
        .def_rw("reach_reject", &vp::TaskSpaceRRTCSettings::reach_reject)
        .def_rw("dead_speed", &vp::TaskSpaceRRTCSettings::dead_speed)
        .def_rw("reach_sample_fraction", &vp::TaskSpaceRRTCSettings::reach_sample_fraction)
        .def_rw("reach_sample_radius", &vp::TaskSpaceRRTCSettings::reach_sample_radius)
        .def_rw("speed_box", &vp::TaskSpaceRRTCSettings::speed_box)
        .def_rw("speed_box_scale", &vp::TaskSpaceRRTCSettings::speed_box_scale)
        .def_rw("walk_dt", &vp::TaskSpaceRRTCSettings::walk_dt)
        .def_rw("parent_k", &vp::TaskSpaceRRTCSettings::parent_k)
        .def_rw("rewire", &vp::TaskSpaceRRTCSettings::rewire);

    nb::class_<vp::AORRTCSettings>(pymodule, "AORRTCSettings")
        .def(nb::init<>())
        .def_rw("rrtc", &vp::AORRTCSettings::rrtc)
        .def_rw("simplify", &vp::AORRTCSettings::simplify)
        .def_rw("optimize", &vp::AORRTCSettings::optimize)
        .def_rw("cost_bound_resample", &vp::AORRTCSettings::cost_bound_resample)
        .def_rw("simplify_intermediate", &vp::AORRTCSettings::simplify_intermediate)
        .def_rw("use_phs", &vp::AORRTCSettings::use_phs)
        .def_rw("anytime", &vp::AORRTCSettings::anytime)
        .def_rw("max_iterations", &vp::AORRTCSettings::max_iterations)
        .def_rw("max_internal_iterations", &vp::AORRTCSettings::max_internal_iterations)
        .def_rw("max_cost_bound_resamples", &vp::AORRTCSettings::max_cost_bound_resamples)
        .def_rw("max_samples", &vp::AORRTCSettings::max_samples);

    nb::class_<vp::GRRTStarSettings>(pymodule, "GRRTStarSettings")
        .def(nb::init<>())
        .def_rw("range", &vp::GRRTStarSettings::range)
        .def_rw("rewire_factor", &vp::GRRTStarSettings::rewire_factor)
        .def_rw("greedy_biasing_ratio", &vp::GRRTStarSettings::greedy_biasing_ratio)
        .def_rw("use_k_nearest", &vp::GRRTStarSettings::use_k_nearest)
        .def_rw("max_k_neighbors", &vp::GRRTStarSettings::max_k_neighbors)
        .def_rw("delay_cc", &vp::GRRTStarSettings::delay_cc)
        .def_rw("balanced", &vp::GRRTStarSettings::balanced)
        .def_rw("tree_ratio", &vp::GRRTStarSettings::tree_ratio)
        .def_rw("use_phs", &vp::GRRTStarSettings::use_phs)
        .def_rw("delay_rewiring", &vp::GRRTStarSettings::delay_rewiring)
        .def_rw("dynamic_domain", &vp::GRRTStarSettings::dynamic_domain)
        .def_rw("dd_radius", &vp::GRRTStarSettings::dd_radius)
        .def_rw("dd_alpha", &vp::GRRTStarSettings::dd_alpha)
        .def_rw("dd_min_radius", &vp::GRRTStarSettings::dd_min_radius)
        .def_rw("tree_pruning", &vp::GRRTStarSettings::tree_pruning)
        .def_rw("prune_threshold", &vp::GRRTStarSettings::prune_threshold)
        .def_rw("optimize", &vp::GRRTStarSettings::optimize)
        .def_rw("max_iterations", &vp::GRRTStarSettings::max_iterations)
        .def_rw("max_samples", &vp::GRRTStarSettings::max_samples)
        .def_rw("nn_epsilon", &vp::GRRTStarSettings::nn_epsilon);

    // TODO: Redesign a neater form of RoadmapSettings/NeighborParams
    // TODO: Expose the other NeighborParams types
    nb::class_<vp::PRMStarNeighborParams>(pymodule, "PRMNeighborParams")
        .def(nb::init<std::size_t, double>())
        .def_rw("dim", &vp::PRMStarNeighborParams::dim)
        .def_rw("space_measure", &vp::PRMStarNeighborParams::space_measure)
        .def_rw("gamma_scale", &vp::PRMStarNeighborParams::gamma_scale)
        .def("max_neighbors", &vp::PRMStarNeighborParams::max_neighbors)
        .def("neighbor_radius", &vp::PRMStarNeighborParams::neighbor_radius);

    using PRMStarSettings = vp::RoadmapSettings<vp::PRMStarNeighborParams>;
    nb::class_<PRMStarSettings>(pymodule, "PRMSettings")
        .def(nb::init<vp::PRMStarNeighborParams>())
        .def_rw("max_iterations", &PRMStarSettings::max_iterations)
        .def_rw("max_samples", &PRMStarSettings::max_samples)
        .def_rw("neighbor_params", &PRMStarSettings::neighbor_params)
        .def_rw("nn_epsilon", &PRMStarSettings::nn_epsilon)
        .def("max_neighbors", &PRMStarSettings::max_neighbors)
        .def("neighbor_radius", &PRMStarSettings::neighbor_radius);

    nb::class_<vp::FCITStarNeighborParams>(pymodule, "FCITNeighborParams")
        .def(nb::init<std::size_t, double>())
        .def_rw("dim", &vp::FCITStarNeighborParams::dim)
        .def_rw("space_measure", &vp::FCITStarNeighborParams::space_measure)
        .def_rw("gamma_scale", &vp::FCITStarNeighborParams::gamma_scale)
        .def("max_neighbors", &vp::FCITStarNeighborParams::max_neighbors)
        .def("neighbor_radius", &vp::FCITStarNeighborParams::neighbor_radius);

    using FCITStarSettings = vp::RoadmapSettings<vp::FCITStarNeighborParams>;
    nb::class_<FCITStarSettings>(pymodule, "FCITSettings")
        .def(nb::init<vp::FCITStarNeighborParams>())
        .def_rw("max_iterations", &FCITStarSettings::max_iterations)
        .def_rw("max_samples", &FCITStarSettings::max_samples)
        .def_rw("batch_size", &FCITStarSettings::batch_size)
        .def_rw("optimize", &FCITStarSettings::optimize)
        .def_rw("neighbor_params", &FCITStarSettings::neighbor_params)
        .def_rw("nn_epsilon", &FCITStarSettings::nn_epsilon)
        .def("max_neighbors", &FCITStarSettings::max_neighbors)
        .def("neighbor_radius", &FCITStarSettings::neighbor_radius);

    nb::enum_<vp::SimplifyRoutine>(pymodule, "SimplifyRoutine")
        .value("BSPLINE", vp::SimplifyRoutine::BSPLINE)
        .value("REDUCE", vp::SimplifyRoutine::REDUCE)
        .value("SHORTCUT", vp::SimplifyRoutine::SHORTCUT)
        .value("PERTURB", vp::SimplifyRoutine::PERTURB)
        .value("INTERP", vp::SimplifyRoutine::INTERP)
        .export_values();

    nb::enum_<vc::ProjMethod>(pymodule, "ProjMethod")
        .value("InnerLM", vc::ProjMethod::InnerLM)
        .value("OuterLM", vc::ProjMethod::OuterLM)
        .value("GradDesc", vc::ProjMethod::GradDesc)
        .value("BoundedLS", vc::ProjMethod::BoundedLS);

    nb::class_<vc::ConstraintSettings>(pymodule, "ConstraintSettings")
        .def(nb::init<>())
        .def_rw("method", &vc::ConstraintSettings::method)
        .def_rw("descend_rate", &vc::ConstraintSettings::descend_rate)
        .def_rw("tolerance", &vc::ConstraintSettings::tolerance)
        .def_rw("drift_scale", &vc::ConstraintSettings::drift_scale)
        .def_rw("drift_floor", &vc::ConstraintSettings::drift_floor)
        .def_rw("drift_check_prev", &vc::ConstraintSettings::drift_check_prev)
        .def_rw("drift_check_start", &vc::ConstraintSettings::drift_check_start)
        .def_rw("max_iterations", &vc::ConstraintSettings::max_iterations)
        .def_rw("metric_weights", &vc::ConstraintSettings::metric_weights)
        .def_rw("proj_step_scale", &vc::ConstraintSettings::proj_step_scale)
        .def_rw("resolve_passes", &vc::ConstraintSettings::resolve_passes)
        .def_rw("perturbation_scale", &vc::ConstraintSettings::perturbation_scale)
        .def_rw("emit_all_waypoints", &vc::ConstraintSettings::emit_all_waypoints)
        .def_rw("clamp_parameter_to_target", &vc::ConstraintSettings::clamp_parameter_to_target)
        .def_rw("connect_slack", &vc::ConstraintSettings::connect_slack)
        .def_rw("reached_radius2", &vc::ConstraintSettings::reached_radius2)
        .def_rw("endpoint_tolerance2", &vc::ConstraintSettings::endpoint_tolerance2)
        .def_rw("hold_satisfied_rows", &vc::ConstraintSettings::hold_satisfied_rows)
        .def_rw("stacked", &vc::ConstraintSettings::stacked);

    nb::class_<vp::BSplineSettings>(pymodule, "BSplineSettings")
        .def(nb::init<>())
        .def_rw("max_steps", &vp::BSplineSettings::max_steps)
        .def_rw("min_change", &vp::BSplineSettings::min_change)
        .def_rw("midpoint_interpolation", &vp::BSplineSettings::midpoint_interpolation);

    nb::class_<vp::ReduceSettings>(pymodule, "ReduceSettings")
        .def(nb::init<>())
        .def_rw("max_steps", &vp::ReduceSettings::max_steps)
        .def_rw("max_empty_steps", &vp::ReduceSettings::max_empty_steps)
        .def_rw("range_ratio", &vp::ReduceSettings::range_ratio);

    nb::class_<vp::ShortcutSettings>(pymodule, "ShortcutSettings").def(nb::init<>());

    nb::class_<vp::PerturbSettings>(pymodule, "PerturbSettings")
        .def(nb::init<>())
        .def_rw("max_steps", &vp::PerturbSettings::max_steps)
        .def_rw("max_empty_steps", &vp::PerturbSettings::max_empty_steps)
        .def_rw("perturbation_attempts", &vp::PerturbSettings::perturbation_attempts)
        .def_rw("range_ratio", &vp::PerturbSettings::range);

    nb::class_<vp::SimplifySettings>(pymodule, "SimplifySettings")
        .def(nb::init<>())
        .def_rw("max_iterations", &vp::SimplifySettings::max_iterations)
        .def_rw("interpolate", &vp::SimplifySettings::interpolate)
        .def_rw("operations", &vp::SimplifySettings::operations)
        .def_rw("reduce", &vp::SimplifySettings::reduce)
        .def_rw("shortcut", &vp::SimplifySettings::shortcut)
        .def_rw("perturb", &vp::SimplifySettings::perturb)
        .def_rw("bspline", &vp::SimplifySettings::bspline);
}
