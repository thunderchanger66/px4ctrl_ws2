#include <ego_planner/planner_manager.h>
#include <memory>
#include <thread>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <limits>
#include <chrono>
#include <cstdint>

namespace ego_planner
{
    EGOPlannerManager::EGOPlannerManager() = default;

    EGOPlannerManager::~EGOPlannerManager() = default;

    void EGOPlannerManager::initPlanModules(rclcpp::Node::SharedPtr& node, PlanningVisualization::Ptr vis)
    {
        clock_ = node->get_clock();
        node->declare_parameter("manager/max_vel", -1.0);
        node->declare_parameter("manager/max_acc", -1.0);
        node->declare_parameter("manager/max_jerk", -1.0);
        node->declare_parameter("manager/feasibility_tolerance", 0.0);
        node->declare_parameter("manager/control_points_distance", -1.0);
        node->declare_parameter("manager/planning_horizon", 5.0);
        node->declare_parameter("manager/use_distinctive_trajs", false);
        node->declare_parameter("manager/drone_id", -1);
        node->declare_parameter("feasibility/mode", "legacy_norm");
        node->declare_parameter("feasibility/v_up_max", 1.0);
        node->declare_parameter("feasibility/v_down_max", 1.0);
        node->declare_parameter("feasibility/enforce_total_speed", true);
        node->declare_parameter("feasibility/gravity_mps2", 9.81);
        node->declare_parameter("feasibility/hover_thrust", 0.864);
        node->declare_parameter("feasibility/min_thrust", 0.08);
        node->declare_parameter("feasibility/max_thrust", 0.95);
        node->declare_parameter("feasibility/thrust_reserve_mps2", 0.5);
        node->declare_parameter("feasibility/tilt_plan_deg", 25.0);
        node->declare_parameter("feasibility/vertical_force_min_mps2", 1.0);

        node->get_parameter("manager/max_vel", pp_.max_vel_);
        node->get_parameter("manager/max_acc", pp_.max_acc_);
        node->get_parameter("manager/max_jerk", pp_.max_jerk_);
        node->get_parameter("manager/feasibility_tolerance", pp_.feasibility_tolerance_);
        node->get_parameter("manager/control_points_distance", pp_.ctrl_pt_dist);
        node->get_parameter("manager/planning_horizon", pp_.planning_horizen_);
        node->get_parameter("manager/use_distinctive_trajs", pp_.use_distinctive_trajs);
        node->get_parameter("manager/drone_id", pp_.drone_id);
        std::string feasibility_mode;
        node->get_parameter("feasibility/mode", feasibility_mode);
        if (feasibility_mode == "legacy_norm")
            feasibility_limits_.mode = FeasibilityMode::legacy_norm;
        else if (feasibility_mode == "quadrotor")
            feasibility_limits_.mode = FeasibilityMode::quadrotor;
        else
            throw std::invalid_argument("feasibility/mode must be legacy_norm or quadrotor");
        feasibility_limits_.legacy_velocity_max = pp_.max_vel_;
        feasibility_limits_.legacy_acceleration_max = pp_.max_acc_;
        feasibility_limits_.legacy_jerk_max = pp_.max_jerk_;
        feasibility_limits_.v_xy_max = pp_.max_vel_;
        feasibility_limits_.v_total_max = pp_.max_vel_;
        feasibility_limits_.v_up_max = node->get_parameter("feasibility/v_up_max").as_double();
        feasibility_limits_.v_down_max = node->get_parameter("feasibility/v_down_max").as_double();
        feasibility_limits_.enforce_total_speed =
            node->get_parameter("feasibility/enforce_total_speed").as_bool();
        feasibility_limits_.gravity = node->get_parameter("feasibility/gravity_mps2").as_double();
        feasibility_limits_.hover_thrust = node->get_parameter("feasibility/hover_thrust").as_double();
        feasibility_limits_.thrust_min = node->get_parameter("feasibility/min_thrust").as_double();
        feasibility_limits_.thrust_max = node->get_parameter("feasibility/max_thrust").as_double();
        feasibility_limits_.thrust_reserve = node->get_parameter("feasibility/thrust_reserve_mps2").as_double();
        feasibility_limits_.tilt_plan_rad = node->get_parameter("feasibility/tilt_plan_deg").as_double() * M_PI / 180.0;
        feasibility_limits_.vertical_force_min = node->get_parameter("feasibility/vertical_force_min_mps2").as_double();
        feasibility_limits_.software_acceleration_max = pp_.max_acc_;
        feasibility_limits_.jerk_max = pp_.max_jerk_;
        feasibility_limits_.feasibility_tolerance = pp_.feasibility_tolerance_;
        feasibility_limits_.validation_tolerance = node->declare_parameter(
            "feasibility/validation_tolerance", 1e-5);
        feasibility_limits_.max_time_scale = node->declare_parameter(
            "feasibility/max_time_scale", 4.0);
        feasibility_limits_.velocity_scale = std::max({feasibility_limits_.v_xy_max,
            feasibility_limits_.v_up_max, feasibility_limits_.v_down_max});
        feasibility_limits_.force_scale = std::max(feasibility_limits_.planned_force_max(), 1.0);
        feasibility_limits_.tilt_scale = std::max(pp_.max_acc_, feasibility_limits_.gravity *
            feasibility_limits_.tan_tilt());
        feasibility_limits_.vertical_force_scale = feasibility_limits_.gravity;
        feasibility_limits_.acceleration_scale = pp_.max_acc_;
        feasibility_limits_.jerk_scale = pp_.max_jerk_;
        const auto feasibility_config = validateFeasibilityLimits(feasibility_limits_);
        if (!feasibility_config.valid)
            throw std::invalid_argument("invalid EGO feasibility profile: " + feasibility_config.reason);

        if (!std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0 ||
            !std::isfinite(pp_.max_acc_) || pp_.max_acc_ <= 0.0 ||
            !std::isfinite(pp_.max_jerk_) || pp_.max_jerk_ <= 0.0 ||
            !std::isfinite(pp_.ctrl_pt_dist) || pp_.ctrl_pt_dist <= 0.0 ||
            !std::isfinite(pp_.planning_horizen_) || pp_.planning_horizen_ <= 0.0 ||
            !std::isfinite(pp_.feasibility_tolerance_) || pp_.feasibility_tolerance_ < 0.0)
        {
            RCLCPP_FATAL(node->get_logger(),
                         "Invalid EGO manager limits: max_vel, max_acc, max_jerk, control-point distance, and horizon must be positive");
            throw std::invalid_argument("invalid EGO manager parameters");
        }

        local_data_.traj_id_ = 0;
        grid_map_ = std::make_shared<GridMap>();
        grid_map_->initMap(node);

        bspline_optimizer_ = std::make_unique<BsplineOptimizer>();
        bspline_optimizer_->setParam(node);
        bspline_optimizer_->setFeasibilityLimits(feasibility_limits_);
        bspline_optimizer_->setEnvironment(grid_map_);
        bspline_optimizer_->a_star_ = std::make_shared<AStar>();
        bspline_optimizer_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

        visualization_ = vis;
    }

    bool EGOPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                          Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                          Eigen::Vector3d local_target_vel, bool flag_polyInit,
                                          bool flag_randomPolyTraj)
    {
        using SteadyClock = std::chrono::steady_clock;
        const uint64_t plan_id = ++next_plan_attempt_id_;
        const auto plan_wall_start = SteadyClock::now();
        auto phase_wall_start = plan_wall_start;
        double init_wall_ms = 0.0;
        double optimizer_wall_ms = 0.0;
        const char* rejection_reason = "planning_failure";
        bool plan_accepted = false;
        const int trajectory_id_before = local_data_.traj_id_;
        const char* profile_name = feasibility_limits_.mode == FeasibilityMode::quadrotor ? "quadrotor" : "legacy_norm";
        struct PlanAttemptSummary
        {
            rclcpp::Logger logger;
            uint64_t plan_id;
            int drone_id;
            int& trajectory_id;
            int trajectory_id_before;
            const char* frame_id;
            const char*& rejection_reason;
            bool& accepted;
            SteadyClock::time_point wall_start;
            double& init_ms;
            double& optimizer_ms;
            ~PlanAttemptSummary()
            {
                const double total_ms = std::chrono::duration<double, std::milli>(
                    SteadyClock::now() - wall_start).count();
                RCLCPP_INFO(logger,
                    "EGO_PLAN_EVENT plan_id=%llu traj_id=%d previous_traj_id=%d drone_id=%d "
                    "frame=%s result=%s reason=%s init_ms=%.3f optimizer_ms=%.3f "
                    "postprocess_ms=%.3f total_steady_ms=%.3f",
                    static_cast<unsigned long long>(plan_id), trajectory_id, trajectory_id_before,
                    drone_id, frame_id, accepted ? "accepted" : "rejected", rejection_reason,
                    init_ms, optimizer_ms, std::max(0.0, total_ms - init_ms - optimizer_ms), total_ms);
            }
        } plan_summary{rclcpp::get_logger("EGOPlannerManager"), plan_id, pp_.drone_id,
                       local_data_.traj_id_, trajectory_id_before, grid_map_->frameId().c_str(),
                       rejection_reason, plan_accepted, plan_wall_start, init_wall_ms, optimizer_wall_ms};
        RCLCPP_INFO(rclcpp::get_logger("EGOPlannerManager"),
            "EGO_PLAN_EVENT plan_id=%llu event=start frame=%s profile=%s "
            "start_p=[%.3f,%.3f,%.3f] start_v=[%.3f,%.3f,%.3f] start_a=[%.3f,%.3f,%.3f] "
            "local_goal=[%.3f,%.3f,%.3f] distance=%.3f "
            "limits=[%.3f m/s, %.3f m/s2, %.3f m/s3] map_generation=%llu map_age_sec=%.3f",
            static_cast<unsigned long long>(plan_id), grid_map_->frameId().c_str(), profile_name,
            start_pt.x(), start_pt.y(), start_pt.z(), start_vel.x(), start_vel.y(), start_vel.z(),
            start_acc.x(), start_acc.y(), start_acc.z(),
            local_target_pt.x(), local_target_pt.y(), local_target_pt.z(),
            (start_pt-local_target_pt).norm(), pp_.max_vel_, pp_.max_acc_, pp_.max_jerk_,
            static_cast<unsigned long long>(grid_map_->generation()), grid_map_->cloudAgeSeconds());
        if (!start_pt.allFinite() || !local_target_pt.allFinite() ||
            !grid_map_->isInMap(start_pt) || !grid_map_->isInMap(local_target_pt))
        {
            rejection_reason = "outside_map_or_nonfinite_state";
            RCLCPP_ERROR(rclcpp::get_logger("EGOPlannerManager"),
                         "Rejecting plan: start or local goal is outside the configured occupancy-map bounds");
            rejection_reason = "outside_map_or_nonfinite_state";
            return false;
        }
        static int count = 0;
        printf("\033[47;30m\n[drone %d replan %d]==============================================\033[0m\n", pp_.drone_id,
               count++);

        if ((start_pt - local_target_pt).norm() < 1e-3)
        {
            cout << "Close to goal" << endl;
            rejection_reason = "zero_length_local_goal";
            continous_failures_count_++;
            return false;
        }

        bspline_optimizer_->setLocalTargetPt(local_target_pt);

        rclcpp::Time t_start = clock_->now();
        rclcpp::Duration t_init(0, 0), t_opt(0, 0), t_refine(0, 0);

        phase_wall_start = SteadyClock::now();
        /*** STEP 1: INIT
        根据起始点和目标点的距离计算首个时间步长ts,向量的模大于0.1则用1.5倍否则用5倍
        ***/
        double ts = (start_pt - local_target_pt).norm() > 0.1
                        ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.5
                        : pp_.ctrl_pt_dist / pp_.max_vel_ * 5;
        // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
        vector<Eigen::Vector3d> point_set;
        const vector<Eigen::Vector3d> start_end_derivatives{
            start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero()};
        static bool flag_first_call = true, flag_force_polynomial = false;
        bool flag_regenerate = false;
        do
        {
            point_set.clear();
            flag_regenerate = false;

            // 这里如果正常进入if（通常为初次生成），则do部分只进行一次，即只清空一次点集；若进入else则有可能对异常情况重置flag_regenerate并再do一次
            if (flag_first_call || flag_polyInit || flag_force_polynomial
                /*|| ( start_pt - local_target_pt ).norm() < 1.0*/)
            // Initial path generated from a min-snap traj by order.
            {
                flag_first_call = false;
                flag_force_polynomial = false;
                // 用于存储生成的轨迹
                PolynomialTraj gl_traj;

                double dist = (start_pt - local_target_pt).norm();
                // Seed with the rest-to-rest quintic peak bounds. The final
                // derivative check also covers nonzero entry and exit states.
                const double time = std::max({0.6, 1.875 * dist / pp_.max_vel_,
                    std::sqrt(5.774 * dist / pp_.max_acc_),
                    std::cbrt(60.0 * dist / pp_.max_jerk_)});

                if (!flag_randomPolyTraj)
                // false生成一段单一的多项式轨迹，true生成一个包含随机插入点的轨迹
                {
                    gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt,
                                                                   local_target_vel, Eigen::Vector3d::Zero(), time);
                }
                else
                {
                    const Eigen::Vector3d direction = (start_pt - local_target_pt) / dist;
                    Eigen::Vector3d horizen_dir = direction.cross(Eigen::Vector3d::UnitZ());
                    if (horizen_dir.squaredNorm() < 1e-12)
                        horizen_dir = direction.unitOrthogonal();
                    else
                        horizen_dir.normalize();
                    const Eigen::Vector3d vertical_dir = direction.cross(horizen_dir);
                    Eigen::Vector3d random_inserted_pt = (start_pt + local_target_pt) / 2 +
                        (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * horizen_dir * 0.8 *
                        (-0.978 / (continous_failures_count_ + 0.989) + 0.989) +
                        (((double)rand()) / RAND_MAX - 0.5) * (start_pt - local_target_pt).norm() * vertical_dir * 0.4 *
                        (-0.978 / (continous_failures_count_ + 0.989) + 0.989);
                    Eigen::MatrixXd pos(3, 3);
                    pos.col(0) = start_pt;
                    pos.col(1) = random_inserted_pt;
                    pos.col(2) = local_target_pt;
                    Eigen::VectorXd t(2);
                    t(0) = t(1) = time / 2;
                    gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc,
                                                          Eigen::Vector3d::Zero(), t);
                }

                int spans = std::max(6, static_cast<int>(std::ceil(time / ts)));
                for (;;)
                {
                    ts = time / spans;
                    point_set.clear();
                    point_set.push_back(start_pt);
                    for (int i = 1; i < spans; ++i)
                        point_set.push_back(gl_traj.evaluate(i * ts));
                    point_set.push_back(local_target_pt);
                    const auto dense_enough = std::adjacent_find(point_set.begin(), point_set.end(),
                        [&](const auto& first, const auto& second) {
                            return !second.allFinite() ||
                                (second - first).norm() > pp_.ctrl_pt_dist * 1.5;
                        }) == point_set.end();
                    if (dense_enough)
                        break;
                    if (spans >= 256)
                    {
                        rejection_reason = "initial_sampling_density_limit";
                        return false;
                    }
                    spans = std::min(256, 2 * spans);
                }
            }
            else // Initial path generated from previous trajectory.
            {
                double t;
                const double t_cur = std::clamp((clock_->now() - local_data_.start_time_).seconds(),
                                                0.0, local_data_.duration_);

                vector<double> pseudo_arc_length;
                vector<Eigen::Vector3d> segment_point;
                pseudo_arc_length.push_back(0.0);
                for (t = t_cur; t < local_data_.duration_ + 1e-3; t += ts)
                {
                    segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(t));
                    if (t > t_cur)
                    {
                        pseudo_arc_length.push_back(
                            (segment_point.back() - segment_point[segment_point.size() - 2]).norm() + pseudo_arc_length.
                            back());
                    }
                }
                t -= ts;

                double poly_time = (local_data_.position_traj_.evaluateDeBoorT(t) - local_target_pt).norm() / pp_.
                    max_vel_ * 2;
                if (poly_time > ts)
                {
                    PolynomialTraj gl_traj = PolynomialTraj::one_segment_traj_gen(
                        local_data_.position_traj_.evaluateDeBoorT(t),
                        local_data_.velocity_traj_.evaluateDeBoorT(t),
                        local_data_.acceleration_traj_.evaluateDeBoorT(t),
                        local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);

                    for (t = ts; t < poly_time; t += ts)
                    {
                        if (!pseudo_arc_length.empty())
                        {
                            segment_point.push_back(gl_traj.evaluate(t));
                            pseudo_arc_length.push_back(
                                (segment_point.back() - segment_point[segment_point.size() - 2]).norm() +
                                pseudo_arc_length.back());
                        }
                        else
                        {
                            RCLCPP_ERROR(rclcpp::get_logger("ego_planner"), "pseudo_arc_length is empty, return!");
                            continous_failures_count_++;
                            return false;
                        }
                    }
                }

                double sample_length = 0;
                double cps_dist = pp_.ctrl_pt_dist * 1.5; // cps_dist will be divided by 1.5 in the next
                size_t id = 0;
                do
                {
                    cps_dist /= 1.5;
                    point_set.clear();
                    sample_length = 0;
                    id = 0;
                    while ((id <= pseudo_arc_length.size() - 2) && sample_length <= pseudo_arc_length.back())
                    {
                        if (sample_length >= pseudo_arc_length[id] && sample_length < pseudo_arc_length[id + 1])
                        {
                            point_set.push_back(
                                (sample_length - pseudo_arc_length[id]) / (pseudo_arc_length[id + 1] - pseudo_arc_length
                                    [id]) * segment_point[id + 1] +
                                (pseudo_arc_length[id + 1] - sample_length) / (pseudo_arc_length[id + 1] -
                                    pseudo_arc_length[id]) * segment_point[id]);
                            sample_length += cps_dist;
                        }
                        else
                            id++;
                    }
                    point_set.push_back(local_target_pt);
                }
                while (point_set.size() < 7); // If the start point is very close to end point, this will help

                point_set.front() = start_pt;

                if (point_set.size() > pp_.planning_horizen_ / pp_.ctrl_pt_dist * 3)
                // The initial path is unnormally too long!
                {
                    flag_force_polynomial = true;
                    flag_regenerate = true;
                }
            }
        }
        while (flag_regenerate);

        // 将轨迹变为B样条轨迹
        Eigen::MatrixXd ctrl_pts, ctrl_pts_temp;
        if (!UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts))
        {
            rejection_reason = "initial_bspline_parameterization_failed";
            return false;
        }

        vector<std::pair<int, int>> segments;
        segments = bspline_optimizer_->initControlPoints(ctrl_pts, true);
        // 计算时间差并更新时间
        auto now = clock_->now();
        t_init = now - t_start;
        init_wall_ms = std::chrono::duration<double, std::milli>(
            SteadyClock::now() - phase_wall_start).count();
        phase_wall_start = SteadyClock::now();
        t_start = now;

        /*** STEP 2: OPTIMIZE ***/
        bool flag_step_1_success = false;
        vector<vector<Eigen::Vector3d>> vis_trajs;

        if (pp_.use_distinctive_trajs)
        {
            // cout << "enter" << endl;
            std::vector<ControlPoints> trajs = bspline_optimizer_->distinctiveTrajs(segments);
            cout << "\033[1;33m"
                << "multi-trajs=" << trajs.size() << "\033[1;0m" << endl;

            double final_cost, min_cost = 999999.0;
            for (int i = trajs.size() - 1; i >= 0; i--)
            {
                if (bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts_temp, final_cost, trajs[i], ts))
                {
                    cout << "traj " << trajs.size() - i << " success." << endl;

                    flag_step_1_success = true;
                    if (final_cost < min_cost)
                    {
                        min_cost = final_cost;
                        ctrl_pts = ctrl_pts_temp;
                    }

                    // visualization
                    point_set.clear();
                    for (int j = 0; j < ctrl_pts_temp.cols(); j++)
                    {
                        point_set.push_back(ctrl_pts_temp.col(j));
                    }
                    vis_trajs.push_back(point_set);
                }
                else
                {
                    cout << "traj " << trajs.size() - i << " failed." << endl;
                }
            }

            t_opt = clock_->now() - t_start;

            visualization_->displayMultiInitPathList(vis_trajs, 0.2);
        }
        else
        {
            flag_step_1_success = bspline_optimizer_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
            t_opt = clock_->now() - t_start;
            // static int vis_id = 0;
            visualization_->displayInitPathList(point_set, 0.2, 0);
        }

        optimizer_wall_ms = std::chrono::duration<double, std::milli>(
            SteadyClock::now() - phase_wall_start).count();
        if (!flag_step_1_success)
        {
            visualization_->displayOptimalList(ctrl_pts, 0);
            rejection_reason = "rebound_optimizer_failed";
            continous_failures_count_++;
            return false;
        }

        t_start = clock_->now();

        UniformBspline pos(ctrl_pts, 3, ts);
        const auto dynamically_feasible = [&](UniformBspline& candidate, double& ratio) {
            candidate.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.max_jerk_,
                                        pp_.feasibility_tolerance_);
            candidate.setFeasibilityLimits(feasibility_limits_);
            return candidate.checkFeasibility(ratio);
        };
        double scale = 1.0;
        bool feasible = dynamically_feasible(pos, scale);
        if (!feasible && pp_.drone_id <= 0 && std::isfinite(scale))
        {
            const int spans = static_cast<int>(ctrl_pts.cols()) - 3;
            if (spans <= 0)
            {
                rejection_reason = "invalid_spline_span_count";
                return false;
            }
            vector<Eigen::Vector3d> samples;
            samples.reserve(static_cast<size_t>(spans + 1));
            for (int i = 0; i <= spans; ++i)
                samples.push_back(pos.evaluateDeBoorT(i * ts));
            samples.front() = start_pt;
            samples.back() = local_target_pt;
            bspline_optimizer_->ref_pts_ = samples;

            // For the selected convex quadrotor envelope, affine knot dilation
            // keeps the geometric curve exactly fixed and reduces v/a/j by
            // 1/r, 1/r^2 and 1/r^3. Find the minimum pure-dilation bracket first.
            // Refit changes the curve, so every refit is re-optimized and fully
            // revalidated rather than inheriting this monotonicity assumption.
            double minimum_scale = std::max(1.0, scale * 1.001);
            if (feasibility_limits_.mode == FeasibilityMode::quadrotor)
            {
                double low = 1.0;
                double high = std::min(feasibility_limits_.max_time_scale,
                                       std::max(1.02, scale * 1.05));
                bool high_feasible = false;
                for (int grow = 0; grow < 8; ++grow)
                {
                    UniformBspline stretched = pos;
                    double candidate_scale = 1.0;
                    if (!stretched.scaleTimeUniform(high))
                        break;
                    high_feasible = dynamically_feasible(stretched, candidate_scale);
                    if (high_feasible)
                        break;
                    low = high;
                    if (high >= feasibility_limits_.max_time_scale)
                        break;
                    high = std::min(feasibility_limits_.max_time_scale, high * 1.7);
                }
                if (!high_feasible)
                {
                    rejection_reason = "pure_time_dilation_exceeded_max_scale";
                    RCLCPP_WARN(rclcpp::get_logger("EGOPlannerManager"),
                        "Quadrotor retiming could not satisfy the pure-dilation bound before max_time_scale=%.3f",
                        feasibility_limits_.max_time_scale);
                    return false;
                }
                for (int bisect = 0; bisect < 12; ++bisect)
                {
                    const double middle = 0.5 * (low + high);
                    UniformBspline stretched = pos;
                    double candidate_scale = 1.0;
                    if (stretched.scaleTimeUniform(middle) &&
                        dynamically_feasible(stretched, candidate_scale))
                        high = middle;
                    else
                        low = middle;
                }
                minimum_scale = high;
            }

            constexpr int kRetimingAttempts = 8;
            const double initial_scale = minimum_scale;
            double fitted_dt = ts * minimum_scale * 1.01;
            for (int attempt = 0; attempt < kRetimingAttempts && !feasible; ++attempt)
            {
                if (fitted_dt > ts * feasibility_limits_.max_time_scale)
                    break;
                Eigen::MatrixXd controls;
                if (!UniformBspline::parameterizeToBspline(fitted_dt, samples,
                                                            start_end_derivatives, controls))
                {
                    rejection_reason = "retimed_parameterization_failed";
                    break;
                }
                Eigen::MatrixXd optimized_controls;
                const bool refined_ok = bspline_optimizer_->BsplineOptimizeTrajRefine(
                    controls, fitted_dt, optimized_controls);
                if (refined_ok)
                {
                    UniformBspline refined(optimized_controls, 3, fitted_dt);
                    double refined_scale = 1.0;
                    const bool refined_dynamic = dynamically_feasible(refined, refined_scale);
                    Eigen::Vector3d refined_blocked = Eigen::Vector3d::Constant(
                        std::numeric_limits<double>::quiet_NaN());
                    const bool refined_clear = refined_dynamic &&
                        collisionFree(refined, pp_.max_vel_, &refined_blocked);
                    if (refined_dynamic && refined_clear)
                    {
                        pos = std::move(refined);
                        feasible = true;
                    }
                }
                if (!feasible)
                {
                    UniformBspline fitted(controls, 3, fitted_dt);
                    double fitted_scale = 1.0;
                    const bool fitted_dynamic = dynamically_feasible(fitted, fitted_scale);
                    Eigen::Vector3d fitted_blocked = Eigen::Vector3d::Constant(
                        std::numeric_limits<double>::quiet_NaN());
                    const bool fitted_clear = fitted_dynamic &&
                        collisionFree(fitted, pp_.max_vel_, &fitted_blocked);
                    if (fitted_dynamic && fitted_clear)
                    {
                        pos = std::move(fitted);
                        feasible = true;
                    }
                    else
                    {
                        scale = fitted_scale;
                        // A re-fit/refine can change feasibility non-monotonically.
                        // Increase time with a fixed bound and re-run every check.
                        fitted_dt *= std::clamp(std::isfinite(scale) ? scale * 1.04 : 1.5,
                                                1.15, 1.7);
                    }
                }
            }
            if (feasible)
                RCLCPP_INFO(rclcpp::get_logger("EGOPlannerManager"),
                    "Retimed spline feasible: pure_scale_min=%.4f final_duration=%.3f s attempts<=%d",
                    initial_scale, pos.getTimeSum(), kRetimingAttempts);
            else
                rejection_reason = "retimed_candidates_failed_dynamic_or_collision_validation";
        }
        Eigen::Vector3d first_collision_rejection = Eigen::Vector3d::Constant(
            std::numeric_limits<double>::quiet_NaN());
        const bool collision_clear = feasible &&
            collisionFree(pos, pp_.max_vel_, &first_collision_rejection);
        if (!feasible || !collision_clear)
        {
            if (!feasible && feasibility_limits_.mode == FeasibilityMode::quadrotor)
            {
                auto velocity = pos.getDerivative();
                auto acceleration = velocity.getDerivative();
                auto jerk = acceleration.getDerivative();
                const auto report = validateDerivativeControlPoints(velocity.getControlPoint(),
                    acceleration.getControlPoint(), jerk.getControlPoint(), feasibility_limits_);
                RCLCPP_WARN(rclcpp::get_logger("EGOPlannerManager"),
                    "Quadrotor candidate dynamic rejection: valid=%d feasible=%d required_time_scale=%.4f "
                    "max_violation=%.5f worst=%s cp=%ld vmax=%.3f amax=%.3f thrustmax=%.3f "
                    "tiltmax_deg=%.2f fzmin=%.3f jerkmax=%.3f",
                    report.valid, report.feasible, report.required_time_scale,
                    report.max_normalized_violation, report.worst_constraint.c_str(),
                    static_cast<long>(report.offending_control_point), report.max_speed,
                    report.max_acceleration, report.max_thrust_acceleration,
                    report.max_tilt_rad * 180.0 / M_PI, report.min_vertical_force, report.max_jerk);
            }
            if (feasible && first_collision_rejection.allFinite())
            {
                const bool rejection_in_map = grid_map_->isInMap(first_collision_rejection);
                const int rejection_occupancy = rejection_in_map ?
                    grid_map_->getInflateOccupancy(first_collision_rejection) : -1;
                RCLCPP_WARN(rclcpp::get_logger("EGOPlannerManager"),
                    "Rejecting final spline at first blocked sample [%.3f %.3f %.3f], "
                    "in_map=%s inflate_occupancy=%d",
                    first_collision_rejection.x(), first_collision_rejection.y(),
                    first_collision_rejection.z(), rejection_in_map ? "true" : "false",
                    rejection_occupancy);
            }
            rejection_reason = feasible ? "final_collision_check_failed" : "dynamic_retiming_failed";
            RCLCPP_WARN(rclcpp::get_logger("EGOPlannerManager"),
                        "Rejecting final spline: %s",
                        feasible ? "inflated occupancy or map bounds" : "no fit met the dynamic and occupancy limits");
            continous_failures_count_++;
            return false;
        }

        // t_refine = ros::Time::now() - t_start;
        t_refine = clock_->now() - t_start;

        // Save planned results only after the dynamic and collision validator passes.
        updateTrajInfo(pos, clock_->now());
        plan_accepted = true;
        rejection_reason = "none";
        const auto peak_norm = [](const Eigen::MatrixXd& controls) {
            return controls.cols() > 0 ? controls.colwise().norm().maxCoeff() : 0.0;
        };
        auto velocity = pos.getDerivative();
        auto acceleration = velocity.getDerivative();
        auto jerk = acceleration.getDerivative();
        RCLCPP_INFO(rclcpp::get_logger("EGOPlannerManager"),
            "EGO_PLAN_EVENT plan_id=%llu traj_id=%d frame=%s duration_sec=%.3f "
            "control_points=%ld derivative_control_point_peaks=[v=%.3f,a=%.3f,j=%.3f] "
            "ros_phase_sec=[init=%.6f,optimizer=%.6f,postprocess=%.6f]",
            static_cast<unsigned long long>(plan_id), local_data_.traj_id_, grid_map_->frameId().c_str(),
            local_data_.duration_, static_cast<long>(pos.getControlPoint().cols()),
            peak_norm(velocity.getControlPoint()), peak_norm(acceleration.getControlPoint()),
            peak_norm(jerk.getControlPoint()), t_init.seconds(), t_opt.seconds(), t_refine.seconds());

        static double sum_time = 0;
        static int count_success = 0;

        sum_time += (t_init + t_opt + t_refine).seconds();

        count_success++;

        // cout << "total time:\033[42m" << (t_init + t_opt + t_refine).toSec() << "\033[0m,optimize:" << (t_init + t_opt).toSec() << ",refine:" << t_refine.toSec() << ",avg_time=" << sum_time / count_success << endl;
        cout << "total time:\033[42m" << (t_init + t_opt + t_refine).seconds() << "\033[0m,optimize:" << (t_init +
            t_opt).seconds() << ",refine:" << t_refine.seconds() << ",avg_time=" << sum_time / count_success << endl;

        // success. YoY
        continous_failures_count_ = 0;
        return true;
    }

    bool EGOPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
    {
        Eigen::MatrixXd control_points(3, 6);
        for (int i = 0; i < 6; i++)
        {
            control_points.col(i) = stop_pos;
        }

        updateTrajInfo(UniformBspline(control_points, 3, 1.0), clock_->now());

        return true;
    }

    bool EGOPlannerManager::checkCollision(int drone_id)
    {
        // if (local_data_.start_time_.toSec() < 1e9) // It means my first planning has not started
        if (local_data_.traj_id_ == 0)
            return false;

        // double my_traj_start_time = local_data_.start_time_.toSec();
        // double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.toSec();
        double my_traj_start_time = local_data_.start_time_.seconds();
        double other_traj_start_time = swarm_trajs_buf_[drone_id].start_time_.seconds();

        double t_start = max(my_traj_start_time, other_traj_start_time);
        double t_end = min(my_traj_start_time + local_data_.duration_ * 2 / 3,
                           other_traj_start_time + swarm_trajs_buf_[drone_id].duration_);

        for (double t = t_start; t < t_end; t += 0.03)
        {
            if ((local_data_.position_traj_.evaluateDeBoorT(t - my_traj_start_time) - swarm_trajs_buf_[drone_id].
                    position_traj_.evaluateDeBoorT(t - other_traj_start_time)).norm() < bspline_optimizer_->
                getSwarmClearance())
            {
                return true;
            }
        }

        return false;
    }

    bool EGOPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& start_vel,
                                                    const Eigen::Vector3d& start_acc,
                                                    const std::vector<Eigen::Vector3d>& waypoints,
                                                    const Eigen::Vector3d& end_vel, const Eigen::Vector3d& end_acc)
    {
        if (waypoints.empty() || !start_pos.allFinite() || !start_vel.allFinite() || !start_acc.allFinite() ||
            !end_vel.allFinite() || !end_acc.allFinite() ||
            !std::all_of(waypoints.begin(), waypoints.end(),
                         [this](const Eigen::Vector3d& point) {
                             return point.allFinite() && (!grid_map_ || grid_map_->isInMap(point));
                         }) ||
            !std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0)
        {
            RCLCPP_ERROR(rclcpp::get_logger("EGOPlannerManager"),
                         "Rejecting global waypoint trajectory with empty/non-finite input or invalid speed limit");
            return false;
        }
        // generate global reference trajectory

        vector<Eigen::Vector3d> points;
        points.push_back(start_pos);

        for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
        {
            points.push_back(waypoints[wp_i]);
        }

        double total_len = 0;
        total_len += (start_pos - waypoints[0]).norm();
        for (size_t i = 0; i < waypoints.size() - 1; i++)
        {
            total_len += (waypoints[i + 1] - waypoints[i]).norm();
        }

        // insert intermediate points if too far
        vector<Eigen::Vector3d> inter_points;
        double dist_thresh = max(total_len / 8, 4.0);

        for (size_t i = 0; i < points.size() - 1; ++i)
        {
            inter_points.push_back(points.at(i));
            double dist = (points.at(i + 1) - points.at(i)).norm();

            if (dist > dist_thresh)
            {
                int id_num = floor(dist / dist_thresh) + 1;

                for (int j = 1; j < id_num; ++j)
                {
                    Eigen::Vector3d inter_pt =
                        points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
                    inter_points.push_back(inter_pt);
                }
            }
        }

        inter_points.push_back(points.back());

        int pt_num = inter_points.size();
        Eigen::MatrixXd pos(3, pt_num);
        for (int i = 0; i < pt_num; ++i)
            pos.col(i) = inter_points[i];

        Eigen::VectorXd time(pt_num - 1);
        for (int i = 0; i < pt_num - 1; ++i)
        {
            time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
            if (!std::isfinite(time(i)) || time(i) <= 1e-6)
            {
                RCLCPP_ERROR(rclcpp::get_logger("EGOPlannerManager"),
                             "Rejecting global waypoint trajectory with coincident consecutive points");
                return false;
            }
        }

        time(0) *= 2.0;
        time(time.rows() - 1) *= 2.0;

        PolynomialTraj gl_traj;
        if (pos.cols() >= 3)
            gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
        else if (pos.cols() == 2)
            gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel,
                                                           end_acc, time(0));
        else
            return false;

        auto time_now = clock_->now();

        global_data_.setGlobalTraj(gl_traj, time_now);

        return true;
    }

    bool EGOPlannerManager::planGlobalTraj(const Eigen::Vector3d& start_pos, const Eigen::Vector3d& start_vel,
                                           const Eigen::Vector3d& start_acc,
                                           const Eigen::Vector3d& end_pos, const Eigen::Vector3d& end_vel,
                                           const Eigen::Vector3d& end_acc)
    {
        if (!start_pos.allFinite() || !start_vel.allFinite() || !start_acc.allFinite() ||
            !end_pos.allFinite() || !end_vel.allFinite() || !end_acc.allFinite() ||
            !std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0 ||
            (end_pos - start_pos).norm() <= 1e-6 ||
            (grid_map_ && (!grid_map_->isInMap(start_pos) || !grid_map_->isInMap(end_pos))))
        {
            RCLCPP_ERROR(rclcpp::get_logger("EGOPlannerManager"),
                         "Rejecting global trajectory with non-finite state, invalid speed, or map-outside endpoint");
            return false;
        }
        // generate global reference trajectory

        vector<Eigen::Vector3d> points;
        points.push_back(start_pos);
        points.push_back(end_pos);

        // insert intermediate points if too far
        vector<Eigen::Vector3d> inter_points;
        const double dist_thresh = 4.0;

        for (size_t i = 0; i < points.size() - 1; ++i)
        /*挨个读取点并计算点距判断是否需要插点，随后计算插点并写入矩阵，最后根据插点数量生成全局轨迹
          最终返回值为是否规划成功的布尔值 */
        {
            inter_points.push_back(points.at(i));
            double dist = (points.at(i + 1) - points.at(i)).norm();

            if (dist > dist_thresh)
            {
                int id_num = floor(dist / dist_thresh) + 1;

                for (int j = 1; j < id_num; ++j)
                {
                    Eigen::Vector3d inter_pt =
                        points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
                    inter_points.push_back(inter_pt);
                }
            }
        }

        inter_points.push_back(points.back());

        // write position matrix
        int pt_num = inter_points.size();
        Eigen::MatrixXd pos(3, pt_num);
        for (int i = 0; i < pt_num; ++i)
            pos.col(i) = inter_points[i];

        Eigen::Vector3d zero(0, 0, 0);
        Eigen::VectorXd time(pt_num - 1);
        for (int i = 0; i < pt_num - 1; ++i)
        {
            time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
        }

        time(0) *= 2.0;
        time(time.rows() - 1) *= 2.0;

        PolynomialTraj gl_traj;
        if (pos.cols() >= 3)
            gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
        else if (pos.cols() == 2)
            gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc,
                                                           time(0));
        else
            return false;

        auto time_now = clock_->now();

        global_data_.setGlobalTraj(gl_traj, time_now);

        return true;
    }

    bool EGOPlannerManager::collisionFree(UniformBspline& spline, double speed_bound,
                                               Eigen::Vector3d* first_rejection)
    {
        const double duration = spline.getTimeSum();
        const double resolution = grid_map_->getResolution();
        if (!(std::isfinite(duration) && duration > 0.0 && resolution > 0.0))
            return false;
        // Sample no farther apart than a quarter of a voxel using the checked
        // speed bound, and explicitly include both endpoints.
        const double step = std::min(0.05, 0.25 * resolution /
            (speed_bound * (1.0 + pp_.feasibility_tolerance_) + 1e-4));
        const int intervals = std::max(1, static_cast<int>(std::ceil(duration / step)));
        for (int i = 0; i <= intervals; ++i)
        {
            const Eigen::Vector3d point = spline.evaluateDeBoorT(duration * i / intervals);
            if (!point.allFinite() || grid_map_->getInflateOccupancy(point) != 0)
            {
                if (first_rejection) *first_rejection = point;
                return false;
            }
        }
        return true;
    }

    bool EGOPlannerManager::collisionFreeWindow(UniformBspline& spline, double speed_bound,
                                                 double begin, double end)
    {
        const double duration = spline.getTimeSum();
        if (!std::isfinite(begin) || !std::isfinite(end) || begin < 0.0 || end < begin ||
            end > duration || !std::isfinite(speed_bound) || speed_bound <= 0.0)
            return false;
        const double step = std::min(0.05, 0.25 * grid_map_->getResolution() / speed_bound);
        const int count = std::max(1, static_cast<int>(std::ceil((end - begin) / step)));
        for (int i = 0; i <= count; ++i)
        {
            const Eigen::Vector3d point = spline.evaluateDeBoorT(begin + (end - begin) * i / count);
            if (!point.allFinite() || !grid_map_->isInMap(point) || grid_map_->getInflateOccupancy(point) != 0)
                return false;
        }
        return true;
    }

    bool EGOPlannerManager::planTerminalCorrection(const Eigen::Vector3d& start_pos,
                                                       const Eigen::Vector3d& start_vel,
                                                       const Eigen::Vector3d& start_acc,
                                                       const Eigen::Vector3d& end_pos)
    {
        if (!grid_map_ || !clock_ || !start_pos.allFinite() || !start_vel.allFinite() ||
            !start_acc.allFinite() || !end_pos.allFinite() ||
            !grid_map_->isInMap(start_pos) || !grid_map_->isInMap(end_pos) ||
            grid_map_->getInflateOccupancy(end_pos) != 0)
            return false;

        const double distance = (end_pos - start_pos).norm();
        if (!std::isfinite(distance) || distance < 1e-3 || distance > 0.60 || start_vel.norm() > 0.25)
            return false;

        // Rest-to-rest quintic bounds provide a conservative starting duration;
        // nonzero measured entry velocity is retained as a boundary condition.
        const double correction_speed = std::min(0.40, pp_.max_vel_);
        const double duration_min = std::max({
            0.7,
            1.875 * distance / correction_speed,
            std::sqrt(5.8 * distance / pp_.max_acc_),
            std::cbrt(60.0 * distance / pp_.max_jerk_),
        });
        if (!std::isfinite(duration_min) || duration_min <= 0.0)
            return false;

        constexpr int kMaximumAttempts = 8;
        constexpr double kDurationGrowth = 1.35;
        const double spatial_step = grid_map_->getResolution() * 0.25;
        if (!std::isfinite(spatial_step) || spatial_step <= 0.0)
            return false;
        for (int attempt = 0; attempt < kMaximumAttempts; ++attempt)
        {
            const double duration = duration_min * std::pow(kDurationGrowth, attempt);
            const int segments = std::clamp(static_cast<int>(std::ceil(duration / 0.05)), 12, 200);
            const double sample_dt = duration / static_cast<double>(segments);
            const Eigen::Vector3d zero = Eigen::Vector3d::Zero();
            PolynomialTraj polynomial = PolynomialTraj::one_segment_traj_gen(
                start_pos, start_vel, start_acc, end_pos, zero, zero, duration);

            std::vector<Eigen::Vector3d> samples;
            samples.reserve(static_cast<size_t>(segments + 1));
            bool polynomial_clear = true;
            for (int i = 0; i <= segments; ++i)
            {
                const double t = sample_dt * static_cast<double>(i);
                const Eigen::Vector3d point = polynomial.evaluate(t);
                if (!point.allFinite() || !grid_map_->isInMap(point) ||
                    grid_map_->getInflateOccupancy(point) != 0)
                {
                    polynomial_clear = false;
                    break;
                }
                samples.push_back(point);
            }
            if (!polynomial_clear || samples.size() != static_cast<size_t>(segments + 1))
            {
                RCLCPP_WARN(rclcpp::get_logger("EGOPlannerManager"),
                            "Terminal correction candidate %d/%d intersects inflated occupancy or leaves map",
                            attempt + 1, kMaximumAttempts);
                continue;
            }

            std::vector<Eigen::Vector3d> boundary_derivatives{
                start_vel, zero, start_acc, zero};
            Eigen::MatrixXd control_points;
            if (!UniformBspline::parameterizeToBspline(sample_dt, samples,
                                                       boundary_derivatives, control_points))
                continue;
            UniformBspline candidate(control_points, 3, sample_dt);
            candidate.setPhysicalLimits(correction_speed, pp_.max_acc_, pp_.max_jerk_, 0.0);
            auto correction_limits=feasibility_limits_;
            correction_limits.legacy_velocity_max=correction_speed;
            correction_limits.v_xy_max=std::min(correction_limits.v_xy_max,correction_speed);
            correction_limits.v_total_max=std::min(correction_limits.v_total_max,correction_speed);
            correction_limits.legacy_acceleration_max=pp_.max_acc_;
            correction_limits.legacy_jerk_max=pp_.max_jerk_;
            correction_limits.software_acceleration_max=pp_.max_acc_;
            correction_limits.jerk_max=pp_.max_jerk_;
            correction_limits.velocity_scale=correction_speed;
            candidate.setFeasibilityLimits(correction_limits);
            double required_scale = 1.0;
            if (!candidate.checkFeasibility(required_scale, false))
            {
                RCLCPP_INFO(rclcpp::get_logger("EGOPlannerManager"),
                            "Terminal correction candidate %d/%d exceeds dynamic limits (time scale %.3f); retrying slower",
                            attempt + 1, kMaximumAttempts, required_scale);
                continue;
            }

            const double candidate_duration = candidate.getTimeSum();
            if (!std::isfinite(candidate_duration) || candidate_duration <= 0.0)
                continue;
            UniformBspline velocity = candidate.getDerivative();
            UniformBspline acceleration = velocity.getDerivative();
            const Eigen::Vector3d terminal_position = candidate.evaluateDeBoorT(candidate_duration);
            const Eigen::Vector3d terminal_velocity = velocity.evaluateDeBoorT(candidate_duration);
            const Eigen::Vector3d terminal_acceleration = acceleration.evaluateDeBoorT(candidate_duration);
            if (!terminal_position.allFinite() || !terminal_velocity.allFinite() ||
                !terminal_acceleration.allFinite() ||
                (terminal_position - end_pos).norm() > 0.02 ||
                terminal_velocity.norm() > 0.05 || terminal_acceleration.norm() > 0.10)
                continue;

            const double sample_time_step = std::min(
                0.05, spatial_step / (correction_speed + 1e-4));
            const int collision_samples = std::max(
                1, static_cast<int>(std::ceil(candidate_duration / sample_time_step)));
            bool spline_clear = true;
            for (int i = 0; i <= collision_samples; ++i)
            {
                const double t = candidate_duration * static_cast<double>(i) /
                                 static_cast<double>(collision_samples);
                const Eigen::Vector3d point = candidate.evaluateDeBoorT(t);
                if (!point.allFinite() || !grid_map_->isInMap(point) ||
                    grid_map_->getInflateOccupancy(point) != 0)
                {
                    spline_clear = false;
                    break;
                }
            }
            if (!spline_clear)
            {
                RCLCPP_WARN(rclcpp::get_logger("EGOPlannerManager"),
                            "Terminal correction B-spline failed the final inflated-map check");
                continue;
            }

            updateTrajInfo(candidate, clock_->now());
            RCLCPP_INFO(rclcpp::get_logger("EGOPlannerManager"),
                        "Accepted checked minimum-jerk terminal correction: %.3f m, %.3f s, attempt %d/%d",
                        distance, candidate_duration, attempt + 1, kMaximumAttempts);
            return true;
        }

        RCLCPP_ERROR(rclcpp::get_logger("EGOPlannerManager"),
                     "No collision-free terminal correction met EGO velocity/acceleration/jerk limits");
        return false;
    }

    void EGOPlannerManager::updateTrajInfo(const UniformBspline& position_traj, const rclcpp::Time time_now)
    {
        local_data_.start_time_ = time_now;
        local_data_.position_traj_ = position_traj;
        local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
        local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
        local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
        local_data_.duration_ = local_data_.position_traj_.getTimeSum();
        local_data_.traj_id_ = ++last_trajectory_id_;
    }

} // namespace ego_planner
