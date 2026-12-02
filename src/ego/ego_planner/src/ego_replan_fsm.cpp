#include <ego_planner/ego_replan_fsm.h>
#include <ego_planner/trajectory_boundary.h>
#include <ego_planner/local_target_selection.h>

#include <memory>
#include <chrono>
#include <algorithm>
#include <stdexcept>
namespace ego_planner
{
    namespace
    {
        constexpr double kTerminalBudgetSec = 12.0;
        constexpr int kTerminalAttempts = 3;
    }
    void EGOReplanFSM::init(rclcpp::Node::SharedPtr& node)
    {
        node_ = node;

        current_wp_ = 0;
        exec_state_ = INIT;
        have_target_ = false;
        have_odom_ = false;
        odom_acc_.setZero();
        have_recv_pre_agent_ = false;
        flag_escape_emergency_ = true;

        node_->declare_parameter("fsm/flight_type", -1);
        node_->declare_parameter("fsm/thresh_replan_time", -1.0);
        node_->declare_parameter("fsm/thresh_no_replan_meter", -1.0);
        node_->declare_parameter("fsm/goal_tolerance_m", 0.20);
        node_->declare_parameter("fsm/goal_speed_tolerance_mps", 0.20);
        node_->declare_parameter("fsm/goal_stable_duration_sec", 0.40);
        node_->declare_parameter("fsm/replan_retry_interval", 0.25);
        node_->declare_parameter("fsm/odom_timeout_sec", 0.5);
        node_->declare_parameter("fsm/odom_max_speed_mps", 5.0);
        node_->declare_parameter("fsm/odom_position_jump_slack_m", 0.35);
        node_->declare_parameter("fsm/planning_horizon", -1.0);
        node_->declare_parameter("fsm/emergency_time", 1.0);
        node_->declare_parameter("fsm/realworld_experiment", false);
        node_->declare_parameter("fsm/fail_safe", true);
        node_->declare_parameter("fsm/wait_for_stable_px4", false);

        node_->get_parameter("fsm/flight_type", target_type_);
        node_->get_parameter("fsm/thresh_replan_time", replan_thresh_);
        node_->get_parameter("fsm/thresh_no_replan_meter", no_replan_thresh_);
        node_->get_parameter("fsm/goal_tolerance_m", goal_tolerance_);
        node_->get_parameter("fsm/goal_speed_tolerance_mps", goal_speed_tolerance_);
        node_->get_parameter("fsm/goal_stable_duration_sec", goal_stable_duration_);
        node_->get_parameter("fsm/replan_retry_interval", replan_retry_interval_);
        if (!std::isfinite(goal_speed_tolerance_) || goal_speed_tolerance_ <= 0.0)
            goal_speed_tolerance_ = 0.20;
        if (!std::isfinite(goal_stable_duration_) || goal_stable_duration_ < 0.0 || goal_stable_duration_ > 5.0)
            throw std::invalid_argument("fsm/goal_stable_duration_sec must be in [0, 5]");
        if (!std::isfinite(replan_retry_interval_) || replan_retry_interval_ < 0.05)
        {
            RCLCPP_WARN(node_->get_logger(), "fsm/replan_retry_interval must be >= 0.05; using 0.25 s");
            replan_retry_interval_ = 0.25;
        }
        node_->get_parameter("fsm/odom_timeout_sec", odom_timeout_sec_);
        node_->get_parameter("fsm/odom_max_speed_mps", odom_max_speed_mps_);
        node_->get_parameter("fsm/odom_position_jump_slack_m", odom_position_jump_slack_m_);
        if (!std::isfinite(odom_timeout_sec_) || odom_timeout_sec_ <= 0.0) odom_timeout_sec_ = 0.5;
        if (!std::isfinite(odom_max_speed_mps_) || odom_max_speed_mps_ <= 0.0) odom_max_speed_mps_ = 5.0;
        if (!std::isfinite(odom_position_jump_slack_m_) || odom_position_jump_slack_m_ < 0.0)
            odom_position_jump_slack_m_ = 0.35;
        next_plan_attempt_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
        node_->get_parameter("fsm/planning_horizon", planning_horizen_);
        node_->get_parameter("fsm/emergency_time", emergency_time_);
        node_->get_parameter("fsm/realworld_experiment", flag_realworld_experiment_);
        node_->get_parameter("fsm/fail_safe", enable_fail_safe_);
        node_->get_parameter("fsm/wait_for_stable_px4", wait_for_stable_px4_);

        brake_failure_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/planning/brake_failure", 10);
        switch_lead_ = node_->declare_parameter("replan/switch_lead_sec", 0.20);
        switch_lateness_ = node_->declare_parameter("replan/max_switch_lateness_sec", 0.04);
        prediction_age_ = node_->declare_parameter("replan/max_state_age_sec", 0.30);
        prediction_horizon_ = node_->declare_parameter("replan/max_prediction_sec", 0.45);
        prediction_map_age_ = node_->declare_parameter("replan/max_map_age_sec", 0.50);
        switch_position_error_ = node_->declare_parameter("replan/max_switch_position_error", 0.20);
        switch_velocity_error_ = node_->declare_parameter("replan/max_switch_velocity_error", 0.40);
        for (double value : {switch_lead_, switch_lateness_, prediction_age_, prediction_horizon_,
                             prediction_map_age_, switch_position_error_, switch_velocity_error_})
            if (!std::isfinite(value) || value <= 0.0)
                throw std::invalid_argument("replan limits must be finite and positive");
        if (switch_lead_ < 0.06 || switch_lead_ > prediction_horizon_ || switch_lateness_ > 0.15)
            throw std::invalid_argument("invalid replan switch timing limits");
        switch_pub_ = node_->create_publisher<traj_utils::msg::TrajectorySwitch>("planning/switch", 10);
        switch_status_sub_ = node_->create_subscription<traj_utils::msg::TrajectorySwitchStatus>(
            "planning/switch_status", 10,
            [this](const traj_utils::msg::TrajectorySwitchStatus& msg) { switchStatus(msg); });

        have_trigger_ = !flag_realworld_experiment_;

        node_->declare_parameter("fsm/waypoint_num", -1);
        node_->get_parameter("fsm/waypoint_num", waypoint_num_);

        if (target_type_ < MANUAL_TARGET || target_type_ > REFENCE_PATH)
        {
            RCLCPP_FATAL(node_->get_logger(), "fsm/flight_type must be 1, 2, or 3 (got %d)", target_type_);
            throw std::invalid_argument("invalid EGO flight_type");
        }
        if (waypoint_num_ < 0 || waypoint_num_ > 50 ||
            (target_type_ == PRESET_TARGET && waypoint_num_ == 0))
        {
            RCLCPP_FATAL(node_->get_logger(),
                         "fsm/waypoint_num must be in [1, 50] for preset targets and [0, 50] otherwise (got %d)",
                         waypoint_num_);
            throw std::invalid_argument("invalid EGO waypoint_num");
        }

        for (int i = 0; i < waypoint_num_; i++)
        {
            node_->declare_parameter("fsm/waypoint" + to_string(i) + "_x", -1.0);
            node_->declare_parameter("fsm/waypoint" + to_string(i) + "_y", -1.0);
            node_->declare_parameter("fsm/waypoint" + to_string(i) + "_z", -1.0);

            node_->get_parameter("fsm/waypoint" + to_string(i) + "_x", waypoints_[i][0]);
            node_->get_parameter("fsm/waypoint" + to_string(i) + "_y", waypoints_[i][1]);
            node_->get_parameter("fsm/waypoint" + to_string(i) + "_z", waypoints_[i][2]);
            if (!std::isfinite(waypoints_[i][0]) || !std::isfinite(waypoints_[i][1]) ||
                !std::isfinite(waypoints_[i][2]))
            {
                RCLCPP_FATAL(node_->get_logger(), "Waypoint %d contains a non-finite coordinate", i);
                throw std::invalid_argument("non-finite EGO waypoint");
            }
        }

        /* initialize main modules */
        visualization_ = std::make_shared<PlanningVisualization>(node_);

        planner_manager_ = std::make_unique<EGOPlannerManager>();

        planner_manager_->initPlanModules(node_, visualization_);

        planner_manager_->deliverTrajToOptimizer(); // store trajectories
        planner_manager_->setDroneIdtoOpt();

        /* callback*/
        // This planner runs with use_sim_time=true.  A wall timer keeps firing
        // when Gazebo is rendering slowly or paused, while node_->now() (and
        // trajectory timestamps) advances with /clock.  That produces several
        // FSM decisions for the same simulation instant and can cause repeated
        // replans/oscillation near the goal.  Drive planning from ROS time.
        exec_timer_ = node_->create_timer(std::chrono::milliseconds(10),
                                          std::bind(&EGOReplanFSM::execFSMCallback, this));

        safety_timer_ = node_->create_timer(std::chrono::milliseconds(50),
                                            std::bind(&EGOReplanFSM::checkCollisionCallback, this));

        // odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        //     "odom_world",
        //     1,
        //     [this](const std::shared_ptr<const nav_msgs::msg::Odometry>& msg)
        //     {
        //         this->odometryCallback(msg);
        //     });
        odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
            "odom_world",
            rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
            [this](const std::shared_ptr<const nav_msgs::msg::Odometry>& msg)
            {
                this->odometryCallback(msg);
            });
        // std::bind(&EGOReplanFSM::odometryCallback, this, std::placeholders::_1));

        if (planner_manager_->pp_.drone_id >= 1)
        {
            const string sub_topic_name = "/drone_" + std::to_string(planner_manager_->pp_.drone_id - 1) +
                "_planning/swarm_trajs";
            swarm_trajs_sub_ = node_->create_subscription<traj_utils::msg::MultiBsplines>(
                sub_topic_name,
                10,
                [this](const std::shared_ptr<const traj_utils::msg::MultiBsplines>& msg)
                {
                    this->swarmTrajsCallback(msg);
                });
        }

        // ros2 中topic名字中不能出现负号，单机id是-1需要处理
        // string pub_topic_name = string("/drone_") + std::to_string(planner_manager_->pp_.drone_id) + string("_planning/swarm_trajs");
        string pub_topic_name;
        if (planner_manager_->pp_.drone_id <= -1)
        {
            RCLCPP_INFO(node_->get_logger(), "single drone:%d", planner_manager_->pp_.drone_id);
            pub_topic_name = "/drone_single_planning/swarm_trajs";
        }
        else
        {
            pub_topic_name = "/drone_" + std::to_string(planner_manager_->pp_.drone_id) + "_planning/swarm_trajs";
        }

        swarm_trajs_pub_ = node_->create_publisher<traj_utils::msg::MultiBsplines>(pub_topic_name, 10);

        broadcast_bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>(
            "planning/broadcast_bspline_from_planner", 10);
        broadcast_bspline_sub_ = node_->create_subscription<traj_utils::msg::Bspline>(
            "planning/broadcast_bspline_to_planner",
            100,
            [this](const std::shared_ptr<const traj_utils::msg::Bspline>& msg)
            {
                this->BroadcastBsplineCallback(msg);
            });

        bspline_pub_ = node_->create_publisher<traj_utils::msg::Bspline>("planning/bspline", 10);
        emergency_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/planning/emergency_stop", 10);
        emergency_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
            "/planning/emergency_stop", 10,
            std::bind(&EGOReplanFSM::externalEmergencyCallback, this, std::placeholders::_1));
        px4_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
            "/px4ctrl/status", rclcpp::QoS(10),
            std::bind(&EGOReplanFSM::px4StatusCallback, this, std::placeholders::_1));
        if (wait_for_stable_px4_)
        {
            takeoff_ready_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
                "/px4ctrl/takeoff_ready", rclcpp::QoS(1).transient_local(),
                [this](const std_msgs::msg::Bool& msg) {
                    if (!msg.data || planner_fault_ || px4_stable_seen_) return;
                    px4_stable_seen_ = true;
                    RCLCPP_INFO(node_->get_logger(), "PX4Ctrl is stable; EGO may now plan and execute the pending goal");
                });
            RCLCPP_INFO(node_->get_logger(), "EGO waits for the takeoff publisher to release control");
        }

        if (target_type_ == MANUAL_TARGET)
        {
            waypoint_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                "/goal_pose",
                1,
                [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg)
                {
                    this->waypointCallback(msg);
                });
        }
        else if (target_type_ == PRESET_TARGET)
        {
            trigger_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
                "/traj_start_trigger",
                1,
                [this](const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg)
                {
                    this->triggerCallback(msg);
                });

            RCLCPP_INFO(node_->get_logger(), "Wait for 1 second.");
            int count = 0;
            while (rclcpp::ok() && count++ < 1000)
            {
                spin_some(node_);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }

            RCLCPP_WARN(node_->get_logger(), "Waiting for trigger from [n3ctrl] from RC");

            while (rclcpp::ok() && (!have_odom_ || !have_trigger_))
            {
                spin_some(node_);
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }

            readGivenWps();
        }
        else
            cout << "Wrong target_type_ value! target_type_=" << target_type_ << endl;
        capability_lock_ = node_->add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter>& changes) {
            rcl_interfaces::msg::SetParametersResult result;
            result.successful = changes.empty();
            if (!result.successful) result.reason = "Restart bringup to change EGO parameters";
            return result;
        });
    }

    void EGOReplanFSM::readGivenWps()

    {
        if (waypoint_num_ <= 0)
        {
            RCLCPP_ERROR(node_->get_logger(), "Wrong waypoint_num_ = %d", waypoint_num_);
            return;
        }

        wps_.resize(waypoint_num_);
        for (int i = 0; i < waypoint_num_; i++)
        {
            wps_[i](0) = waypoints_[i][0];
            wps_[i](1) = waypoints_[i][1];
            wps_[i](2) = waypoints_[i][2];
        }

        // 用 visualization_->displayGoalPoint() 方法对waypoint进行可视化
        for (size_t i = 0; i < (size_t)waypoint_num_; i++)
        {
            visualization_->displayGoalPoint(wps_[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        // plan first global waypoint
        wp_id_ = 0;
        planNextWaypoint(wps_[wp_id_]);
    }

    void EGOReplanFSM::planNextWaypoint(const Eigen::Vector3d next_wp)
    {
        if (!next_wp.allFinite() || !planner_manager_->grid_map_->isInMap(next_wp) ||
            planner_manager_->grid_map_->getInflateOccupancy(next_wp) != 0)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "Rejecting unreachable waypoint inside/outside the inflated planning map: %.2f %.2f %.2f",
                         next_wp.x(), next_wp.y(), next_wp.z());
            have_target_ = false;
            return;
        }
        cancelSwitch();
        finish_active_.reset();
        ++goal_generation_;
        new_plan_failures_ = 0;
        terminal_recovery_attempts_ = 0;
        goal_stability_started_ = false;
        terminal_started_.reset();
        terminal_quiet_since_.reset();
        next_normal_plan_.reset();
        bool success = false;
        success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), next_wp,
                                                   Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

        if (success)
        {
            end_pt_ = next_wp;

            constexpr double step_size_t = 0.1;
            int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
            vector<Eigen::Vector3d> gloabl_traj(i_end);
            for (int i = 0; i < i_end; i++)
            {
                gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
            }

            end_vel_.setZero();
            have_target_ = true;
            have_new_target_ = true;
            enable_fail_safe_ = true;

            /*** FSM状态转换 ***/
            // This function can be called from a subscription/timer callback.
            // Spinning this node here would try to add it to a second executor
            // and abort with "Node ... has already been added to an executor".
            // Let the existing FSM timer perform the requested transition.
            if (exec_state_ == EXEC_TRAJ)
                changeFSMExecState(REPLAN_TRAJ, "TRIG");
            else if (exec_state_ == INIT || exec_state_ == WAIT_TARGET ||
                     exec_state_ == SEQUENTIAL_START)
                changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
            else if (exec_state_ == EMERGENCY_STOP)
                changeFSMExecState(GEN_NEW_TRAJ, "NEW_GOAL");

            visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0.78, 0.42, 1.0, 1.0), 0.18, 0);
            visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
        }
        else
        {
            RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory!");
        }
    }

    void EGOReplanFSM::triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped>&)
    {
        have_trigger_ = true;
        cout << "Triggered!" << endl;
        init_pt_ = odom_pos_;
    }

    void EGOReplanFSM::waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg)
    {
        if (!msg || planner_fault_ || braking_) return;
        if (msg->header.frame_id != node_->get_parameter("planning_frame").as_string())
        {
            RCLCPP_ERROR(node_->get_logger(), "Goal frame %s differs from planning frame; transform the goal first", msg->header.frame_id.c_str());
            return;
        }
        if (msg->pose.position.z < -0.1)
            return;

        cout << "Triggered!" << endl;

        init_pt_ = odom_pos_;

        Eigen::Vector3d end_wp(
            msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
        if (have_target_ && (end_pt_ - end_wp).norm() <= 1e-3)
        {
            RCLCPP_DEBUG(node_->get_logger(), "Ignoring duplicate active goal");
            return;
        }
        if (!end_wp.allFinite() || !planner_manager_->grid_map_->isInMap(end_wp))
        {
            RCLCPP_ERROR(node_->get_logger(), "Rejecting goal outside the configured occupancy-map bounds: %.2f %.2f %.2f",
                         end_wp.x(), end_wp.y(), end_wp.z());
            return;
        }
        if (!odometryFresh() || planner_manager_->grid_map_->cloudAgeSeconds() > prediction_map_age_ ||
            (wait_for_stable_px4_ && !px4_stable_seen_))
        {
            pending_waypoint_ = msg;
            RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "Holding goal until odometry, LiDAR map and PX4 are ready");
            return;
        }
        pending_waypoint_.reset();
        if (planner_manager_->grid_map_->getInflateOccupancy(end_wp) != 0)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "Rejecting goal inside an occupied or out-of-map inflated voxel: %.2f %.2f %.2f",
                         end_wp.x(), end_wp.y(), end_wp.z());
            return;
        }

        have_trigger_ = true;
        planNextWaypoint(end_wp);
    }

    void EGOReplanFSM::px4StatusCallback(const std::shared_ptr<const std_msgs::msg::String>& msg)
    {
        if (!msg || planner_fault_) return;
        if (msg->data.rfind("safety_", 0) == 0 || msg->data.rfind("control_suspended_", 0) == 0)
        {
            planner_fault_ = true;
            braking_ = have_target_ = have_trigger_ = false;
            cancelSwitch();
            pending_waypoint_.reset();
            return;
        }

    }

    void EGOReplanFSM::odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry>& msg)
    {
        if (msg->header.frame_id != node_->get_parameter("planning_frame").as_string())
        {
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "Odometry frame %s differs from planning frame",
                                 msg->header.frame_id.c_str());
            return;
        }
        const Eigen::Vector3d position(
            msg->pose.pose.position.x,
            msg->pose.pose.position.y,
            msg->pose.pose.position.z);
        if (!position.allFinite() || !planner_manager_->grid_map_->isInMap(position))
        {
            Eigen::Vector3d map_origin, map_size;
            planner_manager_->grid_map_->getRegion(map_origin, map_size);
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                  "Rejecting odometry [%.3f %.3f %.3f] outside map [%.3f %.3f %.3f]..[%.3f %.3f %.3f]",
                                  position.x(), position.y(), position.z(),
                                  map_origin.x(), map_origin.y(), map_origin.z(),
                                  (map_origin + map_size).x(), (map_origin + map_size).y(),
                                  (map_origin + map_size).z());
            return;
        }
        Eigen::Quaterniond orientation(
            msg->pose.pose.orientation.w,
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z);
        if (!position.allFinite() || !std::isfinite(orientation.norm()) ||
            orientation.norm() < 1e-6) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "Ignoring odometry with invalid pose or orientation");
            return;
        }
        orientation.normalize();

        // FAST-LIO publishes twist in child_frame_id (the body frame), while
        // EGO's state and trajectory are expressed in header.frame_id (lidar).
        // Rotate the measured velocity into the planning/world frame before
        // using it as the initial condition for a trajectory.
        const Eigen::Vector3d child_velocity(
            msg->twist.twist.linear.x,
            msg->twist.twist.linear.y,
            msg->twist.twist.linear.z);
        if (!child_velocity.allFinite()) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "Ignoring odometry with invalid velocity");
            return;
        }
        const rclcpp::Time stamp(msg->header.stamp, node_->get_clock()->get_clock_type());
        const double age = (node_->now() - stamp).seconds();
        const double speed = child_velocity.norm();
        // FAST-LIO stamps the scan at its simulated sensor end time.  During
        // startup that time can lead the ROS executor clock by one or two
        // sensor periods; rejecting it at 50 ms drops the first valid state
        // and can leave the planner in WAIT_TARGET with no usable odometry.
        // Sensor timestamps can lead /clock while Gazebo publishes a burst
        // after startup. Freshness is checked from callback receipt time
        // below; retain only a broad sanity bound for malformed clocks.
        const double odom_future_tolerance = 1.0;
        if (stamp.nanoseconds() <= 0 || !std::isfinite(age) || age < -odom_future_tolerance ||
            age > odom_timeout_sec_ || !std::isfinite(speed) || speed > odom_max_speed_mps_)
        {
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                  "Rejecting stale/invalid odometry: age %.3f s, speed %.2f m/s", age, speed);
            return;
        }
        if (have_odom_)
        {
            const double dt = (stamp - last_odom_stamp_).seconds();
            if (!std::isfinite(dt) || dt <= 0.0)
            {
                RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                     "Rejecting odometry with repeated or out-of-order timestamp");
                return;
            }
            const double step = (position - last_odom_pos_).norm();
            const double limit = odom_position_jump_slack_m_ + odom_max_speed_mps_ * dt;
            if (!std::isfinite(step) || step > limit)
            {
                RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                      "Rejecting odometry jump %.2f m over %.3f s (limit %.2f m)", step, dt, limit);
                return;
            }
        }
        const Eigen::Vector3d world_velocity = orientation * child_velocity;
        if (!world_velocity.allFinite()) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                 "Ignoring odometry with invalid world velocity");
            return;
        }
        if (have_odom_)
        {
            const auto estimate = estimateAcceleration(world_velocity, odom_vel_, odom_acc_,
                (stamp - last_odom_stamp_).seconds(), planner_manager_->pp_.max_acc_);
            acceleration_valid_ = estimate.has_value();
            odom_acc_ = estimate.value_or(Eigen::Vector3d::Zero());
        }
        odom_pos_ = position;
        odom_orient_ = orientation;
        odom_vel_ = world_velocity;
        last_odom_pos_ = position;
        last_odom_stamp_ = stamp;
        last_odom_time_ = node_->now();

        // odom_acc_ = estimateAcc( msg );

        have_odom_ = true;
    }

    void EGOReplanFSM::externalEmergencyCallback(
        const std::shared_ptr<const std_msgs::msg::Empty>&)
    {
        if (exec_state_ == EMERGENCY_STOP)
            return;

        RCLCPP_ERROR(node_->get_logger(), "External safety event received; latching EGO emergency stop");
        have_target_ = false;
        have_trigger_ = false;
        enable_fail_safe_ = false;
        flag_escape_emergency_ = true;
        changeFSMExecState(EMERGENCY_STOP, "EXTERNAL_SAFETY_EVENT");
    }

    bool EGOReplanFSM::odometryFresh() const
    {
        if (!have_odom_) return false;
        const double age = (node_->now() - last_odom_time_).seconds();
        // last_odom_time_ is recorded at callback receipt, so a sensor clock
        // lead cannot make a valid stream look stale or trigger a false stop.
        return std::isfinite(age) && age >= 0.0 && age <= odom_timeout_sec_;
    }

    void EGOReplanFSM::BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline>& msg)
    {
        const size_t id = msg->drone_id;
        if (static_cast<int>(id) == planner_manager_->pp_.drone_id)
            return;

        // if (abs((ros::Time::now() - msg->start_time).toSec()) > 0.25)
        auto &clock = *node_->get_clock();
        auto msg_time = rclcpp::Time(msg->start_time, clock.get_clock_type());
        // RCLCPP_INFO(node_->get_logger(), "Clock type: %d", node_->now().get_clock_type());
        // RCLCPP_INFO(node_->get_logger(), "Start time clock type: %d", rclcpp::Time(msg->start_time).get_clock_type());
        // RCLCPP_INFO(node_->get_logger(), "msg_time: %d", msg_time.get_clock_type());
        if (abs((node_->now() - msg_time).seconds()) > 0.25)
        {
            // ROS_ERROR("Time difference is too large! Local - Remote Agent %d = %fs", msg->drone_id, (ros::Time::now() - msg->start_time).toSec());
            RCLCPP_ERROR(node_->get_logger(), "Time difference is too large! Local - Remote Agent %d = %fs",
                         msg->drone_id, (node_->now() - msg_time).seconds());
            return;
        }

        // 路径缓冲区初始化
        if (planner_manager_->swarm_trajs_buf_.size() <= id)
        {
            for (size_t i = planner_manager_->swarm_trajs_buf_.size(); i <= id; i++)
            {
                OneTrajDataOfSwarm blank;
                blank.drone_id = -1;
                planner_manager_->swarm_trajs_buf_.push_back(blank);
            }
        }

        /* Test distance to the agent */
        Eigen::Vector3d cp0(msg->pos_pts[0].x, msg->pos_pts[0].y, msg->pos_pts[0].z);
        Eigen::Vector3d cp1(msg->pos_pts[1].x, msg->pos_pts[1].y, msg->pos_pts[1].z);
        Eigen::Vector3d cp2(msg->pos_pts[2].x, msg->pos_pts[2].y, msg->pos_pts[2].z);
        Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
        if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
        {
            planner_manager_->swarm_trajs_buf_[id].drone_id = -1;
            return; // if the current drone is too far to the received agent.
        }

        /* Store data */
        Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
        Eigen::VectorXd knots(msg->knots.size());
        for (size_t j = 0; j < msg->knots.size(); ++j)
        {
            knots(j) = msg->knots[j];
        }
        for (size_t j = 0; j < msg->pos_pts.size(); ++j)
        {
            pos_pts(0, j) = msg->pos_pts[j].x;
            pos_pts(1, j) = msg->pos_pts[j].y;
            pos_pts(2, j) = msg->pos_pts[j].z;
        }

        planner_manager_->swarm_trajs_buf_[id].drone_id = id;

        // 计算路径持续时间
        if (msg->order % 2)
        {
            double cutback = (double)msg->order / 2 + 1.5;
            planner_manager_->swarm_trajs_buf_[id].duration_ = msg->knots[msg->knots.size() - ceil(cutback)];
        }
        else
        {
            double cutback = (double)msg->order / 2 + 1.5;
            planner_manager_->swarm_trajs_buf_[id].duration_ = (msg->knots[msg->knots.size() - floor(cutback)] + msg->
                knots[msg->knots.size() - ceil(cutback)]) / 2;
        }

        // 生成bspline并存储
        UniformBspline pos_traj(pos_pts, msg->order, msg->knots[1] - msg->knots[0]);
        pos_traj.setKnot(knots);
        planner_manager_->swarm_trajs_buf_[id].position_traj_ = pos_traj;

        planner_manager_->swarm_trajs_buf_[id].start_pos_ = planner_manager_->swarm_trajs_buf_[id].position_traj_.
            evaluateDeBoorT(0);

        planner_manager_->swarm_trajs_buf_[id].start_time_ = msg->start_time;

        /* Check Collision */
        if (planner_manager_->checkCollision(id))
        {
            changeFSMExecState(REPLAN_TRAJ, "TRAJ_CHECK");
        }
    }

    void EGOReplanFSM::swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines>& msg)
    {
        multi_bspline_msgs_buf_.traj.clear();
        multi_bspline_msgs_buf_ = *msg;

        if (!have_odom_)
        {
            RCLCPP_ERROR(node_->get_logger(), "swarmTrajsCallback(): no odom!, return.");
            return;
        }

        if ((int)msg->traj.size() != msg->drone_id_from + 1) // drone_id must start from 0
        {
            RCLCPP_ERROR(node_->get_logger(), "Wrong trajectory size!msg->traj.size()=%d, msg->drone_id_from+1=%d",
                         (int)msg->traj.size(), msg->drone_id_from + 1);
            return;
        }

        if (msg->traj[0].order != 3) // only support B-spline order equals 3.
        {
            RCLCPP_ERROR(node_->get_logger(), "Only support B-spline order equals 3.");
            return;
        }

        // Step 1. receive the trajectories
        planner_manager_->swarm_trajs_buf_.clear();
        planner_manager_->swarm_trajs_buf_.resize(msg->traj.size());

        // 处理每条路径
        for (size_t i = 0; i < msg->traj.size(); i++)
        {
            Eigen::Vector3d cp0(msg->traj[i].pos_pts[0].x, msg->traj[i].pos_pts[0].y, msg->traj[i].pos_pts[0].z);
            Eigen::Vector3d cp1(msg->traj[i].pos_pts[1].x, msg->traj[i].pos_pts[1].y, msg->traj[i].pos_pts[1].z);
            Eigen::Vector3d cp2(msg->traj[i].pos_pts[2].x, msg->traj[i].pos_pts[2].y, msg->traj[i].pos_pts[2].z);
            Eigen::Vector3d swarm_start_pt = (cp0 + 4 * cp1 + cp2) / 6;
            if ((swarm_start_pt - odom_pos_).norm() > planning_horizen_ * 4.0f / 3.0f)
            {
                planner_manager_->swarm_trajs_buf_[i].drone_id = -1;
                continue;
            }

            // 存储路径控制点和节点
            Eigen::MatrixXd pos_pts(3, msg->traj[i].pos_pts.size());
            Eigen::VectorXd knots(msg->traj[i].knots.size());
            for (size_t j = 0; j < msg->traj[i].knots.size(); ++j)
            {
                knots(j) = msg->traj[i].knots[j];
            }
            for (size_t j = 0; j < msg->traj[i].pos_pts.size(); ++j)
            {
                pos_pts(0, j) = msg->traj[i].pos_pts[j].x;
                pos_pts(1, j) = msg->traj[i].pos_pts[j].y;
                pos_pts(2, j) = msg->traj[i].pos_pts[j].z;
            }

            planner_manager_->swarm_trajs_buf_[i].drone_id = i;

            // 计算路径持续时间
            if (msg->traj[i].order % 2)
            {
                double cutback = static_cast<double>(msg->traj[i].order) / 2 + 1.5;
                planner_manager_->swarm_trajs_buf_[i].duration_ = msg->traj[i].knots[msg->traj[i].knots.size() -
                    ceil(cutback)];
            }
            else
            {
                double cutback = static_cast<double>(msg->traj[i].order) / 2 + 1.5;
                planner_manager_->swarm_trajs_buf_[i].duration_ = (msg->traj[i].knots[msg->traj[i].knots.size() -
                    floor(cutback)] + msg->traj[i].knots[msg->traj[i].knots.size() - ceil(cutback)]) / 2;
            }

            // planner_manager_->swarm_trajs_buf_[i].position_traj_ =
            UniformBspline pos_traj(pos_pts, msg->traj[i].order, msg->traj[i].knots[1] - msg->traj[i].knots[0]);
            pos_traj.setKnot(knots);
            planner_manager_->swarm_trajs_buf_[i].position_traj_ = pos_traj;

            planner_manager_->swarm_trajs_buf_[i].start_pos_ = planner_manager_->swarm_trajs_buf_[i].position_traj_.
                evaluateDeBoorT(0);

            planner_manager_->swarm_trajs_buf_[i].start_time_ = msg->traj[i].start_time;
        }

        have_recv_pre_agent_ = true;
    }

    void EGOReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
    {
        static string state_str[8] = {
            "INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP", "SEQUENTIAL_START"
        };
        int pre_s = int(exec_state_);
        exec_state_ = new_state;
        if (new_state != EXEC_TRAJ) finish_active_.reset();
        if (new_state == EMERGENCY_STOP) cancelSwitch();
        cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
    }

    void EGOReplanFSM::execFSMCallback()
    {
        if (planner_fault_) return;
        exec_timer_->cancel(); // To avoid blockage

        const auto fsm_now = node_->now();
        if (last_fsm_clock_ && fsm_now < *last_fsm_clock_)
        {
            cancelSwitch();
            have_odom_ = have_target_ = have_trigger_ = false;
            pending_waypoint_.reset();
            acceleration_valid_ = false;
            last_odom_stamp_ = rclcpp::Time(0, 0, fsm_now.get_clock_type());
            changeFSMExecState(INIT, "ROS_CLOCK_REWIND");
        }
        last_fsm_clock_ = fsm_now;

        if (!braking_ && pending_waypoint_ && odometryFresh() &&
            planner_manager_->grid_map_->cloudAgeSeconds() <= prediction_map_age_ &&
            (!wait_for_stable_px4_ || px4_stable_seen_))
        {
            auto goal = std::move(pending_waypoint_);
            waypointCallback(goal);
        }

        if (braking_)
        {
            auto& brake = planner_manager_->local_data_;
            const double t = (node_->now() - brake.start_time_).seconds();
            const double now_t = std::clamp(t, 0.0, brake.duration_);
            const Eigen::Vector3d reference = brake.position_traj_.evaluateDeBoorT(now_t);
            const Eigen::Vector3d error = (odom_pos_ - reference).cwiseAbs();
            auto& map = *planner_manager_->grid_map_;
            if (t < 0.0 || !odometryFresh() || map.cloudAgeSeconds() > prediction_map_age_ ||
                (error.array() > kBrakeTrackingReserve.array()).any() ||
                !map.inflatedBoxFree(reference - kBrakeTrackingReserve, reference + kBrakeTrackingReserve, true) ||
                planner_manager_->safePrefix(brake.position_traj_, now_t, brake.duration_,
                                             kBrakeTrackingReserve) < brake.duration_)
                escalateBrakeFailure("brake tracking corridor lost");
            else
            {
                const bool near_stop = t >= brake.duration_ && odom_vel_.norm() <= kBrakeStopSpeed &&
                    error.norm() <= kBrakeStopError;
                if (!near_stop) brake_stable_stamp_.reset();
                else if (!brake_stable_stamp_) brake_stable_stamp_ = last_odom_stamp_;
                else if ((last_odom_stamp_ - *brake_stable_stamp_).seconds() >= kBrakeDwell)
                {
                    braking_ = false;
                    RCLCPP_INFO(node_->get_logger(),
                        "EGO_BRAKE stopped elapsed=%.3f position_error=%.3f speed=%.3f ros_sec=%.6f",
                        t, error.norm(), odom_vel_.norm(), node_->now().seconds());
                    changeFSMExecState(WAIT_TARGET, "BRAKE_STOPPED");
                }
                if (braking_ && t > brake.duration_ + kBrakeRecoveryBudget)
                {
                    RCLCPP_WARN(node_->get_logger(), "EGO_BRAKE timeout elapsed=%.3f position_error=%.3f speed=%.3f",
                        t, error.norm(), odom_vel_.norm());
                    escalateBrakeFailure("vehicle did not stop at brake endpoint");
                }
            }
            exec_timer_->reset();
            return;
        }

        if (!odometryFresh())
        {
            RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                                  "Odometry timeout; holding the last accepted position and suspending planning");
            if (exec_state_ == EXEC_TRAJ || exec_state_ == REPLAN_TRAJ)
            {
                flag_escape_emergency_ = true;
                changeFSMExecState(EMERGENCY_STOP, "ODOM_STALE");
            }
            else if (exec_state_ == GEN_NEW_TRAJ)
            {
                goto force_return;
            }
        }

        if (maintainSwitch() && exec_state_ != EMERGENCY_STOP)
            goto force_return;

        switch (exec_state_)
        {
        case INIT:
            {
                if (!have_odom_)
                {
                    goto force_return;
                }
                changeFSMExecState(WAIT_TARGET, "FSM");
                break;
            }

        case WAIT_TARGET:
            {
                if (!have_target_ || !have_trigger_)
                    goto force_return;
                changeFSMExecState(SEQUENTIAL_START, "FSM");
                break;
            }

        case SEQUENTIAL_START: // for swarm
            {
                if (node_->now() < next_plan_attempt_) break;
                if (planner_manager_->pp_.drone_id <= 0 || (planner_manager_->pp_.drone_id >= 1 &&
                    have_recv_pre_agent_))
                {
                    if (have_odom_ && have_target_ && have_trigger_)
                    {
                        bool success = planFromGlobalTraj(10); // zx-todo
                        if (success)
                        {
                            changeFSMExecState(EXEC_TRAJ, "FSM");

                            publishSwarmTrajs(true);
                        }
                        else
                        {
                            deferInitialPlan();
                        }
                    }
                    else
                    {
                        RCLCPP_ERROR(node_->get_logger(), "No odom or no target! have_odom_=%d, have_target_=%d",
                                     have_odom_, have_target_);
                    }
                }

                break;
            }

        case GEN_NEW_TRAJ:
            {
                if (node_->now() < next_plan_attempt_)
                    break;
                // For a short next leg, the optimizer can repeatedly reject
                // its minimum-knot spline. Try the same checked short path
                // used at a terminal correction once normal planning fails.
                if (!have_target_)
                    break;
                if (planFromGlobalTraj(10))
                {
                    next_plan_attempt_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
                    changeFSMExecState(EXEC_TRAJ, "FSM");
                    flag_escape_emergency_ = true;
                    publishSwarmTrajs(false);
                }
                else if (planner_manager_->local_data_.traj_id_ > 0 &&
                         tryShortGoalTrajectory())
                {
                    next_plan_attempt_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
                    changeFSMExecState(EXEC_TRAJ, "SHORT_GOAL_TRAJECTORY");
                }
                else
                {
                    deferInitialPlan();
                }
                break;
            }

        case REPLAN_TRAJ:
            {
                if (node_->now() < next_plan_attempt_)
                    break;
                if (!replan_from_odom_ && planner_manager_->local_data_.traj_id_ > 0)
                {
                    if (!schedulePredictedReplan())
                    {
                        recoverFailedSwitch("P2_NO_CANDIDATE", false);
                    }
                    break;
                }
                const bool success = replan_from_odom_ ? planFromGlobalTraj(1) : planFromCurrentTraj(1);
                if (success)
                {
                    next_plan_attempt_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
                    replan_from_odom_ = false;
                    changeFSMExecState(EXEC_TRAJ, "FSM");
                    publishSwarmTrajs(false);
                }
                else
                {
                    next_plan_attempt_ = node_->now() + rclcpp::Duration::from_seconds(replan_retry_interval_);
                    RCLCPP_ERROR(node_->get_logger(),
                                 "Unable to validate replanned trajectory; publishing a safe hover");
                    publishHoldTrajectory();
                }

                break;
            }

        case EXEC_TRAJ:
            {
                /* determine if need to replan */
                LocalTrajData* info = &planner_manager_->local_data_;
                rclcpp::Time time_now = node_->now();
                double t_cur = (time_now - info->start_time_).seconds();
                const double elapsed = t_cur;
                t_cur = std::clamp(t_cur, 0.0, info->duration_);

                Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);
                if (finish_active_)
                {
                    resumeAfterActiveStop(*info, elapsed, pos);
                    break;
                }

                /* && (end_pt_ - pos).norm() < 0.5 */
                if ((target_type_ == TARGET_TYPE::PRESET_TARGET) &&
                    (wp_id_ < waypoint_num_ - 1) &&
                    (end_pt_ - pos).norm() < no_replan_thresh_)
                {
                    wp_id_++;
                    planNextWaypoint(wps_[wp_id_]);
                }
                else if ((local_target_pt_ - end_pt_).norm() < 1e-3) // close to the global target
                {
                    if (elapsed >= info->duration_)
                    {
                        const double goal_error = (end_pt_ - odom_pos_).norm();
                        const double terminal_speed = odom_vel_.norm();
                        const double reference_error = (end_pt_ - pos).norm();
                        if (!terminal_started_) terminal_started_ = time_now;
                        const bool inside_goal_tube = reference_error <= goal_tolerance_ &&
                            goal_error <= goal_tolerance_ && std::isfinite(terminal_speed) &&
                            terminal_speed <= std::min(goal_speed_tolerance_, 0.06);
                        if (inside_goal_tube)
                        {
                            if (!goal_stability_started_)
                            {
                                goal_stability_started_ = true;
                                goal_stable_since_ = last_odom_stamp_;
                            }
                            if ((last_odom_stamp_ - goal_stable_since_).seconds() < goal_stable_duration_)
                                goto force_return;
                            RCLCPP_INFO(node_->get_logger(), "EGO_TERMINAL goal=%llu result=settled error=%.4f speed=%.4f corrections=%d ros_sec=%.6f",
                                static_cast<unsigned long long>(goal_generation_), goal_error,
                                terminal_speed, terminal_recovery_attempts_, time_now.seconds());
                            have_target_ = false;
                            have_trigger_ = false;

                            if (target_type_ == TARGET_TYPE::PRESET_TARGET)
                            {
                                wp_id_ = 0;
                                planNextWaypoint(wps_[wp_id_]);
                            }

                            changeFSMExecState(WAIT_TARGET, "FSM");
                            goto force_return;
                        }

                        goal_stability_started_ = false;
                        // Do not replace a terminal reference while the controller
                        // is still settling. Start correction only after sustained low speed.
                        const double quiet_speed = goal_error >= 1.5 * goal_tolerance_ ? 0.10 : 0.06;
                        const bool settled_outside = goal_error > goal_tolerance_ && terminal_speed <= quiet_speed;
                        if (!settled_outside) terminal_quiet_since_.reset();
                        else if (!terminal_quiet_since_) terminal_quiet_since_ = last_odom_stamp_;
                        const bool persistently_quiet = terminal_quiet_since_ &&
                            (last_odom_stamp_ - *terminal_quiet_since_).seconds() >= 0.70;
                        const bool endpoint_reference = reference_error <= 1e-3;
                        const bool near_goal = goal_error <= 1.25 * goal_tolerance_;
                        if ((time_now - *terminal_started_).seconds() > kTerminalBudgetSec)
                        {
                            const bool keep_reference = endpoint_reference && near_goal &&
                                terminal_speed <= quiet_speed && odometryFresh() &&
                                planner_manager_->collisionFreeWindow(info->position_traj_, info->duration_, info->duration_) &&
                                planner_manager_->grid_map_->inflatedBoxFree(
                                    odom_pos_.cwiseMin(pos), odom_pos_.cwiseMax(pos), true);
                            RCLCPP_WARN(node_->get_logger(),
                                "EGO_TERMINAL result=%s error=%.4f speed=%.4f corrections=%d",
                                keep_reference ? "timeout_keep_reference" : "timeout",
                                goal_error, terminal_speed, terminal_recovery_attempts_);
                            if (keep_reference)
                            {
                                have_target_ = have_trigger_ = false;
                                changeFSMExecState(WAIT_TARGET, "TERMINAL_HOLD");
                            }
                            else publishHoldTrajectory();
                            goto force_return;
                        }
                        // A spline ending at the exact target is already a
                        // position controller command. Re-seeding from measured
                        // position would move that command away from the goal.
                        if (endpoint_reference || !persistently_quiet ||
                            elapsed < info->duration_ + 0.70 || terminal_recovery_attempts_ >= kTerminalAttempts)
                            goto force_return;

                        ++terminal_recovery_attempts_;
                        terminal_quiet_since_.reset();
                        if (tryShortGoalTrajectory())
                            changeFSMExecState(EXEC_TRAJ, "TERMINAL_CORRECTION");
                        else
                            RCLCPP_WARN(node_->get_logger(),
                                "EGO_TERMINAL result=correction_rejected error=%.4f; keep checking the current reference",
                                goal_error);
                        goto force_return;
                    }
                    else if (planner_manager_->pp_.drone_id > 0 &&
                             (end_pt_ - pos).norm() > no_replan_thresh_ && t_cur > replan_thresh_)
                    {
                        changeFSMExecState(REPLAN_TRAJ, "FSM");
                    }
                    // For a solo UAV this spline already reaches the final goal.
                    // The collision timer still replaces it if occupancy changes.
                }
                else if (t_cur > replan_thresh_)
                {
                    // An early refresh to nearly the same point can replace
                    // a good acceleration phase with a new measured boundary.
                    // Goal updates and collision checks request replans separately.
                    const bool refresh_horizon =
                        (end_pt_ - odom_pos_).norm() <= planning_horizen_ ||
                        (local_target_pt_ - pos).norm() <= 0.5 * planning_horizen_ ||
                        info->duration_ - elapsed <= replan_thresh_ + switch_lead_;
                    if ((!next_normal_plan_ || time_now >= *next_normal_plan_) &&
                        (planner_manager_->pp_.drone_id > 0 || refresh_horizon))
                    {
                        next_normal_plan_ = time_now + rclcpp::Duration::from_seconds(0.50);
                        changeFSMExecState(REPLAN_TRAJ, "HORIZON_REFRESH");
                    }
                }

                break;
            }

        case EMERGENCY_STOP:
            {
                if (flag_escape_emergency_) // Avoiding repeated calls
                {
                    if (!tryBrake()) callEmergencyStop(odom_pos_);
                }
                else
                {
                    if (enable_fail_safe_ && odometryFresh() && odom_vel_.norm() < 0.1)
                    {
                        const bool target_safe = have_target_ &&
                            planner_manager_->grid_map_->isInMap(end_pt_) &&
                            planner_manager_->grid_map_->getInflateOccupancy(end_pt_) == 0;
                        if (target_safe)
                        {
                            RCLCPP_WARN(node_->get_logger(),
                                        "Vehicle stopped after obstacle emergency; replanning from current odometry");
                            replan_from_odom_ = true;
                            changeFSMExecState(GEN_NEW_TRAJ, "SAFE_RECOVERY");
                        }
                        else
                        {
                            RCLCPP_ERROR(node_->get_logger(),
                                         "Emergency recovery blocked because the active goal is occupied or outside the map");
                            have_target_ = false;
                            have_trigger_ = false;
                            enable_fail_safe_ = false;
                        }
                    }
                }

                flag_escape_emergency_ = false;
                break;
            }
        }


    force_return:;
        // exec_timer_.start();
        if (exec_timer_ && exec_timer_->is_canceled())
        {
            // 取消状态下无需重新创建，可以复用现有计时器
            exec_timer_->reset();
        }
    }

    bool EGOReplanFSM::planFromGlobalTraj(const int trial_times /*=1*/) // zx-todo
    {
        start_pt_ = odom_pos_;
        start_vel_ = odom_vel_;
        start_acc_.setZero();
        for (int i = 0; i < trial_times; i++)
        {
            if (callReboundReplan(true, i % 9))
            {
                return true;
            }
        }
        return false;
    }

    bool EGOReplanFSM::planFromCurrentTraj(const int trial_times /*=1*/)
    {
        LocalTrajData* info = &planner_manager_->local_data_;
        // ros::Time time_now = ros::Time::now();
        auto time_now = node_->now();
        // double t_cur = (time_now - info->start_time_).toSec();
        double t_cur = (time_now - info->start_time_).seconds();
        if (!std::isfinite(t_cur) || !std::isfinite(info->duration_) || info->duration_ <= 0.0)
            return false;
        t_cur = std::clamp(t_cur, 0.0, info->duration_);

        // Replanning must start from the measured vehicle state.  The old
        // implementation restarted from the previous spline's prediction;
        // when PX4/FAST-LIO tracking lagged behind that prediction, the newly
        // published spline began ahead of the aircraft and the controller had
        // to absorb a position/velocity step.  Keep the smooth predicted
        // acceleration, but anchor position and velocity to fresh odometry.
        const Eigen::Vector3d predicted_pos = info->position_traj_.evaluateDeBoorT(t_cur);
        const Eigen::Vector3d predicted_vel = info->velocity_traj_.evaluateDeBoorT(t_cur);
        start_pt_ = odom_pos_;
        start_vel_ = odom_vel_;
        start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);
        const double position_lag = (predicted_pos - odom_pos_).norm();
        const double velocity_lag = (predicted_vel - odom_vel_).norm();
        const double odom_age = (node_->now() - last_odom_time_).seconds();
        RCLCPP_INFO(node_->get_logger(),
            "EGO_REPLAN_EVENT active_traj_id=%d elapsed_ros_sec=%.6f odom_age_ros_sec=%.6f "
            "map_generation=%llu map_age_ros_sec=%.6f measured_p=[%.3f,%.3f,%.3f] "
            "measured_v=[%.3f,%.3f,%.3f] measured_a=[%.3f,%.3f,%.3f] "
            "predicted_p=[%.3f,%.3f,%.3f] predicted_v=[%.3f,%.3f,%.3f] "
            "position_lag_m=%.3f velocity_lag_mps=%.3f",
            info->traj_id_, t_cur, odom_age,
            static_cast<unsigned long long>(planner_manager_->grid_map_->generation()),
            planner_manager_->grid_map_->cloudAgeSeconds(), odom_pos_.x(), odom_pos_.y(), odom_pos_.z(),
            odom_vel_.x(), odom_vel_.y(), odom_vel_.z(), start_acc_.x(), start_acc_.y(), start_acc_.z(),
            predicted_pos.x(), predicted_pos.y(), predicted_pos.z(), predicted_vel.x(), predicted_vel.y(),
            predicted_vel.z(), position_lag, velocity_lag);
        if (position_lag > 0.25 || velocity_lag > 0.50)
        {
            RCLCPP_WARN(node_->get_logger(),
                        "Replanning from measured odometry; previous spline lag %.3f m, %.3f m/s",
                        position_lag, velocity_lag);
        }

        bool success = callReboundReplan(false);

        if (!success)
        {
            success = callReboundReplan(true);
            if (!success)
            {
                for (int i = 0; i < std::max(2, trial_times); i++)
                {
                    success = callReboundReplan(true, 1 + i % 8);
                    if (success)
                        break;
                }
                if (!success)
                {
                    return false;
                }
            }
        }

        return true;
    }

    void EGOReplanFSM::checkCollisionCallback()
    {
        LocalTrajData* info = &planner_manager_->local_data_;
        auto map = planner_manager_->grid_map_;

        if (planner_fault_ || braking_ || exec_state_ == EMERGENCY_STOP ||
            info->start_time_.seconds() < 1e-5)
            return;

        if (have_target_ && planner_manager_->grid_map_->isInMap(end_pt_) &&
            planner_manager_->grid_map_->getInflateOccupancy(end_pt_) != 0)
        {
            RCLCPP_ERROR(node_->get_logger(),
                         "Active goal became occupied in the inflated map; stopping instead of replanning toward it");
            have_target_ = false;
            have_trigger_ = false;
            enable_fail_safe_ = false;
            flag_escape_emergency_ = true;
            changeFSMExecState(EMERGENCY_STOP, "GOAL_OCCUPIED");
            return;
        }

        /* ---------- check trajectory ---------- */
        constexpr double time_step = 0.01;
        // double t_cur = (ros::Time::now() - info->start_time_).toSec();
        double t_cur = (node_->now() - info->start_time_).seconds();
        if (!std::isfinite(t_cur) || !std::isfinite(info->duration_) || info->duration_ <= 0.0)
            return;
        t_cur = std::clamp(t_cur, 0.0, info->duration_);

        const double verified_until = planner_manager_->safePrefix(info->position_traj_, t_cur, info->duration_);
        if (map->cloudAgeSeconds() > prediction_map_age_ ||
            (t_cur == info->duration_ && !planner_manager_->collisionFreeWindow(info->position_traj_, t_cur, t_cur)))
        {
            changeFSMExecState(EMERGENCY_STOP, "MAP_STALE_OR_ENDPOINT_UNSAFE");
            publishHoldTrajectory();
            return;
        }

        const double CLEARANCE = 1.0 * planner_manager_->getSwarmClearance();

        for (double t = t_cur; t < info->duration_; t += time_step)
        {
            const Eigen::Vector3d trajectory_point = info->position_traj_.evaluateDeBoorT(t);
            bool occ = map->getInflateOccupancy(trajectory_point) != 0 ||
                (verified_until < info->duration_ && t + time_step >= verified_until);

            for (size_t id = 0; id < planner_manager_->swarm_trajs_buf_.size(); id++)
            {
                if ((planner_manager_->swarm_trajs_buf_.at(id).drone_id != (int)id) || (planner_manager_->
                    swarm_trajs_buf_.at(id).drone_id == planner_manager_->pp_.drone_id))
                {
                    continue;
                }

                const double t_global = info->start_time_.seconds() + t;
                double t_X = t_global - planner_manager_->swarm_trajs_buf_.at(id).start_time_.seconds();
                const double other_duration = planner_manager_->swarm_trajs_buf_.at(id).duration_;
                if (!std::isfinite(t_X) || !std::isfinite(other_duration) || t_X < 0.0 || t_X > other_duration)
                    continue;
                Eigen::Vector3d swarm_pridicted = planner_manager_->swarm_trajs_buf_.at(id).position_traj_.
                                                                    evaluateDeBoorT(t_X);
                double dist = (trajectory_point - swarm_pridicted).norm();

                if (dist < CLEARANCE)
                {
                    occ = true;
                    break;
                }
            }

            if (occ)
            {
                const double collision_lookahead = std::max(0.0, std::min(t, verified_until) - t_cur);
                if (collision_lookahead <= emergency_time_)
                {
                    cancelSwitch();
                    RCLCPP_WARN(node_->get_logger(), "EGO_SAFETY insufficient planning window %.3f s", collision_lookahead);
                    publishHoldTrajectory();
                    return;
                }
                if (pending_switch_)
                {
                    if (collision_lookahead > (pending_switch_->trajectory.start_time_ - node_->now()).seconds() + switch_lateness_)
                    {
                        // Keep the outstanding offer stable while the active
                        // trajectory remains collision-free through its switch window.
                        break;
                    }
                    // The old active spline is now unsafe before the pending
                    // activation time; cancel and use the immediate safety path.
                    cancelSwitch();
                }
                if (collision_lookahead > switch_lead_ + switch_lateness_ &&
                    schedulePredictedReplan())
                {
                    RCLCPP_INFO(node_->get_logger(),
                        "P2 collision-triggered candidate scheduled %.3f s before predicted occupancy",
                        collision_lookahead);
                    break;
                }
                cancelSwitch();
                if (planFromCurrentTraj()) // Replace the unsafe trajectory only after validation succeeds.
                {
                    RCLCPP_INFO(node_->get_logger(),
                        "EGO_COLLISION_IMMEDIATE id=%d plan_ros=%.9f lookahead=%.3f",
                        planner_manager_->local_data_.traj_id_, node_->now().seconds(), collision_lookahead);
                    next_plan_attempt_ = rclcpp::Time(0, 0, node_->get_clock()->get_clock_type());
                    changeFSMExecState(EXEC_TRAJ, "SAFETY");
                    publishSwarmTrajs(false);
                }
                else
                {
                    next_plan_attempt_ = node_->now() + rclcpp::Duration::from_seconds(replan_retry_interval_);
                    RCLCPP_ERROR(node_->get_logger(),
                                 "No collision-free replacement trajectory; publishing a hold (collision lookahead %.3f s)",
                                 t - t_cur);
                    publishHoldTrajectory();
                    return;
                }
                break;
            }
        }
    }

    bool EGOReplanFSM::callReboundReplan(bool flag_use_poly_init, int seed_variant)
    {
        const auto target = selectLocalTarget(start_pt_);

        bool plan_and_refine_success =
            planner_manager_->reboundReplan(start_pt_, start_vel_, start_acc_, target.position, target.velocity,
                                            (have_new_target_ || flag_use_poly_init), seed_variant);
        have_new_target_ = false;

        cout << "refine_success=" << plan_and_refine_success << endl;

        if (plan_and_refine_success)
        {
            useLocalTarget(target);
            publishLocalTrajectory();
        }
        return plan_and_refine_success;
    }

    void EGOReplanFSM::deferInitialPlan()
    {
        if (++new_plan_failures_ < 3)
        {
            next_plan_attempt_ = node_->now() + rclcpp::Duration::from_seconds(replan_retry_interval_);
            return;
        }
        RCLCPP_ERROR(node_->get_logger(), "EGO_GOAL_FAILED reason=no feasible initial trajectory attempts=%d",
                     new_plan_failures_);
        have_target_ = have_trigger_ = have_new_target_ = false;
        pending_waypoint_.reset();
        // If a reference already exists, let the checked hold/brake path decide
        // whether it is safe to remain there. Never fabricate a first trajectory.
        if (planner_manager_->local_data_.traj_id_ > 0) publishHoldTrajectory();
        else changeFSMExecState(WAIT_TARGET, "GOAL_REJECTED_NO_PATH");
    }

    bool EGOReplanFSM::tryShortGoalTrajectory()
    {
        const double budget = terminal_started_ ?
            kTerminalBudgetSec - (node_->now() - *terminal_started_).seconds() : kTerminalBudgetSec;
        if (target_type_ != MANUAL_TARGET || !odometryFresh() ||
            !planner_manager_->planTerminalCorrection(
                odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), end_pt_, budget))
            return false;

        local_target_pt_ = end_pt_;
        have_new_target_ = false;
        replan_from_odom_ = false;
        flag_escape_emergency_ = true;
        publishLocalTrajectory();
        publishSwarmTrajs(false);
        return true;
    }

    traj_utils::msg::Bspline EGOReplanFSM::trajectoryMessage(LocalTrajData& trajectory) const
    {
        traj_utils::msg::Bspline message;
        message.order = 3;
        message.start_time = trajectory.start_time_;
        message.traj_id = trajectory.traj_id_;
        const Eigen::MatrixXd points = trajectory.position_traj_.getControlPoint();
        message.pos_pts.reserve(points.cols());
        for (Eigen::Index i = 0; i < points.cols(); ++i)
        {
            auto& point = message.pos_pts.emplace_back();
            point.x = points(0, i);
            point.y = points(1, i);
            point.z = points(2, i);
        }
        const Eigen::VectorXd knots = trajectory.position_traj_.getKnot();
        message.knots.assign(knots.data(), knots.data() + knots.size());
        return message;
    }

    void EGOReplanFSM::switchStatus(const traj_utils::msg::TrajectorySwitchStatus& msg)
    {
        if (!pending_switch_ || msg.trajectory_id != pending_switch_->trajectory.traj_id_)
            return;
        RCLCPP_INFO(node_->get_logger(), "EGO_SWITCH id=%ld old=%d state=%u event_ros=%.9f recv_ros=%.9f goal=%llu map=%llu",
            static_cast<long>(msg.trajectory_id), pending_switch_->previous_id, msg.state,
            rclcpp::Time(msg.stamp, node_->get_clock()->get_clock_type()).seconds(), node_->now().seconds(),
            static_cast<unsigned long long>(goal_generation_),
            static_cast<unsigned long long>(planner_manager_->grid_map_->generation()));
        if (msg.state == traj_utils::msg::TrajectorySwitchStatus::COMMITTED)
        {
            if (pending_switch_->committed && !pending_switch_->preparation_measured)
            {
                pending_switch_->preparation_measured = true;
                const auto commit_time = rclcpp::Time(msg.stamp, node_->get_clock()->get_clock_type());
                const auto preparation = (commit_time - pending_switch_->request).seconds();
                RCLCPP_INFO(node_->get_logger(), "EGO_PREPARATION id=%ld prepare_ros=%.6f",
                            static_cast<long>(msg.trajectory_id), preparation);
            }
        }
        else if (msg.state == traj_utils::msg::TrajectorySwitchStatus::REJECTED)
        {
            RCLCPP_WARN(node_->get_logger(), "P2 candidate rejected id=%ld reason=%s",
                        static_cast<long>(msg.trajectory_id), msg.reason.c_str());
            recoverFailedSwitch("P2_REJECTED", pending_switch_->authorized);
        }
        else if (msg.state == traj_utils::msg::TrajectorySwitchStatus::READY)
        {
            if (pending_switch_->committed) return;
            auto& old = planner_manager_->local_data_;
            const double now_t = (node_->now() - old.start_time_).seconds();
            const double end_t = (pending_switch_->trajectory.start_time_ - old.start_time_).seconds() + switch_lateness_;
            const auto future = predictState({odom_pos_, odom_vel_, odom_acc_}, last_odom_stamp_.nanoseconds(),
                node_->now().nanoseconds(), pending_switch_->trajectory.start_time_.nanoseconds(),
                prediction_age_, prediction_horizon_, false);
            auto& candidate = pending_switch_->trajectory;
            const bool state_valid = future &&
                (candidate.position_traj_.evaluateDeBoorT(0.0) - future->p).norm() <= switch_position_error_ &&
                (candidate.velocity_traj_.evaluateDeBoorT(0.0) - future->v).norm() <= switch_velocity_error_;
            const bool goal_valid = goal_generation_ == pending_switch_->goal_generation;
            const bool map_fresh = planner_manager_->grid_map_->cloudAgeSeconds() <= prediction_map_age_;
            const bool old_window_safe = old.traj_id_ == pending_switch_->previous_id && end_t <= old.duration_ && planner_manager_->collisionFreeWindow(old.position_traj_, std::clamp(now_t, 0.0, old.duration_),
                std::clamp(end_t, 0.0, old.duration_));
            const bool candidate_safe = planner_manager_->collisionFreeWindow(
                pending_switch_->trajectory.position_traj_, 0.0, pending_switch_->trajectory.duration_);
            if (!state_valid || !goal_valid || !map_fresh || !old_window_safe || !candidate_safe)
            {
                RCLCPP_WARN(node_->get_logger(),
                    "P2 candidate id=%ld failed precommit revalidation state=%d goal=%d map_fresh=%d "
                    "old_window_safe=%d candidate_safe=%d cloud_age=%.3f",
                    static_cast<long>(msg.trajectory_id), state_valid, goal_valid, map_fresh,
                    old_window_safe, candidate_safe, planner_manager_->grid_map_->cloudAgeSeconds());
                recoverFailedSwitch("P2_REVALIDATION", false);
                return;
            }
            traj_utils::msg::TrajectorySwitch commit;
            commit.action = traj_utils::msg::TrajectorySwitch::COMMIT;
            commit.previous_id = old.traj_id_;
            commit.trajectory.traj_id = pending_switch_->trajectory.traj_id_;
            pending_switch_->committed = true;
            switch_pub_->publish(commit);
            RCLCPP_INFO(node_->get_logger(), "P2 candidate COMMIT id=%ld start=%.9f map_generation=%llu",
                static_cast<long>(commit.trajectory.traj_id), pending_switch_->trajectory.start_time_.seconds(),
                static_cast<unsigned long long>(planner_manager_->grid_map_->generation()));
        }
        else if (msg.state == traj_utils::msg::TrajectorySwitchStatus::DUE)
        {
            if (pending_switch_->authorized) return;
            const auto now = node_->now();
            const double lateness = (now - pending_switch_->trajectory.start_time_).seconds();
            const auto predicted = predictState({odom_pos_, odom_vel_, odom_acc_}, last_odom_stamp_.nanoseconds(),
                now.nanoseconds(), now.nanoseconds(), prediction_age_, prediction_horizon_, false);
            const double candidate_t = std::clamp(lateness, 0.0, pending_switch_->trajectory.duration_);
            const Eigen::Vector3d candidate_p = pending_switch_->trajectory.position_traj_.evaluateDeBoorT(candidate_t);
            const Eigen::Vector3d candidate_v = pending_switch_->trajectory.velocity_traj_.evaluateDeBoorT(candidate_t);
            const double candidate_ep = predicted ? (candidate_p - predicted->p).norm() :
                std::numeric_limits<double>::infinity();
            const double candidate_ev = predicted ? (candidate_v - predicted->v).norm() :
                std::numeric_limits<double>::infinity();
            auto& old = planner_manager_->local_data_;
            const double old_t = (now - old.start_time_).seconds();
            const double old_end = old_t + std::max(0.0, switch_lateness_ - lateness);
            const bool old_id_ok = old.traj_id_ == pending_switch_->previous_id;
            const bool old_timing_ok = old_t >= 0.0 && old_end <= old.duration_;
            const bool old_window_safe = old_timing_ok && planner_manager_->collisionFreeWindow(
                old.position_traj_, std::max(0.0, old_t), old_end);
            const bool lateness_ok = lateness >= 0.0 && lateness <= switch_lateness_;
            const bool state_fresh = predicted.has_value() && odometryFresh();
            const bool state_error_ok = candidate_ep <= switch_position_error_ &&
                candidate_ev <= switch_velocity_error_;
            const bool transaction_ok = pending_switch_->committed &&
                goal_generation_ == pending_switch_->goal_generation;
            const bool map_fresh = planner_manager_->grid_map_->cloudAgeSeconds() <= prediction_map_age_;
            const bool candidate_safe = map_fresh && planner_manager_->collisionFreeWindow(
                pending_switch_->trajectory.position_traj_,
                std::clamp(lateness, 0.0, pending_switch_->trajectory.duration_),
                pending_switch_->trajectory.duration_);
            const bool vehicle_clear = planner_manager_->grid_map_->isInMap(odom_pos_) &&
                planner_manager_->grid_map_->getInflateOccupancy(odom_pos_) == 0;
            const bool valid = old_id_ok && old_window_safe && lateness_ok && state_fresh &&
                state_error_ok && transaction_ok && candidate_safe && vehicle_clear;
            if (!valid)
            {
                RCLCPP_WARN(node_->get_logger(),
                    "P2 rejected at switch: ep=%.3f ev=%.3f late=%.3f checks="
                    "old_id:%d old_window:%d timing:%d state:%d error:%d transaction:%d "
                    "map:%d candidate:%d vehicle_clear:%d",
                    candidate_ep, candidate_ev, lateness, old_id_ok, old_window_safe,
                    lateness_ok, state_fresh, state_error_ok, transaction_ok,
                    map_fresh, candidate_safe, vehicle_clear);
                recoverFailedSwitch("P2_DUE_REJECTED", false);
                return;
            }
            pending_switch_->authorized = true;
            traj_utils::msg::TrajectorySwitch activate;
            activate.action=traj_utils::msg::TrajectorySwitch::ACTIVATE;
            activate.previous_id=pending_switch_->previous_id;
            activate.trajectory.traj_id=pending_switch_->trajectory.traj_id_;
            switch_pub_->publish(activate);
        }
        else if (msg.state == traj_utils::msg::TrajectorySwitchStatus::ACTIVE)
        {
            auto candidate = std::move(pending_switch_->trajectory);
            const auto now = node_->now();
            const auto activated = rclcpp::Time(msg.stamp, node_->get_clock()->get_clock_type());
            const double elapsed = (activated - candidate.start_time_).seconds();
            const auto comparison_time = std::max(activated, last_odom_stamp_);
            const KinematicState measured{odom_pos_, odom_vel_, odom_acc_};
            const double comparison_offset = (comparison_time - activated).seconds();
            const auto predicted = predictState(measured, last_odom_stamp_.nanoseconds(), comparison_time.nanoseconds(),
                comparison_time.nanoseconds(), prediction_age_, prediction_horizon_, false);
            if (!pending_switch_->authorized || elapsed < 0.0 || elapsed > switch_lateness_ || comparison_offset > switch_lateness_ || !predicted ||
                goal_generation_ != pending_switch_->goal_generation ||
                planner_manager_->grid_map_->cloudAgeSeconds() > prediction_map_age_ ||
                !planner_manager_->grid_map_->isInMap(odom_pos_) ||
                planner_manager_->grid_map_->getInflateOccupancy(odom_pos_) != 0)
            {
                RCLCPP_ERROR(node_->get_logger(), "P2 active switch missed validation; latching controlled hold");
                pending_switch_.reset();
                have_target_ = false;
                flag_escape_emergency_ = true;
                changeFSMExecState(EMERGENCY_STOP, "P2_SWITCH_INVALID");
                publishHoldTrajectory();
                return;
            }
            const double candidate_t = std::clamp((comparison_time - candidate.start_time_).seconds(), 0.0, candidate.duration_);
            const auto p0 = candidate.position_traj_.evaluateDeBoorT(candidate_t);
            const auto v0 = candidate.velocity_traj_.evaluateDeBoorT(candidate_t);
            const double ep = (p0 - predicted->p).norm();
            const double ev = (v0 - predicted->v).norm();
            if (ep > switch_position_error_ || ev > switch_velocity_error_)
            {
                RCLCPP_ERROR(node_->get_logger(), "P2 switch error exceeded: ep=%.3f ev=%.3f; holding", ep, ev);
                pending_switch_.reset();
                have_target_ = false;
                flag_escape_emergency_ = true;
                changeFSMExecState(EMERGENCY_STOP, "P2_SWITCH_ERROR");
                publishHoldTrajectory();
                return;
            }
            useLocalTarget(pending_switch_->target);
            have_new_target_ = false;
            finish_active_.reset();
            planner_manager_->local_data_ = std::move(candidate);
            pending_switch_.reset();
            changeFSMExecState(EXEC_TRAJ, "P2_SWITCH_ACTIVE");
            RCLCPP_INFO(node_->get_logger(), "P2_SWITCH_ACTIVE traj_id=%d ep_m=%.6f ev_mps=%.6f alignment_offset_sec=%.6f ack_sec=%.6f",
                        planner_manager_->local_data_.traj_id_, ep, ev, comparison_offset, (now - activated).seconds());
        }
    }

    void EGOReplanFSM::cancelSwitch()
    {
        if (!pending_switch_ || !switch_pub_) return;
        traj_utils::msg::TrajectorySwitch cancel;
        cancel.action = traj_utils::msg::TrajectorySwitch::CANCEL;
        cancel.previous_id = planner_manager_->local_data_.traj_id_;
        cancel.trajectory.traj_id = pending_switch_->trajectory.traj_id_;
        switch_pub_->publish(cancel);
        pending_switch_.reset();
    }

    void EGOReplanFSM::recoverFailedSwitch(const char* reason, bool activation_uncertain)
    {
        cancelSwitch();
        auto& old = planner_manager_->local_data_;
        const auto now = node_->now();
        const double t = (now - old.start_time_).seconds();
        const bool state_fresh = odometryFresh();
        const double map_age = planner_manager_->grid_map_->cloudAgeSeconds();
        auto& map = *planner_manager_->grid_map_;
        const bool map_fresh = map_age <= prediction_map_age_;
        const bool vehicle_clear = map.isInMap(odom_pos_) && map.getInflateOccupancy(odom_pos_) == 0;
        double safe_until = t;
        bool finish = false;
        if (!activation_uncertain && old.traj_id_ > 0 && std::isfinite(t) && t >= 0.0 &&
            std::isfinite(old.duration_) && old.duration_ > 0.0 && state_fresh && map_fresh && vehicle_clear)
        {
            const double current = std::min(t, old.duration_);
            safe_until = planner_manager_->safePrefix(old.position_traj_, current, old.duration_);
            if (have_target_ && safe_until >= old.duration_)
            {
                const KinematicState endpoint{
                    old.position_traj_.evaluateDeBoorT(old.duration_),
                    old.velocity_traj_.evaluateDeBoorT(old.duration_),
                    old.acceleration_traj_.evaluateDeBoorT(old.duration_)};
                const Eigen::Vector3d ref = old.position_traj_.evaluateDeBoorT(current);
                const bool tracking_clear = (ref - odom_pos_).norm() <= switch_position_error_ &&
                    map.inflatedBoxFree(ref.cwiseMin(odom_pos_), ref.cwiseMax(odom_pos_), true);
                finish = planner_manager_->collisionFreeWindow(old.position_traj_, old.duration_, old.duration_) &&
                    canFinishActiveTrajectoryAfterSwitchFailure(t, old.duration_, safe_until, endpoint,
                        activation_uncertain, state_fresh, map_fresh, tracking_clear);
            }
        }
        const double safe_remaining = std::max(0.0, safe_until - std::max(0.0, t));
        // A rejected offer does not invalidate the active trajectory. Continue
        // its certified safe prefix and retry planning while there is enough
        // time; only brake when the current path is close to its unsafe region.
        const double retry_window = emergency_time_ + std::max(0.10, replan_retry_interval_);
        const bool keep = !activation_uncertain && t >= 0.0 && t < old.duration_ &&
            canContinueActiveTrajectoryAfterSwitchFailure(safe_remaining, emergency_time_,
                replan_retry_interval_, activation_uncertain, state_fresh, map_fresh, vehicle_clear);
        RCLCPP_WARN(node_->get_logger(),
            "%s keep_active=%d finish_active=%d activation_uncertain=%d safe_remaining=%.3f retry_window=%.3f "
            "odom_fresh=%d map_fresh=%d map_age=%.3f vehicle_clear=%d speed=%.3f",
            reason, keep || finish, !keep && finish, activation_uncertain, safe_remaining, retry_window,
            state_fresh, map_fresh, map_age, vehicle_clear, odom_vel_.norm());
        if (keep) {
            next_plan_attempt_ = now + rclcpp::Duration::from_seconds(
                std::min(replan_retry_interval_, std::max(0.05, safe_remaining - emergency_time_)));
            changeFSMExecState(EXEC_TRAJ, reason);
        } else if (finish) {
            finish_active_.emplace();
            next_plan_attempt_ = now;
            changeFSMExecState(EXEC_TRAJ, "P2_FINISH_ACTIVE");
        } else {
            changeFSMExecState(EMERGENCY_STOP, reason);
            publishHoldTrajectory();
        }
    }

    void EGOReplanFSM::resumeAfterActiveStop(LocalTrajData& old, double elapsed,
                                             const Eigen::Vector3d& reference)
    {
        const auto now = node_->now();
        auto& map = *planner_manager_->grid_map_;
        const double error = (reference - odom_pos_).norm();
        if (!have_target_ || map.cloudAgeSeconds() > prediction_map_age_ ||
            !(error <= switch_position_error_) ||
            !map.inflatedBoxFree(reference.cwiseMin(odom_pos_), reference.cwiseMax(odom_pos_), true))
        {
            changeFSMExecState(EMERGENCY_STOP, "P2_FINISH_UNSAFE");
            publishHoldTrajectory();
            return;
        }
        // The collision timer keeps checking the remaining path in flight.
        // Once it ends, traj_server holds this same reference with v=a=0.
        if (elapsed < old.duration_) return;
        if (!planner_manager_->collisionFreeWindow(old.position_traj_, old.duration_, old.duration_))
        {
            changeFSMExecState(EMERGENCY_STOP, "P2_FINISH_ENDPOINT_UNSAFE");
            publishHoldTrajectory();
            return;
        }
        auto& stable_since = finish_active_->stable_since;
        const double speed = odom_vel_.norm();
        if (speed <= kBrakeStopSpeed && error <= kBrakeStopError)
        {
            if (!stable_since) stable_since = last_odom_stamp_;
            if ((last_odom_stamp_ - *stable_since).seconds() >= kBrakeDwell && now >= next_plan_attempt_ &&
                elapsed < old.duration_ + kBrakeRecoveryBudget)
            {
                if ((end_pt_ - reference).norm() <= goal_tolerance_ &&
                    (end_pt_ - odom_pos_).norm() <= goal_tolerance_)
                {
                    local_target_pt_ = end_pt_;
                    have_new_target_ = false;
                    finish_active_.reset();
                    return;
                }
                // Seed at the held reference, after validating the measured
                // state. Starting at measured p would step the position command.
                start_pt_ = reference;
                start_vel_.setZero();
                start_acc_.setZero();
                const int old_id = old.traj_id_;
                if (callReboundReplan(true, new_plan_failures_))
                {
                    new_plan_failures_ = 0;
                    replan_from_odom_ = false;
                    flag_escape_emergency_ = true;
                    publishSwarmTrajs(false);
                    RCLCPP_INFO(node_->get_logger(), "P2_RESUME_FROM_STOP old_id=%d new_id=%d error=%.3f speed=%.3f",
                        old_id, planner_manager_->local_data_.traj_id_, error, speed);
                    return;
                }
                next_plan_attempt_ = now + rclcpp::Duration::from_seconds(replan_retry_interval_);
                if (++new_plan_failures_ >= 3)
                {
                    RCLCPP_ERROR(node_->get_logger(), "EGO_GOAL_FAILED reason=no feasible trajectory from verified stop");
                    have_target_ = have_trigger_ = have_new_target_ = false;
                    changeFSMExecState(WAIT_TARGET, "P2_RESUME_NO_PATH");
                    return;
                }
            }
        }
        else stable_since.reset();
        if (elapsed >= old.duration_ + kBrakeRecoveryBudget)
        {
            RCLCPP_ERROR(node_->get_logger(), "EGO_GOAL_FAILED reason=handoff stop recovery timed out error=%.3f speed=%.3f",
                error, speed);
            if (stable_since && (last_odom_stamp_ - *stable_since).seconds() >= kBrakeDwell)
            {
                have_target_ = have_trigger_ = have_new_target_ = false;
                changeFSMExecState(WAIT_TARGET, "P2_RESUME_TIMEOUT_HOLD");
            }
            else
            {
                changeFSMExecState(EMERGENCY_STOP, "P2_RESUME_TIMEOUT");
                publishHoldTrajectory();
            }
        }
    }

    bool EGOReplanFSM::maintainSwitch()
    {
        if (!pending_switch_) return false;
        const auto now = node_->now();
        const double late = (now - pending_switch_->trajectory.start_time_).seconds();
        const bool authorized = pending_switch_->authorized;
        if (now < pending_switch_->request || late > switch_lateness_ ||
            (!pending_switch_->committed && late >= -switch_lateness_) ||
            !odometryFresh() || planner_manager_->grid_map_->cloudAgeSeconds() > prediction_map_age_)
        {
            recoverFailedSwitch("P2_DEADLINE_OR_STALE", authorized);
            return false;
        }
        return pending_switch_->committed;
    }

    bool EGOReplanFSM::schedulePredictedReplan()
    {
        if (!switch_pub_ || pending_switch_ || !odometryFresh()) return false;
        const auto snapshot_pos = odom_pos_;
        const auto snapshot_vel = odom_vel_;
        const auto snapshot_acc = odom_acc_;
        const auto odom_stamp = last_odom_stamp_;
        const auto map_generation = planner_manager_->grid_map_->generation();
        const auto goal_generation = goal_generation_;
        auto active_snapshot = planner_manager_->local_data_;
        const auto previous_id = active_snapshot.traj_id_;
        if (planner_manager_->grid_map_->cloudAgeSeconds() > prediction_map_age_) return false;
        const auto begin = std::chrono::steady_clock::now();
        const auto plan_start_ros = node_->now();
        const double lead = switch_lead_;
        const auto switch_time = plan_start_ros + rclcpp::Duration::from_seconds(lead);
        if ((switch_time - active_snapshot.start_time_).seconds() + switch_lateness_ > active_snapshot.duration_)
            return false;
        auto predicted = predictState({snapshot_pos, snapshot_vel, snapshot_acc}, odom_stamp.nanoseconds(),
            node_->now().nanoseconds(), switch_time.nanoseconds(), prediction_age_, prediction_horizon_,
            false);
        if (!predicted) return false;
        const double switch_elapsed = (switch_time - active_snapshot.start_time_).seconds();
        const double old_t = std::clamp(switch_elapsed, 0.0, active_snapshot.duration_);
        KinematicState old_reference{
            active_snapshot.position_traj_.evaluateDeBoorT(old_t),
            Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
        if (switch_elapsed < active_snapshot.duration_)
        {
            old_reference.v = active_snapshot.velocity_traj_.evaluateDeBoorT(old_t);
            old_reference.a = active_snapshot.acceleration_traj_.evaluateDeBoorT(old_t);
        }
        // Optimize from the boundary we actually intend to command. Fitting
        // from measured p/v and patching them afterwards can invalidate jerk
        // and collision checks. Measured prediction gates the handoff here
        // and is checked again before COMMIT and ACTIVATE.
        if ((old_reference.p - predicted->p).norm() > switch_position_error_ ||
            (old_reference.v - predicted->v).norm() > switch_velocity_error_)
            return false;
        const auto target = selectLocalTarget(old_reference.p);
        const auto fit = [&](bool from_polynomial) {
            return planner_manager_->reboundReplan(old_reference.p, old_reference.v, old_reference.a,
                target.position, target.velocity, from_polynomial, 0, old_t);
        };
        if (!fit(false))
        {
            // The old path is a poor seed precisely when it now has a new
            // collision. Try the deterministic polynomial initializer before
            // falling back to an immediate measured-state replacement.
            const double plan_age = (node_->now() - plan_start_ros).seconds();
            if (plan_age < 0.0 || plan_age >= lead - switch_lateness_ || !fit(true))
                return false;
        }
        const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
        const double planning_ros_sec = (node_->now() - plan_start_ros).seconds();
        if (!std::isfinite(planning_ros_sec) || planning_ros_sec < 0.0 ||
            planning_ros_sec > lead - switch_lateness_ ||
            map_generation != planner_manager_->grid_map_->generation() ||
            goal_generation != goal_generation_ || planner_manager_->local_data_.traj_id_ <= previous_id ||
            !odometryFresh())
        {
            RCLCPP_WARN(node_->get_logger(), "P2 plan over deadline or snapshot stale; preserve active trajectory");
            planner_manager_->local_data_ = active_snapshot;
            return false;
        }
        auto candidate = planner_manager_->local_data_;
        candidate.start_time_ = switch_time;
        {
            const auto incoming = splineBoundary(candidate.position_traj_, 0.0);
            const bool direct = matchesBoundary(incoming, old_reference);
            if (!direct)
            {
                auto bridge = withContinuousStart(candidate.position_traj_, old_reference);
                if (!bridge || !planner_manager_->validateCandidate(*bridge))
                {
                    RCLCPP_WARN(node_->get_logger(),
                        "EGO_C2 id=%d rejected bridge dp=%.9f dv=%.9f da=%.9f reason=%s",
                        candidate.traj_id_, (incoming.p - old_reference.p).norm(),
                        (incoming.v - old_reference.v).norm(), (incoming.a - old_reference.a).norm(),
                        bridge ? "dynamics_or_occupancy" : "boundary_fit");
                    planner_manager_->local_data_ = active_snapshot;
                    return false;
                }
                candidate.position_traj_ = std::move(*bridge);
                candidate.velocity_traj_ = candidate.position_traj_.getDerivative();
                candidate.acceleration_traj_ = candidate.velocity_traj_.getDerivative();
                candidate.start_pos_ = old_reference.p;
            }
            RCLCPP_INFO(node_->get_logger(), "EGO_C2 id=%d mode=%s dp=%.9f dv=%.9f da=%.9f",
                candidate.traj_id_, direct ? "direct" : "cubic_bridge", (incoming.p - old_reference.p).norm(),
                (incoming.v - old_reference.v).norm(), (incoming.a - old_reference.a).norm());
        }
        if (!planner_manager_->collisionFreeWindow(candidate.position_traj_, 0.0, std::min(candidate.duration_, lead)) ||
            planner_manager_->grid_map_->cloudAgeSeconds() > prediction_map_age_)
        {
            planner_manager_->local_data_ = active_snapshot;
            return false;
        }
        pending_switch_ = PendingSwitch{candidate, target, previous_id, goal_generation, false, false, false, plan_start_ros};
        planner_manager_->local_data_ = active_snapshot;
        traj_utils::msg::TrajectorySwitch offer;
        offer.action = traj_utils::msg::TrajectorySwitch::OFFER;
        offer.previous_id = previous_id;
        offer.trajectory = trajectoryMessage(candidate);
        switch_pub_->publish(offer);
        finish_active_.reset();
        changeFSMExecState(EXEC_TRAJ, "P2_OFFER");
        RCLCPP_INFO(node_->get_logger(),
            "P2_OFFER old_id=%d candidate_id=%d odom_stamp=%.9f plan_start_ros=%.9f plan_finish_ros=%.9f "
            "planning_ros_sec=%.6f planning_steady_ms=%.3f switch_ros=%.9f lead_sec=%.3f continuous=1",
            previous_id, candidate.traj_id_, odom_stamp.seconds(), plan_start_ros.seconds(), node_->now().seconds(),
            planning_ros_sec, elapsed * 1000.0, switch_time.seconds(), lead);
        return true;
    }

    void EGOReplanFSM::publishLocalTrajectory()
    {
        finish_active_.reset();
        cancelSwitch();
        auto& trajectory = planner_manager_->local_data_;
        bspline_pub_->publish(trajectoryMessage(trajectory));
    }

    void EGOReplanFSM::escalateBrakeFailure(const char* reason)
    {
        if (planner_fault_) return;
        planner_fault_ = true;
        braking_ = false;
        have_target_ = have_trigger_ = have_new_target_ = false;
        enable_fail_safe_ = false;
        pending_waypoint_.reset();
        cancelSwitch();
        RCLCPP_ERROR(node_->get_logger(), "EGO_BRAKE_FAILED reason=%s", reason);
        brake_failure_pub_->publish(std_msgs::msg::Empty{});
        changeFSMExecState(WAIT_TARGET, "BRAKE_FAILED");
    }

    bool EGOReplanFSM::tryBrake()
    {
        if (planner_fault_ || braking_) return true;
        if (!odometryFresh() || planner_manager_->grid_map_->cloudAgeSeconds() > prediction_map_age_)
        {
            escalateBrakeFailure("stale odometry or map");
            return true;
        }
        if (odom_vel_.norm() <= 0.15 && planner_manager_->grid_map_->inflatedBoxFree(odom_pos_, odom_pos_, true))
        {
            RCLCPP_WARN(node_->get_logger(),
                "No brake spline required: vehicle is nearly stationary at a verified free hover point");
            return false;
        }
        const auto now = node_->now();
        const auto actual = predictState({odom_pos_, odom_vel_, odom_acc_}, last_odom_stamp_.nanoseconds(),
            now.nanoseconds(), now.nanoseconds(), prediction_age_, prediction_horizon_, acceleration_valid_);
        if (!actual || !planner_manager_->planBrake(actual->p, actual->v, actual->a))
        {
            escalateBrakeFailure("no verified stopping trajectory");
            return true;
        }
        auto& brake = planner_manager_->local_data_;
        RCLCPP_WARN(node_->get_logger(), "EGO_BRAKE id=%d duration=%.3f distance=%.3f acceleration_estimated=%d",
            brake.traj_id_, brake.duration_,
            (brake.position_traj_.evaluateDeBoorT(brake.duration_) - actual->p).norm(), acceleration_valid_);
        have_target_ = have_trigger_ = have_new_target_ = false;
        enable_fail_safe_ = false;
        braking_ = true;
        brake_stable_stamp_.reset();
        publishLocalTrajectory();
        changeFSMExecState(EMERGENCY_STOP, "VALIDATED_BRAKE");
        return true;
    }

    void EGOReplanFSM::publishHoldTrajectory()
    {
        finish_active_.reset();
        cancelSwitch();
        if (tryBrake()) return;
        if (!have_odom_ || !odom_pos_.allFinite()) {
            return;
        }
        planner_manager_->EmergencyStop(odom_pos_);
        RCLCPP_WARN(node_->get_logger(),
            "EGO_SAFE_HOLD id=%d position=[%.3f,%.3f,%.3f] speed=%.3f ros_sec=%.6f",
            planner_manager_->local_data_.traj_id_, odom_pos_.x(), odom_pos_.y(), odom_pos_.z(),
            odom_vel_.norm(), node_->now().seconds());
        bspline_pub_->publish(trajectoryMessage(planner_manager_->local_data_));
        have_target_ = false;
        have_new_target_ = false;
        replan_from_odom_ = false;
        enable_fail_safe_ = false;
        flag_escape_emergency_ = true;
        changeFSMExecState(WAIT_TARGET, "SAFE_HOLD");
    }

    void EGOReplanFSM::publishSwarmTrajs(bool startup_pub)
    {
        auto info = &planner_manager_->local_data_;

        traj_utils::msg::Bspline bspline;
        bspline.order = 3;
        bspline.start_time = info->start_time_;
        bspline.drone_id = planner_manager_->pp_.drone_id;
        bspline.traj_id = info->traj_id_;

        Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
        bspline.pos_pts.reserve(pos_pts.cols());
        for (int i = 0; i < pos_pts.cols(); ++i)
        {
            geometry_msgs::msg::Point pt;
            pt.x = pos_pts(0, i);
            pt.y = pos_pts(1, i);
            pt.z = pos_pts(2, i);
            bspline.pos_pts.push_back(pt);
        }

        Eigen::VectorXd knots = info->position_traj_.getKnot();

        bspline.knots.reserve(knots.rows());
        for (int i = 0; i < knots.rows(); ++i)
        {
            bspline.knots.push_back(knots(i));
        }

        if (startup_pub)
        {
            multi_bspline_msgs_buf_.drone_id_from = planner_manager_->pp_.drone_id; // zx-todo
            if (static_cast<int>(multi_bspline_msgs_buf_.traj.size()) == planner_manager_->pp_.drone_id + 1)
            {
                multi_bspline_msgs_buf_.traj.back() = bspline;
            }
            else if (static_cast<int>(multi_bspline_msgs_buf_.traj.size()) == planner_manager_->pp_.drone_id)
            {
                multi_bspline_msgs_buf_.traj.push_back(bspline);
            }
            else
            {
                RCLCPP_ERROR(node_->get_logger(), "Wrong traj nums and drone_id pair!!! traj.size()=%d, drone_id=%d",
                             static_cast<int>(multi_bspline_msgs_buf_.traj.size()), planner_manager_->pp_.drone_id);
                // return plan_and_refine_success;
            }
            swarm_trajs_pub_->publish(multi_bspline_msgs_buf_);
        }

        broadcast_bspline_pub_->publish(bspline);
    }

    bool EGOReplanFSM::callEmergencyStop(Eigen::Vector3d stop_pos)
    {
        cancelSwitch();
        if (emergency_pub_)
        {
            emergency_pub_->publish(std_msgs::msg::Empty{});
        }
        planner_manager_->EmergencyStop(stop_pos);

        auto info = &planner_manager_->local_data_;

        /* publish traj */
        traj_utils::msg::Bspline bspline;
        bspline.order = 3;
        bspline.start_time = info->start_time_;
        bspline.traj_id = info->traj_id_;

        Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
        bspline.pos_pts.reserve(pos_pts.cols());
        for (int i = 0; i < pos_pts.cols(); ++i)
        {
            geometry_msgs::msg::Point pt;
            pt.x = pos_pts(0, i);
            pt.y = pos_pts(1, i);
            pt.z = pos_pts(2, i);
            bspline.pos_pts.push_back(pt);
        }

        Eigen::VectorXd knots = info->position_traj_.getKnot();
        bspline.knots.reserve(knots.rows());
        for (int i = 0; i < knots.rows(); ++i)
        {
            bspline.knots.push_back(knots(i));
        }

        bspline_pub_->publish(bspline);

        return true;
    }

    EGOReplanFSM::LocalTarget EGOReplanFSM::selectLocalTarget(const Eigen::Vector3d& start) const
    {
        auto& global = planner_manager_->global_data_;
        const auto& limits = planner_manager_->pp_;
        const double duration = global.global_duration_;
        const double progress = global.last_progress_time_;
        if (!std::isfinite(planning_horizen_) || planning_horizen_ <= 0.0 ||
            !std::isfinite(limits.max_vel_) || limits.max_vel_ <= 0.0 ||
            !std::isfinite(duration) || duration <= 0.0)
        {
            return {end_pt_, Eigen::Vector3d::Zero(), progress};
        }

        const double sample_step = std::min(
            planning_horizen_ / (20.0 * limits.max_vel_),
            0.5 * planner_manager_->grid_map_->getResolution() / limits.max_vel_);
        if (!std::isfinite(sample_step) || sample_step <= 0.0) return {start, Eigen::Vector3d::Zero(), progress};

        std::vector<LocalTargetSample> samples;
        samples.reserve(static_cast<std::size_t>(std::ceil((duration - progress) / sample_step)) + 1);
        for (double t = progress; t < duration; t += sample_step)
            samples.push_back({global.global_traj_.evaluate(t), global.global_traj_.evaluateVel(t), t});
        samples.push_back({global.global_traj_.evaluate(duration), global.global_traj_.evaluateVel(duration), duration});

        const double braking_distance = limits.max_vel_ * limits.max_vel_ / (2.0 * limits.max_acc_);
        const auto selected = selectSafeLocalTarget(samples, start, planning_horizen_, braking_distance,
            [this](const Eigen::Vector3d& point) {
                return !planner_manager_->grid_map_->isInMap(point) ||
                       planner_manager_->grid_map_->getInflateOccupancy(point) != 0;
            });
        if (!selected)
        {
            RCLCPP_WARN(node_->get_logger(), "No collision-free global-reference sample inside local horizon");
            return {start, Eigen::Vector3d::Zero(), progress};
        }
        if (selected->stop_before_obstacle)
            RCLCPP_INFO(node_->get_logger(),
                        "Local target stops before occupied global-reference section at progress=%.3f",
                        selected->sample.progress);
        return {selected->sample.position, selected->sample.velocity, selected->sample.progress};
    }

    void EGOReplanFSM::useLocalTarget(const LocalTarget& target)
    {
        local_target_pt_ = target.position;
        planner_manager_->global_data_.last_progress_time_ = target.progress;
    }
} // namespace ego_planner
