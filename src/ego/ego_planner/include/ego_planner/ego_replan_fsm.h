#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <iostream>
#include "nav_msgs/msg/path.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include <vector>
#include "visualization_msgs/msg/marker.hpp"

#include "bspline_opt/bspline_optimizer.h"
#include "plan_env/grid_map.h"
#include "traj_utils/msg/bspline.hpp"
#include "traj_utils/msg/trajectory_switch.hpp"
#include "traj_utils/msg/trajectory_switch_status.hpp"
#include "ego_planner/replan_prediction.h"
#include "traj_utils/msg/multi_bsplines.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "ego_planner/planner_manager.h"
#include "traj_utils/planning_visualization.h"

using std::vector;

namespace ego_planner
{
    class EGOReplanFSM
    {
        /* ---------- flag ---------- */
        enum FSM_EXEC_STATE
        {
            INIT,
            WAIT_TARGET,
            GEN_NEW_TRAJ,
            REPLAN_TRAJ,
            EXEC_TRAJ,
            EMERGENCY_STOP,
            SEQUENTIAL_START
        };

        enum TARGET_TYPE
        {
            MANUAL_TARGET = 1,
            PRESET_TARGET = 2,
            REFENCE_PATH = 3
        };

        /* planning utils */
        EGOPlannerManager::Ptr planner_manager_;
        PlanningVisualization::Ptr visualization_;
        traj_utils::msg::MultiBsplines multi_bspline_msgs_buf_;

        /* parameters */
        int target_type_; // 1 mannual select, 2 hard code
        double no_replan_thresh_, replan_thresh_, goal_tolerance_, goal_speed_tolerance_, goal_stable_duration_;
        std::optional<rclcpp::Time> terminal_started_, terminal_quiet_since_, next_normal_plan_;
        rclcpp::Time goal_stable_since_;
        bool goal_stability_started_{false};
        double replan_retry_interval_{0.25};
        double odom_timeout_sec_{0.5};
        double odom_max_speed_mps_{5.0};
        double odom_position_jump_slack_m_{0.35};
        double waypoints_[50][3];
        int waypoint_num_, wp_id_;
        bool replan_from_odom_{false};
        double planning_horizen_;
        double emergency_time_;
        bool flag_realworld_experiment_;
        bool enable_fail_safe_;
        bool wait_for_stable_px4_{false};
        bool px4_stable_seen_{false};
        std::shared_ptr<const geometry_msgs::msg::PoseStamped> pending_waypoint_;

        struct LocalTarget
        {
            Eigen::Vector3d position, velocity;
            double progress;
        };

        struct PendingSwitch
        {
            LocalTrajData trajectory;
            LocalTarget target;
            int previous_id;
            uint64_t goal_generation;
            bool committed{false}, authorized{false}, preparation_measured{false};
            rclcpp::Time request;
        };
        std::optional<PendingSwitch> pending_switch_;
        rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr capability_lock_;
        std::optional<rclcpp::Time> last_fsm_clock_;
        bool braking_{false};
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr brake_failure_pub_;
        std::optional<rclcpp::Time> brake_stable_stamp_;
        bool planner_fault_{false};
        bool tryBrake();
        void escalateBrakeFailure(const char* reason);
        bool acceleration_valid_{false};
        double switch_lead_, switch_lateness_, prediction_age_, prediction_horizon_, prediction_map_age_;
        double switch_position_error_, switch_velocity_error_;
        uint64_t goal_generation_{0};
        rclcpp::Publisher<traj_utils::msg::TrajectorySwitch>::SharedPtr switch_pub_;
        rclcpp::Subscription<traj_utils::msg::TrajectorySwitchStatus>::SharedPtr switch_status_sub_;
        bool schedulePredictedReplan();
        bool maintainSwitch();
        void recoverFailedSwitch(const char* reason, bool activation_uncertain);
        struct FinishActiveTrajectory
        {
            std::optional<rclcpp::Time> stable_since;
        };
        std::optional<FinishActiveTrajectory> finish_active_;
        void resumeAfterActiveStop(LocalTrajData& old, double elapsed, const Eigen::Vector3d& reference);
        void cancelSwitch();
        void switchStatus(const traj_utils::msg::TrajectorySwitchStatus& msg);
        traj_utils::msg::Bspline trajectoryMessage(LocalTrajData& trajectory) const;

        /* planning data */
        bool have_trigger_, have_target_, have_odom_, have_new_target_, have_recv_pre_agent_;
        FSM_EXEC_STATE exec_state_;

        Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
        Eigen::Quaterniond odom_orient_;
        Eigen::Vector3d last_odom_pos_;
        rclcpp::Time last_odom_stamp_{0, 0, RCL_ROS_TIME};
        rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};

        Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
        Eigen::Vector3d end_pt_, end_vel_; // goal state
        Eigen::Vector3d local_target_pt_; // active local target
        std::vector<Eigen::Vector3d> wps_;
        int current_wp_;

        bool flag_escape_emergency_;
        int terminal_recovery_attempts_{0};
        int new_plan_failures_{0};
        void deferInitialPlan();

        /* ROS utils */
        rclcpp::Node::SharedPtr node_;
        rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;
        rclcpp::Time next_plan_attempt_;

        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr waypoint_sub_;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
        rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr emergency_sub_;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr px4_status_sub_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr takeoff_ready_sub_;
        rclcpp::Subscription<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_sub_;
        rclcpp::Subscription<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_sub_;
        rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr trigger_sub_;

        rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr bspline_pub_;
        rclcpp::Publisher<traj_utils::msg::MultiBsplines>::SharedPtr swarm_trajs_pub_;
        rclcpp::Publisher<traj_utils::msg::Bspline>::SharedPtr broadcast_bspline_pub_;
        rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr emergency_pub_;

        /* helper functions */
        bool callReboundReplan(bool flag_use_poly_init, int seed_variant = 0);
        bool callEmergencyStop(Eigen::Vector3d stop_pos); // front-end and back-end method
        bool planFromGlobalTraj(int trial_times = 1);
        bool planFromCurrentTraj(int trial_times = 1);
        // Publish a collision-free hold at the current estimate when a new
        // trajectory cannot be validated. This keeps PX4Ctrl in a controlled
        // hover and waits for a fresh goal instead of executing stale points.
        void publishHoldTrajectory();

        void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);

        void readGivenWps();
        void planNextWaypoint(Eigen::Vector3d next_wp);
        LocalTarget selectLocalTarget(const Eigen::Vector3d& start) const;
        void useLocalTarget(const LocalTarget& target);

        /* ROS functions */
        void execFSMCallback();
        void checkCollisionCallback();
        void waypointCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg);
        void px4StatusCallback(const std::shared_ptr<const std_msgs::msg::String>& msg);
        void triggerCallback(const std::shared_ptr<const geometry_msgs::msg::PoseStamped>& msg);
        void odometryCallback(const std::shared_ptr<const nav_msgs::msg::Odometry>& msg);
        void externalEmergencyCallback(const std::shared_ptr<const std_msgs::msg::Empty>& msg);
        void swarmTrajsCallback(const std::shared_ptr<const traj_utils::msg::MultiBsplines>& msg);
        void BroadcastBsplineCallback(const std::shared_ptr<const traj_utils::msg::Bspline>& msg);

        bool checkCollision();
        bool odometryFresh() const;
        bool tryShortGoalTrajectory();
        void publishLocalTrajectory();
        void publishSwarmTrajs(bool startup_pub);

    public:
        EGOReplanFSM() = default;

        ~EGOReplanFSM() = default;

        void init(rclcpp::Node::SharedPtr& node);

        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    };
} // namespace ego_planner

#endif
