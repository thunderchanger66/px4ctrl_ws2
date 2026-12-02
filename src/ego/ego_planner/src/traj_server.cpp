#include "bspline_opt/uniform_bspline.h"
#include "traj_utils/msg/bspline.hpp"
#include "traj_utils/msg/trajectory_switch.hpp"
#include "traj_utils/msg/trajectory_switch_status.hpp"
#include "quadrotor_msgs/msg/position_command.hpp"
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr active_path_pub;
rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr active_marker_pub;
rclcpp::Publisher<quadrotor_msgs::msg::PositionCommand>::SharedPtr pos_cmd_pub;
rclcpp::Publisher<traj_utils::msg::TrajectorySwitchStatus>::SharedPtr switch_status_pub;
struct PendingTrajectory { std::vector<ego_planner::UniformBspline> traj; double duration; rclcpp::Time start; int id; };
using Switch = traj_utils::msg::TrajectorySwitch;
using Status = traj_utils::msg::TrajectorySwitchStatus;
enum class Phase { offered, committed, due };
struct Transaction { PendingTrajectory candidate; int64_t previous; Phase phase; };
std::optional<Transaction> transaction;
std::optional<rclcpp::Time> observed_clock;
int64_t last_offer_id = 0;
int64_t last_activated_from = -1;
std::optional<rclcpp::Time> activated_at;
bool first_output = false;
double max_lateness = 0.04;
void trajectorySwitchCallback(const traj_utils::msg::TrajectorySwitch::SharedPtr msg);
bool observeClock(const rclcpp::Time& now);

quadrotor_msgs::msg::PositionCommand cmd;

using ego_planner::UniformBspline;

bool receive_traj_ = false;
vector<UniformBspline> traj_;
double traj_duration_{0.0};
rclcpp::Time start_time_;
rclcpp::Clock::SharedPtr trajectory_clock_;
std::string planning_frame_;
int traj_id_{0};
bool have_last_command_time_{false};
rclcpp::Time last_command_time_;

// yaw control
double last_yaw_{0.0};
double time_forward_{1.0};
bool hold_auto_yaw_{false};

PendingTrajectory decodeTrajectory(const traj_utils::msg::Bspline& msg)
{
    constexpr size_t order = 3;
    const auto count = msg.pos_pts.size();
    if (msg.order != static_cast<int>(order) || count < order + 1 || count > 2048 ||
        msg.knots.size() != count + order + 1 ||
        !std::is_sorted(msg.knots.begin(), msg.knots.end()) ||
        !std::all_of(msg.knots.begin(), msg.knots.end(), [](double knot) { return std::isfinite(knot); }) ||
        msg.traj_id < 0 || msg.traj_id > std::numeric_limits<int>::max())
        throw std::invalid_argument("malformed B-spline knots, order or id");

    for (size_t i = 0; i + 1 < count; ++i)
    {
        if (msg.knots[i + order + 1] <= msg.knots[i + 1] ||
            (i + 2 < count && msg.knots[i + order + 1] <= msg.knots[i + 2]) ||
            (i + 3 < count && msg.knots[i + order + 1] <= msg.knots[i + 3]))
            throw std::invalid_argument("degenerate derivative knot span");
    }
    const rclcpp::Time start(msg.start_time, trajectory_clock_->get_clock_type());
    if (start.nanoseconds() <= 0) throw std::invalid_argument("invalid B-spline start time");

    Eigen::MatrixXd points(3, count);
    for (size_t i = 0; i < count; ++i)
        points.col(i) << msg.pos_pts[i].x, msg.pos_pts[i].y, msg.pos_pts[i].z;
    if (!points.allFinite()) throw std::invalid_argument("non-finite B-spline control points");

    const Eigen::Map<const Eigen::VectorXd> knots(msg.knots.data(), msg.knots.size());
    UniformBspline position(points, msg.order, 0.1);
    position.setKnot(knots);
    const double duration = position.getTimeSum();
    if (!std::isfinite(duration) || duration < 0.001 || duration > 180.0)
        throw std::invalid_argument("invalid B-spline duration");
    auto velocity = position.getDerivative();
    auto acceleration = velocity.getDerivative();
    auto jerk = acceleration.getDerivative();
    if (!velocity.getControlPoint().allFinite() || !acceleration.getControlPoint().allFinite() ||
        !jerk.getControlPoint().allFinite())
        throw std::invalid_argument("non-finite B-spline derivatives");
    return {{std::move(position), std::move(velocity), std::move(acceleration)},
            duration, start, static_cast<int>(msg.traj_id)};
}

std::optional<std::pair<rclcpp::Time, double>> measured_yaw;

void setActiveTrajectory(PendingTrajectory trajectory)
{
    const auto now = trajectory_clock_->now();
    if (!receive_traj_ && measured_yaw) {
        const double age = (now - measured_yaw->first).seconds();
        if (age >= -0.05 && age <= 0.25) last_yaw_ = measured_yaw->second;
    }
    // Reversing heading for a small correction can disturb an otherwise
    // settled hover. The control polygon bounds the whole spline, including
    // detours that cannot be detected from the endpoint distance alone.
    const auto controls = trajectory.traj.front().getControlPoint();
    const auto horizontal = controls.topRows<2>();
    hold_auto_yaw_ = (horizontal.colwise() - horizontal.col(0)).colwise().norm().maxCoeff() <= 0.30;
    traj_ = std::move(trajectory.traj);
    traj_duration_ = trajectory.duration;
    start_time_ = trajectory.start;
    traj_id_ = trajectory.id;
    first_output = true;
    receive_traj_ = true;
}

void bsplineCallback(const traj_utils::msg::Bspline::SharedPtr msg)
{
    const auto now = trajectory_clock_->now();
    if (!msg || !observeClock(now) || msg->traj_id <= traj_id_) return;
    try
    {
        setActiveTrajectory(decodeTrajectory(*msg));
        // An immediate trajectory (including an emergency hold) supersedes
        // any unactivated candidate, even if a late ACTIVATE is in flight.
        transaction.reset();
        activated_at.reset();
        RCLCPP_INFO(rclcpp::get_logger("traj_server"),
            "EGO_TRAJECTORY_ACCEPTED traj_id=%d frame=%s start_ros_sec=%.9f "
            "start_delay_ros_sec=%.6f duration_sec=%.3f control_points=%zu",
            traj_id_, planning_frame_.c_str(), start_time_.seconds(),
            (start_time_ - trajectory_clock_->now()).seconds(), traj_duration_, msg->pos_pts.size());
    }
    catch (const std::exception& error)
    {
        RCLCPP_WARN(rclcpp::get_logger("traj_server"), "Ignoring B-spline: %s", error.what());
    }
}

void publishActivePath(const rclcpp::Time& now, bool clear = false)
{
    nav_msgs::msg::Path path;
    path.header.frame_id = planning_frame_;
    path.header.stamp = now;
    if (!clear) {
        const double elapsed = std::clamp((now - start_time_).seconds(), 0.0, traj_duration_);
        const int segments = std::clamp(static_cast<int>(std::ceil((traj_duration_ - elapsed) / 0.035)), 1, 2000);
        path.poses.reserve(static_cast<size_t>(segments + 1));
        for (int i = 0; i <= segments; ++i) {
            const double t = elapsed + (traj_duration_ - elapsed) * i / segments;
            const Eigen::Vector3d p = traj_[0].evaluateDeBoorT(t);
            auto& pose = path.poses.emplace_back();
            pose.header = path.header;
            pose.pose.position.x = p.x();
            pose.pose.position.y = p.y();
            pose.pose.position.z = p.z();
            pose.pose.orientation.w = 1.0;
        }
    }
    // Keep the original RViz red line and topic. Use the executed curve as
    // its source, never the optimizer's rejected or pending control polygon.
    visualization_msgs::msg::Marker marker;
    marker.header = path.header;
    marker.id = 1000;
    marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    marker.action = clear ? visualization_msgs::msg::Marker::DELETE : visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.075;
    marker.color.r = marker.color.a = 1.0;
    marker.points.reserve(path.poses.size());
    for (const auto& pose : path.poses) marker.points.push_back(pose.pose.position);
    active_path_pub->publish(path);
    active_marker_pub->publish(marker);
}

std::pair<double, double> calculate_yaw(double t_cur, const Eigen::Vector3d& pos, double dt)
{
    constexpr double PI = 3.14159265358979323846;
    constexpr double YAW_DOT_MAX_PER_SEC = PI;
    Eigen::Vector3d dir = t_cur + time_forward_ <= traj_duration_
                              ? traj_[0].evaluateDeBoorT(t_cur + time_forward_) - pos
                              : traj_[0].evaluateDeBoorT(traj_duration_) - pos;
    const double desired_yaw = std::hypot(dir.x(), dir.y()) > 0.1 ?
        std::atan2(dir.y(), dir.x()) : last_yaw_;
    const double yaw_error = std::atan2(std::sin(desired_yaw - last_yaw_),
                                        std::cos(desired_yaw - last_yaw_));
    const double yaw_step = std::clamp(yaw_error, -YAW_DOT_MAX_PER_SEC * dt,
                                       YAW_DOT_MAX_PER_SEC * dt);
    const double yaw = std::atan2(std::sin(last_yaw_ + yaw_step),
                                  std::cos(last_yaw_ + yaw_step));
    const double yawdot = yaw_step / dt;
    last_yaw_ = yaw;
    return {yaw, yawdot};
}

void emitStatus(uint8_t state, int64_t id, const rclcpp::Time& now, const char* reason)
{
    Status status;
    status.state = state;
    status.trajectory_id = id;
    status.stamp = now;
    status.reason = reason;
    switch_status_pub->publish(status);
}

bool observeClock(const rclcpp::Time& now)
{
    if (observed_clock && now < *observed_clock)
    {
        if (transaction)
            emitStatus(Status::REJECTED, transaction->candidate.id, now, "ROS clock went backwards");
        transaction.reset();
        activated_at.reset();
        receive_traj_ = false;
        measured_yaw.reset();
        publishActivePath(now, true);
        have_last_command_time_ = false;
        RCLCPP_ERROR(rclcpp::get_logger("traj_server"), "ROS clock went backwards; suppressing old references");
    }
    observed_clock = now;
    return now.nanoseconds() > 0;
}

void trajectorySwitchCallback(const Switch::SharedPtr msg)
{
    if (!msg) return;
    const auto now = trajectory_clock_->now();
    if (!observeClock(now)) return;
    const auto id = msg->trajectory.traj_id;
    const auto reply = [id, &now](uint8_t state, const char* reason) { emitStatus(state, id, now, reason); };
    const bool matching = transaction && id == transaction->candidate.id && msg->previous_id == transaction->previous;
    if (msg->action == Switch::CANCEL)
    {
        if (matching) {
            transaction.reset();
            reply(Status::REJECTED, "cancelled before activation");
        }
        return;
    }
    if (msg->action == Switch::OFFER)
    {
        if (matching) {
            // The first payload is immutable. Replays do not replace it.
            if (transaction->phase == Phase::offered) reply(Status::READY, "duplicate offer");
            return;
        }
        if (transaction || !receive_traj_ || msg->previous_id != traj_id_ || id <= std::max<int64_t>(traj_id_, last_offer_id))
        {
            reply(Status::REJECTED, "busy or stale base/candidate id");
            return;
        }
        try
        {
            auto candidate = decodeTrajectory(msg->trajectory);
            if (candidate.start <= now) throw std::invalid_argument("non-future start");
            last_offer_id = id;
            transaction = Transaction{std::move(candidate), msg->previous_id, Phase::offered};
            reply(Status::READY, "candidate validated; awaiting commit");
        }
        catch (const std::exception& error) { reply(Status::REJECTED, error.what()); }
        return;
    }
    if (msg->action == Switch::ACTIVATE && activated_at && id == traj_id_ && msg->previous_id == last_activated_from)
    {
        emitStatus(Status::ACTIVE, id, *activated_at, "duplicate activation");
        return;
    }
    if (!matching || !receive_traj_ || traj_id_ != msg->previous_id) {
        reply(Status::REJECTED, "activation id or timing mismatch");
        return;
    }
    if (msg->action == Switch::COMMIT && transaction->phase == Phase::due)
    {
        reply(Status::COMMITTED, "duplicate commit after due");
        return;
    }
    if (msg->action == Switch::COMMIT && now < transaction->candidate.start)
    {
        transaction->phase = Phase::committed;
        reply(Status::COMMITTED, "old trajectory remains active");
    }
    else if (msg->action == Switch::ACTIVATE && transaction->phase == Phase::due &&
             now >= transaction->candidate.start && (now - transaction->candidate.start).seconds() <= max_lateness)
    {
        last_activated_from = msg->previous_id;
        setActiveTrajectory(std::move(transaction->candidate));
        transaction.reset();
        activated_at = now;
        reply(Status::ACTIVE, "activated on original time axis");
        RCLCPP_INFO(rclcpp::get_logger("traj_server"),
            "EGO_SWITCH id=%d t_s=%.9f t_active=%.9f", traj_id_, start_time_.seconds(), now.seconds());
    }
    else
    {
        transaction.reset();
        reply(Status::REJECTED, "invalid transition or deadline missed");
    }
}

void cmdCallback()
{
    const auto time_now = trajectory_clock_->now();
    if (!observeClock(time_now)) return;
    if (transaction)
    {
        const double late = (time_now - transaction->candidate.start).seconds();
        const auto id = transaction->candidate.id;
        if (late > max_lateness || (late >= 0.0 && transaction->phase == Phase::offered))
        {
            transaction.reset();
            emitStatus(Status::REJECTED, id, time_now, "activation validation deadline missed");
        }
        else if (late >= 0.0 && transaction->phase == Phase::committed)
        {
            transaction->phase = Phase::due;
            emitStatus(Status::DUE, id, time_now, "scheduled time reached");
        }
    }
    if (!receive_traj_) return;
    const double t_cur = (time_now - start_time_).seconds();

    Eigen::Vector3d pos(Eigen::Vector3d::Zero()), vel(Eigen::Vector3d::Zero()), acc(Eigen::Vector3d::Zero());
    std::pair<double, double> yaw_yawdot(0, 0);

    if (!have_last_command_time_)
    {
        last_command_time_ = time_now - rclcpp::Duration::from_seconds(0.01);
        have_last_command_time_ = true;
    }
    if (time_now < last_command_time_)
    {
        last_command_time_ = time_now;
            return;
    }
    const double dt = (time_now - last_command_time_).seconds();
    if (!std::isfinite(dt) || dt <= 0.0)
        return;
    if (t_cur < traj_duration_ && t_cur >= 0.0)
    {
        pos = traj_[0].evaluateDeBoorT(t_cur);
        vel = traj_[1].evaluateDeBoorT(t_cur);
        acc = traj_[2].evaluateDeBoorT(t_cur);

        yaw_yawdot = hold_auto_yaw_ ? std::make_pair(last_yaw_, 0.0) : calculate_yaw(t_cur, pos, dt);

    }
    else if (t_cur >= traj_duration_)
    {
        /* hover when finish traj_ */
        pos = traj_[0].evaluateDeBoorT(traj_duration_);
        vel.setZero();
        acc.setZero();

        yaw_yawdot.first = last_yaw_;
        yaw_yawdot.second = 0;

    }
    else
    {
        // Do not publish a zero reference before the trajectory begins.
        last_command_time_ = time_now;
        return;
    }
    if (!pos.allFinite() || !vel.allFinite() || !acc.allFinite() ||
        !std::isfinite(yaw_yawdot.first) || !std::isfinite(yaw_yawdot.second))
    {
        RCLCPP_ERROR_THROTTLE(rclcpp::get_logger("traj_server"), *trajectory_clock_, 2000,
                              "Suppressing non-finite trajectory command");
        return;
    }
    last_command_time_ = time_now;

    cmd.header.stamp = time_now;
    cmd.header.frame_id = planning_frame_;
    cmd.trajectory_flag = quadrotor_msgs::msg::PositionCommand::TRAJECTORY_STATUS_READY;
    cmd.trajectory_id = traj_id_;

    cmd.position.x = pos(0);
    cmd.position.y = pos(1);
    cmd.position.z = pos(2);

    cmd.velocity.x = vel(0);
    cmd.velocity.y = vel(1);
    cmd.velocity.z = vel(2);

    cmd.acceleration.x = acc(0);
    cmd.acceleration.y = acc(1);
    cmd.acceleration.z = acc(2);

    cmd.yaw = yaw_yawdot.first;
    cmd.yaw_dot = yaw_yawdot.second;

    pos_cmd_pub->publish(cmd);
    if (first_output) {
        first_output = false;
        publishActivePath(time_now);
        RCLCPP_INFO(rclcpp::get_logger("traj_server"),
            "EGO_FIRST_OUTPUT id=%d t_s=%.9f t_first=%.9f", traj_id_, start_time_.seconds(), time_now.seconds());
    }
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto node = rclcpp::Node::make_shared("traj_server");
    trajectory_clock_ = node->get_clock();
    planning_frame_ = node->declare_parameter<std::string>("planning_frame", "world");

    active_path_pub = node->create_publisher<nav_msgs::msg::Path>(
        "planning/active_path", rclcpp::QoS(1).transient_local());
    active_marker_pub = node->create_publisher<visualization_msgs::msg::Marker>(
        "planning/active_marker", rclcpp::QoS(1).transient_local());
    auto yaw_sub = node->create_subscription<nav_msgs::msg::Odometry>(
        "odom_world", rclcpp::SensorDataQoS(), [](const nav_msgs::msg::Odometry& msg) {
            if (msg.header.frame_id != planning_frame_) return;
            const auto& q = msg.pose.pose.orientation;
            const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
            if (!std::isfinite(norm2) || norm2 < 1e-8) return;
            const double yaw = std::atan2(2.0 * (q.w*q.z + q.x*q.y), norm2 - 2.0*(q.y*q.y + q.z*q.z));
            const rclcpp::Time stamp(msg.header.stamp, trajectory_clock_->get_clock_type());
            if (!measured_yaw || stamp > measured_yaw->first) measured_yaw.emplace(stamp, yaw);
        });

    auto bspline_sub = node->create_subscription<traj_utils::msg::Bspline>(
        "planning/bspline",
        10,
        bsplineCallback);

    pos_cmd_pub = node->create_publisher<quadrotor_msgs::msg::PositionCommand>(
        "/position_cmd",
        50);

    // Use the node/ROS clock because trajectory time is based on /clock when
    // running Gazebo with use_sim_time=true.  A wall timer publishes many
    // duplicate samples when the GUI lowers the simulation real-time factor.
    max_lateness = node->declare_parameter("replan/max_switch_lateness_sec", 0.04);
    if (!std::isfinite(max_lateness) || max_lateness <= 0.0 || max_lateness > 0.15)
        throw std::invalid_argument("invalid replan/max_switch_lateness_sec");
    switch_status_pub = node->create_publisher<traj_utils::msg::TrajectorySwitchStatus>("planning/switch_status", 10);
    auto switch_sub = node->create_subscription<traj_utils::msg::TrajectorySwitch>("planning/switch", 10, trajectorySwitchCallback);

    auto cmd_timer = node->create_timer(
        std::chrono::milliseconds(10),
        cmdCallback);

    node->declare_parameter("traj_server/time_forward", -1.0);
    node->get_parameter("traj_server/time_forward", time_forward_);
    if (!std::isfinite(time_forward_) || time_forward_ < 0.0)
    {
        RCLCPP_WARN(node->get_logger(), "Invalid traj_server/time_forward; using 1.0 s");
        time_forward_ = 1.0;
    }

    node->declare_parameter("traj_server/initial_yaw", 0.0);
    node->get_parameter("traj_server/initial_yaw", last_yaw_);

    RCLCPP_INFO(node->get_logger(), "Trajectory server ready");

    rclcpp::spin(node);
    // These publishers are namespace-scope for the legacy callback interface.
    // Destroy their RMW handles while the context is still valid to avoid
    // late static destruction after SIGINT/launch shutdown.
    active_marker_pub.reset();
    active_path_pub.reset();
    pos_cmd_pub.reset();
    switch_status_pub.reset();
    rclcpp::shutdown();

    return 0;
}
