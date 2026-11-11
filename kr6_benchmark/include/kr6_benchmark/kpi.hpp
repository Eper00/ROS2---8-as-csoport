#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/robot_trajectory/robot_trajectory.h>

namespace kpi {

    struct KPIMetrics {
        bool success = false;
        double planning_time = 0.0;               // [s]    sum of plan.planning_time_
        double exec_time = 0.0;                   // [s]    sum of trajectory durations (cycle time)
        double tcp_trajectory_length = 0.0;       // [m]    sum
        double max_joint_angular_velocity = 0.0;  // [rad/s] max over the whole cycle
        double smoothness = 0.0;                  // [rad^2/s^5] sum of integral of jerk^2 dt (lower = smoother)
    };


    KPIMetrics ComputeKPI(
        const moveit::planning_interface::MoveGroupInterface::Plan &plan, 
        moveit::planning_interface::MoveGroupInterface &mgi)
    {
        KPIMetrics k;
        k.success = true;
        k.planning_time = plan.planning_time_;

        const auto &pts = plan.trajectory_.joint_trajectory.points;
        if (pts.size() < 2) return k;

        const size_t n = plan.trajectory_.joint_trajectory.joint_names.size();
        auto t = [&](size_t i) { return rclcpp::Duration(pts[i].time_from_start).seconds(); };

        k.exec_time = t(pts.size() - 1);

        // --- max joint velocity -------------------------------------------------
        for (const auto &p : pts)
            for (size_t j = 0; j < p.velocities.size(); ++j)
                k.max_joint_angular_velocity =
                    std::max(k.max_joint_angular_velocity, std::abs(p.velocities[j]));

        // --- smoothness: integral of squared jerk (joint space) -----------------
        // Uses the accelerations if the planner filled them, otherwise
        // differentiates the velocities.
        auto accel = [&](size_t i, size_t j) -> double {
            if (pts[i].accelerations.size() == n) return pts[i].accelerations[j];
            if (i == 0 || pts[i].velocities.size() != n) return 0.0;
            const double dt = t(i) - t(i - 1);
            return dt > 1e-6 ? (pts[i].velocities[j] - pts[i - 1].velocities[j]) / dt : 0.0;
        };
        for (size_t i = 1; i < pts.size(); ++i) {
            const double dt = t(i) - t(i - 1);
            if (dt < 1e-6) continue;
            for (size_t j = 0; j < n; ++j) {
                const double jerk = (accel(i, j) - accel(i - 1, j)) / dt;
                k.smoothness += jerk * jerk * dt;
            }
        }

        // --- TCP path length, resampled at a fixed time step --------------------
        auto model = mgi.getRobotModel();
        moveit::core::RobotState start(model);
        moveit::core::robotStateMsgToRobotState(plan.start_state_, start);

        robot_trajectory::RobotTrajectory rt(model, mgi.getName());
        rt.setRobotTrajectoryMsg(start, plan.trajectory_);

        std::string tcp = mgi.getEndEffectorLink();
        if (tcp.empty()) tcp = "tool0";

        const double dt = 0.01;  // 10 ms
        const double T = rt.getDuration();
        auto state = std::make_shared<moveit::core::RobotState>(start);
        Eigen::Vector3d prev;
        bool first = true;
        auto visit = [&](double time) {
            rt.getStateAtDurationFromStart(time, state);
            state->updateLinkTransforms();
            const Eigen::Vector3d p = state->getGlobalLinkTransform(tcp).translation();
            if (!first) k.tcp_trajectory_length += (p - prev).norm();
            prev = p;
            first = false;
        };
        for (double time = 0.0; time < T; time += dt) visit(time);
        visit(T);

        return k;
    }

    void Accumulate(
        KPIMetrics &total, 
        const KPIMetrics &seg)
    {
        total.planning_time += seg.planning_time;
        total.exec_time += seg.exec_time;
        total.tcp_trajectory_length += seg.tcp_trajectory_length;
        total.max_joint_angular_velocity = std::max(total.max_joint_angular_velocity, seg.max_joint_angular_velocity);
        total.smoothness += seg.smoothness;
    }
}