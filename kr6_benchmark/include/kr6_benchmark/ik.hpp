// =====================================================================================
// ===== ÚJ FÁJL (az eredeti kódban nem volt) =====
// Póz -> csuklóállás a move_group /compute_ik service-ével. A CHOMP csak csuklótérbeli célt
// fogad el, ezért a kr6_benchmark.cpp MoveToPose függvénye CHOMP esetén ezzel számolja ki a célt.
// Az IK az aktuális robotállapotból indul, és ütközésmentes megoldást kér (a planning scene
// szerint, a megfogott munkadarabbal együtt).
// =====================================================================================
#pragma once

#include <chrono>
#include <future>
#include <memory>
#include <stdexcept>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/srv/get_position_ik.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace ik
{
    using GetPositionIK = moveit_msgs::srv::GetPositionIK;

    inline rclcpp::Client<GetPositionIK>::SharedPtr client;

    // Must be called once, before Solve(). The node has to be spinning when Solve() is called.
    inline void Init(const rclcpp::Node::SharedPtr &node)
    {
        client = node->create_client<GetPositionIK>("compute_ik");
    }

    // Pose -> collision-free joint configuration, seeded with the current robot state.
    // Uses move_group's /compute_ik service, so it sees the same planning scene
    // (cell, attached workpiece) as the planners.
    inline sensor_msgs::msg::JointState Solve(
        moveit::planning_interface::MoveGroupInterface &move_group_interface,
        const geometry_msgs::msg::Pose &pose)
    {
        using namespace std::chrono_literals;

        if (!client->wait_for_service(5s))
            throw std::runtime_error("compute_ik service is not available");

        auto request = std::make_shared<GetPositionIK::Request>();
        request->ik_request.group_name = move_group_interface.getName();
        request->ik_request.robot_state.is_diff = true;  // seed: current state
        request->ik_request.avoid_collisions = true;
        request->ik_request.pose_stamped.header.frame_id = move_group_interface.getPoseReferenceFrame();
        request->ik_request.pose_stamped.pose = pose;
        request->ik_request.timeout = rclcpp::Duration::from_seconds(1.0);

        auto future = client->async_send_request(request);
        if (future.wait_for(5s) != std::future_status::ready)
            throw std::runtime_error("compute_ik timed out");

        const auto response = future.get();
        if (response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
            throw std::runtime_error("no collision-free IK solution for the target pose");
        return response->solution.joint_state;
    }
}
