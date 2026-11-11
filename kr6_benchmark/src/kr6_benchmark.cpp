#include <cmath>
#include <memory>
#include <thread>
#include <string>
#include <vector>
#include <fstream>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

#include "kr6_benchmark/cell.hpp"
#include "kr6_benchmark/kpi.hpp"

struct PlannerConfig { 
    std::string pipeline_id;
    std::string planner_id;
    int runs;
    double max_velocity_scaling_factor;
    double max_acceleration_scaling_factor;
    double planning_time;
};

using namespace cell;
using namespace kpi;

geometry_msgs::msg::Pose pick_up_pose, pre_pick_up_pose, drop_off_pose, pre_drop_off_pose;

kpi::KPIMetrics PlanAndExecute(
    moveit::planning_interface::MoveGroupInterface &move_group_interface, 
    const rclcpp::Logger &logger)
{
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (static_cast<bool>(move_group_interface.plan(plan))) {
        kpi::KPIMetrics kpi = kpi::ComputeKPI(plan, move_group_interface);
        if (static_cast<bool>(move_group_interface.execute(plan))) {
            RCLCPP_INFO(logger, "success");
            return kpi;
        }
    }
    throw std::runtime_error("failed");
}

kpi::KPIMetrics MoveToPose(
    const geometry_msgs::msg::Pose target_pose,
    moveit::planning_interface::MoveGroupInterface &move_group_interface,
    const rclcpp::Logger &logger)
{
    move_group_interface.setPoseTarget(target_pose);
    return PlanAndExecute(move_group_interface, logger);  
}

kpi::KPIMetrics MoveToHome(
    moveit::planning_interface::MoveGroupInterface &move_group_interface,
    const rclcpp::Logger &logger) 
{
    move_group_interface.setNamedTarget("home");
    return PlanAndExecute(move_group_interface, logger); 
}

kpi::KPIMetrics DoCycle(
    moveit::planning_interface::MoveGroupInterface &move_group_interface,
    PlannerConfig &planner_config,
    const rclcpp::Logger &logger)
{
    
    move_group_interface.setPlanningTime(planner_config.planning_time);
    move_group_interface.setMaxVelocityScalingFactor(planner_config.max_velocity_scaling_factor);
    move_group_interface.setMaxAccelerationScalingFactor(planner_config.max_acceleration_scaling_factor);

    try{
        kpi::KPIMetrics kpi; 
        move_group_interface.setPlanningPipelineId(planner_config.pipeline_id);
        move_group_interface.setPlannerId(planner_config.planner_id);
        // do not accumulate optional first move to home, expected to be relevant in the first run
        MoveToHome(move_group_interface, logger);
        kpi::Accumulate(kpi, MoveToPose(pre_pick_up_pose, move_group_interface, logger));

        // set planner to pilz LIN for precision movement inside the machine
        move_group_interface.setPlanningPipelineId("pilz_industrial_motion_planner");
        move_group_interface.setPlannerId("LIN");
        kpi::Accumulate(kpi, MoveToPose(pick_up_pose, move_group_interface, logger));
        move_group_interface.attachObject("workpiece");
        Accumulate(kpi, MoveToPose(pre_pick_up_pose, move_group_interface, logger));

        move_group_interface.setPlanningPipelineId(planner_config.pipeline_id);
        move_group_interface.setPlannerId(planner_config.planner_id);
        kpi::Accumulate(kpi, MoveToPose(pre_drop_off_pose, move_group_interface, logger));

        // set planner to pilz LIN for precision movement around the conveyor
        move_group_interface.setPlanningPipelineId("pilz_industrial_motion_planner");
        move_group_interface.setPlannerId("LIN");
        kpi::Accumulate(kpi, MoveToPose(drop_off_pose, move_group_interface, logger));
        move_group_interface.detachObject("workpiece");
        kpi::Accumulate(kpi, MoveToPose(pre_drop_off_pose, move_group_interface, logger));

        move_group_interface.setPlanningPipelineId(planner_config.pipeline_id);
        move_group_interface.setPlannerId(planner_config.planner_id);
        kpi::Accumulate(kpi, MoveToHome(move_group_interface, logger));

        kpi.success = true;
        return kpi;

    } catch (std::runtime_error& e) {
        RCLCPP_ERROR(logger, "%s", e.what());
        kpi::KPIMetrics fail;
        fail.success = false;
        fail.planning_time = fail.exec_time = fail.tcp_trajectory_length = fail.max_joint_angular_velocity = fail.smoothness = -1.0;
        return fail;
    }
}

std::vector<PlannerConfig> LoadPlannerConfigs(const rclcpp::Node::SharedPtr &node)
{
    auto declare = [&](const std::string &name, auto default_value) {
        if (!node->has_parameter(name))
            node->declare_parameter(name, default_value);
        return node->get_parameter(name).get_value<decltype(default_value)>();
    };

    const auto pipelines = declare("pipeline_ids", std::vector<std::string>{"ompl", "pilz_industrial_motion_planner"});
    const auto planners  = declare("planner_ids",  std::vector<std::string>{"RRTConnectkConfigDefault", "PTP"});
    const auto runs      = declare("runs", std::vector<int>{1, 1});
    const auto times     = declare("planning_times", std::vector<double>{5.0, 5.0});
    const auto vel       = declare("velocity_scalings", std::vector<double>{1.0, 1.0});
    const auto acc       = declare("acceleration_scalings", std::vector<double>{1.0, 1.0});

    std::vector<PlannerConfig> configs;
    for (size_t i = 0; i < pipelines.size(); ++i)
        configs.push_back({pipelines[i], planners[i], runs[i], vel[i], acc[i], times[i]});
    return configs;
}

int main(int argc, char *argv[])
{
    // Initialize ROS and create the Node
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<rclcpp::Node>("kr6_benchmark", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
    const auto logger = rclcpp::get_logger("kr6_benchmark");
    // Create an executor so that the visual tools have access to the event system
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto spinner = std::thread([&executor](){ executor.spin(); });

    auto move_group_interface = moveit::planning_interface::MoveGroupInterface(node, "manipulator");
    auto planning_scene_interface = moveit::planning_interface::PlanningSceneInterface();

    cell::Build(planning_scene_interface);

    const auto workpiece_pos = planning_scene_interface.getObjects({"workpiece"})["workpiece"].pose.position;
    const auto conveyor_pos = planning_scene_interface.getObjects({"conveyor"})["conveyor"].pose.position;

    pick_up_pose.orientation.x = 0.0;
    pick_up_pose.orientation.y = std::sqrt(0.5);
    pick_up_pose.orientation.z = 0.0;
    pick_up_pose.orientation.w = std::sqrt(0.5);
    pick_up_pose.position.x = workpiece_pos.x - cell::kPart/2 - 1e-3;
    pick_up_pose.position.y = workpiece_pos.y;
    pick_up_pose.position.z = workpiece_pos.z;

    pre_pick_up_pose.orientation.x = 0.0;
    pre_pick_up_pose.orientation.y = std::sqrt(0.5);
    pre_pick_up_pose.orientation.z = 0.0;
    pre_pick_up_pose.orientation.w = std::sqrt(0.5);
    pre_pick_up_pose.position.x = workpiece_pos.x - 0.05 - 1e-3 - 0.3;
    pre_pick_up_pose.position.y = workpiece_pos.y;
    pre_pick_up_pose.position.z = workpiece_pos.z;

    drop_off_pose.orientation.x = 0.5;
    drop_off_pose.orientation.y = 0.5;
    drop_off_pose.orientation.z = -0.5;
    drop_off_pose.orientation.w = 0.5;
    drop_off_pose.position.x = conveyor_pos.x;
    drop_off_pose.position.y = conveyor_pos.y + cell::kPart/2 + 1e-3;
    drop_off_pose.position.z = conveyor_pos.z + cell::kConvHeight/2 + cell::kPart/2 + 1e-3;

    pre_drop_off_pose.orientation.x = 0.5;
    pre_drop_off_pose.orientation.y = 0.5;
    pre_drop_off_pose.orientation.z = -0.5;
    pre_drop_off_pose.orientation.w = 0.5;
    pre_drop_off_pose.position.x = conveyor_pos.x;
    pre_drop_off_pose.position.y = conveyor_pos.y + cell::kPart/2 + 1e-3 + 0.1;
    pre_drop_off_pose.position.z = conveyor_pos.z + cell::kConvHeight/2 + cell::kPart/2 + 1e-3 + 0.3;

    const auto planner_configs = LoadPlannerConfigs(node);

    std::ofstream csv("kr6_benchmark.csv");
    csv << "pipeline,planner,run,success,planning_time,exec_time,tcp_length,max_joint_vel,smoothness\n";

    for (auto config : planner_configs) {
        const size_t runs = static_cast<size_t>(config.runs);
        for (size_t j = 0; j < runs; j++){
            RCLCPP_INFO(logger, "Run %zu/%zu with %s (%s)", j, runs, config.planner_id.c_str(), config.pipeline_id.c_str());
            kpi::KPIMetrics kpi = DoCycle(move_group_interface, config, logger);
            csv << config.pipeline_id << ',' << config.planner_id << ',' << j << ','
                << kpi.success << ',' << kpi.planning_time << ',' << kpi.exec_time << ','
                << kpi.tcp_trajectory_length << ',' << kpi.max_joint_angular_velocity << ','
                << kpi.smoothness << '\n';
            csv.flush();
            cell::Reset(planning_scene_interface);
        }
    }

    rclcpp::shutdown();
    spinner.join();
    return 0;
}