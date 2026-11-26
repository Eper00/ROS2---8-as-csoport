// =====================================================================================
// kr6_benchmark: pályatervezők összehasonlítása pick-and-place feladaton (KUKA KR 6 R900-2)
//
// A node felépíti a cellát a MoveIt planning scene-ben, majd minden beállított tervezővel
// (pipeline + planner) lefuttatja a ciklust a megadott számban, kiszámolja a KPI-kat, és
// minden ciklusról egy sort ír a kr6_benchmark.csv fájlba (az aktuális mappába).
//
// Jelölések az eredeti kódhoz képest (d8f3a20 commit):
//   // ===== ÚJ: ... =====          ...  // ===== ÚJ vége =====          új kód
//   // ===== MÓDOSÍTVA: ... =====   ...  // ===== MÓDOSÍTVA vége =====   megváltoztatott eredeti kód
// =====================================================================================

// ===== ÚJ: a valós ciklusidő méréséhez =====
#include <chrono>
// ===== ÚJ vége =====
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
// ===== ÚJ: inverz kinematika a CHOMP-hoz (póz -> csuklóállás) =====
#include "kr6_benchmark/ik.hpp"
// ===== ÚJ vége =====
#include "kr6_benchmark/kpi.hpp"

// Egy mérési beállítás: melyik tervezővel, hányszor, milyen időkorláttal és skálázással fusson a ciklus.
// Az értékeket a launch fájl adja át ROS-paraméterként (LoadPlannerConfigs).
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

// A ciklus célpózai (a main-ben számoljuk ki a cella geometriájából).
// ===== MÓDOSÍTVA: a pre_drop_off_pose (lerakás előtti póz) törölve, a robot közvetlenül a szalagra tesz =====
geometry_msgs::msg::Pose pick_up_pose, pre_pick_up_pose, drop_off_pose;
// ===== MÓDOSÍTVA vége =====

// Megtervezi a mozgást a beállított célra, kiszámolja a KPI-kat, majd végrehajtja.
// Ha a tervezés vagy a végrehajtás nem sikerül, kivételt dob (a DoCycle elkapja).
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

// Mozgás egy TCP-pózba (pozíció + orientáció) az éppen beállított tervezővel.
kpi::KPIMetrics MoveToPose(
    const geometry_msgs::msg::Pose target_pose,
    moveit::planning_interface::MoveGroupInterface &move_group_interface,
    const rclcpp::Logger &logger)
{
    // ===== ÚJ: CHOMP támogatás =====
    // A CHOMP csak csuklótérbeli célt fogad el, pózcélt nem. Ezért a pózt előbb a move_group
    // /compute_ik service-ével ütközésmentes csuklóállássá alakítjuk, és azt adjuk meg célként.
    // Az IK ideje nem számít bele a tervezési időbe.
    // CHOMP only supports joint-space goals, so the pose is converted with IK first.
    // The IK time is not part of the planning time.
    if (move_group_interface.getPlanningPipelineId() == "chomp") {
        const auto joint_target = ik::Solve(move_group_interface, target_pose);
        if (!move_group_interface.setJointValueTarget(joint_target))
            throw std::runtime_error("IK solution is outside of the joint limits");
        return PlanAndExecute(move_group_interface, logger);
    }
    // ===== ÚJ vége =====

    // A többi tervező közvetlenül pózcélt kap, az IK-t maga oldja meg.
    move_group_interface.setPoseTarget(target_pose);
    return PlanAndExecute(move_group_interface, logger);
}

// Mozgás az SRDF-ben definiált "home" csuklóállásba.
kpi::KPIMetrics MoveToHome(
    moveit::planning_interface::MoveGroupInterface &move_group_interface,
    const rclcpp::Logger &logger)
{
    move_group_interface.setNamedTarget("home");
    return PlanAndExecute(move_group_interface, logger);
}

// Egy teljes pick-and-place ciklus (epizód):
//   0. home (nem mért)  1. megfogás előtt  2. LIN be a gépbe  3. LIN ki a gépből
//   4. közvetlenül a szalagra, elengedés  5. vissza home-ba
// A KPI-k az 1-5. mozgásra összegződnek. Hiba esetén a sikertelen ciklust -1 értékekkel jelöli.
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
        // ===== ÚJ: a valós ciklusidő mérésének kezdete (az 1. mozgás tervezése előtt) =====
        const auto cycle_start = std::chrono::steady_clock::now();
        // ===== ÚJ vége =====
        kpi::Accumulate(kpi, MoveToPose(pre_pick_up_pose, move_group_interface, logger));

        // set planner to pilz LIN for precision movement inside the machine
        move_group_interface.setPlanningPipelineId("pilz_industrial_motion_planner");
        move_group_interface.setPlannerId("LIN");
        kpi::Accumulate(kpi, MoveToPose(pick_up_pose, move_group_interface, logger));
        move_group_interface.attachObject("workpiece");
        Accumulate(kpi, MoveToPose(pre_pick_up_pose, move_group_interface, logger));

        move_group_interface.setPlanningPipelineId(planner_config.pipeline_id);
        move_group_interface.setPlannerId(planner_config.planner_id);
        // ===== MÓDOSÍTVA: új ciklus =====
        // Eredetileg: a lerakás előtti pózba, onnan LIN-nel le a szalagra, elengedés, LIN-nel fel,
        // majd home. Most: a gépből kihúzott munkadarabot a vizsgált tervező közvetlenül a szalagra
        // teszi (felülről), elengedi, és onnan rögtön home-ba megy. A LIN csak a gépbe való be- és
        // kinyúlásnál marad.
        // straight from the machine to the conveyor with the tested planner
        kpi::Accumulate(kpi, MoveToPose(drop_off_pose, move_group_interface, logger));
        move_group_interface.detachObject("workpiece");

        // and back to home
        // ===== MÓDOSÍTVA vége =====
        kpi::Accumulate(kpi, MoveToHome(move_group_interface, logger));
        // ===== ÚJ: a valós ciklusidő vége (az 5. mozgás végrehajtása után) =====
        kpi.wall_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - cycle_start).count();
        // ===== ÚJ vége =====

        kpi.success = true;
        return kpi;

    } catch (std::runtime_error& e) {
        RCLCPP_ERROR(logger, "%s", e.what());
        // ===== ÚJ: hibajavítás =====
        // Hiba után elengedjük a munkadarabot. Enélkül a robothoz csatolva maradna, és minden
        // további ciklus elbukna (a régi és az új munkadarab ütközése miatt).
        // release the workpiece, otherwise it stays attached and every later episode fails
        move_group_interface.detachObject("workpiece");
        // ===== ÚJ vége =====
        kpi::KPIMetrics fail;
        fail.success = false;
        // ===== MÓDOSÍTVA: az új KPI-k (joint_limit_margin, wall_time) is -1-et kapnak =====
        fail.planning_time = fail.exec_time = fail.tcp_trajectory_length = fail.max_joint_angular_velocity = fail.smoothness = fail.joint_limit_margin = fail.wall_time = -1.0;
        // ===== MÓDOSÍTVA vége =====
        return fail;
    }
}

// A mérési beállítások beolvasása ROS-paraméterekből (a launch fájlból). A listák azonos
// indexű elemei alkotnak egy beállítást (tervező, futásszám, időkorlát, skálázás).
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

    // MoveIt API-k: tervezés/végrehajtás (move_group actionök) és a planning scene (service-ek)
    auto move_group_interface = moveit::planning_interface::MoveGroupInterface(node, "manipulator");
    auto planning_scene_interface = moveit::planning_interface::PlanningSceneInterface();

    // ===== ÚJ: a /compute_ik service kliensének létrehozása (a CHOMP-hoz) =====
    ik::Init(node);
    // ===== ÚJ vége =====

    // A cella (szerszámgép, asztal, szalag, munkadarab) felvétele a planning scene-be
    cell::Build(planning_scene_interface);

    const auto workpiece_pos = planning_scene_interface.getObjects({"workpiece"})["workpiece"].pose.position;
    const auto conveyor_pos = planning_scene_interface.getObjects({"conveyor"})["conveyor"].pose.position;

    // Megfogás: a szerszám +x irányba (a gép felé) néz, 1 mm-re a munkadarab -x oldalától
    pick_up_pose.orientation.x = 0.0;
    pick_up_pose.orientation.y = std::sqrt(0.5);
    pick_up_pose.orientation.z = 0.0;
    pick_up_pose.orientation.w = std::sqrt(0.5);
    pick_up_pose.position.x = workpiece_pos.x - cell::kPart/2 - 1e-3;
    pick_up_pose.position.y = workpiece_pos.y;
    pick_up_pose.position.z = workpiece_pos.z;

    // Megfogás előtt: ugyanez az orientáció, 30 cm-rel a gép előtt (innen indul a LIN be a gépbe)
    pre_pick_up_pose.orientation.x = 0.0;
    pre_pick_up_pose.orientation.y = std::sqrt(0.5);
    pre_pick_up_pose.orientation.z = 0.0;
    pre_pick_up_pose.orientation.w = std::sqrt(0.5);
    pre_pick_up_pose.position.x = workpiece_pos.x - 0.05 - 1e-3 - 0.3;
    pre_pick_up_pose.position.y = workpiece_pos.y;
    pre_pick_up_pose.position.z = workpiece_pos.z;


    // ===== MÓDOSÍTVA: új lerakási póz =====
    // Eredetileg: oldalról, vízszintes (-y irányú) szerszámmal, a szalag szélénél.
    // Most: felülről, lefelé néző szerszámmal, a szalag közepére, hogy elengedés után a kar felfelé,
    // a munkadarabtól elfelé mozduljon (a home felé induló mozgás így nem ütközik vele).
    // A lefelé néző orientációk közül az x tengely körüli 180°-os forgatás olyan, amelyhez az IK mindig
    // ugyanazt a csuklóállást adja, közel a megfogás előtti álláshoz.
    // place the workpiece from above (tool pointing down) onto the middle of the conveyor,
    // so that the robot moves up and away from it after releasing
    // (180° about x: of the tool-down orientations this one gives a unique IK solution close to the pre-pick state)
    drop_off_pose.orientation.x = 1.0;
    drop_off_pose.orientation.y = 0.0;
    drop_off_pose.orientation.z = 0.0;
    drop_off_pose.orientation.w = 0.0;
    drop_off_pose.position.x = conveyor_pos.x;
    drop_off_pose.position.y = conveyor_pos.y;
    drop_off_pose.position.z = conveyor_pos.z + cell::kConvHeight/2 + cell::kPart + 2e-3;
    // ===== MÓDOSÍTVA vége =====


    const auto planner_configs = LoadPlannerConfigs(node);

    std::ofstream csv("kr6_benchmark.csv");
    // ===== MÓDOSÍTVA: új oszlopok a CSV fejlécben: joint_margin, vel_scaling, wall_time, segment_times =====
    csv << "pipeline,planner,run,success,planning_time,exec_time,tcp_length,max_joint_vel,smoothness,joint_margin,vel_scaling,wall_time,segment_times\n";
    // ===== MÓDOSÍTVA vége =====

    // Minden beállításra (tervező + skálázás) a megadott számú ciklus, ciklusonként egy CSV-sor
    for (auto config : planner_configs) {
        const size_t runs = static_cast<size_t>(config.runs);
        for (size_t j = 0; j < runs; j++){
            RCLCPP_INFO(logger, "Run %zu/%zu with %s (%s)", j, runs, config.planner_id.c_str(), config.pipeline_id.c_str());
            kpi::KPIMetrics kpi = DoCycle(move_group_interface, config, logger);
            csv << config.pipeline_id << ',' << config.planner_id << ',' << j << ','
                << kpi.success << ',' << kpi.planning_time << ',' << kpi.exec_time << ','
                << kpi.tcp_trajectory_length << ',' << kpi.max_joint_angular_velocity << ','
                << kpi.smoothness << ','
            // ===== ÚJ: új CSV-oszlopok: csuklóhatár-tartalék, skálázás, valós ciklusidő, szakaszidők (';'-vel elválasztva) =====
                << kpi.joint_limit_margin << ','
                << config.max_velocity_scaling_factor << ',' << kpi.wall_time << ',';
            for (size_t k = 0; k < kpi.segment_times.size(); ++k)
                csv << (k ? ";" : "") << kpi.segment_times[k];
            csv << '\n';
            // ===== ÚJ vége =====
            csv.flush();
            // A munkadarab visszahelyezése a gépbe a következő ciklushoz
            cell::Reset(planning_scene_interface);
        }
    }

    rclcpp::shutdown();
    spinner.join();
    // ===== ÚJ: az IK kliens felszabadítása a ROS leállítása után =====
    // (globális objektum; ha a main után szűnne meg, kilépéskor összeomlana a program)
    ik::client.reset();  // must not outlive main()
    // ===== ÚJ vége =====
    return 0;
}
