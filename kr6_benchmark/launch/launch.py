# KR 6 R900-2 + MoveIt demó szimulált (mock) hardverrel és RViz-zel.
#
# Elindított node-ok:
#   robot_state_publisher  - a /joint_states-ből kiszámolja a szegmensek helyzetét (/tf)
#   ros2_control_node      - a szimulált KUKA hardver + vezérlők futtatója
#   spawner (x2)           - betölti és elindítja a két vezérlőt
#   move_group             - a MoveIt: IK, pályatervezés, időzítés, végrehajtás
#   rviz2                  - megjelenítés és a MotionPlanning panel
#
# Használat:
#   ros2 launch kr6_moveit_config demo.launch.py [use_rviz:=false]

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from launch.event_handlers import OnProcessExit, OnProcessStart


def generate_launch_description():
    # Összegyűjti a config/ mappa fájljait (URDF, SRDF, kinematika, csuklóhatárok,
    # vezérlők) és a tervezők (OMPL, Pilz, CHOMP) alapbeállításait
    moveit_config = MoveItConfigsBuilder(
        "kr6_r900_2", package_name="kr6_benchmark"
    ).to_moveit_configs()
    config_dir = moveit_config.package_path / "config"

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    # A URDF-ben lévő ros2_control leírás alapján betölti a szimulált hardvert
    # (KukaMockHardwareInterface), és futtatja rajta a vezérlőket
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="both",
        parameters=[moveit_config.robot_description, str(config_dir / "ros2_controllers.yaml")],
    )

    # A vezérlők a ros2_controllers.yaml-ban vannak definiálva
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    manipulator_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["manipulator_controller"],
        output="screen",
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    benchmark_runner = Node(
        package="kr6_benchmark",
        executable="kr6_benchmark",
        output="screen",
        parameters=[
            moveit_config.to_dict(), 
            {
                # ===== MÓDOSÍTVA: CHOMP felvéve, és minden tervező két skálázással fut =====
                # (eredetileg: PTP, RRTConnect, RRT, PRM, csak 0,5-ös skálázással)
                "pipeline_ids": ["pilz_industrial_motion_planner", "ompl", "ompl", "ompl", "chomp"] * 2,
                "planner_ids": ["PTP", "RRTConnect", "RRT", "PRM", "CHOMP"] * 2,
                "runs": [10] * 10,
                "planning_times": [10.0, 20.0, 20.0, 20.0, 20.0] * 2,
                # 0.5-ös, majd teljes (1.0) sebesség- és gyorsulásskálázás
                "velocity_scalings": [0.5] * 5 + [1.0] * 5,
                "acceleration_scalings": [0.5] * 5 + [1.0] * 5,
                # ===== MÓDOSÍTVA vége =====
            },
        ],
        condition=IfCondition(LaunchConfiguration("run_motion_client")),
    )

    # Az RViz-nek is kellenek a robotleírások és a kinematika, mert a
    # MotionPlanning panelen a gömb húzásakor maga futtatja az IK-t
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", str(config_dir / "moveit.rviz")],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("run_motion_client", default_value="false"),
            robot_state_publisher,
            ros2_control_node,
            joint_state_broadcaster_spawner,
            RegisterEventHandler(
                OnProcessExit(
                    target_action=joint_state_broadcaster_spawner,
                    on_exit=[manipulator_controller_spawner],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=manipulator_controller_spawner,
                    on_exit=[
                        move_group
                    ],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=move_group,
                    on_start=[
                        rviz,
                    ],
                )
            ),
            RegisterEventHandler(
                OnProcessStart(
                    target_action=rviz,
                    on_start=[TimerAction(period=5.0, actions=[benchmark_runner])],
                )
            )
        ]
    )
