# Author: Chen Shichao

import os

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from eli_cs_robot_moveit_config.launch_common import load_yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution


def launch_setup(context, *args, **kwargs):

    # Initialize Arguments
    cs_type = LaunchConfiguration("cs_type")
    use_fake_hardware = LaunchConfiguration("use_fake_hardware")
    safety_limits = LaunchConfiguration("safety_limits")
    safety_pos_margin = LaunchConfiguration("safety_pos_margin")
    safety_k_position = LaunchConfiguration("safety_k_position")
    # General arguments
    description_package = LaunchConfiguration("description_package")
    description_file = LaunchConfiguration("description_file")
    moveit_config_package = LaunchConfiguration("moveit_config_package")
    moveit_joint_limits_file = LaunchConfiguration("moveit_joint_limits_file")
    moveit_controllers_file = LaunchConfiguration("moveit_controllers_file")
    moveit_config_file = LaunchConfiguration("moveit_config_file")
    warehouse_sqlite_path = LaunchConfiguration("warehouse_sqlite_path")
    prefix = LaunchConfiguration("prefix")
    use_sim_time = LaunchConfiguration("use_sim_time")
    launch_rviz = LaunchConfiguration("launch_rviz")
    launch_servo = LaunchConfiguration("launch_servo")
    publish_robot_description = LaunchConfiguration("publish_robot_description")
    publish_robot_description_semantic = LaunchConfiguration("publish_robot_description_semantic")

    cs_type_value = cs_type.perform(context)
    is_5_axis = cs_type_value.endswith("h")
    attach_forearm_accessory = "true" if cs_type_value == "ls65" else "false"
    description_file_value = description_file.perform(context)
    moveit_config_file_value = moveit_config_file.perform(context)
    moveit_joint_limits_file_value = moveit_joint_limits_file.perform(context)
    moveit_controllers_file_value = moveit_controllers_file.perform(context)
    description_subdir = "urdf"
    if is_5_axis and description_file_value == "cs.urdf.xacro":
        description_subdir = "urdf_5f"
    if is_5_axis and moveit_config_file_value == "cs.srdf.xacro":
        moveit_config_file_value = "cs_5f.srdf.xacro"
    if is_5_axis and moveit_joint_limits_file_value == "joint_limits.yaml":
        moveit_joint_limits_file_value = "joint_limits_5f.yaml"
    if is_5_axis and moveit_controllers_file_value == "controllers.yaml":
        moveit_controllers_file_value = "controllers_5f.yaml"

    joint_limit_params = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", cs_type, "joint_limits.yaml"]
    )
    kinematics_params = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", cs_type, "default_kinematics.yaml"]
    )
    physical_params = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", cs_type, "physical_parameters.yaml"]
    )
    visual_params = PathJoinSubstitution(
        [FindPackageShare(description_package), "config", cs_type, "visual_parameters.yaml"]
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare(description_package), description_subdir, description_file_value]
            ),
            " ",
            "robot_ip:=xxx.yyy.zzz.www",
            " ",
            "joint_limit_params:=",
            joint_limit_params,
            " ",
            "kinematics_params:=",
            kinematics_params,
            " ",
            "physical_params:=",
            physical_params,
            " ",
            "visual_params:=",
            visual_params,
            " ",
            "safety_limits:=",
            safety_limits,
            " ",
            "safety_pos_margin:=",
            safety_pos_margin,
            " ",
            "safety_k_position:=",
            safety_k_position,
            " ",
            "name:=",
            "cs",
            " ",
            "cs_type:=",
            cs_type,
            " ",
            "script_filename:=external_control.script",
            " ",
            "input_recipe_filename:=input_recipe.txt",
            " ",
            "output_recipe_filename:=output_recipe.txt",
            " ",
            "prefix:=",
            prefix,
            " ",
            "attach_forearm_accessory:=",
            attach_forearm_accessory,
            " ",
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # MoveIt Configuration
    robot_description_semantic_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [FindPackageShare(moveit_config_package), "srdf", moveit_config_file_value]
            ),
            " ",
            "name:=",
            # Also cs_type parameter could be used but then the planning group names in yaml
            # configs has to be updated!
            "cs",
            " ",
            "prefix:=",
            prefix,
            " ",
            "attach_forearm_accessory:=",
            attach_forearm_accessory,
            " ",
        ]
    )
    robot_description_semantic = {"robot_description_semantic": robot_description_semantic_content}

    robot_description_kinematics = PathJoinSubstitution(
        [FindPackageShare(moveit_config_package), "config", "kinematics.yaml"]
    )

    robot_description_planning = {
        "robot_description_planning": load_yaml(
            str(moveit_config_package.perform(context)),
            os.path.join("config", moveit_joint_limits_file_value),
        )
    }

    # Use the installed MoveIt defaults: Jazzy requires arrays of plugins and
    # separate request/response adapters; older releases use the older schema.
    ompl_defaults = load_yaml("moveit_configs_utils", "default_configs/ompl_planning.yaml")
    if not ompl_defaults:
        raise RuntimeError("Cannot load the installed MoveIt OMPL pipeline defaults")
    ompl_defaults.update(load_yaml("eli_cs_robot_moveit_config", "config/ompl_planning.yaml"))
    ompl_planning_pipeline_config = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": ompl_defaults,
    }

    # Trajectory Execution Configuration
    controllers_yaml = load_yaml(
        str(moveit_config_package.perform(context)),
        os.path.join("config", moveit_controllers_file_value),
    )
    # the scaled_joint_trajectory_controller does not work on fake hardware
    change_controllers = context.perform_substitution(use_fake_hardware)
    if change_controllers == "true":
        controllers_yaml["scaled_joint_trajectory_controller"]["default"] = False
        controllers_yaml["joint_trajectory_controller"]["default"] = True

    moveit_controllers = {
        "moveit_simple_controller_manager": controllers_yaml,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
    }

    # MoveIt 根据规划轨迹中的 time_from_start 估算执行超时时间。真机使用
    # scaled_joint_trajectory_controller，示教器上的速度缩放会让实际运动时间
    # 变长，例如 50% 速度大约需要 2 倍时间。这里仅放宽 MoveIt 的等待时限，
    # 不会改变或绕过示教器速度缩放，控制器仍然读取真机的 speed_scaling。
    if change_controllers == "true":
        execution_duration_monitoring = True
        execution_duration_scaling = 1.2
        goal_duration_margin = 0.5
    else:
        # 真机的控制器会在执行过程中持续读取示教器速度缩放。缩放值可能在
        # 轨迹执行期间变化，MoveIt 无法提前准确计算实际结束时间，因此让
        # FollowJointTrajectory action 的结果决定何时完成，不再按名义时长取消。
        execution_duration_monitoring = False
        execution_duration_scaling = 5.0
        goal_duration_margin = 5.0

    trajectory_execution = {
        "moveit_manage_controllers": False,
        "trajectory_execution.execution_duration_monitoring": (
            execution_duration_monitoring
        ),
        "trajectory_execution.allowed_execution_duration_scaling": (
            execution_duration_scaling
        ),
        "trajectory_execution.allowed_goal_duration_margin": goal_duration_margin,
        "trajectory_execution.allowed_start_tolerance": 0.1,
    }

    planning_scene_monitor_parameters = {
        "publish_planning_scene": True,
        "publish_geometry_updates": True,
        "publish_state_updates": True,
        "publish_transforms_updates": True,
        "publish_robot_description" : publish_robot_description,
        "publish_robot_description_semantic" : publish_robot_description_semantic
    }

    warehouse_ros_config = {
        "warehouse_plugin": "warehouse_ros_sqlite::DatabaseConnection",
        "warehouse_host": warehouse_sqlite_path,
    }

    # Start the actual move_group node/action server
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            ompl_planning_pipeline_config,
            trajectory_execution,
            moveit_controllers,
            planning_scene_monitor_parameters,
            {"use_sim_time": use_sim_time},
            warehouse_ros_config,
        ],
    )

    # rviz with moveit configuration
    rviz_config_file = PathJoinSubstitution(
        [FindPackageShare(moveit_config_package), "rviz", "view_robot.rviz"]
    )
    rviz_node = Node(
        package="rviz2",
        condition=IfCondition(launch_rviz),
        executable="rviz2",
        name="rviz2_moveit",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            ompl_planning_pipeline_config,
            robot_description_kinematics,
            robot_description_planning,
            warehouse_ros_config,
        ],
    )

    # Servo node for realtime control
    servo_yaml = load_yaml("eli_cs_robot_moveit_config", "config/cs_servo.yaml")
    servo_yaml["command_out_type"] = "trajectory_msgs/JointTrajectory"
    servo_yaml["robot_link_command_frame"] = "base_link"
    servo_yaml["is_primary_planning_scene_monitor"] = False
    servo_yaml["use_gazebo"] = change_controllers == "true"
    if change_controllers == "true":
        servo_yaml["command_out_topic"] = "/joint_trajectory_controller/joint_trajectory"
    else:
        servo_yaml["command_out_topic"] = "/scaled_joint_trajectory_controller/joint_trajectory"
    servo_params = {"moveit_servo": servo_yaml}
    servo_node = Node(
        package="moveit_servo",
        condition=IfCondition(launch_servo),
        executable="servo_node_main",
        parameters=[
            servo_params,
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
        ],
        output="screen",
    )

    ground_node = Node(
        package="eli_cs_robot_moveit_config",
        executable="ground_scene.py",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "base_frame": prefix.perform(context).strip('"')+"base_link",
            "ground_height": 0.08,
            "fixed_mount_links": [
                prefix.perform(context).strip('"')+"base_link",
                prefix.perform(context).strip('"')+"base_link_inertia",
            ],
        }],
    )
    nodes_to_start = [move_group_node, ground_node, rviz_node, servo_node]

    return nodes_to_start


def generate_launch_description():

    declared_arguments = []
    # cs specific arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "cs_type",
            description="Type/series of used ELITE CS robot.",
            choices=["cs63", "cs66", "cs68", "cs612", "cs616", "cs618f", "cs620", "cs625", "cs66a", "cs520h", "ls65"],
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="Indicate whether robot is running with fake hardware mirroring command to its states.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_limits",
            default_value="true",
            description="Enables the safety limits controller if true.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_pos_margin",
            default_value="0.15",
            description="The margin to lower and upper limits in the safety controller.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "safety_k_position",
            default_value="20",
            description="k-position factor in the safety controller.",
        )
    )
    # General arguments
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_package",
            default_value="eli_cs_robot_description",
            description="Description package with robot URDF/XACRO files. Usually the argument "
            "is not set, it enables use of a custom description.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "description_file",
            default_value="cs.urdf.xacro",
            description="URDF/XACRO description file with the robot. The default switches to urdf_5f for cs_type values ending with 'h'.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "moveit_config_package",
            default_value="eli_cs_robot_moveit_config",
            description="MoveIt config package with robot SRDF/XACRO files. Usually the argument "
            "is not set, it enables use of a custom moveit config.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "moveit_config_file",
            default_value="cs.srdf.xacro",
            description="MoveIt SRDF/XACRO description file with the robot. The default switches to the 5-axis SRDF for cs_type values ending with 'h'.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "moveit_joint_limits_file",
            default_value="joint_limits.yaml",
            description="MoveIt joint limits that augment or override the values from the URDF robot_description. "
            "The default switches to the 5-axis file for cs_type values ending with 'h'.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "moveit_controllers_file",
            default_value="controllers.yaml",
            description="MoveIt controller list configuration file. The default switches to the 5-axis file for cs_type values ending with 'h'.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "warehouse_sqlite_path",
            default_value=os.path.expanduser("~/.ros/warehouse_ros.sqlite"),
            description="Path where the warehouse database should be stored",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Make MoveIt to use simulation time. This is needed for the trajectory planing in simulation.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "prefix",
            default_value='""',
            description="Prefix of the joint names, useful for "
            "multi-robot setup. If changed than also joint names in the controllers' configuration "
            "have to be updated.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Launch RViz?",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_servo",
            default_value="true",
            description="Launch Servo?",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "publish_robot_description",
            default_value="true",
            description="MoveGroup publishes robot description"
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "publish_robot_description_semantic",
            default_value="true",
            description="MoveGroup publishes robot description semantic"
        )
    )

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=launch_setup)])
