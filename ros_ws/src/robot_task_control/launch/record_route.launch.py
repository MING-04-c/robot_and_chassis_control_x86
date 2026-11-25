"""Record through intermediate stations, publish the standard, reverse home."""
from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from robot_task_control.route_recording import recording_recipe, check_recording_storage
from robot_task_control.workflow_controller import WorkflowController


def launch_setup(context):
    settings, recipe = recording_recipe(
        LaunchConfiguration('config_file').perform(context),
        LaunchConfiguration('route_name').perform(context),
        LaunchConfiguration('routes_dir', default='').perform(context))
    control_params = LaunchConfiguration('control_params').perform(context)
    controls = yaml.safe_load(Path(control_params).read_text())['line_follow_controller']['ros__parameters']
    if controls.get('record_route', True) is not True or controls.get('navigation_mode', 'vision') != 'vision':
        raise ValueError('Recording requires record_route=true and navigation_mode=vision in control_params')
    if LaunchConfiguration('validate_only').perform(context) == 'true':
        get_logger('record_route').info(
            f"Validation only: forward recording -> standard {settings['standard_file']} -> reverse; no devices started")
        return []
    check_recording_storage(settings)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', suffix='_route_recording.yaml', delete=False) as stream:
            temporary = Path(stream.name)
            yaml.safe_dump(recipe, stream)
        # Check the exact shared workflow before constructing hardware actions.
        WorkflowController.load_workflow(temporary)
        def cleanup(_context):
            temporary.unlink(missing_ok=True)
            return []
        get_logger('record_route').warning(
            f"Automatic recording will move the chassis after readiness checks. Secure the arm first. "
            f"Raw: {settings['route_file']}; standard: {settings['standard_file']}")
        follower = Path(get_package_share_directory('masc_chassis_user_control'))/'launch/line_follow.launch.py'
        return [
            SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST'),
            RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(follower)),
                launch_arguments={
                    'enabled': 'false',
                    'drive_direction': 'forward',
                    'dry_run': 'false',
                    'route_file': settings['route_file'],
                    'forward_speed': str(settings['forward_speed']),
                    'station_log_file': settings['station_log_file'],
                    'reverse_speed': str(settings['reverse_speed']),
                    'charging_mode': str(settings['charging_mode']).lower(),
                    'show_window': str(settings['show_window']).lower(),
                    'control_params': control_params,
                    'cmd_vel_topic': '/robot_control/line_follow/cmd_vel',
                }.items(),
            ),
            Node(
                package='robot_task_control',
                executable='velocity_mux',
                name='chassis_velocity_mux',
                output='screen',
                parameters=[{
                    'enabled_on_startup': False,
                    'command_timeout_sec': .15,
                }],
            ),
            Node(
                package='robot_task_control',
                executable='task_controller',
                name='task_controller',
                output='screen',
                parameters=[{
                    'workflow_file': str(temporary),
                    'auto_start': True,
                    'standard_route_output': settings['standard_file'],
                    'use_velocity_mux': True,
                    'stop_pid_before_follow': False,
                    'check_devices_on_startup': True,
                    'require_arm_ready': False,
                    'manage_admittance': False,
                    'manage_line_stream': False,
                    'require_image_receiver': False,
                }],
            ),
        ]
    except Exception:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
        raise


def generate_launch_description():
    task_share = Path(get_package_share_directory('robot_task_control'))
    control_share = Path(get_package_share_directory('masc_chassis_user_control'))
    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=str(task_share/'config/recording/route_recording.yaml'),
        ),
        DeclareLaunchArgument(
            'route_name',
            default_value='',
            description='Empty uses route_recording.yaml route_name',
        ),
        DeclareLaunchArgument(
            'routes_dir',
            default_value='',
            description='Route storage directory; empty uses current workspace routes',
        ),
        DeclareLaunchArgument(
            'control_params',
            default_value=str(control_share/'config/line_follow.yaml'),
        ),
        DeclareLaunchArgument(
            'validate_only',
            default_value='false',
            choices=['true', 'false'],
        ),
        OpaqueFunction(function=launch_setup),
    ])
