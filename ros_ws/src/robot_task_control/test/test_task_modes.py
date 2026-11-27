"""Mode selection, launch wiring and low-power return; no hardware or motion."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import yaml
from launch import LaunchContext
from masc_chassis_msgs.msg import BmsStatus, CommStatus
from nav_msgs.msg import Odometry

from robot_task_control.camera_detection_oline import CameraDetectionOline
from robot_task_control.camera_detection_task import CameraDetectionTask
from robot_task_control.task_config import load_task_config
from robot_task_control.task_modes import mode_config
from robot_task_control.workflow_controller import WorkflowController

ROOT = Path(__file__).resolve().parents[1]


def follow_harness(state, stamp=100.):
    """Exercise the workflow branch without a ROS node, sockets or commands."""
    node = SimpleNamespace(
        use_velocity_mux=True, phase='follow_tracking', follow_status=state,
        follow_status_time=stamp, follow_last_tick=99.9, follow_tracking_seconds=1.,
        follow_last_tracking=100., follow_boundary_since=None,
        follow_station_confirm_since=None, follow_resume_sent=0., station_rearmed=True,
        follow_resume_publisher=Mock(), begin_station=Mock(), request_bool=Mock(),
        fail_workflow=Mock(), get_logger=Mock(return_value=Mock()),
        follow_enable_client=Mock(), checked_bool=Mock(),
        follow_intermediate_since=None, wheel_odom=Odometry(), wheel_odom_received=100.)
    refresh_station_feedback(node, 100.)
    node.follow_status_time = stamp
    node.intermediate_stop_ready = lambda step, now: WorkflowController.intermediate_stop_ready(node, step, now)
    node.wheel_feedback_stopped = lambda now: WorkflowController.wheel_feedback_stopped(node, now)
    return node


def refresh_station_feedback(node, now):
    node.wheel_odom_received = node.follow_status_time = now
    node.wheel_odom.header.stamp.sec = int(now)
    node.wheel_odom.header.stamp.nanosec = int((now-int(now))*1e9)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int(now*1e9)))


@pytest.mark.parametrize('direction', ['forward', 'reverse'])
def test_intermediate_dwell_waits_five_stationary_seconds_before_resume(direction):
    node = follow_harness('stop_marker_intermediate')
    step = dict(drive_direction=direction, skip_intermediate_markers=True,
                intermediate_stop_seconds=5., until_untrusted=True, require_final_marker=True)
    for now in (100., 101., 104.99):
        refresh_station_feedback(node, now)
        with patch('robot_task_control.workflow_controller.monotonic', return_value=now):
            WorkflowController.advance_line_follow(node, step)
        node.follow_resume_publisher.publish.assert_not_called()
    refresh_station_feedback(node, 105.)
    with patch('robot_task_control.workflow_controller.monotonic', return_value=105.):
        WorkflowController.advance_line_follow(node, step)
    node.follow_resume_publisher.publish.assert_called_once()
    node.request_bool.assert_not_called()


@pytest.mark.parametrize('bad', ['moving', 'stale_receipt', 'stale_source', 'nan'])
def test_dwell_resets_on_motion_or_unusable_odometry(bad):
    node = follow_harness('stop_marker_intermediate')
    step = dict(intermediate_stop_seconds=5.)
    assert not node.intermediate_stop_ready(step, 100.)
    refresh_station_feedback(node, 104.)
    if bad == 'moving':
        node.wheel_odom.twist.twist.linear.x = .1
    elif bad == 'nan':
        node.wheel_odom.twist.twist.angular.z = float('nan')
    elif bad == 'stale_receipt':
        node.wheel_odom_received = 103.
    else:
        node.wheel_odom.header.stamp.sec = 102
    assert not node.intermediate_stop_ready(step, 104.)
    assert node.follow_intermediate_since is None
    node.wheel_odom = Odometry()
    refresh_station_feedback(node, 105.)
    assert not node.intermediate_stop_ready(step, 105.)
    refresh_station_feedback(node, 109.99)
    assert not node.intermediate_stop_ready(step, 109.99)
    refresh_station_feedback(node, 110.)
    assert node.intermediate_stop_ready(step, 110.)


@pytest.mark.parametrize('direction', ['forward', 'reverse'])
def test_confirmed_intermediate_automatically_continues_without_finishing_leg(direction):
    node = follow_harness('stop_marker_intermediate')
    step = dict(drive_direction=direction, skip_intermediate_markers=True,
                finish_at_first_marker=False, until_untrusted=True, require_final_marker=True)
    with patch('robot_task_control.workflow_controller.monotonic', return_value=100.):
        WorkflowController.advance_line_follow(node, step)
    node.follow_resume_publisher.publish.assert_called_once()
    node.request_bool.assert_not_called()
    node.fail_workflow.assert_not_called()
    assert node.phase == 'follow_tracking'
    with patch('robot_task_control.workflow_controller.monotonic', return_value=100.2):
        WorkflowController.advance_line_follow(node, step)
    assert node.follow_resume_publisher.publish.call_count == 1  # Rate-limited requests.


@pytest.mark.parametrize('state,stamp', [
    ('stop_marker_unknown', 100.), ('stop_marker_missing', 100.),
    ('stop_marker_settling', 100.), ('stop_marker_intermediate', 98.),
])
def test_uncertain_missing_or_stale_station_never_automatically_continues(state, stamp):
    node = follow_harness(state, stamp)
    step = dict(drive_direction='forward', skip_intermediate_markers=True,
                until_untrusted=True, require_final_marker=True)
    with patch('robot_task_control.workflow_controller.monotonic', return_value=100.):
        WorkflowController.advance_line_follow(node, step)
    node.follow_resume_publisher.publish.assert_not_called()
    node.request_bool.assert_not_called()


@pytest.mark.parametrize('state,direction', [
    ('stop_marker_final', 'forward'), ('reverse_route_complete', 'reverse')])
def test_only_confirmed_terminal_or_return_completion_disables_following(state, direction):
    node = follow_harness(state)
    step = dict(drive_direction=direction, skip_intermediate_markers=True,
                until_untrusted=True, require_final_marker=True)
    with patch('robot_task_control.workflow_controller.monotonic', return_value=100.):
        WorkflowController.advance_line_follow(node, step)
    node.follow_resume_publisher.publish.assert_not_called()
    node.request_bool.assert_called_once()
    assert node.request_bool.call_args.args[1] is False
    assert node.phase == 'follow_disable_pending'


@pytest.mark.parametrize('mode', ['local', 'online'])
@pytest.mark.parametrize('profile', ['full', 'line', 'photo'])
def test_modes_keep_shared_protection_and_select_only_requested_steps(tmp_path, mode, profile):
    _, original = load_task_config(ROOT/'config/robot_task.yaml')
    config = mode_config(original, mode, profile)
    path = tmp_path/'effective.yaml'
    path.write_text(yaml.safe_dump(config))
    load_task_config(path)
    flow = WorkflowController.load_workflow(path)
    assert config['detect_controller'] == original['detect_controller']
    assert config['travel'] == original['travel']
    assert config['system']['auto_start'] is (mode == 'local')
    assert config['system']['line_charging_mode'] is (profile != 'photo')
    camera = config['camera_detection_task']['ros__parameters']
    assert camera['target_source'] == ('tcp' if mode == 'online' else 'local')
    assert camera['low_battery_return_enabled'] is (mode == 'online' and profile == 'full')
    assert camera['low_battery_threshold'] == 10.
    actions = [s['action'] for s in flow['steps']]
    if profile == 'photo':
        assert actions == ['camera_detection']
    else:
        assert actions.count('line_follow') == 2
        for index, step in enumerate(flow['steps']):
            if step['action'] == 'line_follow':
                assert flow['steps'][index-1]['posture'] == 'travel'
        if profile == 'line':
            assert set(actions) == {'wait_chassis_stopped', 'arm_posture', 'line_follow'}
            legs = [step for step in flow['steps'] if step['action'] == 'line_follow']
            assert legs[0]['drive_direction'] == 'forward'
            assert legs[0]['finish_at_first_marker'] is False
            assert legs[0]['skip_intermediate_markers'] is True
            assert legs[0]['intermediate_stop_seconds'] == 5.
            assert legs[0]['require_final_marker'] is True
            assert legs[1]['drive_direction'] == 'reverse'
            assert legs[1]['skip_intermediate_markers'] is True
            assert legs[1]['intermediate_stop_seconds'] == 5.
            assert legs[1]['return_to_start'] is True
        elif mode == 'local':
            legs = [step for step in flow['steps'] if step['action'] == 'line_follow']
            assert legs[0]['service_intermediate_stations'] and legs[0]['auto_continue_station']
            assert legs[0]['finish_at_first_marker'] is False
            assert legs[1]['reverse_skip_intermediate_markers'] and legs[1]['return_to_start']
            assert actions.count('final_capture') == 1
            assert 'camera_detection' not in actions
            stationed = [step['action'] for step in flow['station_steps']]
            assert stationed[0] == 'wait_chassis_stopped'
            assert stationed.count('camera_detection') == 1
            assert stationed.count('arm_move') == 7
            assert 'line_follow' not in stationed
            capture = actions.index('final_capture')
            waypoint_3, waypoint_2, waypoint_1 = flow['steps'][capture+1:capture+4]
            assert [step['name'] for step in (waypoint_3, waypoint_2, waypoint_1)] == [
                'return_camera_waypoint_3', 'return_camera_waypoint_2', 'return_camera_via']
            assert waypoint_2['target_pose'] == dict(
                position_mode='absolute', position=[0., .565, .575], orientation=[-155., 0., -5.])
            for station_steps, capture_action in ((flow['steps'], 'final_capture'),
                                                  (flow['station_steps'], 'camera_detection')):
                station_capture = next(i for i, step in enumerate(station_steps) if step['action'] == capture_action)
                assert [step['target_pose'] for step in station_steps[station_capture+1:station_capture+4]] == [
                    waypoint_3['target_pose'], waypoint_2['target_pose'], waypoint_1['target_pose']]
                assert [step['target_pose'] for step in station_steps[station_capture-4:station_capture-1]] == [
                    waypoint_1['target_pose'], waypoint_2['target_pose'], waypoint_3['target_pose']]
            assert flow['steps'][capture+4]['posture'] == 'detection_ready_2'
        else:
            assert config['workflow']['steps'] == original['workflow']['steps']
    assert original['camera_detection_task']['ros__parameters']['target_source'] == 'local'


def test_local_station_continues_only_after_travel_camera_and_fresh_stop():
    node = follow_harness('stop_marker_intermediate')
    node.phase = 'ready'
    node.station_context = {'step': {'auto_continue_station': True}}
    node.advance_arm_posture = Mock()
    node.prepare_step_camera = Mock(side_effect=[False, True])
    node.mux_enable_client, node.on_station_released = Mock(), Mock()
    node.station_resume_client, node.add_callback, node.on_station_marker_released = Mock(), Mock(), Mock()
    WorkflowController.advance_station_continue(node)
    node.advance_arm_posture.assert_called_once_with('travel', next_phase='station_resume_camera')
    node.request_bool.assert_not_called()
    node.phase = 'station_resume_camera'
    WorkflowController.advance_station_continue(node)
    node.request_bool.assert_not_called()
    with patch('robot_task_control.workflow_controller.monotonic', return_value=102.):
        WorkflowController.advance_station_continue(node)
        assert node.phase == 'station_resume_marker'
        WorkflowController.advance_station_continue(node)
        node.station_resume_client.call_async.assert_not_called()
        refresh_station_feedback(node, 102.)
        WorkflowController.advance_station_continue(node)
        node.add_callback.assert_called_once_with(node.station_resume_client.call_async.return_value,
                                                  node.on_station_marker_released)
        node.request_bool.assert_not_called()
        WorkflowController.on_station_marker_released(node, Mock(result=Mock(
            return_value=SimpleNamespace(success=False, message='camera_timeout'))))
        WorkflowController.advance_station_continue(node)
        assert node.station_resume_client.call_async.call_count == 1

    with patch('robot_task_control.workflow_controller.monotonic', return_value=103.):
        refresh_station_feedback(node, 103.)
        WorkflowController.advance_station_continue(node)
        assert node.station_resume_client.call_async.call_count == 2
        node.request_bool.assert_not_called()
        WorkflowController.on_station_marker_released(node, Mock(result=Mock(
            return_value=SimpleNamespace(success=True, message='released'))))
        WorkflowController.advance_station_continue(node)
    node.request_bool.assert_called_once_with(node.mux_enable_client, True, node.on_station_released)


def test_local_station_resume_timeout_leaves_mux_locked():
    node = follow_harness('stop_marker_intermediate')
    node.phase = 'station_resume_marker_pending'
    node.station_context = {'step': {'auto_continue_station': True}}
    node.station_resume_deadline = 105.
    node.station_resume_detail = 'camera_timeout'
    with patch('robot_task_control.workflow_controller.monotonic', return_value=105.):
        WorkflowController.advance_station_continue(node)
    node.fail_workflow.assert_called_once_with('中途站恢复循迹超时，底盘保持停车：camera_timeout')
    node.request_bool.assert_not_called()


@pytest.mark.parametrize('mode', ['local', 'online'])
@pytest.mark.parametrize('auto', [True, False])
def test_either_mode_can_start_locally_or_wait_for_local_remote_trigger(mode, auto):
    _, original = load_task_config(ROOT/'config/robot_task.yaml')
    config = mode_config(original, mode, auto_start=auto)
    assert config['system']['auto_start'] is auto
    assert config['tcp']['enabled'] is True


@pytest.mark.parametrize('mode', ['local', 'online'])
@pytest.mark.parametrize('profile', ['full', 'line', 'photo'])
def test_launch_uses_effective_recipe_and_photo_never_starts_chassis(tmp_path, mode, profile):
    spec = importlib.util.spec_from_file_location('task_modes_launch', ROOT/'launch/robot_task.launch.py')
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    from test_task_config import recipe
    path, _ = recipe(tmp_path)
    if profile == 'photo':
        document = yaml.safe_load(path.read_text())
        document['system']['standard_route_file'] = '/no-route-needed-for-photo'
        path.write_text(yaml.safe_dump(document))
    context = LaunchContext()
    context.launch_configurations.update(config_file=str(path), mode=mode, workflow=profile,
                                         auto_start='false', validate_only='true')
    with patch.object(launch, 'Node') as node, patch.object(launch, 'IncludeLaunchDescription') as include:
        assert launch.launch_setup(context) == []
        node.assert_not_called()
        include.assert_not_called()
    context.launch_configurations['validate_only'] = 'false'
    with patch.object(launch, 'Node') as node, patch.object(launch, 'IncludeLaunchDescription') as include:
        launch.launch_setup(context)
    arguments = [dict(call.kwargs['launch_arguments']) for call in include.call_args_list]
    system = next(a for a in arguments if 'workflow_file' in a)
    effective = Path(system['workflow_file'])
    try:
        config = yaml.safe_load(effective.read_text())
        assert config['workflow']['task_mode'] == mode
        assert config['workflow']['task_profile'] == profile
        assert system['auto_start'] == 'false'
        assert system['line_charging_mode'] == str(profile != 'photo').lower()
        if profile == 'photo':
            assert system['start_chassis'] == system['start_line_camera'] == 'false'
            assert system['use_velocity_mux'] == 'false'
        camera = next(c.kwargs for c in node.call_args_list
                      if c.kwargs.get('name') == 'camera_detection_task')
        assert camera['executable'] == ('camera_detection_oline' if mode == 'online' else 'camera_detection_task')
        two_faces = mode == 'online' and profile == 'full'
        assert camera['parameters'][0].get('station_return_enabled', False) is two_faces
        if two_faces:
            roles = [step.get('station_role') for step in config['workflow']['steps']
                     if step['action'] == 'camera_detection']
            assert roles == ['middle_detect', 'terminal_photo', 'middle_wait']
        detector = next(a for a in arguments if a.get('transport') == 'serial')
        assert detector['measurement_unit'] == 'um'
    finally:
        effective.unlink(missing_ok=True)


def power_node():
    node = CameraDetectionOline.__new__(CameraDetectionOline)
    node.power_samples = {}
    node.low_battery_enabled = True
    node.low_battery_threshold = 10.
    node.low_battery_return_pending = False
    node.phase = 'WAIT_NEXT'
    node.get_clock = Mock(return_value=SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1000*10**9)))
    return node


@pytest.mark.parametrize('soc,health,connected,stamp,received,expected', [
    (10, 1, True, 1000, 100., False),
    (9, 1, True, 1000, 100., True),
    (0, 1, True, 1000, 100., True),
    (101, 1, True, 1000, 100., False),
    (9, 0, True, 1000, 100., False),
    (9, 255, True, 1000, 100., False),
    (9, 1, False, 1000, 100., False),
    (9, 1, True, 996, 100., False),
    (9, 1, True, 1000, 96., False),
    (9, 1, True, 0, 100., False),
])
def test_only_fresh_connected_valid_soc_below_ten_latches_return(soc, health, connected, stamp, received, expected):
    node = power_node()
    bms = BmsStatus(bat_soc=soc, bms_health=health, bat_voltage=48., bat_current=-1.)
    comm = CommStatus(comm_state=CommStatus.COMM_STATE_CONNECTED if connected else 0)
    bms.header.stamp.sec = comm.header.stamp.sec = stamp
    node.power_samples = {'bms': (bms, received), 'comm': (comm, received)}
    with patch('robot_task_control.camera_detection_oline.monotonic', return_value=100.):
        node.update_battery()
    assert node.low_battery_return_pending is expected


def test_low_battery_never_interrupts_running_detection_and_survives_stale_feedback():
    node = power_node()
    node.low_battery_return_pending = True
    node.stop_capture, node.transition, node.ready = Mock(), Mock(), Mock(return_value=True)
    node.results = []
    node.operation = None
    node.phase = 'RUNNING'
    assert not node.return_if_safe()
    node.stop_capture.assert_not_called()
    node.transition.assert_not_called()
    node.update_battery()  # Missing feedback cannot clear a latched request.
    assert node.battery_percent is None and node.low_battery_return_pending
    node.phase = 'WAIT_NEXT'
    assert node.return_if_safe()
    assert node.home_requested and node.return_reason == 'low_battery'
    assert node.transition.call_args.args[0] == 'DONE'


def test_low_battery_will_not_release_home_if_motion_is_not_ready():
    node = power_node()
    node.low_battery_return_pending = True
    node.ready, node.transition = Mock(return_value=False), Mock()
    assert not node.return_if_safe()
    node.transition.assert_not_called()


def test_low_battery_blocks_new_detection_even_before_the_next_timer_tick():
    from test_oline_control import task
    from std_srvs.srv import Trigger
    node = task('WAIT_NEXT')
    node.low_battery_return_pending = True
    response = CameraDetectionOline.detect_request(node, Trigger.Request(), Trigger.Response())
    assert not response.success and '返回充电' in response.message
    node.reset_cycle.assert_not_called()


@pytest.mark.parametrize('phase', ['STARTING', 'RUNNING', 'FAULT', 'IDLE', 'DONE'])
def test_low_battery_cannot_release_return_outside_confirmed_safe_phases(phase):
    node = power_node()
    node.phase, node.low_battery_return_pending = phase, True
    node.ready, node.transition = Mock(return_value=True), Mock()
    assert not node.return_if_safe()
    node.transition.assert_not_called()


def test_arrival_waits_for_detect_before_first_capture():
    node = power_node()
    node.detection_requested = False
    node.transition = Mock()
    with patch.object(CameraDetectionTask, 'begin_capture') as capture:
        node.begin_capture()
        capture.assert_not_called()
        assert node.transition.call_args.args[0] == 'WAIT_DETECT'
        node.detection_requested = True
        node.begin_capture()
        capture.assert_called_once()
