"""Check station-specific poses and the online handoffs without hardware."""
import json
from concurrent.futures import Future
from time import monotonic
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import yaml
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState

from eli_cs_robot_moveit_config.joint_postures import JOINTS, load_postures
from robot_task_control.camera_detection_oline import CameraDetectionOline
from robot_task_control.camera_detection_task import CameraDetectionTask
from robot_task_control.oline_config import load_oline_config
from robot_task_control.station_cycle import early_home_steps, station_cycle_config
from robot_task_control.workflow_controller import WorkflowController
from test_oline_control import ROOT, task
from industrial_pc_protocol import HK_CAPTURE_FILES, hk_capture_manifest_sha256


def recipe(tmp_path):
    config = load_oline_config(ROOT/'config/robot_task_station_cycle.yaml')
    path = tmp_path/'recipe.yaml'
    path.write_text(yaml.safe_dump(config))
    return config, path


def test_fault_return_waits_for_operator_and_starts_only_chassis_steps():
    node = SimpleNamespace(
        active=False, failed=True, capture_only=False, recovery_state='idle',
        recovery_home_step=dict(action='line_follow', route_segment='recover_home'), station_route_reached=True,
        recovery_arm_stowed=Mock(return_value=False),
        recovery_safety_clear=Mock(return_value=True), wheel_feedback_stopped=Mock(return_value=True),
        motion_stop_pending=Mock(return_value=False), camera_detection_status=None, posture_status=None,
        recovery_travel=[0.]*6, stationary_arm_positions=Mock(return_value=None),
        generation=0, reset_device_checks=Mock(),
    )
    node.arm_matches = WorkflowController.arm_matches
    node.recovery_return_plan = lambda: WorkflowController.recovery_return_plan(node)
    node.recovery_return_status = lambda: WorkflowController.recovery_return_status(node)
    node.recovery_motion_ready = lambda: WorkflowController.recovery_motion_ready(node)
    assert node.recovery_return_status()['state'] == 'waiting'
    assert not WorkflowController.on_recover_home_request(node, None, Trigger.Response()).success
    node.stationary_arm_positions.return_value = node.recovery_travel
    assert node.recovery_return_status()['available']
    assert not node.active
    assert WorkflowController.on_recover_home_request(node, None, Trigger.Response()).success
    assert node.active and node.recovery_state == 'running'
    assert [step['action'] for step in node.steps] == ['line_follow', 'wait_chassis_stopped']
    assert not WorkflowController.on_recover_home_request(node, None, Trigger.Response()).success
    node.recovery_safety_clear.return_value = False
    node.fail_workflow = Mock()
    WorkflowController.advance(node)
    node.fail_workflow.assert_called_once()


@pytest.mark.parametrize('role, station', [('middle_detect', 'middle'), ('terminal_photo', 'terminal')])
def test_stop_during_known_retract_can_request_fold_then_dock(tmp_path, role, station):
    _, path = recipe(tmp_path)
    steps = WorkflowController.load_workflow(path)['steps']
    camera = next(i for i, step in enumerate(steps) if step.get('station_role') == role)
    failed_step = camera+3
    assert steps[failed_step]['return_joint_waypoint'] == station+'.waypoint_1'
    known = {
        station+'.waypoint_1': [.1]*6, station+'.waypoint_2': [.2]*6,
        station+'.waypoint_3': [.3]*6, station+'.photo': [.4]*6,
    }
    node = SimpleNamespace(
        active=False, failed=True, capture_only=False, recovery_state='idle',
        recovery_home_step=dict(action='line_follow', route_segment='recover_home'), station_route_reached=True,
        recovery_safety_clear=Mock(return_value=True), wheel_feedback_stopped=Mock(return_value=True),
        motion_stop_pending=Mock(return_value=False), camera_detection_status=None, posture_status=None,
        camera_detection_status_time=monotonic(),
        recovery_travel=[0.]*6, stationary_arm_positions=Mock(return_value=[.25]*6),
        arm_waypoint_joints=known, arm_matches=WorkflowController.arm_matches,
        steps=steps, step_index=failed_step, generation=0, reset_device_checks=Mock(),
        fail_workflow=Mock(), mux_enable_client=Mock(), request_bool=Mock(),
    )
    node.current_step = lambda: node.steps[node.step_index]
    node.recovery_return_plan = lambda: WorkflowController.recovery_return_plan(node)
    node.recovery_motion_ready = lambda: WorkflowController.recovery_motion_ready(node)
    node.recovery_arm_stowed = lambda: WorkflowController.recovery_arm_stowed(node)
    node.stationary_arm_positions.return_value = [.2]*6
    node.station_route_reached = False
    assert not WorkflowController.recovery_return_status(node)['available']
    node.station_route_reached = True
    node.stationary_arm_positions.return_value = [.25]*6
    assert not WorkflowController.recovery_return_status(node)['available']
    node.stationary_arm_positions.return_value = [.2]*6
    assert WorkflowController.recovery_return_status(node)['retracting']
    assert WorkflowController.recovery_return_status(node)['available']
    assert not node.active
    node.step_index = camera
    node.stationary_arm_positions.return_value = [.4]*6
    assert WorkflowController.recovery_return_status(node)['available']
    node.step_index = failed_step
    node.stationary_arm_positions.return_value = [.2]*6
    assert WorkflowController.on_recover_home_request(node, None, Trigger.Response()).success
    assert node.steps[0]['return_joint_waypoint'] == station+'.waypoint_1'
    assert node.steps[node.recovery_retract_count-1]['posture'] == 'travel_direct'
    assert node.steps[node.recovery_retract_count]['route_segment'] == 'recover_home'
    assert not node.recovery_motion_ready()
    assert node.request_bool.call_args.args[1] is False
    assert node.phase == 'recovery_lock_pending'
    node.wheel_feedback_stopped.return_value = False
    assert not node.recovery_motion_ready()
    node.fail_workflow.assert_called_once()
    node.fail_workflow.reset_mock()
    node.step_index = node.recovery_retract_count
    assert not node.recovery_motion_ready()
    node.fail_workflow.assert_called_once()
    node.stationary_arm_positions.return_value = node.recovery_travel
    assert node.recovery_motion_ready()


def test_recovery_arm_confirmation_needs_fresh_stationary_joint_feedback():
    message = JointState(name=JOINTS, position=[0.]*6, velocity=[0.]*6)
    message.header.stamp.sec = 1
    node = SimpleNamespace(
        recovery_joint_state=message, recovery_joint_received=monotonic(),
        recovery_travel=[0.]*6, get_clock=lambda: SimpleNamespace(
            now=lambda: SimpleNamespace(nanoseconds=1_100_000_000)),
        arm_matches=WorkflowController.arm_matches,
    )
    node.stationary_arm_positions = lambda: WorkflowController.stationary_arm_positions(node)
    assert WorkflowController.recovery_arm_stowed(node)
    message.velocity = [0.]*5
    assert not WorkflowController.recovery_arm_stowed(node)
    message.velocity = [0.]*6
    message.position = [.02]+[0.]*5
    assert not WorkflowController.recovery_arm_stowed(node)
    message.position = [0.]*6
    message.header.stamp.sec = 0
    assert not WorkflowController.recovery_arm_stowed(node)


def test_retract_sends_recorded_joints_and_checks_actual_arrival():
    key = 'middle.waypoint_1'
    outbound = {'record_joint_waypoint': key}
    inbound = {'return_joint_waypoint': key, 'control_mode': 'moveit'}
    angles = [.1, -.2, .3, -.4, .5, -.6]
    node = SimpleNamespace(
        arm_waypoint_arrival=9.5, arm_waypoint_joints={}, stationary_arm_positions=Mock(),
        current_step=lambda: inbound, pending_arm_skip=False, arm_joint_client=Mock(),
        on_arm_response=Mock(), add_callback=Mock(), target_publisher=Mock(),
        deadline_ns=1_000_000_000, step_index=3, get_logger=Mock(), fail_workflow=Mock(),
    )
    node.stationary_arm_positions.return_value = None
    assert not WorkflowController.confirm_arm_waypoint(node, outbound, 1_000_000_000)
    assert node.arm_waypoint_joints == {}
    node.stationary_arm_positions.return_value = angles
    assert WorkflowController.confirm_arm_waypoint(node, outbound, 1_000_000_000)
    node.stationary_arm_positions.assert_called_with(received_after=9.5)
    WorkflowController.arm_mode_ready(node)
    assert node.phase == 'arm_pending'
    request = node.arm_joint_client.call_async.call_args.args[0]
    assert list(request.joint_names) == JOINTS and list(request.positions) == angles
    node.target_publisher.publish.assert_not_called()
    assert WorkflowController.confirm_arm_waypoint(node, inbound, 1_000_000_000)
    node.stationary_arm_positions.return_value = [0.]*6
    assert not WorkflowController.confirm_arm_waypoint(node, inbound, 4_000_000_000)
    node.fail_workflow.assert_called_once()


def test_station_sequence_and_ordinary_online_recipe(tmp_path):
    config, path = recipe(tmp_path)
    normal = load_oline_config(ROOT/'config/robot_task_oline.yaml')
    assert not normal['camera_detection_task']['ros__parameters'].get('station_return_enabled', False)
    assert config['camera_detection_task']['ros__parameters']['station_return_enabled']
    assert config['detect_controller'] == normal['detect_controller']
    steps = WorkflowController.load_workflow(path)['steps']
    assert [s.get('station_role') for s in steps if s['action'] == 'camera_detection'] == [
        'middle_detect', 'terminal_photo', 'middle_wait']
    for role in ('middle_detect', 'terminal_photo'):
        camera = next(i for i, step in enumerate(steps) if step.get('station_role') == role)
        assert steps[camera-3]['name'] == 'to_camera_waypoint_2'
        assert steps[camera+2]['name'] == 'return_camera_waypoint_2'
        assert steps[camera-3]['target_pose'] == steps[camera+2]['target_pose']
        station = 'middle' if role == 'middle_detect' else 'terminal'
        assert steps[camera+2]['return_joint_waypoint'] == (
            steps[camera-3]['record_joint_waypoint']) == station+'.waypoint_2'
        assert steps[camera+2]['target_pose']['position'] == [0., .565, .575]
        assert steps[camera+2]['target_pose']['orientation'] == [-155., 0., -5.]
    assert [s.get('route_segment') for s in steps if s['action'] == 'line_follow'] == [
        None, 'forward', 'return_saved', 'home']
    assert [s.get('stop_at_intermediate', False) for s in steps if s['action'] == 'line_follow'] == [
        True, False, True, False]
    first, returned = (next(i for i, s in enumerate(steps) if s.get('station_role') == role)
                       for role in ('middle_detect', 'middle_wait'))
    assert steps[returned-1]['target_pose'] == steps[first-1]['target_pose']
    assert steps[returned+1]['target_pose'] == steps[first+1]['target_pose']
    assert steps[returned+5]['posture'] == 'middle_transition_1'
    assert load_postures(path)['travel_direct'] == load_postures(path)['travel']


def test_pose_changes_only_affect_the_selected_station():
    config = load_oline_config(ROOT/'config/robot_task_oline.yaml')
    settings = yaml.safe_load((ROOT/'config/robot_task_station_cycle.yaml').read_text())['station_poses']
    settings['terminal']['waypoint_1']['position'][0] = -.4
    settings['terminal']['waypoint_1']['orientation'][2] = 38.
    settings['terminal']['transition_2'][2] = 179.
    station_cycle_config(config, settings)
    steps = config['workflow']['steps']
    assert config['station_joint_postures']['terminal_transition_2'][2] == 179.
    assert config['station_joint_postures']['middle_transition_2'][2] == 180.
    assert [s['target_pose']['position'][0] for s in steps if s.get('name') == 'to_camera_via'] == [-.435, -.4, -.435]
    assert [s['target_pose']['position'][0] for s in steps if s.get('name') == 'return_camera_via'] == [-.435, -.4, -.435]
    assert [s['target_pose']['orientation'][2] for s in steps
            if s.get('return_joint_waypoint') == 'terminal.waypoint_1'] == [38.]


def test_additional_waypoints_run_in_number_order_and_retract_in_reverse(tmp_path):
    config = load_oline_config(ROOT/'config/robot_task_oline.yaml')
    settings = yaml.safe_load((ROOT/'config/robot_task_station_cycle.yaml').read_text())['station_poses']
    # YAML insertion order must not affect the movement order.
    settings['terminal']['waypoint_4'] = dict(position=[.18, .42, .61], orientation=[180., 0., -70.])
    settings['terminal']['waypoint_3'] = dict(position=[.14, .43, .62], orientation=[180., 0., -45.])
    station_cycle_config(config, settings)
    path = tmp_path/'recipe.yaml'
    path.write_text(yaml.safe_dump(config, sort_keys=False))
    steps = WorkflowController.load_workflow(path)['steps']
    camera = next(i for i, s in enumerate(steps) if s.get('station_role') == 'terminal_photo')
    assert [s['name'] for s in steps[camera-3:camera-1]] == [
        'to_camera_waypoint_3', 'to_terminal_waypoint_4']
    assert steps[camera-1]['target_pose']['position'] == settings['terminal']['photo']['position']
    assert [s['name'] for s in steps[camera+1:camera+5]] == [
        'return_terminal_waypoint_4', 'return_camera_waypoint_3',
        'return_camera_waypoint_2', 'return_camera_via']
    assert steps[camera-2]['target_pose'] == steps[camera+1]['target_pose']
    assert steps[camera-3]['target_pose'] == steps[camera+2]['target_pose']
    outbound_keys = [step['record_joint_waypoint'] for step in steps[camera-5:camera-1]]
    assert outbound_keys == [f'terminal.waypoint_{number}' for number in range(1, 5)]
    assert [step['return_joint_waypoint'] for step in steps[camera+1:camera+5]] == outbound_keys[::-1]
    assert not any('middle_waypoint_4' in s.get('name', '') for s in steps)
    del settings['terminal']['waypoint_3']
    original = load_oline_config(ROOT/'config/robot_task_oline.yaml')
    with pytest.raises(ValueError, match='consecutive waypoints'):
        station_cycle_config(original, settings)
    del settings['terminal']['waypoint_4']
    station_cycle_config(original, settings)
    steps = original['workflow']['steps']
    camera = next(i for i, step in enumerate(steps) if step.get('station_role') == 'terminal_photo')
    assert [step['name'] for step in steps[camera+1:camera+3]] == [
        'return_camera_waypoint_2', 'return_camera_via']
    assert steps[camera+3]['posture'] == 'terminal_transition_2'


def test_terminal_photo_returns_automatically_after_matching_save_ack(tmp_path):
    node = task('WAIT_SAVED')
    node.station_role, node.run_id, node.storage = 'terminal_photo', 'photo-id', tmp_path
    node.check_stationary = Mock(return_value=True)
    node.check_hardware = Mock()
    node.return_if_safe = lambda: False
    node.connected = lambda: True
    node.detect_at = node.since = monotonic()
    node.detect, node.timeouts = {'state': 'DONE'}, {'result': 100.}
    node.release_terminal_return = lambda: CameraDetectionOline.release_terminal_return(node)
    files = {'hk.jpg': 'b'*64}
    digest = hk_capture_manifest_sha256(node.run_id, files['hk.jpg'])
    node.snapshot, node.fail = {'capture_manifest_sha256': digest, 'expected_capture_files': HK_CAPTURE_FILES}, Mock()
    (tmp_path/'.capture_index.json').write_text(json.dumps({'sessions': {node.run_id: {'files': files}}}))
    packet = dict(capture_set_id='old', capture_manifest_sha256=digest, files_sha256=files)
    CameraDetectionOline.on_capture_saved(node, String(data=json.dumps(packet)))
    assert node.phase == 'WAIT_SAVED'
    packet['capture_set_id'] = node.run_id
    CameraDetectionOline.on_capture_saved(node, String(data=json.dumps(packet)))
    assert node.phase == 'WAIT_TERMINAL_RETURN'
    node.check_stationary.return_value = False
    CameraDetectionOline.advance(node)
    assert node.phase == 'WAIT_TERMINAL_RETURN'
    node.check_stationary.return_value = True
    CameraDetectionOline.advance(node)
    assert node.phase == 'DONE' and node.return_reason == 'terminal_photo_saved'
    node.fail.assert_not_called()


@pytest.mark.parametrize('role, hk_only', [('terminal_photo', True), ('middle_detect', False), ('standard', False)])
def test_online_station_selects_capture_before_starting_any_camera(role, hk_only):
    node = CameraDetectionOline.__new__(CameraDetectionOline)
    node.station_role, node.detection_requested = role, True
    with patch.object(CameraDetectionTask, 'begin_capture') as begin:
        node.begin_capture()
    begin.assert_called_once_with(hk_only=hk_only)

def test_terminal_role_automatically_requests_capture():
    node = task('WAIT_READY')
    node.station_return_enabled = True
    node.root_run_id, node.completed_cycles = 'middle', 1
    node.publish_oline_status = Mock()
    node.start_request = Mock(return_value=Trigger.Response(success=True))
    assert CameraDetectionOline.start_role(node, 'terminal_photo', None, Trigger.Response()).success
    assert node.station_role == 'terminal_photo' and node.detection_requested is True
    assert not CameraDetectionOline.detect_request(node, None, Trigger.Response()).success

def test_middle_measurement_keeps_photo_pose_until_second_face_request():
    node = CameraDetectionOline.__new__(CameraDetectionOline)
    node.station_role, node.home_requested, node.completed_cycles = 'middle_detect', False, 0
    node.get_logger, node.save_report = Mock(), Mock()
    node.ready = Mock(return_value=True)
    node.update_battery = Mock()
    node.low_battery_return_pending = False
    with patch.object(CameraDetectionOline, 'publish_oline_status'):
        node.transition('DONE', 'batch finished and photo home confirmed')
        assert node.phase == 'WAIT_SECOND_REQUEST' and not node.home_requested
        assert node.detect_request(None, Trigger.Response()).success
    assert node.phase == 'DONE' and node.return_reason == 'second_face_requested'
    assert node.completed_cycles == 1


def test_returned_middle_waits_and_only_allows_home():
    node = task('WAIT_READY')
    node.station_role = 'middle_wait'
    CameraDetectionOline.begin_capture(node)
    assert node.phase == 'WAIT_NEXT'
    assert not CameraDetectionOline.detect_request(node, None, Trigger.Response()).success
    node.ready.return_value = False
    node.readiness_issue = lambda: '等待 MoveIt 规划和执行接口'
    refused = CameraDetectionOline.go_home_request(node, None, Trigger.Response())
    assert not refused.success and 'MoveIt' in refused.message and node.phase == 'WAIT_NEXT'
    node.ready.return_value = True
    assert CameraDetectionOline.go_home_request(node, None, Trigger.Response()).success
    assert node.phase == 'DONE' and node.return_reason == 'go_home'


def test_explicit_online_stop_can_start_a_new_station_after_detector_confirms():
    node = CameraDetectionOline.__new__(CameraDetectionOline)
    node.phase = 'RUNNING'
    node.auto_start = False
    node.station_return_enabled = True
    node.operator_stop_at = None
    node.late_detection_cancel_pending = False
    node.started_detection, node.operation = True, None
    node.cancel_client = Mock()
    cancellation = Future()
    node.cancel_client.call_async.return_value = cancellation
    node.stop_capture, node.get_logger, node.save_report = Mock(), Mock(), Mock()
    node.publish_oline_status = Mock()
    node.run_id, node.root_run_id, node.completed_cycles = 'new-run', 'old-root', 2
    node.reset_cycle = Mock()

    assert node.stop_request(None, Trigger.Response()).success
    assert node.phase == 'FAULT'
    assert node.operator_stop_pending()
    assert not node.start_role('middle_detect', None, Trigger.Response()).success
    cancellation.set_result(SimpleNamespace(success=True))
    node.detect_at = monotonic()
    node.detect = {'state': 'FAULT', 'cancelled_by_user': True, 'stop_confirmed': True}
    assert node.detector_state_ready()
    assert node.start_role('middle_detect', None, Trigger.Response()).success
    assert node.phase == 'WAIT_READY' and node.station_role == 'middle_detect'
    assert node.root_run_id == 'new-run'
    assert node.completed_cycles == 0 and node.operator_stop_at is None
    node.reset_cycle.assert_called_once_with(False)

    node.phase = 'FAULT'
    node.detect = {'state': 'FAULT', 'stop_confirmed': True}
    assert not node.detector_state_ready()
    assert not node.start_role('middle_detect', None, Trigger.Response()).success


def test_local_camera_rearms_with_new_batch_and_original_points_after_stop():
    node = CameraDetectionTask.__new__(CameraDetectionTask)
    node.auto_start = False
    node.phase = 'WAIT_READY'
    node.started_detection, node.operation = False, None
    node.stop_capture, node.get_logger, node.save_report = Mock(), Mock(), Mock()
    node.run_id = node.root_run_id = 'old-batch'
    node.results, node.point_ids, node.targets = [{'old': True}], ['old-point'], ['old-goal']
    node.completed_point_ids, node.expected_point_ids, node.return_events = {'old'}, {'old'}, {('old', 1)}
    node.points_mm = [[0, 0, 100]]
    points = node.points_mm

    assert node.stop_request(None, Trigger.Response()).success
    assert node.phase == 'FAULT'
    assert node.start_request(None, Trigger.Response()).success
    assert node.phase == 'WAIT_READY'
    assert node.run_id == node.root_run_id and node.run_id != 'old-batch'
    assert not (node.results or node.point_ids or node.targets or node.expected_point_ids or node.return_events)
    assert node.points_mm is points

    node.phase = 'DONE'
    previous = node.run_id
    assert node.start_request(None, Trigger.Response()).success
    assert node.run_id != previous


@pytest.mark.parametrize('role,segment', [('middle_detect', 'home'), ('terminal_photo', None)])
def test_early_home_keeps_station_specific_arm_retract(tmp_path, role, segment):
    _, path = recipe(tmp_path)
    steps = WorkflowController.load_workflow(path)['steps']
    idx = next(i for i, s in enumerate(steps) if s.get('station_role') == role)
    tail = early_home_steps(steps, idx, role)
    assert [s.get('route_segment') for s in tail if s['action'] == 'line_follow'] == [segment]
    assert tail[0]['name'] == 'return_camera_waypoint_3'
    assert tail[-3]['posture'] == 'travel'


def test_previous_station_done_does_not_release_next():
    node = SimpleNamespace(phase='camera_detection_running',
        camera_detection_status={'state': 'DONE', 'station_role': 'middle_detect'},
        current_step=lambda: {'station_role': 'terminal_photo'}, complete_step=Mock())
    WorkflowController.advance_camera_detection(node)
    node.complete_step.assert_not_called()
