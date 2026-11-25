"""Check station-specific poses and the online handoffs without hardware."""
import json
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import yaml
from std_msgs.msg import String
from std_srvs.srv import Trigger

from eli_cs_robot_moveit_config.joint_postures import load_postures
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
        assert steps[camera+2]['target_pose']['position'] == [0., .668, .680]
    assert [s.get('route_segment') for s in steps if s['action'] == 'line_follow'] == [
        None, 'forward', 'return_saved', 'home']
    assert [s.get('stop_at_intermediate', False) for s in steps if s['action'] == 'line_follow'] == [
        True, False, True, False]
    assert steps[[i for i, s in enumerate(steps) if s.get('station_role') == 'middle_wait'][0]-1]['action'] == 'wait_chassis_stopped'
    assert load_postures(path)['travel_direct'] == load_postures(path)['travel']


def test_pose_changes_only_affect_the_selected_station():
    config = load_oline_config(ROOT/'config/robot_task_oline.yaml')
    settings = yaml.safe_load((ROOT/'config/robot_task_station_cycle.yaml').read_text())['station_poses']
    settings['terminal']['waypoint_1']['position'][0] = -.4
    settings['terminal']['transition_2'][2] = 179.
    station_cycle_config(config, settings)
    steps = config['workflow']['steps']
    assert config['station_joint_postures']['terminal_transition_2'][2] == 179.
    assert config['station_joint_postures']['middle_transition_2'][2] == 180.
    assert [s['target_pose']['position'][0] for s in steps if s.get('name') == 'to_camera_via'] == [-.435, -.4]
    assert [s['target_pose']['position'][0] for s in steps if s.get('name') == 'return_camera_via'] == [-.435, -.4]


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


def test_terminal_photo_waits_for_matching_save_ack_and_never_requests_xyz(tmp_path):
    node = task('WAIT_SAVED')
    node.station_role, node.run_id, node.storage = 'terminal_photo', 'photo-id', tmp_path
    files = {'hk.jpg': 'b'*64}
    digest = hk_capture_manifest_sha256(node.run_id, files['hk.jpg'])
    node.snapshot, node.fail = {'capture_manifest_sha256': digest, 'expected_capture_files': HK_CAPTURE_FILES}, Mock()
    (tmp_path/'.capture_index.json').write_text(json.dumps({'sessions': {node.run_id: {'files': files}}}))
    packet = dict(capture_set_id='old', capture_manifest_sha256=digest, files_sha256=files)
    CameraDetectionOline.on_capture_saved(node, String(data=json.dumps(packet)))
    assert node.phase == 'WAIT_SAVED'
    packet['capture_set_id'] = node.run_id
    CameraDetectionOline.on_capture_saved(node, String(data=json.dumps(packet)))
    assert node.phase == 'DONE' and node.return_reason == 'terminal_photo_saved'
    node.fail.assert_not_called()


@pytest.mark.parametrize('role, hk_only', [('terminal_photo', True), ('middle_detect', False), ('standard', False)])
def test_online_station_selects_capture_before_starting_any_camera(role, hk_only):
    node = CameraDetectionOline.__new__(CameraDetectionOline)
    node.station_role, node.detection_requested = role, True
    with patch.object(CameraDetectionTask, 'begin_capture') as begin:
        node.begin_capture()
    begin.assert_called_once_with(hk_only=hk_only)

def test_middle_measurement_releases_after_detector_confirms_completion():
    node = CameraDetectionOline.__new__(CameraDetectionOline)
    node.station_role, node.home_requested, node.completed_cycles = 'middle_detect', False, 0
    node.get_logger, node.save_report = Mock(), Mock()
    with patch.object(CameraDetectionOline, 'publish_oline_status'):
        node.transition('DONE', 'batch finished and photo home confirmed')
    assert node.phase == 'DONE' and node.return_reason == 'detection_complete'
    assert node.completed_cycles == 1


def test_returned_middle_waits_and_only_allows_home():
    node = task('WAIT_READY')
    node.station_role = 'middle_wait'
    CameraDetectionOline.begin_capture(node)
    assert node.phase == 'WAIT_NEXT'
    assert not CameraDetectionOline.detect_request(node, None, Trigger.Response()).success
    assert CameraDetectionOline.go_home_request(node, None, Trigger.Response()).success
    assert node.phase == 'DONE' and node.return_reason == 'go_home'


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
