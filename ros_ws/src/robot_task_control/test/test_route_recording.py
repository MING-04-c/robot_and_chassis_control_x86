"""Recording recipe and launch wiring, without hardware or motion."""
import importlib.util
from pathlib import Path
from unittest.mock import Mock, patch

import pytest
import yaml
from launch import LaunchContext
from launch.events import Shutdown

from robot_task_control.route_recording import recording_recipe, check_recording_storage
from robot_task_control.workflow_controller import WorkflowController

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT/'config/recording/route_recording.yaml'
CONTROL = ROOT.parent/'masc_chassis_user_control/config/line_follow.yaml'


def test_default_records_without_an_old_standard_and_saves_before_reverse(tmp_path):
    settings, recipe = recording_recipe(CONFIG)
    assert settings['route_name'] == 'route_01'
    assert settings['route_file'].endswith('/routes/recordings/route_01.json')
    assert settings['standard_file'].endswith('/routes/standards/route_01/standard_route.json')
    path = tmp_path/'workflow.yaml'
    path.write_text(yaml.safe_dump(recipe))
    flow = WorkflowController.load_workflow(path)
    assert flow['auto_start'] is True and flow['lock_chassis_between_steps'] is True
    assert [s['action'] for s in flow['steps']] == [
        'wait_chassis_stopped', 'line_follow', 'wait_chassis_stopped',
        'save_line_route', 'delay', 'line_follow', 'wait_chassis_stopped']
    forward, reverse = flow['steps'][1], flow['steps'][5]
    assert forward['drive_direction'] == 'forward' and not forward['finish_at_first_marker']
    assert forward['skip_intermediate_markers'] and forward['require_final_marker']
    assert reverse['drive_direction'] == 'reverse' and reverse['return_to_start']
    assert reverse['skip_intermediate_markers']
    assert forward['intermediate_stop_seconds'] == reverse['intermediate_stop_seconds'] == 5.
    assert not any(s['action'].startswith('arm_') for s in flow['steps'])


@pytest.mark.parametrize('name', ['../route', '/tmp/route', 'two names', '.', 'a'*65])
def test_recording_name_cannot_escape_routes(name):
    with pytest.raises(ValueError):
        recording_recipe(CONFIG, name)


def test_named_recording_keeps_separate_raw_and_standard():
    settings, _ = recording_recipe(CONFIG, 'route_02')
    assert settings['route_file'].endswith('/recordings/route_02.json')
    assert settings['standard_file'].endswith('/standards/route_02/standard_route.json')


def test_custom_directory_applies_to_raw_standard_and_station_log(tmp_path):
    directory = tmp_path/'tiema routes'
    settings, _ = recording_recipe(CONFIG, 'route_02', str(directory))
    assert Path(settings['route_file']) == directory/'recordings/route_02.json'
    assert Path(settings['standard_file']) == directory/'standards/route_02/standard_route.json'
    assert Path(settings['station_log_file']) == directory/'recordings/route_02_station_log.json'
    check_recording_storage(settings)
    assert not Path(settings['route_file']).exists()
    assert not Path(settings['standard_file']).exists()


def test_unusable_storage_fails_before_hardware(tmp_path):
    module = load_launch()
    directory = tmp_path/'not_a_directory'
    directory.touch()
    ctx = context(False)
    ctx.launch_configurations['routes_dir'] = str(directory)
    with patch.object(module, 'Node') as node, patch.object(module, 'IncludeLaunchDescription') as include:
        with pytest.raises(ValueError, match='not writable'):
            module.launch_setup(ctx)
        node.assert_not_called()
        include.assert_not_called()


def load_launch():
    spec = importlib.util.spec_from_file_location('recording_launch', ROOT/'launch/record_route.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context(validate):
    result = LaunchContext()
    result.launch_configurations.update(config_file=str(CONFIG), route_name='',
                                        control_params=str(CONTROL), validate_only=str(validate).lower())
    return result


def test_validation_never_constructs_hardware_or_creates_a_recording():
    module = load_launch()
    with patch.object(module, 'Node') as node, patch.object(module, 'IncludeLaunchDescription') as include:
        assert module.launch_setup(context(True)) == []
        node.assert_not_called()
        include.assert_not_called()


def test_launch_uses_disabled_recording_follower_mux_and_automatic_workflow():
    module = load_launch()
    with patch.object(module, 'Node') as node, patch.object(module, 'IncludeLaunchDescription') as include:
        actions = module.launch_setup(context(False))
    child = dict(include.call_args.kwargs['launch_arguments'])
    assert child['enabled'] == child['dry_run'] == 'false'
    assert child['drive_direction'] == 'forward'
    assert child['station_log_file'].endswith('/routes/recordings/route_01_station_log.json')
    assert child['cmd_vel_topic'] == '/robot_control/line_follow/cmd_vel'
    assert child['forward_speed'] == '0.03' and child['reverse_speed'] == '0.05'
    assert child['charging_mode'] == 'false'
    nodes = {call.kwargs['name']: call.kwargs['parameters'][0] for call in node.call_args_list}
    assert set(nodes) == {'chassis_velocity_mux', 'task_controller'}
    assert nodes['chassis_velocity_mux']['enabled_on_startup'] is False
    controller = nodes['task_controller']
    assert controller['check_devices_on_startup'] and controller['auto_start']
    assert controller['use_velocity_mux'] and not controller['stop_pid_before_follow']
    assert controller['standard_route_output'].endswith('/standards/route_01/standard_route.json')
    workflow = Path(controller['workflow_file'])
    try:
        assert WorkflowController.load_workflow(workflow)['name'] == 'record_route_route_01'
        # Explicitly exercise the launch's OnShutdown cleanup callback.
        handler = actions[1].event_handler
        ctx = context(False)
        for action in handler.handle(Shutdown(reason='unit cleanup'), ctx):
            action.execute(ctx)
        assert not workflow.exists()
    finally:
        workflow.unlink(missing_ok=True)


def test_quality_failure_does_not_allow_reverse():
    node = Mock()
    response = Mock(success=True, message='{"snapshot_file": "/missing/recording.json"}')
    future = Mock()
    future.result.return_value = response
    node.standard_output = '/unused/standard.json'
    node.run_id = 'recording'
    with patch('robot_task_control.standard_route.publish_standard', side_effect=ValueError('quality failed')):
        WorkflowController.on_route_checkpoint(node, future)
    node.fail_workflow.assert_called_once()
    node.complete_step.assert_not_called()
