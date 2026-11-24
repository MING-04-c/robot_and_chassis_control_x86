"""Portable route storage without ROS or physical devices."""
from pathlib import Path
import pytest
from masc_chassis_user_control.route_paths import resolve_route_path, workspace_directory


@pytest.mark.parametrize('username', ['robot', 'tiema'])
@pytest.mark.parametrize('layout', ['source', 'isolated', 'merged'])
def test_workspace_root_on_either_computer(tmp_path, monkeypatch, username, layout):
    monkeypatch.delenv('ROBOT_ROUTES_DIR', raising=False)
    workspace = tmp_path/username/'project/robot_and_chassis_control-main/ros_ws'
    if layout == 'source':
        marker = workspace/'src/masc_chassis_user_control/package.xml'
        marker.parent.mkdir(parents=True)
        marker.touch()
        anchor = marker.parent/'masc_chassis_user_control/route_paths.py'
    else:
        prefix = 'masc_chassis_user_control/' if layout == 'isolated' else ''
        anchor = workspace/('install/'+prefix+'lib/python3.12/site-packages/masc_chassis_user_control/route_paths.py')
    assert workspace_directory(anchor) == workspace
    assert resolve_route_path('routes/recordings/route_01.json', anchor) == workspace/'routes/recordings/route_01.json'


def test_default_ignores_terminal_directory(tmp_path, monkeypatch):
    monkeypatch.delenv('ROBOT_ROUTES_DIR', raising=False)
    expected = resolve_route_path('routes')
    monkeypatch.chdir(tmp_path)
    assert resolve_route_path('routes') == expected


def test_absolute_directory_does_not_require_workspace(tmp_path):
    assert resolve_route_path(str(tmp_path/'custom'), '/unknown/file.py') == tmp_path/'custom'


def test_environment_directory_shared_by_recording_and_replay(tmp_path, monkeypatch):
    directory = tmp_path/'my routes'
    monkeypatch.setenv('ROBOT_ROUTES_DIR', str(directory))
    assert resolve_route_path('routes') == directory
    assert resolve_route_path('routes/standards/route_01/standard_route.json') == directory/'standards/route_01/standard_route.json'
    assert resolve_route_path('routes/recordings/route_01.json') == directory/'recordings/route_01.json'


def test_relative_environment_override_rejected(monkeypatch):
    monkeypatch.setenv('ROBOT_ROUTES_DIR', 'relative/path')
    with pytest.raises(ValueError, match='must be absolute'):
        resolve_route_path('routes')
