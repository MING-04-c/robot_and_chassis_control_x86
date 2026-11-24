"""Resolve route storage in the current workspace, independently of user/CWD."""
import os
from pathlib import Path


def workspace_directory(anchor=None):
    """Support source, symlink-install, isolated install and merged install."""
    location = Path(anchor or __file__).resolve()
    for directory in location.parents:
        if ((directory/'src').is_dir()
                and ((directory/'scripts/robot_env.bash').is_file()
                     or (directory/'src/masc_chassis_user_control/package.xml').is_file())):
            return directory
        if directory.name == 'install':
            return directory.parent
    raise ValueError('Cannot locate the ROS workspace; set an absolute route path or ROBOT_ROUTES_DIR')


def resolve_route_path(value, anchor=None):
    """Absolute paths stay explicit; relative paths are anchored to ros_ws."""
    if not isinstance(value, str) or not value.strip():
        raise ValueError('Route path must be a nonempty string')
    path = Path(value).expanduser()
    if path.is_absolute():
        return path
    if path.parts and path.parts[0] == 'routes':
        override = os.environ.get('ROBOT_ROUTES_DIR', '')
        if override:
            directory = Path(override).expanduser()
            if not directory.is_absolute():
                raise ValueError('ROBOT_ROUTES_DIR must be absolute')
        else:
            directory = workspace_directory(anchor)/'routes'
        return directory.joinpath(*path.parts[1:])
    return workspace_directory(anchor)/path
