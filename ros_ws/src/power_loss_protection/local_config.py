"""Resolve local user/workspace without embedding another computer's home."""
import os
from pathlib import Path
import pwd


def login_user():
    name = os.environ.get('SUDO_USER')
    if name and name != 'root':
        return pwd.getpwnam(name).pw_name
    user = pwd.getpwuid(os.getuid())
    if user.pw_uid == 0:
        raise ValueError('Cannot detect a non-root ROS user; specify --user LOGIN or robot_user explicitly')
    return user.pw_name


def source_workspace(directory):
    for parent in (Path(directory).resolve(), *Path(directory).resolve().parents):
        if (parent/'scripts/robot_env.bash').is_file() and (parent/'src').is_dir():
            return str(parent)
    raise ValueError('Cannot find ros_ws; specify --workspace /absolute/path/ros_ws')


def resolve_local_config(config, directory, user_override='', workspace_override='', repair_invalid=False):
    result = dict(config)
    name = result.get('robot_user', 'auto')
    missing_user = False
    if repair_invalid and name != 'auto':
        try:
            pwd.getpwnam(name)
        except KeyError:
            missing_user = True
    if user_override or name == 'auto' or missing_user:
        result['robot_user'] = user_override or login_user()
    workspace = result.get('workspace', 'auto')
    missing_workspace = (repair_invalid and workspace != 'auto'
                         and not (Path(workspace)/'scripts/robot_env.bash').is_file())
    if workspace_override or workspace == 'auto' or missing_workspace:
        result['workspace'] = (str(Path(workspace_override).expanduser().resolve())
                               if workspace_override else source_workspace(directory))
    return result
