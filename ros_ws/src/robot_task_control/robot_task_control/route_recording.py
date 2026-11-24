"""Validated one-shot recording recipe; reuses the normal workflow controller."""
from pathlib import Path
import math
import re
import tempfile

import yaml
from masc_chassis_user_control.route_paths import resolve_route_path


def recording_recipe(config_file, route_name='', routes_directory=''):
    settings = yaml.safe_load(Path(config_file).expanduser().read_text())
    keys = {'routes_directory', 'route_name', 'forward_speed', 'reverse_speed',
            'show_window', 'charging_mode', 'intermediate_stop_seconds'}
    if not isinstance(settings, dict) or set(settings) != keys:
        raise ValueError('Invalid route recording settings')
    name = route_name or settings['route_name']
    if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,63}', name):
        raise ValueError('route_name must contain only letters, digits, underscores or hyphens')
    directory = resolve_route_path(routes_directory or settings['routes_directory'])
    for key, maximum in (('forward_speed', .1), ('reverse_speed', .05)):
        speed = settings[key]
        if type(speed) not in (int, float) or not math.isfinite(speed) or not .01 <= speed <= maximum:
            raise ValueError(f'{key} must be 0.01..{maximum} m/s')
    for key in ('show_window', 'charging_mode'):
        if type(settings[key]) is not bool:
            raise ValueError(f'{key} must be boolean')
    dwell = settings['intermediate_stop_seconds']
    if type(dwell) not in (int, float) or not math.isfinite(dwell) or not 0 <= dwell <= 60.:
        raise ValueError('intermediate_stop_seconds must be 0..60 seconds')
    settings = dict(settings, route_name=name, routes_directory=str(directory),
                    route_file=str(directory/'recordings'/(name+'.json')),
                    station_log_file=str(directory/'recordings'/(name+'_station_log.json')),
                    standard_file=str(directory/'standards'/name/'standard_route.json'))
    forward = dict(action='line_follow', drive_direction='forward',
                   finish_at_first_marker=False, skip_intermediate_markers=True,
                   intermediate_stop_seconds=dwell,
                   until_untrusted=True, require_final_marker=True,
                   boundary_wait_sec=5., marker_confirm_timeout_sec=5.,
                   progress_timeout_sec=5., step_timeout_sec=900.)
    reverse = dict(forward, drive_direction='reverse', return_to_start=True)
    stopped = dict(action='wait_chassis_stopped', stable_seconds=1., step_timeout_sec=15.)
    workflow = dict(name='record_route_'+name, auto_start=True,
                    lock_chassis_between_steps=True, device_check_timeout_sec=120.,
                    device_ready_stable_sec=1., steps=[
                        dict(stopped), forward, dict(stopped),
                        dict(action='save_line_route', step_timeout_sec=30.),
                        dict(action='delay', seconds=.5, step_timeout_sec=5.),
                        reverse, dict(stopped)])
    return settings, {'workflow': workflow}


def check_recording_storage(settings):
    """Fail before hardware starts if the selected storage is not writable."""
    directory = Path(settings['routes_directory'])
    for target in (directory/'recordings', Path(settings['standard_file']).parent):
        try:
            target.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryFile(dir=target):
                pass
        except OSError as error:
            raise ValueError(f'Route storage is not writable: {target}. '
                             f'Choose a writable routes_dir. {error}') from error
