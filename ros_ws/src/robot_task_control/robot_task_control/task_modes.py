"""Select local/online operation without duplicating motion and safety recipes."""
from copy import deepcopy


def local_station_inspection(flow):
    steps = flow['steps']
    forward = next(i for i, step in enumerate(steps)
                   if step['action'] == 'line_follow' and step.get('drive_direction') == 'forward')
    camera = next(i for i, step in enumerate(steps) if i > forward and step['action'] == 'camera_detection')
    reverse = next(i for i, step in enumerate(steps)
                   if i > camera and step['action'] == 'line_follow' and step.get('drive_direction') == 'reverse')
    steps[forward].update(finish_at_first_marker=False, service_intermediate_stations=True,
                          auto_continue_station=True)
    flow['station_steps'] = deepcopy(steps[forward+1:reverse])
    steps[camera] = dict(action='final_capture', step_timeout_sec=300.)
    steps[reverse]['reverse_skip_intermediate_markers'] = True


def mode_config(document, mode='local', workflow='full', auto_start=None):
    if mode not in ('local', 'online') or workflow not in ('full', 'line', 'photo'):
        raise ValueError('mode requires local/online; workflow requires full/line/photo')
    if auto_start is not None and type(auto_start) is not bool:
        raise ValueError('auto_start must be boolean')
    config = deepcopy(document)
    system, flow = config['system'], config['workflow']
    flow.update(task_mode=mode, task_profile=workflow,
                remote_detection_cycles=mode == 'online' and workflow != 'line')
    flow['name'] = ('robot_task_station_cycle' if config.get('station_joint_postures')
                    else 'robot_task_'+mode+'_'+workflow)
    if mode == 'online':
        system['auto_start'] = False
        config['tcp'].update(enabled=True, enable_status_monitor=True)
        config['camera_detection_task']['ros__parameters'].update(
            target_source='tcp', auto_start=False, capture_local=True)
        config['capture']['local_only'] = False
    else:
        config['camera_detection_task']['ros__parameters']['target_source'] = 'local'
        config['capture']['local_only'] = True
    if auto_start is not None:
        system['auto_start'] = auto_start
    # Full and line profiles return along the standard route to the charging dock.
    system['line_charging_mode'] = workflow != 'photo'
    camera = config['camera_detection_task']['ros__parameters']
    camera['low_battery_return_enabled'] = mode == 'online' and workflow == 'full'
    camera['low_battery_threshold'] = 10.0
    if workflow == 'photo':
        flow['steps'] = [s for s in flow['steps'] if s['action'] == 'camera_detection']
    elif workflow == 'line':
        flow['steps'] = [s for s in flow['steps']
                         if s['action'] in ('wait_chassis_stopped', 'line_follow')]
        for step in flow['steps']:
            if step['action'] == 'line_follow':
                step.update(skip_intermediate_markers=True, intermediate_stop_seconds=5.0)
                if step.get('drive_direction') == 'forward':
                    step['finish_at_first_marker'] = False
    elif mode == 'local' and flow.get('local_station_inspection', False):
        local_station_inspection(flow)
    if not flow['steps']:
        raise ValueError('Selected workflow contains no steps')
    return config
