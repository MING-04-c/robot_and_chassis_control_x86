"""Generate the online middle inspection, terminal photo and return workflow."""
from copy import deepcopy
import math


STATION_ROLES = ('middle_detect', 'terminal_photo', 'middle_wait')
STATION_JOINT_NAMES = tuple(
    station+'_'+name for station in ('middle', 'terminal')
    for name in ('transition_1', 'transition_2'))


def station_cycle_config(config, poses):
    flow = config['workflow']
    steps = flow['steps']
    forward = next(i for i, s in enumerate(steps) if s['action'] == 'line_follow'
                   and s.get('drive_direction') == 'forward')
    camera = next(i for i, s in enumerate(steps) if s['action'] == 'camera_detection')
    reverse = next(i for i, s in enumerate(steps) if s['action'] == 'line_follow'
                   and s.get('drive_direction') == 'reverse')
    arm_out = steps[forward+1:camera]
    arm_in = steps[camera+1:reverse]
    joints = {}
    station_steps = {}
    transition_sources = {'detection_ready': 'transition_1', 'detection_ready_2': 'transition_2'}
    required = {'photo', *transition_sources.values()}
    if not isinstance(poses, dict) or set(poses) != {'middle', 'terminal'}:
        raise ValueError('station_poses must define middle and terminal')
    for name, values in poses.items():
        if not isinstance(values, dict):
            raise ValueError(f'station_poses.{name} must be a mapping')
        waypoints = [f'waypoint_{i}' for i in range(1, len(set(values)-required)+1)]
        if len(waypoints) < 2 or set(values) != required | set(waypoints):
            raise ValueError(f'station_poses.{name} requires transition_1, transition_2, photo '
                             'and consecutive waypoints starting with waypoint_1 and waypoint_2')
        for transition in transition_sources.values():
            joints[name+'_'+transition] = coordinates(values[transition], 6, name+'.'+transition)
        outgoing, incoming = deepcopy(arm_out), deepcopy(arm_in)
        outward_moves = [step for step in outgoing if step['action'] == 'arm_move']
        inward_moves = [step for step in incoming if step['action'] == 'arm_move']
        base_count = len(inward_moves)
        if base_count < 2 or len(outward_moves) != base_count+1:
            raise ValueError('station inspection requires mirrored intermediate poses and a photo pose')
        if len(waypoints) < base_count:
            # 允许沿用只配置了两个中间位的旧站点文件。
            omitted = {id(step) for step in outward_moves[len(waypoints):-1]}
            omitted.update(id(step) for step in inward_moves[:base_count-len(waypoints)])
            outgoing = [step for step in outgoing if id(step) not in omitted]
            incoming = [step for step in incoming if id(step) not in omitted]
            outward_moves = outward_moves[:len(waypoints)] + [outward_moves[-1]]
            inward_moves = inward_moves[-len(waypoints):]
        extra = waypoints[base_count:]
        extra_out = [dict(deepcopy(outward_moves[-2]), name=f'to_{name}_{key}') for key in extra]
        extra_in = [dict(deepcopy(inward_moves[0]), name=f'return_{name}_{key}') for key in reversed(extra)]
        photo_index = outgoing.index(outward_moves[-1])
        retract_index = incoming.index(inward_moves[0])
        outgoing[photo_index:photo_index] = extra_out
        incoming[retract_index:retract_index] = extra_in
        outward_moves = outward_moves[:-1]+extra_out+outward_moves[-1:]
        for stage, step in zip([*waypoints, 'photo'], outward_moves):
            pose = values[stage]
            if not isinstance(pose, dict) or set(pose) != {'position', 'orientation'}:
                raise ValueError(f'{name}.{stage} requires position and orientation')
            step['target_pose'].update(
                position=coordinates(pose['position'], 3, name+'.'+stage+'.position'),
                orientation=coordinates(pose['orientation'], 3, name+'.'+stage+'.orientation'))
            step['record_joint_waypoint'] = f'{name}.{stage}'
        for index, step in enumerate(extra_in+inward_moves, 1):
            outbound = outward_moves[-1-index]
            step['target_pose'] = deepcopy(outbound['target_pose'])
            step['return_joint_waypoint'] = outbound['record_joint_waypoint']
            step['return_from_joint_waypoint'] = outward_moves[-index]['record_joint_waypoint']
        for step in outgoing+incoming:
            if step['action'] == 'arm_posture':
                step['posture'] = name+'_'+transition_sources[step['posture']]
        incoming.append(dict(action='arm_posture', posture='travel_direct',
                             step_timeout_sec=flow.get('travel_posture_timeout_sec', 600.)))
        station_steps[name] = (outgoing, incoming)

    initial = dict(steps[forward], name='to_middle_inspection', finish_at_first_marker=False,
                   stop_at_intermediate=True, skip_intermediate_markers=False)
    terminal = dict(steps[forward], name='middle_to_terminal', finish_at_first_marker=False,
                    skip_intermediate_markers=True, route_segment='forward')
    back = dict(steps[reverse], name='return_to_saved_middle', stop_at_intermediate=True,
                skip_intermediate_markers=False, route_segment='return_saved')
    home = dict(steps[reverse], name='middle_to_charging_dock', route_segment='home')
    middle_out, middle_in = station_steps['middle']
    terminal_out, terminal_in = station_steps['terminal']
    if arm_out[0]['action'] != 'wait_chassis_stopped':
        raise ValueError('station inspection requires a chassis stop before opening the arm')
    flow['steps'] = [
        *steps[:forward], initial, *middle_out, camera_step('middle_detect'), *middle_in,
        terminal, *terminal_out, camera_step('terminal_photo'), *terminal_in, back,
        *deepcopy(middle_out), camera_step('middle_wait'), *deepcopy(middle_in),
        home, *steps[reverse+1:],
    ]
    flow['name'] = 'robot_task_station_cycle'
    config['camera_detection_task']['ros__parameters']['station_return_enabled'] = True
    config['station_joint_postures'] = joints


def coordinates(values, size, field):
    if (not isinstance(values, list) or len(values) != size
            or any(type(value) not in (int, float) or not math.isfinite(value) for value in values)):
        raise ValueError(f'{field} requires {size} finite numbers')
    return list(values)


def camera_step(role):
    return dict(action='camera_detection', station_role=role, step_timeout_sec=1200.)


def early_home_steps(steps, current_index, role):
    """Keep the current station's arm retract and choose the correct route anchor."""
    next_drive = next(i for i in range(current_index+1, len(steps))
                      if steps[i]['action'] == 'line_follow')
    home_drive = next(i for i in range(next_drive, len(steps)) if steps[i].get('route_segment') == 'home')
    home = deepcopy(steps[home_drive:])
    if role == 'terminal_photo':
        home[0].pop('route_segment')
    return steps[current_index+1:next_drive] + home
