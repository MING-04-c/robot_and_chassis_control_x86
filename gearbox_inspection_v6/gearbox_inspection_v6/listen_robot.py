#!/usr/bin/env python3
"""麒麟端常驻监听：海康照片、RGB-D采集包、任务状态；无需ROS或相机SDK。"""
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import select
import shutil
import socket
import sys
import tempfile
import threading
import time
from uuid import uuid4
import zipfile

import capture_transfer as rgbd
import capture_storage as storage
from industrial_pc_hk_receiver import receive_frame
from industrial_pc_protocol import (
    HK_CAPTURE_FILES, expected_capture_files, hk_capture_manifest_sha256, validate_detection_result,
)
from robot_tcp_common import configuration, parser, status, heartbeat, request
from industrial_pc_heartbeat import HeartbeatWatch


def atomic_json(path, value):
    temporary = path.with_name('.'+path.name+'.'+uuid4().hex)
    try:
        temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()


class RobotListener:
    def __init__(self, config):
        self.config = config
        self.output = Path(config['output_dir']).resolve()
        self.output.mkdir(parents=True, exist_ok=True)
        self.stop = threading.Event()
        self.pause_capture_acknowledgements = threading.Event()
        self.lock = threading.Lock()
        self.channels = {name: {'state': 'starting', 'count': 0} for name in ('hk', 'rgbd', 'control', 'detection', 'capture_ack')}
        self.channels['detection']['state'] = 'waiting_result'
        self.channels['capture_ack']['state'] = 'waiting'
        self.robot_status = None
        self.terminal_capture = None
        self.saved_capture_acks = set()
        self.heartbeat_enabled = config.get('heartbeat_enabled', True)
        self.heartbeat_watch = HeartbeatWatch(config.get('heartbeat_timeout', 10.), armed=True)
        self.heartbeat_session = uuid4().hex
        self.heartbeat_sequence = 0
        self.heartbeat_state = None
        self.heartbeat_server = None
        self.intervention_required = False
        self.server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.server.bind((config['rgbd_bind'], config['rgbd_port']))
            self.server.listen(4)
            self.server.settimeout(.5)
        except Exception:
            self.server.close()
            raise
        self.rgbd_port = self.server.getsockname()[1]

    def update(self, channel, state, **values):
        with self.lock:
            self.channels[channel].update(state=state, **values)

    def saved(self, channel, path, **values):
        with self.lock:
            self.channels[channel]['count'] += 1
            self.channels[channel].update(state='saved', last_saved=str(path),
                                           received_at=datetime.now(timezone.utc).isoformat(), **values)
        print('[%s] 保存完成：%s' % (channel, path), flush=True)

    def receive_hk(self):
        """9002作为客户端长期连接；无照片时正常等待，不按空闲超时重连。"""
        while not self.stop.is_set():
            self.update('hk', 'connecting')
            try:
                with socket.create_connection((self.config['robot_host'], self.config['hk_port']),
                                              timeout=self.config['timeout']) as connection:
                    connection.settimeout(10)
                    self.update('hk', 'connected', error=None)
                    while not self.stop.is_set():
                        if not select.select([connection], [], [], .5)[0]:
                            continue
                        self.update('hk', 'receiving')
                        header, payload = receive_frame(connection)
                        capture_set = header.get('capture_set_id')
                        if not isinstance(capture_set, str) or not re.fullmatch(r'[A-Za-z0-9_.-]{1,128}', capture_set):
                            capture_set = 'legacy_'+hashlib.sha256(json.dumps(header, sort_keys=True).encode()).hexdigest()
                        destination = storage.save_hk(self.output, capture_set, header, payload)
                        self.saved('hk', destination, capture_index=header.get('capture_index', 1),
                                   capture_set_id=capture_set, error=None)
            except ConnectionRefusedError:
                # 按需拍照任务在采完前不会开放9002，持续等待发送端即可。
                self.update('hk', 'waiting_sender', error=None)
                self.stop.wait(1)
            except Exception as error:
                self.update('hk', 'reconnecting', error=str(error))
                self.stop.wait(1)

    def receive_depth_connection(self, connection):
        """完整接收、校验、解压后回ACK；失败清理临时数据并继续监听下一连接。"""
        staging = Path(tempfile.mkdtemp(prefix='.rgbd-', dir=self.output))
        try:
            if rgbd.read_exact(connection, 4) != rgbd.MAGIC:
                raise ValueError('深度通道协议标识应为RGBD')
            header = rgbd.read_json(connection)
            if not isinstance(header, dict):
                raise ValueError('深度包头必须为JSON对象')
            size = header.get('size')
            if (header.get('version') != 1 or type(size) is not int or not 1 <= size <= rgbd.MAX_ARCHIVE):
                raise ValueError('深度包版本或体积无效')
            archive_path = staging/'source.zip'
            remaining = size
            digest = hashlib.sha256()
            with archive_path.open('wb') as stream:
                while remaining:
                    block = rgbd.read_exact(connection, min(1024*1024, remaining))
                    stream.write(block)
                    digest.update(block)
                    remaining -= len(block)
                    self.update('rgbd', 'receiving', bytes_received=size-remaining, bytes_total=size)
            actual = digest.hexdigest()
            if actual != header.get('sha256'):
                raise ValueError('深度ZIP SHA256不一致')
            self.update('rgbd', 'verifying')
            count = rgbd.verify_archive(archive_path)
            data = staging/'groups'
            data.mkdir()
            # verify_archive 已拒绝路径越界、符号链接及过量解压，目标是全新的私有临时目录。
            with zipfile.ZipFile(archive_path) as archive:
                archive.extractall(data)
            summary_path = data/'dataset_summary.json'
            summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
            previous = storage.archive_record(self.output, actual)
            entries = previous
            if entries is None:
                entries = {'sessions': [], 'directories': []}
                folders = sorted(data.glob('camera_v5_4_*/attempt_*/capture_manifest.json'))
                for manifest in folders:
                    folder = manifest.parent
                    identity = (summary.get('task_run_id') if len(folders) == 1 else None)
                    identity = identity or folder.parent.name[len('camera_v5_4_'):]
                    destination = storage.save_rgbd(self.output, identity, folder, summary.get('capture_name'))
                    entries['sessions'].append(identity)
                    entries['directories'].append(str(destination.relative_to(self.output)))
                storage.archive_record(self.output, actual, entries)
            destination = self.output/entries['directories'][0]
            rgbd.write_json(connection, {'ok': True, 'groups': count, 'sha256': actual,
                                        'saved_to': str(destination), 'duplicate': previous is not None})
            self.saved('rgbd', destination, group_count=count, duplicate=previous is not None,
                       capture_set_id=entries['sessions'][0], error=None)
        except Exception as error:
            self.update('rgbd', 'error', error=str(error))
            try:
                rgbd.write_json(connection, {'ok': False, 'error': str(error)})
            except OSError:
                pass
        finally:
            if staging.exists():
                shutil.rmtree(staging)

    def receive_depth(self):
        self.update('rgbd', 'listening', endpoint='%s:%d' % (self.config['rgbd_bind'], self.rgbd_port))
        while not self.stop.is_set():
            try:
                connection, peer = self.server.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            with connection:
                connection.settimeout(30)
                self.update('rgbd', 'connected', peer=peer[0])
                self.receive_depth_connection(connection)

    def save_detection_results(self, robot_status):
        """轮询可补收多条结果；ID去重并原子保存，监听重启也不会重复生成文件。"""
        directory = self.output/'detection_results'
        for value in (robot_status or {}).get('detection_results', []):
            result = validate_detection_result(value)
            directory.mkdir(exist_ok=True)
            identity = result['result_id']
            destination = directory/(hashlib.sha256(identity.encode()).hexdigest()+'.json')
            if destination.exists():
                if json.loads(destination.read_text()) != result:
                    raise ValueError('同一检测结果ID的内容发生变化')
                continue
            atomic_json(destination, result)
            reading = result.get('measurement')
            self.saved('detection', destination, point_id=result['point_id'],
                       value=reading['value'] if reading else None, success=result['success'])
            print('[测厚] 点=%s 回位完成=%s 成功=%s 最新读数=%s' % (
                result['point_id'], result['returned_home'], result['success'],
                ('%s %s' % (reading['value'], reading['unit'])) if reading else '未取得'), flush=True)

    def snapshot(self):
        with self.lock:
            return {'updated_at': datetime.now(timezone.utc).isoformat(),
                    'channels': {key: dict(value) for key, value in self.channels.items()},
                    'robot_status': self.robot_status,
                    'terminal_capture': dict(self.terminal_capture) if self.terminal_capture else None,
                    'heartbeat': dict(self.heartbeat_watch.snapshot(), enabled=self.heartbeat_enabled,
                                      session_id=self.heartbeat_session, server_id=self.heartbeat_server,
                                      intervention_required=self.intervention_required,
                                      sequence=self.heartbeat_sequence) if self.heartbeat_enabled else {'enabled': False}}

    def poll_control(self):
        if not self.heartbeat_enabled:
            return status(self.config)
        self.heartbeat_sequence += 1
        response = heartbeat(self.config, self.heartbeat_session, self.heartbeat_sequence)
        server_id = response['heartbeat']['server_id']
        if self.heartbeat_server is not None and server_id != self.heartbeat_server:
            self.intervention_required = True
            print('[心跳] 机器人通讯进程已重启，请人工核对任务，重新获取当前状态', flush=True)
        self.heartbeat_server = server_id
        self.heartbeat_watch.observe()
        return response

    def report_heartbeat(self):
        if not self.heartbeat_enabled:
            return
        state = self.heartbeat_watch.snapshot()['state']
        if state != self.heartbeat_state:
            if state == 'timed_out':
                self.intervention_required = True
                print('[心跳] E9901 心跳超时，持续重连中，请人工检查网络和任务状态', flush=True)
            elif state == 'connected':
                print('[心跳] 机器人通讯已连接或恢复'+
                      ('；请人工核对任务，不会自动启动或继续' if self.intervention_required else ''), flush=True)
            self.heartbeat_state = state

    def acknowledge_saved_capture(self, robot_status):
        """校验并确认机器人本批实际需要的落盘图像。"""
        if self.pause_capture_acknowledgements.is_set():
            return
        camera = (robot_status or {}).get('camera_detection') or {}
        data = camera.get('data') or {}
        if not camera.get('fresh') or not data.get('oline_mode') or data.get('state') != 'WAIT_SAVED':
            return
        identity = data.get('run_id')
        if identity in self.saved_capture_acks:
            return
        expected = expected_capture_files(data)
        terminal_photo = None
        path = self.output/'.capture_index.json'
        if not path.is_file():
            return
        with storage.index(self.output) as index:
            record = index['sessions'].get(identity)
            if not record or not all(name in record['files'] for name in expected):
                return
            files = {name: record['files'][name] for name in expected}
            digest = (hk_capture_manifest_sha256(identity, files['hk.jpg']) if expected == HK_CAPTURE_FILES
                      else record.get('rgbd', {}).get('capture_manifest_sha256'))
            if not digest or digest != data.get('capture_manifest_sha256'):
                raise ValueError('当前照片的清单哈希与机器人不一致')
            for name, checksum in files.items():
                if storage.digest(storage.file_path(self.output, record, name)) != checksum:
                    raise ValueError('照片落盘校验失败：'+name)
            if expected == HK_CAPTURE_FILES:
                terminal_photo = storage.file_path(self.output, record, 'hk.jpg')
        moved = storage.group_capture_images(self.output, identity, data.get('station_role'), data.get('root_run_id'))
        if moved:
            locations = {str(source): str(destination) for source, destination in moved.items()}
            rgbd_locations = {str(source.parent): str(destination.parent)
                              for source, destination in moved.items() if source.suffix == '.png'}
            with self.lock:
                for channel, paths in (('hk', locations), ('rgbd', rgbd_locations)):
                    saved = self.channels[channel]
                    previous = saved.get('last_saved')
                    if saved.get('capture_set_id') == identity and previous in paths:
                        saved['last_saved'] = paths[previous]
        payload = dict(schema='paint_robot_capture_saved_v1', message_id='saved-'+identity,
                       capture_set_id=identity, capture_manifest_sha256=data['capture_manifest_sha256'],
                       files_sha256=files)
        if terminal_photo is not None:
            with self.lock:
                self.terminal_capture = {
                    'capture_set_id': identity,
                    'root_run_id': data.get('root_run_id'),
                    'capture_manifest_sha256': digest,
                    'path': str(moved.get(terminal_photo, terminal_photo)),
                }
        try:
            response = request(self.config, payload, retries=0, cancelled=self.pause_capture_acknowledgements.is_set)
        except InterruptedError:
            if self.pause_capture_acknowledgements.is_set():
                return
            raise
        if response.get('ok') is not True:
            raise ValueError('照片保存确认被拒绝：'+str(response.get('reason') or response.get('message')))
        self.saved_capture_acks.add(identity)
        self.update('capture_ack', 'confirmed', capture_set_id=identity, error=None)
        print('[oline] ' + '、'.join(expected) + ' 已校验保存，已确认批次：' + identity, flush=True)

    def run(self):
        threads = [threading.Thread(target=method, daemon=True)
                   for method in (self.receive_hk, self.receive_depth)]
        for thread in threads:
            thread.start()
        print('持续监听已启动，Ctrl+C退出；数据目录：'+str(self.output), flush=True)
        try:
            while not self.stop.is_set():
                try:
                    response = self.poll_control()
                    if response.get('ok') is not True:
                        raise ValueError(str(response.get('reason', '状态查询被拒绝')))
                except (OSError, EOFError, ValueError) as error:
                    with self.lock:
                        self.robot_status = None
                        self.channels['control'].update(state='reconnecting', error=str(error))
                else:
                    current = response.get('robot_status') or {}
                    with self.lock:
                        self.robot_status = current
                        self.channels['control']['count'] += 1
                        self.channels['control'].update(state='connected', error=None)
                    try:
                        self.acknowledge_saved_capture(current)
                    except (OSError, EOFError, ValueError) as error:
                        camera = ((current.get('camera_detection') or {}).get('data') or {})
                        self.update('capture_ack', 'error', capture_set_id=camera.get('run_id'), error=str(error))
                    try:
                        self.save_detection_results(current)
                        for name in ('normal', 'abnormal'):
                            packet = current.get(name+'_status')
                            if isinstance(packet, dict):
                                folder = self.output/'status'
                                folder.mkdir(exist_ok=True)
                                atomic_json(folder/(name+'.json'), packet)
                    except (OSError, ValueError) as error:
                        print('[保存状态失败] '+str(error), flush=True)
                    for fault in (current.get('abnormal_status') or {}).get('active_faults', []):
                        print('[异常状态] %s 来源=%s 原始码=%s %s' % (
                            fault['error_code'], fault['source'], fault.get('native_error_code'), fault['message']), flush=True)
                self.report_heartbeat()
                snapshot = self.snapshot()
                try:
                    atomic_json(self.output/'.listener_status.json', snapshot)
                except OSError as error:
                    print('[保存监听状态失败] '+str(error), flush=True)
                states = ' | '.join('%s=%s(%d)' % (name, value['state'], value['count'])
                                    for name, value in snapshot['channels'].items())
                task = (snapshot['robot_status'] or {}).get('task', {})
                task_data = task.get('data') or {}
                detail = ('任务=%s phase=%s step=%s/%s fresh=%s' % (
                    task_data.get('workflow', '未收到'), task_data.get('phase', '-'),
                    task_data.get('step_index', '-'), task_data.get('step_count', '-'), task.get('fresh', False)))
                detail += ' start_service=%s' % ((snapshot['robot_status'] or {}).get('start_service_ready', False))
                detail += ' capture_service=%s' % ((snapshot['robot_status'] or {}).get('capture_service_ready', False))
                detail += ' active=%s 循迹=%s' % (task_data.get('active', '-'), task_data.get('follow_state', '-'))
                power = (snapshot['robot_status'] or {}).get('chassis_power') or {}
                battery = power.get('battery_percent')
                charging = power.get('charging')
                detail += ' 电量=%s 充电=%s' % (
                    ('%s%%' % battery) if battery is not None else '未知',
                    '未知' if charging is None else ('充电中' if charging else '未充电'))
                if task_data.get('failed'):
                    detail += ' 任务失败='+str(task_data.get('failure_reason', ''))
                errors = '; '.join('%s: %s' % (key, value['error'])
                                   for key, value in snapshot['channels'].items() if value.get('error'))
                print(time.strftime('[%H:%M:%S] ')+states+' | '+detail+(' | '+errors if errors else ''), flush=True)
                self.stop.wait(self.config['status_interval'])
        except KeyboardInterrupt:
            pass
        finally:
            self.stop.set()
            self.server.close()
            for thread in threads:
                thread.join(timeout=1)
            self.update('control', 'stopped')
            atomic_json(self.output/'.listener_status.json', self.snapshot())


def main():
    cli = parser(__doc__)
    args = cli.parse_args()
    RobotListener(configuration(args)).run()


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as error:
        print('ERROR: '+str(error), file=sys.stderr)
        sys.exit(1)
