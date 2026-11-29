"""Host-paced photo/detect cycles, reusing the real guarded detector unchanged."""
import json
import math
from time import monotonic
from uuid import uuid4

from std_msgs.msg import String
from std_srvs.srv import Trigger
from masc_chassis_msgs.msg import BmsStatus, CommStatus
from industrial_pc_protocol import HK_CAPTURE_FILES, THREE_CAPTURE_FILES, expected_capture_files

from robot_task_control.camera_detection_task import CameraDetectionTask
from robot_task_control.station_cycle import STATION_ROLES

HOME_WAIT_STATES = ('WAIT_DETECT', 'WAIT_NEXT', 'WAIT_SECOND_REQUEST')
TERMINAL_RETURN_STATES = ('WAIT_TERMINAL_RETURN', 'WAIT_TERMINAL_RESULT')
FEEDBACK_TIMEOUT = '关节、原始力或滤波力数据超时'


class CameraDetectionOline(CameraDetectionTask):
    def __init__(self):
        super().__init__()
        if self.target_source != 'tcp' or self.auto_start:
            raise ValueError('oline requires TCP points and workflow-triggered start')
        self.detection_requested = False
        self.home_requested = False
        self.completed_cycles = 0
        self.last_cycle_error = ''
        self.low_battery_enabled = bool(self.declare_parameter('low_battery_return_enabled', False).value)
        self.low_battery_threshold = float(self.declare_parameter('low_battery_threshold', 10.0).value)
        if not math.isfinite(self.low_battery_threshold) or not 0 < self.low_battery_threshold <= 100:
            raise ValueError('low_battery_threshold must be in (0,100]')
        self.power_samples = {}
        self.battery_percent = None
        self.low_battery_return_pending = False
        self.return_reason = ''
        self.station_role = 'standard'
        self.station_return_enabled = bool(self.declare_parameter('station_return_enabled', False).value)
        self.create_subscription(BmsStatus, '/masc_chassis/bms_status',
                                 lambda msg: self.cache_power('bms', msg), 10)
        self.create_subscription(CommStatus, '/masc_chassis/comm_status',
                                 lambda msg: self.cache_power('comm', msg), 10)
        self.create_service(Trigger, '~/detect', self.detect_request)
        self.create_service(Trigger, '~/go_home', self.go_home_request)
        self.create_service(Trigger, '~/return_station', self.return_station_request)
        for role in STATION_ROLES:
            self.create_service(Trigger, '~/start_'+role,
                                lambda req, response, station=role: self.start_role(station, req, response))
        self.create_subscription(String, '/industrial_pc/capture_saved', self.on_capture_saved, 10)

    def reset_cycle(self, requested):
        self.stop_capture()
        self.run_id = uuid4().hex
        self.retry_count = 0
        self.detection_requested = requested
        self.home_requested = False
        self.started_detection = False
        self.results.clear()
        self.point_ids = []
        self.targets = []
        self.snapshot = None
        self.holds = 0
        self.ready_since = None
        self.expected_point_ids.clear()
        self.completed_point_ids.clear()
        self.return_events.clear()
        self.completion_wait_started = None
        self.last_cycle_error = ''
        self.operation = None

    def start_request(self, request, response):
        if (self.phase == 'FAULT' and self.operator_stop_at is None
                and self.detail == FEEDBACK_TIMEOUT
                and (self.cancel_future is None or self.cancel_future.done())
                and monotonic()-self.detect_at < 1. and self.detect.get('stop_confirmed') is True):
            self.reset_for_new_task()
            self.transition('IDLE', '本次已到站，清理上一轮已确认停止的反馈超时')
        if self.phase == 'IDLE':
            self.station_role = 'standard'
        return super().start_request(request, response)

    def detector_state_ready(self):
        return super().detector_state_ready() or (
            self.detect.get('state') == 'FAULT' and self.detect.get('message') == FEEDBACK_TIMEOUT
            and self.detect.get('stop_confirmed') is True)

    def retry_issue(self):
        issue = self.readiness_issue()
        if issue:
            return issue
        if self.started_detection and self.detect.get('stop_confirmed') is not True:
            return '等待测厚动作停止确认'
        try:
            if self.tf_wait_since is not None and monotonic()-self.tf_wait_since >= 1.:
                self.tf_wait_since = None
            if self.snapshot and self.check_stationary():
                return ''
        except (ValueError, KeyError):
            return '机械臂已离开本轮拍照位，请中止任务并确认现场位置'
        return '等待拍照位的新鲜位姿反馈'

    def reset_for_new_task(self):
        self.reset_cycle(False)
        self.station_role = 'standard'
        self.root_run_id = self.run_id
        self.home_recorded = False
        self.posture_prepared = False
        self.tf_wait_since = None
        self.completed_cycles = 0
        self.low_battery_return_pending = False
        self.return_reason = ''

    def start_role(self, role, request, response):
        if not self.station_return_enabled:
            response.success, response.message = False, '上一站相机任务尚未结束'
            return response
        root, completed = self.root_run_id, self.completed_cycles
        response = self.start_request(request, response)
        if response.success:
            self.station_role = role
            self.detection_requested = role == 'terminal_photo'
            if role != 'middle_detect':
                self.root_run_id, self.completed_cycles = root, completed
            self.publish_oline_status()
        return response

    def detect_request(self, request, response):
        del request
        role = getattr(self, 'station_role', 'standard')
        if self.phase == 'WAIT_RETRY':
            self.update_battery()
            issue = ('底盘已锁定低电量回桩' if self.low_battery_return_pending else self.retry_issue())
            if issue:
                response.success, response.message = False, issue
                return response
            expected, completed = self.expected_point_ids.copy(), self.completed_point_ids.copy()
            self.reset_cycle(True)
            self.expected_point_ids, self.completed_point_ids = expected, completed
            self.home_recorded = False
            self.tf_wait_since = None
            self.transition('WAIT_READY', '收到本站重拍请求；重新采图并生成新批次')
            response.success, response.message = True, '重拍请求已接受'
            return response
        next_face = role == 'middle_detect' and self.phase == 'WAIT_SECOND_REQUEST'
        if (role in ('middle_wait', 'terminal_photo')
                or (not next_face and self.phase not in ('WAIT_DETECT', 'WAIT_NEXT'))):
            response.success, response.message = False, '当前阶段不能开始检测：'+self.phase
            return response
        self.update_battery()
        if self.low_battery_return_pending:
            response.success, response.message = False, '电量低于阈值，已锁定返回充电，不再开始新检测'
            return response
        if not self.ready():
            response.success, response.message = False, self.readiness_issue()
            return response
        if next_face:
            self.home_requested = True
            self.return_reason = 'second_face_requested'
            self.transition('DONE', '收到第二面检测指令；收臂并前往终点自动拍照')
            response.success, response.message = True, '第二面已受理；收臂后前往终点自动拍照'
            return response
        self.reset_cycle(True)
        self.transition('WAIT_READY', '收到检测指令：重新稳定拍照、发送并等待本轮新坐标')
        response.success = True
        response.message = '检测请求已接受；请根据当前照片批次回传坐标'
        return response

    def go_home_request(self, request, response):
        del request
        if self.phase not in (*HOME_WAIT_STATES, 'WAIT_RETRY'):
            response.success, response.message = False, '请等待机械臂回到第一面拍照位；当前：'+self.phase
            return response
        issue = (self.retry_issue() if self.phase == 'WAIT_RETRY'
                 else '' if self.ready() else self.readiness_issue())
        if issue:
            response.success, response.message = False, issue
            return response
        self.home_requested = True
        self.return_reason = 'go_home'
        self.transition('DONE', '收到回家指令；放行外层返程流程（photo入口保持拍照位）')
        response.success, response.message = True, '回家已接受；实际完成请查询任务状态'
        return response

    def return_station_request(self, request, response):
        del request
        response.success = False
        if self.station_role != 'terminal_photo' or self.phase not in TERMINAL_RETURN_STATES:
            response.message = '等待第二面海康图保存确认；确认后自动返回第一面拍照位'
            return response
        self.update_battery()
        if self.low_battery_return_pending:
            response.message = '底盘已锁定低电量回桩'
            return response
        try:
            response.message = self.release_terminal_return()
        except (ValueError, KeyError) as error:
            response.message = str(error)
        if not response.message:
            response.success, response.message = True, '第二面照片已确认，开始返回第一面拍照位'
        return response

    def release_terminal_return(self):
        if not self.ready():
            return self.readiness_issue()
        if not self.check_stationary():
            return '等待终点拍照位的新鲜反馈'
        self.home_requested = True
        self.return_reason = 'terminal_photo_saved'
        self.transition('DONE', '第二面海康图已确认保存；收臂后倒回中间站并回到第一面拍照位')
        return ''

    def begin_capture(self):
        # Arriving at the photo pose starts a session, not a capture. Every detect
        # command, including the first one, obtains a fresh capture identity.
        if getattr(self, 'station_role', 'standard') == 'middle_wait':
            self.transition('WAIT_NEXT', '已回到本轮中间站的第一面拍照位；等待返回充电或中止')
            return
        if not self.detection_requested:
            self.transition('WAIT_DETECT', '已到拍照位；等待 detect 开始拍照传输，或 go_home 返回')
            return
        super().begin_capture(hk_only=getattr(self, 'station_role', 'standard') == 'terminal_photo')

    def cache_power(self, name, message):
        self.power_samples[name] = (message, monotonic())

    def update_battery(self):
        def fresh(name):
            message, received = self.power_samples.get(name, (None, -math.inf))
            if message is None or monotonic()-received >= 3.:
                return None
            stamp = message.header.stamp
            stamp_ns = stamp.sec*10**9+stamp.nanosec
            age = (self.get_clock().now().nanoseconds-stamp_ns)/1e9
            return message if stamp_ns > 0 and -.1 <= age < 3. else None
        bms, comm = fresh('bms'), fresh('comm')
        valid = (bms is not None and comm is not None
                 and comm.comm_state == CommStatus.COMM_STATE_CONNECTED
                 and 0 <= bms.bat_soc <= 100
                 and math.isfinite(bms.bat_voltage) and math.isfinite(bms.bat_current)
                 and bms.bms_health not in (BmsStatus.BMS_HEALTH_TIMEOUT, BmsStatus.BMS_HEALTH_UNKNOWN))
        self.battery_percent = int(bms.bat_soc) if valid else None
        if (self.low_battery_enabled and valid and self.battery_percent < self.low_battery_threshold
                and self.phase not in ('DONE', 'FAULT')):
            self.low_battery_return_pending = True

    def return_if_safe(self):
        if not self.low_battery_return_pending:
            return False
        # STARTING/RUNNING may already have launched physical motion. Let the
        # guarded detector finish and confirm photo-home before releasing return.
        safe = (*HOME_WAIT_STATES, *TERMINAL_RETURN_STATES, 'WAIT_READY', 'CAPTURE', 'WAIT_SAVED',
                'WAIT_RESULT', 'CLEAR_TARGETS', 'RECORD_HOME', 'WAIT_TARGETS')
        if self.phase not in safe or not self.ready():
            return False
        if self.operation is not None and not self.operation.done():
            return False
        self.stop_capture()
        self.results.clear()
        self.operation = None
        self.home_requested = True
        self.return_reason = 'low_battery'
        self.transition('DONE', f'电量低于{self.low_battery_threshold:g}%；已在拍照原位，收臂后沿标准路线返回充电桩')
        return True

    def after_capture(self):
        files = self.snapshot.get('expected_capture_files', THREE_CAPTURE_FILES)
        images = '海康图' if files == HK_CAPTURE_FILES else 'HK、RGB、深度图'
        self.transition('WAIT_SAVED', f'照片已发送；等待麒麟确认本批{images}校验保存完成')

    def on_capture_saved(self, message):
        if self.phase != 'WAIT_SAVED':
            return
        try:
            payload = json.loads(message.data)
            if (payload['capture_set_id'] != self.run_id or
                    payload['capture_manifest_sha256'] != self.snapshot['capture_manifest_sha256']):
                return
            index = json.loads((self.storage/'.capture_index.json').read_text())
            files = index['sessions'][self.run_id]['files']
            role = getattr(self, 'station_role', 'standard')
            expected = expected_capture_files(dict(self.snapshot, station_role=role))
            if payload['files_sha256'] != {name: files[name] for name in expected}:
                raise ValueError('麒麟保存的图像清单或哈希与本机采集不一致')
            self.snapshot['host_saved'] = True
            if role == 'terminal_photo':
                self.transition('WAIT_TERMINAL_RETURN', '终点海康图已保存；等待确认就绪后自动返回第一面拍照位')
                return
            self.transition('WAIT_RESULT' if self.detection_requested else 'WAIT_DETECT',
                            '麒麟已确认三图保存；等待本批坐标' if self.detection_requested
                            else '麒麟已确认三图保存；等待检测或回家指令')
        except (ValueError, KeyError, TypeError, OSError) as error:
            self.fail('照片保存确认失败：'+str(error))

    def schedule_reacquire(self, reason):
        # The base calls this only before motion or after confirmed recovery/home.
        self.started_detection = False
        self.detection_requested = False
        self.last_cycle_error = str(reason)
        self.transition('WAIT_NEXT', '本轮未完成且已在拍照原位；等待主机重新检测或回家：'+str(reason))

    def fail(self, message):
        capture_issue = str(message).startswith((
            '拍照或发送失败', '采集或发送超时', '等待麒麟确认照片保存超时',
            '照片保存确认失败', '等待主机本次结果超时',
        ))
        if (getattr(self, 'station_role', 'standard') in ('middle_detect', 'terminal_photo')
                and self.snapshot and (
                    (self.phase in ('CAPTURE', 'WAIT_SAVED', 'WAIT_RESULT') and capture_issue)
                    or (self.phase == 'RUNNING' and message == FEEDBACK_TIMEOUT
                        and self.detect.get('state') == 'FAULT'))):
            self.stop_capture()
            self.last_cycle_error = str(message)
            self.transition('WAIT_RETRY', '本站检测中断，等待确认拍照位与运动就绪后重试：'+str(message))
            return
        super().fail(message)

    def advance(self):
        self.check_hardware()
        if self.phase == 'WAIT_RETRY':
            if self.low_battery_return_pending and not self.retry_issue():
                self.home_requested = True
                self.return_reason = 'low_battery'
                self.transition('DONE', '电量低于阈值且拍照位已确认，放行回桩')
            return
        if self.return_if_safe():
            return
        if self.phase in (*HOME_WAIT_STATES, *TERMINAL_RETURN_STATES, 'WAIT_SAVED'):
            if not self.connected() or monotonic()-self.detect_at > 2.:
                raise ValueError('等待主机期间真机外控或检测状态断流')
            if self.detect.get('state') == 'FAULT' and not self.detector_state_ready():
                raise ValueError(self.detect.get('message', '检测器故障'))
            if self.phase in ('WAIT_SAVED', 'WAIT_DETECT'):
                self.check_stationary()
            if self.phase == 'WAIT_SAVED' and monotonic()-self.since > self.timeouts['capture']:
                raise ValueError('等待麒麟确认照片保存超时')
            if self.phase == 'WAIT_TERMINAL_RETURN':
                issue = self.release_terminal_return()
                if issue and monotonic()-self.since > self.timeouts['result']:
                    raise ValueError('第二面已保存，等待返程就绪超时：' + issue)
            return
        super().advance()

    def tick(self):
        try:
            self.update_battery()
            if self.phase not in ('IDLE', 'FAULT', 'DONE'):
                self.advance()
        except Exception as error:
            self.fail(str(error))
        self.publish_oline_status()

    def transition(self, phase, detail):
        if phase == 'DONE' and not self.home_requested:
            self.completed_cycles += 1
            self.detection_requested = False
            if getattr(self, 'station_role', 'standard') == 'middle_detect':
                phase, detail = 'WAIT_SECOND_REQUEST', '第一面测厚完成并回到拍照位；等待第二面检测指令'
            else:
                phase, detail = 'WAIT_NEXT', '本轮检测完成且已回拍照原位；等待再次检测或回家'
        super().transition(phase, detail)
        self.publish_oline_status()

    def publish_oline_status(self):
        can_go_home = self.phase in (*HOME_WAIT_STATES, 'WAIT_RETRY')
        waiting_for_motion = can_go_home or self.phase in TERMINAL_RETURN_STATES
        retry_issue = self.retry_issue() if self.phase == 'WAIT_RETRY' else ''
        motion_issue = (retry_issue if self.phase == 'WAIT_RETRY'
                        else self.readiness_issue() if waiting_for_motion else '')
        self.status_pub.publish(String(data=json.dumps({
            'workflow': 'camera_detection_oline', 'oline_mode': True,
            'state': self.phase, 'phase': self.phase, 'message': self.detail,
            'active': self.phase not in ('IDLE', 'DONE', 'FAULT'),
            'stop_pending': self.operator_stop_pending(),
            'run_id': self.run_id, 'root_run_id': self.root_run_id,
            'completed_cycles': self.completed_cycles, 'last_cycle_error': self.last_cycle_error,
            'mode': 'online', 'battery_percent': self.battery_percent,
            'low_battery_return_enabled': self.low_battery_enabled,
            'low_battery_return_pending': self.low_battery_return_pending,
            'return_reason': self.return_reason,
            'station_role': self.station_role,
            'station_return_enabled': self.station_return_enabled,
            'return_station_available': self.phase == 'WAIT_TERMINAL_RESULT' and not motion_issue,
            'go_home_available': can_go_home and not motion_issue,
            'motion_wait_reason': motion_issue,
            'retry_available': (self.phase == 'WAIT_RETRY' and not retry_issue
                                and not self.low_battery_return_pending),
            'retry_wait_reason': retry_issue,
            'detect_state': self.detect.get('state'),
            'capture_manifest_sha256': (self.snapshot or {}).get('capture_manifest_sha256'),
            'expected_capture_files': (self.snapshot or {}).get('expected_capture_files', THREE_CAPTURE_FILES),
            'capture_saved_by_host': (self.snapshot or {}).get('host_saved', False),
            'completed_points': self.detect.get('completed_points', 0),
        }, ensure_ascii=False)))


def main():
    # Retain the shared bounded SIGINT/SIGTERM cancellation/cleanup implementation.
    from robot_task_control import camera_detection_task
    camera_detection_task.main(node_factory=CameraDetectionOline)
