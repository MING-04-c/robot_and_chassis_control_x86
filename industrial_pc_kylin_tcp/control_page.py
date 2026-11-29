#!/usr/bin/env python3
"""麒麟任务控制页和 AGV 本机监控页。"""
from datetime import datetime, timezone
import errno
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import secrets
import signal
import threading
from uuid import uuid4
import webbrowser

from industrial_pc_protocol import decode, validate_result
from listen_robot import RobotListener
from robot_tcp_common import configuration, parser, request, status
from send_points import prepare_result

PAGE = Path(__file__).with_name('control_page.html')
ACTIONS = {'start', 'detect', 'go_home', 'stop', 'return_station'}
AGV_ACTIONS = {'stop', 'go_home'}


class AGVStatusListener:
    def __init__(self, config):
        self.config = config
        self.stop = threading.Event()
        self.state = {'channels': {'control': {'state': 'connecting'}}}

    def snapshot(self):
        return self.state

    def run(self):
        while not self.stop.is_set():
            try:
                reply = status(self.config)
                robot = reply.get('robot_status')
                if reply.get('ok') is not True or not isinstance(robot, dict):
                    raise ValueError(reply.get('reason') or '机器人未提供状态')
                channel = {'state': 'connected'}
            except (OSError, EOFError, ValueError) as error:
                robot = None
                channel = {'state': 'reconnecting', 'error': str(error)}
            self.state = {
                'updated_at': datetime.now(timezone.utc).isoformat(),
                'channels': {'control': channel},
                'robot_status': robot,
            }
            self.stop.wait(self.config['status_interval'])


class ControlHTTPServer(ThreadingHTTPServer):
    """退出后立即释放本机页面端口；请求线程不阻塞进程结束。"""
    allow_reuse_address = True
    daemon_threads = True


def prepare_coordinate_result(points, capture_manifest_sha256):
    """把页面选中的毫米坐标构造成当前采集批次的正式检测结果。"""
    if not isinstance(points, list) or not 1 <= len(points) <= 100:
        raise ValueError('请选择1～100个XYZ检测点')
    records = []
    for index, point in enumerate(points, 1):
        if not isinstance(point, dict) or set(point) != {'point_id', 'xyz_mm'}:
            raise ValueError('第%d个检测点字段无效' % index)
        point_id = point['point_id'].strip() if isinstance(point['point_id'], str) else ''
        if not point_id:
            raise ValueError('第%d个检测点名称不能为空' % index)
        records.append({'point_id': point_id, 'xyz_camera_mm': point['xyz_mm']})
    payload = {
        'schema': 'paint_v54_pi_remote_result_v1',
        'message_id': 'manual-'+uuid4().hex,
        'status': 'OK_3D_POINTS',
        'capture_manifest_sha256': capture_manifest_sha256,
        'coordinate_frame': 'CAMERA_PINHOLE_PRELIMINARY',
        'depth_source': 'MEASURED',
        'robot_motion_authorized': False,
        'robot_base_coordinate_calibrated': False,
        'robot_command': None,
        'point_source': 'MANUAL_XYZ_INPUT',
        'points_xyz_camera_mm': records,
    }
    validate_result(payload)
    return payload


def make_handler(listener, config, token, *, agv_only=False):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def send_json(self, code, value):
            body = json.dumps(value, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path == '/':
                body = PAGE.read_bytes()
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.end_headers()
                self.wfile.write(body)
            elif self.path == '/api/state':
                self.send_json(200, listener.snapshot())
            else:
                self.send_json(404, {'error': '页面不存在'})

        def do_POST(self):
            if self.path not in ('/api/action', '/api/points', '/api/coordinates'):
                return self.send_json(404, {'error': '接口不存在'})
            if agv_only and self.path != '/api/action':
                return self.send_json(404, {'error': 'AGV 本机页面未开放此接口'})
            origin = self.headers.get('Origin')
            expected = 'http://127.0.0.1:%d' % self.server.server_port
            if self.headers.get('X-Control-Token') != token or (origin and origin != expected):
                return self.send_json(403, {'error': '仅允许本机控制页面发起操作'})
            try:
                length = int(self.headers.get('Content-Length', '-1'))
                if not 0 <= length <= 32768:
                    raise ValueError('请求体长度无效')
                body = json.loads(self.rfile.read(length))
                if not isinstance(body, dict):
                    raise ValueError('请求必须为 JSON 对象')
                if self.path == '/api/action':
                    actions = AGV_ACTIONS if agv_only else ACTIONS
                    if set(body) != {'action'} or body['action'] not in actions:
                        raise ValueError('不支持的任务动作')
                    payload = {'schema': 'paint_robot_task_request_v1',
                               'message_id': uuid4().hex, 'action': body['action']}
                elif self.path == '/api/points':
                    if set(body) != {'file'} or not isinstance(body['file'], str) or not body['file'].strip():
                        raise ValueError('请输入麒麟本机结果 JSON 路径')
                    file = Path(body['file']).expanduser()
                    if not file.is_file() or file.stat().st_size > 262144:
                        raise ValueError('结果文件不存在或过大')
                    payload = prepare_result(decode(file.read_bytes()), config)
                    kind, points, _ = validate_result(payload)
                    if kind == 'demo' or not points:
                        raise ValueError('只允许发送本批真实检测点，不允许 DEMO 或空点')
                else:
                    if set(body) != {'points'}:
                        raise ValueError('XYZ坐标请求字段无效')
                    camera = ((listener.snapshot().get('robot_status') or {}).get('camera_detection') or {})
                    data = camera.get('data') or {}
                    if not camera.get('fresh') or data.get('state') != 'WAIT_RESULT':
                        raise ValueError('机器人当前未处于 WAIT_RESULT，请先完成本轮采图')
                    payload = prepare_coordinate_result(body['points'], data.get('capture_manifest_sha256'))
                if self.path != '/api/action':
                    camera = ((listener.snapshot().get('robot_status') or {}).get('camera_detection') or {})
                    data = camera.get('data') or {}
                    if not camera.get('fresh') or data.get('state') != 'WAIT_RESULT':
                        raise ValueError('机器人当前未处于 WAIT_RESULT，请先完成本轮采图')
                    if payload.get('capture_manifest_sha256') != data.get('capture_manifest_sha256'):
                        raise ValueError('检测点与当前照片清单不一致')
                response = request(config, payload)
                self.send_json(200, {'message_id': payload['message_id'], 'response': response})
            except (OSError, ValueError, EOFError, KeyError, TypeError) as error:
                self.send_json(400, {'error': str(error)})
    return Handler


def main():
    cli = parser(__doc__)
    cli.add_argument('--agv', action='store_true', help='AGV 本机监控、中止任务和返回充电')
    cli.add_argument('--port', type=int, help='本机页面端口，麒麟默认 8765，AGV 默认 8766')
    cli.add_argument('--no-browser', action='store_true', help='不自动打开浏览器')
    args = cli.parse_args()
    if args.port is None:
        args.port = 8766 if args.agv else 8765
    if not 1 <= args.port <= 65535:
        cli.error('端口必须为 1～65535')
    if args.agv and args.host is None:
        args.host = '127.0.0.1'
    config = configuration(args)
    listener = AGVStatusListener(config) if args.agv else RobotListener(config)
    token = secrets.token_urlsafe(32)
    page = (PAGE.read_text(encoding='utf-8').replace('__CONTROL_TOKEN__', token)
            .replace('__AGV_MODE__', 'true' if args.agv else 'false'))

    def close_listener():
        listener.stop.set()
        if not args.agv:
            listener.server.close()

    class PageHandler(make_handler(listener, config, token, agv_only=args.agv)):
        def do_GET(self):
            if self.path == '/':
                body = page.encode('utf-8')
                self.send_response(200)
                self.send_header('Content-Type', 'text/html; charset=utf-8')
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)
            else:
                super().do_GET()
    try:
        server = ControlHTTPServer(('127.0.0.1', args.port), PageHandler)
    except OSError as error:
        # HTTP端口创建失败时，RobotListener 已经打开了深度相机监听端口，必须同步关闭。
        close_listener()
        if getattr(error, 'errno', None) == errno.EADDRINUSE:
            raise SystemExit(
                '页面端口 %d 已被占用。若旧页面仍在运行，请先关闭旧页面；'
                '也可执行 ./start_control_page.sh --port %d' % (args.port, args.port+1))
        raise
    thread = threading.Thread(target=listener.run, daemon=True)
    thread.start()
    url = 'http://127.0.0.1:%d/' % args.port
    print(('AGV 本机监控' if args.agv else '麒麟控制页面')+'：'+url, flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    def request_exit(_signum, _frame):
        raise KeyboardInterrupt
    previous_term = signal.getsignal(signal.SIGTERM)
    signal.signal(signal.SIGTERM, request_exit)
    try:
        server.serve_forever(poll_interval=.25)
    except KeyboardInterrupt:
        print('\n正在退出并释放页面端口 %d……' % args.port, flush=True)
    finally:
        signal.signal(signal.SIGTERM, previous_term)
        server.server_close()
        close_listener()
        thread.join(timeout=3)
        print('页面已退出，端口 %d 已释放' % args.port, flush=True)


if __name__ == '__main__':
    main()
