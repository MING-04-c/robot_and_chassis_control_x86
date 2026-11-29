"""Local UPS dashboard. Reuses the guard's Modbus reads."""
from contextlib import contextmanager
from hmac import compare_digest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
from pathlib import Path
import secrets
from threading import Lock, Thread
import time


HOST = '127.0.0.1'
PORT = 8765
LOG = logging.getLogger('power_loss_protection')


class Dashboard:
    condition_labels = {
        'UPS BACKUP confirmed': 'UPS 备用供电',
        'UPS fault state': 'UPS 故障',
        'UPS output state unsafe': 'UPS 输出状态异常',
    }

    def __init__(self, config, *, arm_on_startup=False):
        self.endpoint = f"{config['host']}:{config['port']}"
        self.can_arm = config['mode'] == 'armed'
        self.freshness = config['communication_loss_seconds']
        self.confirm_seconds = config['confirm_seconds']
        self.armed = self.can_arm and arm_on_startup
        self.committed = False
        self.revision = 0
        self.telemetry = self.last_sample = self.error = self.reason = None
        self.confirm_elapsed = None
        self.lock = Lock()

    def state(self):
        with self.lock:
            current = self.last_sample is not None and time.monotonic()-self.last_sample < self.freshness
            return dict(endpoint=self.endpoint, armed=self.armed, committed=self.committed,
                        telemetry=self.telemetry if current and not self.error else None,
                        error=self.error, reason=self.reason if current else None,
                        confirm_elapsed=self.confirm_elapsed if current else None,
                        confirm_seconds=self.confirm_seconds,
                        can_enable=self.can_arm and not self.committed and current
                        and not self.error and self.telemetry['main'])

    def set_armed(self, enabled):
        with self.lock:
            if self.committed:
                raise ValueError('关机流程已经开始')
            if enabled == self.armed:
                return
            if enabled and (not self.can_arm or self.last_sample is None or self.error
                            or time.monotonic()-self.last_sample >= self.freshness
                            or not self.telemetry['main']):
                raise ValueError('收到正常主电数据后才能开启自动关机')
            self.armed = enabled
            self.revision += 1
            LOG.info('Automatic shutdown %s from local dashboard', 'enabled' if enabled else 'shielded')

    @contextmanager
    def serve(self, port=PORT):
        handler = make_handler(self, port)
        with ThreadingHTTPServer((HOST, port), handler) as server:
            thread = Thread(target=server.serve_forever, daemon=True)
            thread.start()
            LOG.info('UPS dashboard: http://%s:%s (automatic shutdown %s)',
                     HOST, port, 'enabled' if self.armed else 'shielded')
            try:
                yield
            finally:
                server.shutdown()
                thread.join()


def make_handler(dashboard, port):
    authority = f'{HOST}:{port}'
    origin = f'http://{authority}'
    token = secrets.token_hex(32)
    page = Path(__file__).with_name('dashboard.html').read_text().replace('{{DASHBOARD_TOKEN}}', token)

    class Handler(BaseHTTPRequestHandler):
        def setup(self):
            self.request.settimeout(3)
            super().setup()

        def log_message(self, *_):
            pass  # The open dashboard polls every second.

        def reply(self, status, payload, content_type='application/json'):
            body = (json.dumps(payload, ensure_ascii=False) if content_type == 'application/json'
                    else payload).encode()
            self.send_response(status)
            self.send_header('Content-Type', content_type+'; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')
            self.send_header('X-Content-Type-Options', 'nosniff')
            self.send_header('Content-Security-Policy',
                             "default-src 'none'; script-src 'nonce-"+token+"'; "
                             "style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.headers.get('Host') != authority:
                self.reply(403, {'error': '仅限本机访问'})
            elif self.path == '/':
                self.reply(200, page, 'text/html')
            elif self.path == '/api/state':
                self.reply(200, dashboard.state())
            else:
                self.reply(404, {'error': '页面不存在'})

        def do_POST(self):
            if (self.headers.get('Host') != authority or self.headers.get('Origin') != origin
                    or not compare_digest(self.headers.get('X-Dashboard-Token', '').encode(), token.encode())):
                self.reply(403, {'error': '请求来源无效，请刷新页面'})
                return
            if self.path not in ('/api/shield', '/api/enable'):
                self.reply(404, {'error': '操作不存在'})
                return
            try:
                dashboard.set_armed(self.path == '/api/enable')
            except ValueError as error:
                self.reply(409, {'error': str(error)})
                return
            self.reply(200, dashboard.state())

    return Handler
