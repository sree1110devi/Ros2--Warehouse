"""Serve local operator and guest dashboards while the ROS mission runs."""
from functools import partial
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
from threading import Thread

import rclpy

from mission import Mission

WEB = Path(__file__).resolve().parent


class Dashboard(BaseHTTPRequestHandler):
    def __init__(self, mission, token, *args):
        self.mission = mission
        self.token = token
        super().__init__(*args)

    def setup(self):
        super().setup()
        self.connection.settimeout(5)

    def log_message(self, *args):
        pass

    def reply(self, status, content, mime='application/json'):
        self.send_response(status)
        self.send_header('Content-Type', mime)
        self.send_header('Content-Length', str(len(content)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Content-Security-Policy',
                         "default-src 'self'; manifest-src 'self'; worker-src 'self'; "
                         "frame-ancestors 'none'; base-uri 'none'; form-action 'none'")
        self.end_headers()
        self.wfile.write(content)

    def json(self, status, payload):
        self.reply(status, json.dumps(payload, allow_nan=False).encode())

    def valid_host(self):
        bind_host = os.environ.get('STACKER_BIND_HOST', '127.0.0.1')
        if bind_host != '127.0.0.1':
            return bool(self.headers.get('Host'))
        return self.headers.get('Host') in {
            f'{host}:{self.server.server_port}' for host in ('localhost', '127.0.0.1')
        }

    def do_GET(self):
        if not self.valid_host():
            self.json(400, {'message': 'Use the local dashboard address.'})
        elif self.path == '/api/state':
            self.json(200, self.mission.snapshot())
        elif self.path == '/':
            page = (WEB / 'index.html').read_text()
            role = 'operator' if self.token else 'guest'
            page = page.replace('__ROLE__', role).replace('__TOKEN__', self.token or '')
            self.reply(200, page.encode(), 'text/html; charset=utf-8')
        elif self.path == '/dashboard.css':
            self.reply(200, (WEB / 'dashboard.css').read_bytes(), 'text/css; charset=utf-8')
        elif self.path == '/dashboard.js':
            self.reply(200, (WEB / 'dashboard.js').read_bytes(), 'text/javascript; charset=utf-8')
        elif self.path == '/manifest.webmanifest':
            self.reply(200, (WEB / 'manifest.webmanifest').read_bytes(), 'application/manifest+json; charset=utf-8')
        elif self.path == '/sw.js':
            self.reply(200, (WEB / 'sw.js').read_bytes(), 'text/javascript; charset=utf-8')
        elif self.path in ('/icon-192.png', '/icon-512.png'):
            self.reply(200, (WEB / self.path.lstrip('/')).read_bytes(), 'image/png')
        else:
            self.json(404, {'message': 'Page not found.'})

    def do_POST(self):
        if not self.valid_host():
            self.json(400, {'message': 'Use the local dashboard address.'})
            return
        if self.token is None:
            self.json(405, {'message': 'Guest view is read-only.'})
            return
        if self.path != '/api/tasks':
            self.json(404, {'message': 'Page not found.'})
            return
        if not secrets.compare_digest(self.headers.get('X-Stacker-Operator', ''), self.token):
            self.json(403, {'message': 'Use the local operator dashboard.'})
            return
        try:
            size = int(self.headers.get('Content-Length', '0'))
            if not 0 < size <= 1024 or self.headers.get_content_type() != 'application/json':
                raise ValueError
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError
        except (ValueError, UnicodeError):
            self.json(400, {'message': 'Invalid transfer request.'})
            return
        status, text = self.mission.submit(data.get('source'), data.get('destination'))
        self.json(status, {'message': text})


def main():
    rclpy.init(args=[])
    mission = Mission()
    servers = []
    try:
        token = secrets.token_urlsafe(32)
        for env, default, title, credential in [
            ('STACKER_OPERATOR_PORT', '8765', 'Operator', token),
            ('STACKER_GUEST_PORT', '8766', 'Guest', None),
        ]:
            port = int(os.environ.get(env, default))
            bind_host = os.environ.get('STACKER_BIND_HOST', '127.0.0.1')
            server = ThreadingHTTPServer((bind_host, port), partial(Dashboard, mission, credential))
            Thread(target=server.serve_forever, daemon=True).start()
            servers.append(server)
            print(f'{title}: http://{bind_host}:{server.server_port}')
        rclpy.spin(mission)
    except KeyboardInterrupt:
        pass
    finally:
        for server in servers:
            server.shutdown()
            server.server_close()
        mission.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
