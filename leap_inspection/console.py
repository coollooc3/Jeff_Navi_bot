"""Serve the local inspection console from live ROS or a completed run."""

import argparse
from base64 import b64encode
from concurrent.futures import Future, TimeoutError
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from queue import Full, Queue
import struct
from threading import Lock, Thread
from urllib.parse import unquote, urlsplit
import zlib

import yaml


DIRECTORY = Path(__file__).resolve().parent
STATIC = {'/': ('index.html', 'text/html; charset=utf-8'),
          '/style.css': ('style.css', 'text/css; charset=utf-8'),
          '/app.js': ('app.js', 'text/javascript; charset=utf-8')}
COMMANDS = {'/api/start': 'start', '/api/swap': 'swap', '/api/scene': 'scene', '/api/cancel': 'cancel'}


def map_png(rows, resolution, origin_x, origin_y):
    """Encode the top-down occupancy map and adjust its origin for the crop."""
    height, width = len(rows), len(rows[0])
    left, top, right, bottom = width, height, 0, 0
    for y, row in enumerate(rows):
        for x, occupancy in enumerate(row):
            if occupancy >= 0:
                left, top = min(left, x), min(top, y)
                right, bottom = max(right, x + 1), max(bottom, y + 1)
    if right <= left or bottom <= top:
        left, top, right, bottom = 0, 0, width, height
    else:
        padding = 6
        left, top = max(0, left - padding), max(0, top - padding)
        right, bottom = min(width, right + padding), min(height, bottom + padding)

    def chunk(kind, payload):
        return struct.pack('>I', len(payload)) + kind + payload + struct.pack('>I', zlib.crc32(kind + payload))

    def shade(occupancy):
        if occupancy < 0:
            return (234, 233, 227)
        if occupancy >= 65:
            return (140, 145, 135)
        return (246, 246, 239)

    pixels = bytearray()
    for row in rows[top:bottom]:
        pixels.append(0)  # PNG scanline filter
        for occupancy in row[left:right]:
            pixels.extend(shade(occupancy))
    w, h = right - left, bottom - top
    header = struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0)
    png = b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', header) + chunk(b'IDAT', zlib.compress(pixels)) + chunk(b'IEND', b'')
    metadata = dict(url='/api/map', width=w, height=h, resolution=resolution,
                    origin_x=origin_x + left * resolution, origin_y=origin_y + (height - bottom) * resolution)
    return png, metadata


def read_map(path):
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    origin_x, origin_y, yaw = config['origin']
    if yaw != 0:
        raise ValueError('This console needs a map aligned with its x/y axes')
    image = path.parent / config['image']
    with image.open('rb') as stream:
        header = []
        while len(header) < 4:
            line = stream.readline()
            if not line:
                raise ValueError('Incomplete PGM header')
            header.extend(line.split(b'#', 1)[0].split())
        encoding, width, height, max_value = header
        w, h = int(width), int(height)
        if encoding != b'P5' or int(max_value) != 255 or w <= 0 or h <= 0:
            raise ValueError('Expected an 8-bit binary PGM map')
        pixels = stream.read(w * h)
    if len(pixels) != w * h:
        raise ValueError('Incomplete PGM image')
    occupied = config['occupied_thresh']
    free = config['free_thresh']
    rows = []
    for y in range(h):
        occupancy = ((value if config.get('negate') else 255 - value) / 255 for value in pixels[y*w:(y+1)*w])
        rows.append([100 if value > occupied else 0 if value < free else -1 for value in occupancy])
    return map_png(rows, config['resolution'], origin_x, origin_y)


class ConsoleState:
    def __init__(self, mode, stations):
        self.lock = Lock()
        self.commands = Queue(maxsize=8)
        self.png = self.jpeg = None
        self.evidence_files = {}
        self.data = dict(mode=mode, ready=False, state='IDLE', completed=0, total=len(stations),
                         current_station=None, inspecting=False, reason='', stations=stations, catalog=stations,
                         results=[], events=[], map=None, robot=None, camera=None, scene={},
                         sign=dict(alternate=False, pending=False, available=False))

    def update(self, **fields):
        with self.lock:
            self.data.update(fields)

    def state_json(self):
        with self.lock:
            return json.dumps(self.data, allow_nan=False).encode()

    def set_map(self, png, metadata):
        with self.lock:
            self.png, self.data['map'] = png, metadata

    def set_camera(self, jpeg, stamp):
        with self.lock:
            self.jpeg = jpeg
            self.data['camera'] = dict(url=f'/api/camera?stamp={stamp}', stamp_ns=stamp)

    def set_report(self, report, directory):
        results, evidence_files = [], {}
        for result in report['results']:
            entry = dict(result, evidence_url=None)
            if result.get('evidence_image'):
                image = (directory / result['evidence_image']).resolve()
                if image.is_relative_to(directory.resolve()) and image.is_file():
                    name = result['station']
                    entry['evidence_url'] = f'/api/evidence/{name}?run={directory.name}'
                    evidence_files[name] = image
            results.append(entry)
        with self.lock:
            self.evidence_files = evidence_files
            for key in ('state', 'current_station', 'inspecting', 'completed', 'total', 'reason', 'events',
                        'navigation_status', 'sign', 'stations', 'catalog', 'scene', 'scene_at_start'):
                if key in report:
                    self.data[key] = report[key]
            self.data['results'] = results

    def submit(self, command, data):
        if self.data['mode'] != 'live':
            return False, '回放模式仅供查看'
        reply = Future()
        try:
            self.commands.put_nowait((command, data, reply))
        except Full:
            return False, '控制台忙，请稍后重试'
        try:
            return reply.result(timeout=3.0)
        except TimeoutError:
            reply.cancel()
            return False, 'ROS 节点未确认请求，请先查看当前任务状态'


class ConsoleServer(ThreadingHTTPServer):
    def __init__(self, port, state):
        self.console = state
        super().__init__(('127.0.0.1', port), ConsoleRequest)


class ConsoleRequest(BaseHTTPRequestHandler):
    def reply(self, status, content_type, content):
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(content)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        try:
            self.wfile.write(content)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):
        path = urlsplit(self.path).path
        console = self.server.console
        if path in STATIC:
            filename, mime = STATIC[path]
            self.reply(200, mime, (DIRECTORY / 'web' / filename).read_bytes())
        elif path == '/api/state':
            self.reply(200, 'application/json', console.state_json())
        elif path == '/api/map' and console.png is not None:
            self.reply(200, 'image/png', console.png)
        elif path == '/api/camera' and console.jpeg is not None:
            self.reply(200, 'image/jpeg', console.jpeg)
        elif path.startswith('/api/evidence/'):
            station = unquote(path.removeprefix('/api/evidence/'))
            file = console.evidence_files.get(station)
            if file is None or not file.is_file():
                self.send_error(404)
            else:
                self.reply(200, 'image/png', file.read_bytes())
        else:
            self.send_error(404)

    def do_POST(self):
        command = COMMANDS.get(urlsplit(self.path).path)
        host = self.headers.get('Host', '').split(':', 1)[0]
        if command is None or host not in ('127.0.0.1', 'localhost'):
            self.send_error(404)
            return
        if self.headers.get_content_type() != 'application/json':
            self.send_error(415)
            return
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 1024:
                raise ValueError('Invalid request length')
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict) or (command == 'swap' and type(data.get('alternate')) is not bool):
                raise ValueError('Invalid command data')
            if command == 'scene' and (not isinstance(data.get('name'), str) or
                                       data.get('face') not in ('front', 'back', 'hidden')):
                raise ValueError('Invalid scene command data')
        except (UnicodeError, ValueError):
            self.reply(400, 'application/json', json.dumps({'ok': False, 'message': '无效请求'}).encode())
            return
        ok, message = self.server.console.submit(command, data)
        self.reply(200 if ok else 409, 'application/json', json.dumps(dict(ok=ok, message=message)).encode())

    def log_message(self, format, *args):
        return  # The UI polls frequently; the run report records actions.


def export_replay(console, target):
    """Embed a recorded run and its images into one locally readable HTML file."""
    state = json.loads(console.state_json())

    def png_url(data):
        return 'data:image/png;base64,' + b64encode(data).decode('ascii')

    state['map']['url'] = png_url(console.png)
    for result in state['results']:
        image = console.evidence_files.get(result['station'])
        if image is not None:
            result['evidence_url'] = png_url(image.read_bytes())

    web = DIRECTORY / 'web'
    html = (web / 'index.html').read_text(encoding='utf-8')
    css = (web / 'style.css').read_text(encoding='utf-8')
    script = (web / 'app.js').read_text(encoding='utf-8')
    saved_run = json.dumps(state, ensure_ascii=False).replace('<', '\\u003c')
    html = html.replace('<link rel="stylesheet" href="./style.css">', f'<style>{css}</style>')
    html = html.replace('<script defer src="./app.js"></script>', '')
    html = html.replace('</body>', f'<script type="application/json" id="saved-run">{saved_run}</script>\n'
                        f'<script>{script}</script>\n</body>')
    target.write_text(html, encoding='utf-8')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', type=int, default=8780)
    parser.add_argument('--route', type=Path, default=DIRECTORY / 'patrol_route.yaml')
    commands = parser.add_subparsers(dest='mode', required=True)
    live = commands.add_parser('live', help='connect to Gazebo and Nav2 in the simulation domain')
    live.add_argument('output', type=Path, help='directory for run reports and photos')
    replay = commands.add_parser('replay', help='view a saved run with no ROS dependencies')
    replay.add_argument('report', type=Path)
    replay.add_argument('--map', type=Path, required=True, help='map_server YAML for the recorded run')
    replay.add_argument('--export-html', type=Path, help='write a self-contained replay page and exit')
    args = parser.parse_args()
    stations = yaml.safe_load(args.route.read_text(encoding='utf-8'))['waypoints']
    console = ConsoleState(args.mode, stations)
    if args.mode == 'replay':
        console.set_map(*read_map(args.map))
        console.set_report(json.loads(args.report.read_text(encoding='utf-8')), args.report.parent)
        if args.export_html:
            export_replay(console, args.export_html)
            print(args.export_html.resolve())
            return
    with ConsoleServer(args.port, console) as server:
        print(f'Inspection console: http://127.0.0.1:{server.server_port}/', flush=True)
        if args.mode == 'live':
            from console_ros import run_live

            http = Thread(target=server.serve_forever, daemon=True)
            http.start()
            try:
                run_live(console, args.route, args.output)
            finally:
                server.shutdown()
                http.join()
        else:
            try:
                server.serve_forever()
            except KeyboardInterrupt:
                pass


if __name__ == '__main__':
    main()
