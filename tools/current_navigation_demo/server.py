"""Loopback display and fixed task requests, never an input-writing endpoint."""
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import queue
from pathlib import Path
import threading
import time
from urllib.parse import urlparse, parse_qs


WEB = Path(__file__).parent / 'web'


def scenes():
    """Only authored local geometry. It is not supplied to the actor's world."""
    catalog = {}
    titles = (('flat', '平地到指定位置'), ('wall', '绕墙与转弯'),
              ('slabs', '连续上半砖'), ('descent', '连续下降四级'),
              ('revise', '途中改目标'), ('cancel', '途中取消'),
              ('wall_limit', '贴墙：当前能力边界'), ('gap', '跨隙：连续走近与落地续行'))
    for index, (key, title) in enumerate(titles):
        ox = index * 32
        start, goal = (ox+.5, 100., .5), (ox+.9, 100., 11.3)
        blocks = {(ox+x, 99, z): 'minecraft:stone'
                  for x in range(-3, 4) for z in range(-1, 15)}
        if key in {'wall', 'revise'}:
            blocks.update({(ox+x, y, 5): 'minecraft:stone'
                           for x in (-1, 0, 1) for y in (100, 101, 102)})
            goal = (ox+2.5, 100., 11.5)
        elif key == 'wall_limit':
            blocks.update({(ox+2, y, z): 'minecraft:stone'
                           for y in (100, 101, 102) for z in range(4, 10)})
            goal = (ox+1.7, 100., 7.5)
        elif key == 'slabs':
            blocks = {}
            for z, y, material in ((0, 99, 'stone'), (1, 100, 'smooth_stone_slab[type=bottom]'),
                                   (2, 100, 'stone'), (3, 101, 'smooth_stone_slab[type=bottom]'),
                                   (4, 101, 'stone')):
                for x in (-1, 0, 1):
                    blocks[(ox+x, y, z)] = 'minecraft:'+material
            goal = (ox+.5, 102., 4.5)
        elif key == 'descent':
            blocks = {(ox+x, 99-z, z): 'minecraft:stone'
                      for x in (-1, 0, 1) for z in range(5)}
            goal = (ox+.5, 96., 4.5)
        elif key == 'gap':
            blocks = {(ox+x, 99, z): 'minecraft:grass_block'
                      for x in range(-2, 3) for z in range(-2, 10) if z != 3}
            start, goal = (ox+.55, 100., .65), (ox+.5, 100., 8.5)
        catalog[key] = dict(id=key, title=title, origin=ox, start=start, goal=goal,
            blocks=[dict(position=p, block=b) for p, b in blocks.items()],
            expected_limit=key == 'wall_limit')
    return catalog


def route_points(route):
    """Project a read-only owned route; do not build or admit a new route."""
    if route is None:
        return []
    points = []
    for action in route.action_route.actions:
        fixed = getattr(action, 'fixed_route', None)
        if fixed is not None:
            points.extend((p.x, p.y, p.z) for p in fixed.points)
        elif hasattr(action, 'start_surface'):
            points.extend((action.start_surface.position, action.end_surface.position))
        else:
            points.extend((action.edge.start, action.edge.end))
    return points


class DemoState:
    def __init__(self, *, history_limit=1200, stop_path=None):
        self.lock = threading.Lock()
        self.commands = queue.Queue(6)
        self.stop = threading.Event()
        self.stop_path = stop_path
        self.frames = deque(maxlen=history_limit)
        self.catalog = scenes()
        self.record_id = 0
        self.status = dict(phase='starting', message='正在启动独立游戏与正式导航…',
                           ready=False, scene='flat', goal=self.catalog['flat']['goal'],case=0,
                           schema_version='mc2p.current-navigation-demo.v1')

    def update(self, **values):
        with self.lock:
            self.status.update(values)

    def begin(self, scene):
        with self.lock:
            self.frames.clear()
            self.status['case'] += 1
            self.status.update(scene=scene['id'], goal=scene['goal'], phase='preparing',
                               message='通过真实传感器观察场景；尚未开始行走', ready=False,
                               result=None, route=[])

    def record(self, row):
        with self.lock:
            self.record_id += 1
            self.frames.append(dict(row, record_id=self.record_id))

    def snapshot(self, since=None, *, include_catalog=True):
        with self.lock:
            result = dict(self.status, frames=[r for r in self.frames
                          if since is None or r['record_id']>since],server_time=time.time())
            if include_catalog:
                result['scenes'] = list(self.catalog.values())
            return result

    def command(self, request):
        if not isinstance(request, dict):
            raise ValueError('invalid command')
        action = request.get('action')
        keys = {'action', 'scene'} if action == 'play' else {'action'}
        if set(request) != keys or action not in {'play', 'revise', 'cancel', 'camera', 'stop'}:
            raise ValueError('only declared task requests are allowed')
        if action == 'play' and request.get('scene') not in self.catalog:
            raise ValueError('unknown demo scene')
        if action == 'stop':
            self.stop.set()
            if self.stop_path is not None:
                self.stop_path.write_text('{}\n','utf-8')
        else:
            self.commands.put_nowait(dict(request))


def start_server(state, port):
    allowed = {f'127.0.0.1:{port}', f'localhost:{port}'}
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, code, payload, mime='application/json; charset=utf-8'):
            data = json.dumps(payload, ensure_ascii=False).encode() if not isinstance(payload, bytes) else payload
            self.send_response(code)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            if self.headers.get('Host') not in allowed:
                return self.send(403, {'error': 'loopback host required'})
            parsed = urlparse(self.path)
            name = parsed.path
            if name == '/api/catalog':
                return self.send(200, {'scenes':list(state.catalog.values())})
            if name == '/api/state':
                try:
                    since = int(parse_qs(parsed.query).get('since',['0'])[0])
                    if since < 0:
                        raise ValueError('invalid cursor')
                except ValueError:
                    return self.send(400, {'error':'invalid cursor'})
                return self.send(200, state.snapshot(since,include_catalog=False))
            files = {'/': ('index.html', 'text/html'), '/app.js': ('app.js', 'text/javascript'),
                     '/style.css': ('style.css', 'text/css')}
            if name not in files:
                return self.send(404, {'error': 'not found'})
            file, mime = files[name]
            self.send(200, (WEB/file).read_bytes(), mime+'; charset=utf-8')

        def do_POST(self):
            host = self.headers.get('Host')
            origin = self.headers.get('Origin')
            if host not in allowed or (origin is not None and origin != f'http://{host}'):
                return self.send(403, {'error': 'same-origin loopback required'})
            if self.path != '/api/command' or self.headers.get('Content-Type') != 'application/json':
                return self.send(400, {'error': 'invalid command endpoint'})
            try:
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= 512:
                    raise ValueError('invalid request size')
                state.command(json.loads(self.rfile.read(length)))
            except queue.Full:
                return self.send(429, {'error': '请等待当前操作处理完成'})
            except (ValueError, TypeError) as error:
                return self.send(400, {'error': str(error)})
            self.send(202, {'accepted': True})

    server = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    allowed.clear()
    allowed.update({f'127.0.0.1:{server.server_port}',f'localhost:{server.server_port}'})
    threading.Thread(target=server.serve_forever, name='navigation-demo-display', daemon=True).start()
    return server
