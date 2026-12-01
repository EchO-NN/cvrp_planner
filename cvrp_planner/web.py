"""Loopback HTTP editor for standalone planning and the ROS launch handoff."""

import argparse
import functools
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import logging
import mimetypes
import os
from pathlib import Path
import re
import threading
from urllib.parse import urlsplit

import cv2
import numpy as np

from .config import DEFAULT_PARAMS, read_params, Scenario
from .language import language, msg
from .map_scene import make_scene, navigation_map
from .planner import integer, navigable_pixel, plan
from .presets import Presets
from .simulation import Simulation, static_nav_paths

ASSETS = Path(__file__).with_name('web_assets')


class Workspace:

    def __init__(self, scenario, handoff=None, fleet=None, launch_planner=False):
        self.scenario = scenario
        self.launch_planner = launch_planner
        self.handoff = handoff
        self.fleet = fleet
        self.lock = threading.Lock()
        self.last = self.result = None
        self.preview = None
        self.submitted = False
        self.simulation = Simulation()
        g = scenario.grid
        image = np.full((g.height, g.width, 3), (225, 227, 224), np.uint8)
        image[g.free.astype(bool)] = (255, 255, 255)
        image[g.occupied] = (83, 75, 66)
        self.png = cv2.imencode('.png', image)[1].tobytes()
        transform = json.dumps([g.resolution, g.origin, g.anchor, g.yaw]).encode()
        self.presets = Presets(hashlib.sha256(self.png + transform).hexdigest())

    def state(self):
        s, g = self.scenario, self.scenario.grid
        return {
            'draft': s.draft,
            'map_key': self.presets.map_key,
            'grid': {
                'width': g.width,
                'height': g.height,
                'resolution': g.resolution,
                'origin': g.origin,
                'anchor': g.anchor,
                'yaw': g.yaw,
                'name': g.path.stem,
            },
            'ros': bool(self.handoff),
            'dispatch': s.params['auto_dispatch'],
            'launch_planner': self.launch_planner,
            'live': bool(self.fleet and not s.params['use_robot_starts_as_world_pose']),
        }

    def handle(self, path, draft):
        if path == '/api/presets':
            return self.presets.save(draft, self.scenario)
        if path == '/api/check-position':
            if not isinstance(draft, dict):
                raise ValueError(msg('Invalid start parameters'))
            size = integer(draft.get('inflation'), msg('Inflation diameter (pixels)'), 1, 101)
            grid = self.scenario.grid
            label = msg('Task') if draft.get('kind') == 'task' else msg('Robot start')
            navigable_pixel(grid, grid.inflated(size), draft.get('position'), label)
            return {'valid': True}
        if not isinstance(draft, dict) or set(draft) != {
            'robots',
            'tasks',
            'seconds',
            'inflation',
        }:
            raise ValueError(msg('Missing planning parameters'))
        self.scenario.validate_fleet(draft['robots'])
        if self.submitted:
            raise ValueError(msg('This mission has already been submitted.'))
        if path in ('/api/sim/start', '/api/sim/open'):
            if path == '/api/sim/open':
                current = self.simulation.status()
                same = self.simulation.draft == draft
                if current.get('active'):
                    return dict(current, different=not same)
            if not isinstance(draft['tasks'], list):
                raise ValueError(msg('Invalid task list'))
            if draft['tasks'] and self.last != draft:
                raise ValueError(msg(
                    'Calculate routes for the current mission before running it.'))
            result = self.result if draft['tasks'] else None
            return self.simulation.start(make_scene(self.scenario, draft, result), draft,
                                         self.png, navigation_map(self.scenario.grid))
        if path == '/api/plan':
            if self.last != draft:
                result = plan(self.scenario.grid, **draft)
                self.last, self.result, self.preview = draft, result, None
            return self.result
        if self.last != draft:
            raise ValueError(msg('The mission has changed. Recalculate routes first.'))
        if path == '/api/nav2-preview':
            if self.preview is None:
                self.preview = static_nav_paths(draft['robots'], self.result['routes'],
                                                navigation_map(self.scenario.grid))
            return {'paths': self.preview}
        content = self.scenario.yaml(draft)
        if path == '/api/export':
            return {'yaml': content}
        if not self.handoff:
            raise ValueError(msg('The workbench is in offline mode.'))
        self.handoff.parent.mkdir(parents=True, exist_ok=True)
        temp = self.handoff.with_suffix('.tmp')
        temp.write_text(content, encoding='utf-8')
        os.replace(temp, self.handoff)
        self.submitted = True
        return {'submitted': True, 'yaml': content, 'file': str(self.handoff)}


class Handler(BaseHTTPRequestHandler):

    def __init__(self, *args, workspace, **kwargs):
        self.workspace = workspace
        super().__init__(*args, **kwargs)

    def reply(self, status, data, media='application/json'):
        if media == 'application/json':
            data = json.dumps(data, ensure_ascii=False, allow_nan=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', media)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.end_headers()
        self.wfile.write(data)

    def valid_host(self):
        try:
            return urlsplit('//' + self.headers.get('Host', '')).hostname in (
                'localhost',
                '127.0.0.1',
            )
        except ValueError:
            return False

    def video(self, path):
        with path.open('rb') as stream:
            size = os.fstat(stream.fileno()).st_size
            start, end = 0, size - 1
            requested = self.headers.get('Range')
            if requested:
                match = re.fullmatch(r'bytes=(\d*)-(\d*)', requested)
                if match and any(match.groups()):
                    first, last = match.groups()
                    start = int(first) if first else max(0, size - int(last))
                    end = min(end, int(last)) if first and last else end
                else:
                    start = size
                if start > end:
                    self.send_response(416)
                    self.send_header('Content-Range', f'bytes */{size}')
                    self.end_headers()
                    return
            self.send_response(206 if requested else 200)
            self.send_header('Content-Type', 'video/mp4')
            self.send_header('Accept-Ranges', 'bytes')
            if requested:
                self.send_header('Content-Range', f'bytes {start}-{end}/{size}')
            remaining = end - start + 1
            self.send_header('Content-Length', str(remaining))
            self.end_headers()
            stream.seek(start)
            try:
                while remaining:
                    chunk = stream.read(min(256 * 1024, remaining))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    remaining -= len(chunk)
            except (BrokenPipeError, ConnectionResetError):
                pass

    def parse_request(self):
        if not super().parse_request():
            return False
        language.set('en' if self.headers.get('Accept-Language') == 'en' else 'zh-CN')
        return True

    def do_GET(self):
        if not self.valid_host():
            return self.reply(403, {'error': msg('Local access only')})
        url = urlsplit(self.path).path
        if url == '/api/state':
            return self.reply(200, self.workspace.state())
        if url == '/api/presets':
            return self.reply(200, self.workspace.presets.entries())
        if url == '/api/sim/state':
            return self.reply(200, self.workspace.simulation.status())
        if url.startswith('/sim/'):
            parts = url.split('/')
            path = self.workspace.simulation.file(*parts[2:]) if len(parts) == 4 else None
            if not path:
                return self.reply(404, {'error': msg('This simulation file is not ready yet.')})
            if path.suffix == '.mp4':
                return self.video(path)
            media = {'frame.jpg': 'image/jpeg', 'live-map.jpg': 'image/jpeg',
                     'warehouse.usd': 'application/octet-stream',
                     'isaac.log': 'text/plain; charset=utf-8'}
            return self.reply(200, path.read_bytes(), media[path.name])
        if url == '/api/poses':
            fleet = self.workspace.fleet
            positions = list(fleet.latest) if fleet else []
            names = self.workspace.scenario.names
            return self.reply(200, {
                'positions': positions, 'by_name': dict(zip(names, positions)),
            })
        if url == '/map.png':
            return self.reply(200, self.workspace.png, 'image/png')
        if url in ('/', '/app.css', '/locale.js', '/app.js', '/simulation.js'):
            name = 'index.html' if url == '/' else url[1:]
            media = mimetypes.guess_type(name)[0] or 'text/plain'
            return self.reply(200, (ASSETS / name).read_bytes(), media + '; charset=utf-8')
        return self.reply(404, {'error': msg('Resource not found')})

    def do_POST(self):
        origin = self.headers.get('Origin')
        if not self.valid_host() or (origin and origin != 'http://' + self.headers['Host']):
            return self.reply(403, {'error': msg('Invalid request origin')})
        if self.path not in ('/api/plan', '/api/nav2-preview', '/api/presets', '/api/export',
                             '/api/submit', '/api/check-position',
                             '/api/sim/start', '/api/sim/open', '/api/sim/control'):
            return self.reply(404, {'error': msg('Unknown operation')})
        if self.headers.get_content_type() != 'application/json':
            return self.reply(415, {'error': msg('Expected a JSON request')})
        try:
            length = int(self.headers.get('Content-Length', '0'))
            if not 0 < length <= 131072:
                return self.reply(413, {'error': msg('Invalid request size')})
            data = json.loads(self.rfile.read(length))
            if self.path == '/api/sim/control':
                return self.reply(200, self.workspace.simulation.command(data))
            if self.path == '/api/check-position':
                return self.reply(200, self.workspace.handle(self.path, data))
            if not self.workspace.lock.acquire(blocking=False):
                error = msg('Another planning request is running. Try again shortly.')
                return self.reply(409, {'error': error})
            try:
                result = self.workspace.handle(self.path, data)
            finally:
                self.workspace.lock.release()
            self.reply(200, result)
            if self.path == '/api/submit':
                threading.Thread(target=self.server.shutdown, daemon=True).start()
        except (ValueError, OverflowError) as exc:
            self.reply(422, {'error': str(exc)})
        except (BrokenPipeError, ConnectionResetError):
            pass
        except Exception:
            logging.exception('Planning request failed')
            self.reply(500, {'error': msg('The request failed. See the server log.')})


def serve(workspace, port):
    with ThreadingHTTPServer(
        ('127.0.0.1', port), functools.partial(Handler, workspace=workspace)
    ) as server:
        print(f'CVRP Planner  http://127.0.0.1:{server.server_port}', flush=True)
        try:
            server.serve_forever()
        finally:
            workspace.simulation.stop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=DEFAULT_PARAMS)
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    try:
        serve(Workspace(Scenario(read_params(args.config))), args.port)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
