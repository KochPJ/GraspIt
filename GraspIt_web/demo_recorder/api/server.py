"""HTTP API of demo_recorder: its options, a setup started and stopped, its camera, output and livestream.

    /isaac-sim/kit/python/bin/python3 api/server.py [--host 0.0.0.0] [--port 8301]

Standard library only, on Isaac Sim's Python in the demo_recorder container, as graspsim's API.
API only, under /api: the page is the web service (../../web), which forwards /api/demo/* here.
"""

import argparse
import json
import os
import signal
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import demo_env
import demo_episodes
import demo_options
import demo_plan
import gpu as gpus
import camera_mount
import real_camera
import real_episodes
import setups
import test_sets
from demo_job import DemoJob

job = DemoJob()

CAMERA_IMAGES = {'/api/camera/rgb.png': 'rgb.png', '/api/camera/depth.png': 'depth.png'}


class ApiError(Exception):
    def __init__(self, status: int, detail: str) -> None:
        super().__init__(detail)
        self.status = status
        self.detail = detail


def get_health(_query):
    return {'ok': True}


def get_options(_query):
    return {
        'options': demo_options.OPTIONS,
        # Scene directories under /share (scene_paths' suggestions) and the scenes in them
        'scene_dirs': demo_options.scene_dirs(),
        'scenes': demo_options.scenes(),
        'cameras': real_camera.available(),
        # What a setup can name as its camera on the hand: those with housing and holder
        'camera_mounts': camera_mount.available(),
        'sphere_configs': demo_options.sphere_configs(),
        'robots': demo_options.robots(),
        # setups/*.json: what --setup takes, and what graspsim plans for.
        'setups': setups.available(),
        # graspsim's test sets (test_sets/, the standard first): --tests, and --min_stage's choice
        # among the chosen one's tests
        'test_sets': test_sets.available(),
        # The container's GPUs for --gpu, with how much of their memory is in use right now.
        'gpus': gpus.available(),
        # TEXTURES_DIR of .env as the container has it (--textures' suggestion), with its images
        'textures': {'directory': demo_env.TEXTURES_DIR,
                     'images': len(demo_plan.texture_images(demo_env.TEXTURES_DIR))}
                    if demo_env.TEXTURES_DIR else None,
    }


def get_real_camera(query):
    """A real camera's file as the demo recorder reads it (real_camera.py): its resolution,
    intrinsics, hand-eye calibration and calibrated fixed pose - for the placement view's cameras."""
    file = query.get('file', [''])[0]
    if not file.endswith('.json'):
        raise ApiError(400, 'file: eine Intrinsics-Datei (.json), z. B. cameras/realsense_1280x720.json')
    try:
        return real_camera.load(file).info()
    except ValueError as e:
        raise ApiError(400, str(e)) from None


def get_status(query):
    try:
        after = int(query.get('after', ['0'])[0])
    except ValueError:
        raise ApiError(400, 'after muss eine Zahl sein.') from None
    return job.snapshot(after)


def post_run(body):
    values = body.get('options') or {}
    if not isinstance(values, dict):
        raise ApiError(400, 'options muss ein Objekt sein.')
    try:
        argv, args = demo_options.to_argv(values)
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    try:
        job.start(argv, args.livestream)
    except RuntimeError as e:
        raise ApiError(409, str(e)) from None
    message = 'Aufnahme gestartet' if args.record else 'Demo-Setup gestartet'
    return {'message': message, 'job_id': job.job_id}


def get_cameras(_query):
    """The camera files in cameras/, for the robot config page: each one's content as
    the demo recorder reads it (real_camera.py), whether a setup can name it as a camera on the
    hand (housing and holder: graspsim/camera_mount.py) and what keeps it from it."""
    found = []
    for file in real_camera.available():
        name = os.path.basename(file)
        entry = {'file': name, 'path': file}
        try:
            entry['info'] = real_camera.load(file).info()
        except ValueError as e:
            entry['error'] = str(e)
        try:
            camera_mount.load(name)
            entry['mount'] = True
        except ValueError as e:
            entry['mount'] = False
            entry.setdefault('error', str(e))
        found.append(entry)
    return {'cameras': found, 'camera_mounts': camera_mount.available()}


def post_camera_spheres(body):
    """The spheres graspsim will plan a camera on the hand with (camera_mount.py), in the flange's
    frame, for the placement view: `camera`, `robot`, `finger_axis` as a setup has them, `spheres`
    the robot config's by link, which the page has loaded (this API reads no YAML)."""
    robot, by_link = body.get('robot'), body.get('spheres')
    if robot not in camera_mount.LINKS or not isinstance(by_link, dict):
        raise ApiError(400, f"robot ({', '.join(camera_mount.LINKS)}) und spheres (je Glied) erwartet.")
    try:
        mount = camera_mount.load(body.get('camera'))
        raw = by_link.get(camera_mount.LINKS[robot].gripper) or []
        yaw = setups.FINGER_AXES.get(body.get('finger_axis') or 'y', 0.0)
        if mount is None:
            return {'spheres': []}
        return {'spheres': camera_mount.spheres(mount, camera_mount.gripper_spheres(raw, robot, yaw))}
    except (KeyError, TypeError, ValueError) as e:
        raise ApiError(400, str(e)) from None


def post_scenes(body):
    """The scenes of the form's scene directory: what a recording takes from each, what it
    recorded already, and each one's state in the current recording."""
    values = body.get('options') or {}
    if not isinstance(values, dict):
        raise ApiError(400, 'options muss ein Objekt sein.')
    try:
        return demo_options.scene_list(values, job.scene_state)
    except ValueError as e:
        raise ApiError(400, str(e)) from None


def post_setup(body):
    """Saves a setup from the page's placement view - a new one, or over one of the same name."""
    try:
        setup = demo_options.save_setup(body.get('setup'))
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    except OSError as e:
        raise ApiError(500, f'{setups.SETUPS_DIR} nicht beschreibbar: {e}') from None
    return {
        'message': f'Aufstellung {setup.name} gespeichert',
        'setup': setup.describe(),
        'setups': setups.available(),
    }


def post_stop(_body):
    if not job.stop():
        raise ApiError(409, 'Das Demo-Setup läuft nicht.')
    return {'message': 'Demo-Setup wird gestoppt'}


def _episode_call(fn, *args):
    try:
        return fn(*args)
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    except PermissionError as e:
        raise ApiError(403, str(e)) from None
    except FileNotFoundError as e:
        raise ApiError(404, str(e)) from None
    except OSError as e:
        raise ApiError(500, f'Die Episode ist nicht lesbar: {e}') from None


def _query(query, name: str, kind=str):
    value = query.get(name, [''])[0]
    try:
        return kind(value)
    except ValueError:
        raise ApiError(400, f'{name} fehlt oder ist ungültig.') from None


def post_episodes(body):
    """The episodes recorded for a scene with the form's setup and output directory."""
    values = body.get('options') or {}
    scene = body.get('scene')
    if not isinstance(values, dict) or not isinstance(scene, str) or not scene:
        raise ApiError(400, 'options (Objekt) und scene (Pfad) sind nötig.')
    return _episode_call(demo_episodes.scene_episodes, values, scene)


def post_episode_delete(body):
    """Deletes one of a scene's episodes (demo_episodes.delete_episode) - not while the recording
    is at that scene."""
    values = body.get('options') or {}
    scene = body.get('scene')
    path = body.get('path')
    if not isinstance(values, dict) or not isinstance(scene, str) or not scene or not isinstance(path, str):
        raise ApiError(400, 'options (Objekt), scene und path (Pfade) sind nötig.')
    state = job.scene_state(os.path.normpath(scene)) or job.scene_state(scene)
    busy = job.running and (state or {}).get('state') == 'running'
    try:
        return _episode_call(demo_episodes.delete_episode, values, scene, path, busy)
    except RuntimeError as e:
        raise ApiError(409, str(e)) from None


def get_real_tasks(_query):
    """The tasks Demo-Aufnahme (Real) has bags of (real_episodes.py)."""
    return real_episodes.tasks()


def get_real_episodes(query):
    """A task's bags - without `task` those recorded without one."""
    return _episode_call(real_episodes.episodes, query.get('task', [''])[0])


def post_real_episode_delete(body):
    """Moves one of the real cell's bags to .trash/."""
    if not isinstance(body.get('path'), str):
        raise ApiError(400, 'path (Pfad) ist nötig.')
    return _episode_call(real_episodes.delete, body['path'])


def get_episode(query):
    return _episode_call(demo_episodes.episode, _query(query, 'path'))


def get_episode_frame(query):
    return _episode_call(demo_episodes.frame, _query(query, 'path'), _query(query, 'step', int), _query(query, 'kind'),
                         query.get('camera', [''])[0])


def get_episode_cloud(query):
    data = _episode_call(demo_episodes.cloud, _query(query, 'path'), _query(query, 'step', int),
                         query.get('camera', [''])[0])
    return data, 'application/octet-stream'


ROUTES = {
    ('GET', '/api/health'): get_health,
    ('GET', '/api/options'): get_options,
    ('GET', '/api/real_camera'): get_real_camera,
    ('GET', '/api/cameras'): get_cameras,
    ('GET', '/api/status'): get_status,
    ('POST', '/api/run'): post_run,
    ('POST', '/api/stop'): post_stop,
    ('POST', '/api/setups'): post_setup,
    ('POST', '/api/camera_spheres'): post_camera_spheres,
    ('POST', '/api/scenes'): post_scenes,
    ('POST', '/api/episodes'): post_episodes,
    ('POST', '/api/episode/delete'): post_episode_delete,
    ('GET', '/api/real/tasks'): get_real_tasks,
    ('GET', '/api/real/episodes'): get_real_episodes,
    ('POST', '/api/real/episode/delete'): post_real_episode_delete,
    ('GET', '/api/episode'): get_episode,
}

# Episode frames and point clouds: (bytes, content type). Their URLs carry the episode's version,
# so the browser may keep them.
BINARY_ROUTES = {
    '/api/episode/frame': get_episode_frame,
    '/api/episode/cloud': get_episode_cloud,
}


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    server_version = 'demo-recorder-api'

    def do_GET(self):
        path = urlparse(self.path).path
        if path in CAMERA_IMAGES:
            self._send_image(CAMERA_IMAGES[path])
        elif path in BINARY_ROUTES:
            self._send_binary(BINARY_ROUTES[path])
        else:
            self._dispatch('GET')

    def do_POST(self):
        self._dispatch('POST')

    def _dispatch(self, method: str) -> None:
        url = urlparse(self.path)
        try:
            route = ROUTES.get((method, url.path))
            if route is None:
                raise ApiError(404, f'{method} {url.path} gibt es nicht.')
            if method == 'POST':
                length = int(self.headers.get('Content-Length') or 0)
                try:
                    body = json.loads(self.rfile.read(length) or b'{}')
                except ValueError:
                    raise ApiError(400, 'Ungültiges JSON.') from None
                if not isinstance(body, dict):
                    raise ApiError(400, 'Ungültiges JSON.')
                result = route(body)
            else:
                result = route(parse_qs(url.query))
            self._send(200, result)
        except ApiError as e:
            self._send(e.status, {'detail': e.detail})
        except Exception as e:  # say what broke, rather than a bare 500
            self._send(500, {'detail': f'{type(e).__name__}: {e}'})

    def _send_image(self, name: str) -> None:
        camera = parse_qs(urlparse(self.path).query).get('camera', [''])[0]
        data = job.camera_image(name, camera)
        if data is None:
            self._send(404, {'detail': 'Noch kein Kamerabild.'})
            return
        self._send_bytes(data, 'image/png', 'no-store')

    def _send_binary(self, route) -> None:
        try:
            data, content_type = route(parse_qs(urlparse(self.path).query))
        except ApiError as e:
            self._send(e.status, {'detail': e.detail})
            return
        except Exception as e:
            self._send(500, {'detail': f'{type(e).__name__}: {e}'})
            return
        self._send_bytes(data, content_type, 'private, max-age=86400')

    def _send_bytes(self, data: bytes, content_type: str, cache: str) -> None:
        self.send_response(200)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', cache)
        self.end_headers()
        self.wfile.write(data)

    def _send(self, status: int, payload) -> None:
        data = json.dumps(payload).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(data)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(data)

    def log_message(self, format, *args):
        # The page polls every second: no access log.
        pass


def main() -> None:
    parser = argparse.ArgumentParser(description='HTTP API of demo_recorder')
    parser.add_argument('--host', default=os.environ.get('DEMO_API_HOST', '0.0.0.0'))
    parser.add_argument('--port', type=int, default=int(os.environ.get('DEMO_API_PORT', 8301)))
    args = parser.parse_args()

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True

    def terminate(_signum, _frame):
        def run():
            job.shutdown()
            server.shutdown()
        threading.Thread(target=run, daemon=True).start()

    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGINT, terminate)

    print(f'demo_recorder API on http://{args.host}:{args.port}  (demo_recorder: {demo_env.DEMO_DIR}, '
          f'python: {demo_env.ISAAC_PYTHON})', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
