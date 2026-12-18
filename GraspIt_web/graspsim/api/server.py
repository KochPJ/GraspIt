"""HTTP API of graspsim: its options, a run started and stopped, its output and its livestream.

    /isaac-sim/kit/python/bin/python3 api/server.py [--host 0.0.0.0] [--port 8300]

Standard library only - it runs on Isaac Sim's Python in the graspsim container, next to the
simulation, without packages of its own. API only, under /api: the page is the web service
(../../web), which forwards /api/graspsim/* to /api/* here.
"""

import argparse
import json
import os
import signal
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import graspsim_env
import graspsim_options
import gpu as gpus
import setups
import test_sets
from graspsim_job import GraspsimJob

# A trial run: at most this many trajectories of its object
MAX_TRIAL_GRASPS = 25

job = GraspsimJob()


class ApiError(Exception):
    def __init__(self, status: int, detail: str) -> None:
        super().__init__(detail)
        self.status = status
        self.detail = detail


def get_health(_query):
    return {'ok': True}


def get_options(_query):
    return {
        'options': graspsim_options.OPTIONS,
        'robot_configs': graspsim_options.robot_configs(),
        # For the sphere editor: which robot each one is for and which cuRobo config it names,
        # and the cuRobo config of each robot without one.
        'robot_config_info': graspsim_options.robot_config_info(),
        'robot_defaults': graspsim_options.robot_defaults(),
        # The setups saved from the demo recorder's page (setups/), for --setup.
        'setups': setups.available(),
        # The scene directories under /share, for --scene_paths.
        'scene_dirs': graspsim_options.scene_dirs(),
        # The container's GPUs for --gpu, with how much of their memory is in use right now.
        'gpus': gpus.available(),
        # The test sets (test_sets/, the standard first) for --tests, and what the editor needs
        'test_sets': test_sets.available(),
        'test_spec': test_sets.spec(),
    }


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
        argv, args = graspsim_options.to_argv(values)
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    try:
        job.start(argv, getattr(args, 'livestream', 'none'))
    except RuntimeError as e:
        raise ApiError(409, str(e)) from None
    return {'message': 'graspsim gestartet', 'job_id': job.job_id}


def post_test_set(body):
    """Saves a test set from the page's editor - a new one, or over one of the same name."""
    try:
        test_set = test_sets.TestSet.from_dict(body.get('test_set'))
        path = test_sets.save(test_set, owner=graspsim_env.FILES_OWNER)
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    except OSError as e:
        raise ApiError(500, f'Testsatz nicht gespeichert: {e}') from None
    return {'message': f'Testsatz {test_set.name} gespeichert', 'test_set': test_set.to_dict(), 'path': str(path)}


def post_trial(body):
    """A trial run from the test set editor: its draft (not saved) on the first `grasps`
    trajectories of one object of one scene, with the form's other options - nothing written
    (graspsim.py --trial)."""
    values = body.get('options') or {}
    if not isinstance(values, dict):
        raise ApiError(400, 'options muss ein Objekt sein.')
    draft = body.get('test_set')
    if not isinstance(draft, dict):
        raise ApiError(400, 'test_set muss ein Objekt sein.')
    try:
        # Under a name of its own: the draft may be the standard's, edited
        test_set = test_sets.TestSet.from_dict({**draft, 'name': 'probelauf'})
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    scene, obj, grasps = body.get('scene'), body.get('object'), body.get('grasps')
    if not isinstance(scene, str) or not os.path.isfile(os.path.join(scene, 'scene.yaml')):
        raise ApiError(400, f'Keine Szene (scene.yaml) in {scene!r}.')
    if isinstance(obj, bool) or not isinstance(obj, int) or obj < 0:
        raise ApiError(400, 'object muss ein Objektindex sein.')
    if isinstance(grasps, bool) or not isinstance(grasps, int) or not 1 <= grasps <= MAX_TRIAL_GRASPS:
        raise ApiError(400, f'grasps: 1 bis {MAX_TRIAL_GRASPS} Griffe.')
    # An object without grasp poses has nothing to test - better said now than after Isaac's start
    names = [o.name for o in graspsim_options.scene_files.scene_objects(os.path.join(scene, 'scene.yaml'))]
    if obj >= len(names):
        raise ApiError(400, f'Die Szene hat kein Objekt {obj} (nur {len(names)}).')
    try:
        namespace = graspsim_options.parse(values)[1]
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    robot = graspsim_options.run_robot(namespace)
    fingers = graspsim_options.run_fingers(namespace)
    poses = graspsim_options.grasp_poses(os.path.join(scene, 'scene.yaml'), robot, fingers)
    if poses.get(names[obj]) == 0:
        grasp_file = graspsim_options.grasp_files.for_robot(scene, robot, fingers)
        raise ApiError(400, f'Objekt {obj} ({names[obj]}) hat keine Greifposen ({grasp_file}) - im Probelauf '
                            'gäbe es nichts zu testen. Ein anderes Objekt wählen.')
    try:
        test_sets.write(test_set, graspsim_env.TRIAL_TESTS)
    except OSError as e:
        raise ApiError(500, f'Probelauf-Testsatz nicht geschrieben: {e}') from None
    try:
        # The form's number fields come as text once edited
        max_env = int(values.get('max_env') or 0)
    except (TypeError, ValueError):
        max_env = 0
    trial = {
        **values,
        'scene_paths': scene,
        'indices': '',
        'tests': str(graspsim_env.TRIAL_TESTS),
        'objects': str(obj),
        'trial': True,
        'max_trajectories': grasps,
        # No more environments than grasps: the scene is built that much sooner
        'max_env': min(grasps, max_env) if max_env > 0 else grasps,
        'plan_only': False,
        'debug': False,
        # It takes what was planned and writes nothing (the form's "Fertige Szenen neu planen" and
        # "... neu testen" are for runs)
        'rerun': False,
        'retest': False,
    }
    try:
        argv, args = graspsim_options.to_argv(trial)
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    try:
        job.start(argv, getattr(args, 'livestream', 'none'))
    except RuntimeError as e:
        raise ApiError(409, str(e)) from None
    return {'message': 'Probelauf gestartet', 'job_id': job.job_id}


def post_trial_objects(body):
    """For the test editor's trial run: the objects of a scene with their grasp poses and the
    trajectories a trial would test, for the form's options (its setup)."""
    values = body.get('options') or {}
    scene, grasps = body.get('scene'), body.get('grasps')
    if not isinstance(values, dict) or not isinstance(scene, str):
        raise ApiError(400, 'options (Objekt) und scene (Pfad) erwartet.')
    if isinstance(grasps, int) and not isinstance(grasps, bool) and grasps > 0:
        # As the trial will run: `grasps` trajectories
        values = {**values, 'max_trajectories': grasps}
    try:
        return graspsim_options.trial_objects(values, scene)
    except ValueError as e:
        raise ApiError(400, str(e)) from None


def post_scenes(body):
    """The scenes of the form's scene directory, with graspsim's output for the form's setup and
    each one's state in the current run."""
    values = body.get('options') or {}
    if not isinstance(values, dict):
        raise ApiError(400, 'options muss ein Objekt sein.')
    try:
        return graspsim_options.scene_list(values, job.scene_state)
    except ValueError as e:
        raise ApiError(400, str(e)) from None


def post_pendant_export(body):
    """A scene's best grasps in pendant coordinates (graspsim_options.pendant_export)."""
    values = body.get('options') or {}
    scene = body.get('scene')
    if not isinstance(values, dict) or not isinstance(scene, str) or not scene:
        raise ApiError(400, 'options (Objekt) und scene (Pfad) nötig.')
    try:
        per_object = int(body.get('per_object', 5))
    except (TypeError, ValueError):
        raise ApiError(400, 'per_object muss eine Zahl sein.') from None
    if not 1 <= per_object <= 100:
        raise ApiError(400, 'per_object: 1 bis 100')
    # The pendant's TCP along the flange's z [mm], where it is not the setup's
    tcp_mm = body.get('tcp_mm')
    if tcp_mm in (None, ''):
        tcp_z = None
    else:
        try:
            tcp_z = float(tcp_mm) / 1000
        except (TypeError, ValueError):
            raise ApiError(400, 'tcp_mm muss eine Zahl sein.') from None
        if not 0.05 <= tcp_z <= 0.4:
            raise ApiError(400, 'tcp_mm: 50 bis 400 mm')
    # The grasps' heights from the simulation plus this [mm] (pendant_export.py), None: the registration's
    sim_height_mm = body.get('sim_height_mm')
    if sim_height_mm in (None, ''):
        sim_height_mm = None
    else:
        try:
            sim_height_mm = float(sim_height_mm)
        except (TypeError, ValueError):
            raise ApiError(400, 'sim_height_mm muss eine Zahl sein.') from None
        if not -20 <= sim_height_mm <= 50:
            raise ApiError(400, 'sim_height_mm: -20 bis 50 mm')
    try:
        return graspsim_options.pendant_export(values, scene, per_object, bool(body.get('all_tests', True)), tcp_z,
                                               sim_height_mm)
    except ValueError as e:
        raise ApiError(400, str(e)) from None
    except OSError as e:
        raise ApiError(500, f'Export fehlgeschlagen: {e}') from None


def post_stop(_body):
    if not job.stop():
        raise ApiError(409, 'graspsim läuft nicht.')
    return {'message': 'graspsim wird gestoppt'}


ROUTES = {
    ('GET', '/api/health'): get_health,
    ('GET', '/api/options'): get_options,
    ('GET', '/api/status'): get_status,
    ('POST', '/api/run'): post_run,
    ('POST', '/api/stop'): post_stop,
    ('POST', '/api/scenes'): post_scenes,
    ('POST', '/api/pendant_export'): post_pendant_export,
    ('POST', '/api/test_sets'): post_test_set,
    ('POST', '/api/trial'): post_trial,
    ('POST', '/api/trial_objects'): post_trial_objects,
}


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    server_version = 'graspsim-api'

    def do_GET(self):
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
    parser = argparse.ArgumentParser(description='HTTP API of graspsim')
    parser.add_argument('--host', default=os.environ.get('GRASPSIM_API_HOST', '0.0.0.0'))
    parser.add_argument('--port', type=int, default=int(os.environ.get('GRASPSIM_API_PORT', 8300)))
    args = parser.parse_args()

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True

    def terminate(_signum, _frame):
        # Not in the handler itself: shutdown() waits for serve_forever(), which runs right here.
        def run():
            job.shutdown()
            server.shutdown()
        threading.Thread(target=run, daemon=True).start()

    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGINT, terminate)

    print(f'graspsim API on http://{args.host}:{args.port}  (graspsim: {graspsim_env.GRASPSIM_DIR}, '
          f'python: {graspsim_env.ISAAC_PYTHON})', flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
