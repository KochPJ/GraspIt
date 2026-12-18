"""One graspsim run at a time: started, watched and stopped from the page.

The run is graspsim.py itself, started the way the docker scripts start it - python.sh
graspsim.py <options> - as a child process in its own process group. Isaac Sim holds the GPU,
so there is never more than one. Stopping is Ctrl+C: SIGINT, which ends graspsim's main loop
through its `finally: simulation_app.close()`; SIGKILL if Kit hangs while closing.

Progress is read off graspsim's own console output - the scene list get_scene_paths() prints
and the "Scene <i> Finished!" line per scene. What it is doing within a scene - its objects, the
trajectories planned and tested, each environment's state - comes from its "GRASPSIM_STATUS {json}"
lines (run_status.py), which it prints with GRASPSIM_STATUS=1 and which stay out of the output.
Failure as well: graspsim closes Isaac Sim in a `finally`, and Kit then exits with 0 even after an
exception - the run failed if Python printed a traceback and graspsim never finished its scenes.
The other way round, a run that finished its scenes ("All Scenes Finished!", or "All scenes done
already.") is done whatever its exit code: Kit at times segfaults while closing
(SimulationApp.close, in its app shutdown - measured with the livestream, about one in four
starting with every scene done), and python.sh then exits with 1 - after everything was written.
"""

import ast
import copy
import itertools
import json
import os
import re
import shlex
import signal
import subprocess
import threading
import time
import urllib.request
from collections import deque

import graspsim_env
import run_status

MAX_OUTPUT_LINES = 5000
# Kit can take a while to close - longer still with a stream client connected.
STOP_GRACE_S = 20.0
STREAM_PROBE_S = 2.0
OUTPUT_DRAIN_S = 3.0

# Kit colours its log lines.
_ANSI_RE = re.compile(r'\x1b\[[0-9;?]*[ -/]*[@-~]')
# SimulationApp, once Kit is up.
_APP_READY = 'Simulation App Startup Complete'
# utils.get_scene_paths(): "Szenenpfade", then the list of scene.yaml paths on the next line.
_SCENE_LIST_HEADER = 'Szenenpfade'
# viewer.py
_SCENE_DONE_RE = re.compile(r'^Scene (\d+) Finished!$')
_ALL_DONE = 'All Scenes Finished!'
# graspsim.py: every scene done before, nothing to run
_NOTHING_TO_DO = 'All scenes done already.'
_ROBOT_RE = re.compile(r'^Robot: (\S+)$')
# An uncaught exception: this line, indented frames, then "<ExceptionType>: <message>".
_TRACEBACK = 'Traceback (most recent call last):'
# Not a frame (indented) and not one of Kit's log lines ("2026-..." / "[12.3s] ...") in between.
_EXCEPTION_RE = re.compile(r'^[A-Za-z_][\w.]*(:|$)')

_seq = itertools.count(1)


class GraspsimJob:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._proc: subprocess.Popen | None = None
        self.job_id = 0
        self.state = 'idle'            # idle | running | finished | failed | stopped
        self.argv: list[str] = []
        self.livestream = 'none'
        self.started_at: float | None = None
        self.finished_at: float | None = None
        self.return_code: int | None = None
        self._stop_requested = False
        self._output: deque[tuple[int, str]] = deque(maxlen=MAX_OUTPUT_LINES)
        self._reset_progress()

    def _reset_progress(self) -> None:
        self.app_ready = False
        self.stream_ready = False
        self.robot: str | None = None
        self.scenes: list[str] | None = None
        self.scenes_done = 0
        self.all_done = False
        self.error: str | None = None
        # The current scene as the run reports it (run_status): its objects, the trajectories
        # planned and tested for each, the environments
        self.sim: dict | None = None
        # The tests the run puts the grasps through (run_status "test_set"): name, tests, trial
        self.test_set: dict | None = None
        self._expect_scene_list = False
        self._in_traceback = False

    @property
    def running(self) -> bool:
        return self.state == 'running'

    def start(self, argv: list[str], livestream: str) -> None:
        with self._lock:
            if self.running:
                raise RuntimeError('graspsim läuft bereits.')
            if livestream != 'none' and graspsim_env.livestream_busy():
                raise RuntimeError(
                    f'Port {graspsim_env.SIGNALING_PORT} ist belegt: Es streamt schon ein Isaac Sim '
                    '(Demo-Aufnahme?). Erst dort stoppen oder ohne Livestream starten.')
            self.job_id += 1
            self.state = 'running'
            self.argv = argv
            self.livestream = livestream
            self.started_at = time.time()
            self.finished_at = None
            self.return_code = None
            self._stop_requested = False
            self._output.clear()
            self._reset_progress()
            command = [graspsim_env.ISAAC_PYTHON, 'graspsim.py', *argv]
            self._append(f'$ {shlex.join(command)}')
            try:
                self._proc = subprocess.Popen(
                    command,
                    cwd=graspsim_env.GRASPSIM_DIR,
                    env={**os.environ, 'PYTHONUNBUFFERED': '1', 'GRASPSIM_STATUS': '1'},
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    # Its own process group: python.sh is a shell around Isaac's Python, and a
                    # stop has to reach both.
                    start_new_session=True,
                )
            except OSError as e:
                self.state = 'failed'
                self.finished_at = time.time()
                self._append(f'Start fehlgeschlagen: {e}')
                raise
            proc = self._proc
        threading.Thread(target=self._run, args=(proc,), daemon=True).start()
        if livestream == 'webrtc':
            threading.Thread(target=self._probe_stream, args=(proc,), daemon=True).start()

    def stop(self) -> bool:
        with self._lock:
            if not self.running or self._proc is None:
                return False
            self._stop_requested = True
            proc = self._proc
            self._append('Stopp angefordert (SIGINT an graspsim) ...')
        self._signal(proc, signal.SIGINT)
        threading.Timer(STOP_GRACE_S, self._signal, args=(proc, signal.SIGKILL)).start()
        return True

    def shutdown(self) -> None:
        """The container is stopping: end a run first, so Isaac Sim does not die mid-write."""
        proc = self._proc
        if not self.stop() or proc is None:
            return
        try:
            proc.wait(STOP_GRACE_S)
        except subprocess.TimeoutExpired:
            self._signal(proc, signal.SIGKILL)

    @staticmethod
    def _signal(proc: subprocess.Popen, sig: int) -> None:
        if proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass

    def _run(self, proc: subprocess.Popen) -> None:
        reader = threading.Thread(target=self._read_output, args=(proc,), daemon=True)
        reader.start()
        code = proc.wait()
        # The output to its end - the last scene's line must be counted before the run is over -
        # unless something graspsim left behind in its group still holds it open: that goes too.
        reader.join(OUTPUT_DRAIN_S)
        if reader.is_alive():
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            reader.join(OUTPUT_DRAIN_S)
        with self._lock:
            if proc is not self._proc:
                return
            self.return_code = code
            self.finished_at = time.time()
            trial = bool(self.test_set and self.test_set.get('trial'))
            if self._stop_requested:
                self.state = 'stopped'
            elif not self.all_done and (code != 0 or self.error):
                self.state = 'failed'
            elif trial and not self._tested():
                # A trial that tested nothing: its object had no trajectory
                self.state = 'failed'
                self.error = ('Probelauf: nichts getestet - für das Objekt gab es keine Trajektorie (cuRobo fand '
                              'keinen Weg zu seinen Greifposen).')
            else:
                self.state = 'finished'
            self.app_ready = False
            self.stream_ready = False
            self._append(f'Prozess beendet (Exit-Code {code}).')
            if self.state == 'failed' and trial and self.error:
                self._append(self.error)
            elif code != 0 and self.state == 'finished':
                self._append('Isaac Sim ist erst beim Beenden abgestürzt, nach dem fertigen '
                             + ('Probelauf.' if trial else 'Lauf: die Ergebnisse sind vollständig.'))

    def _tested(self) -> int:
        """How many grasps the current scene's objects had tested (run_status "tests")."""
        objects = (self.sim or {}).get('objects') or []
        return sum((o.get('tests') or {}).get('tested') or 0 for o in objects)

    def _probe_stream(self, proc: subprocess.Popen) -> None:
        """The WebRTC client is ready once Kit's HTTP server serves its page."""
        url = f'http://127.0.0.1:{graspsim_env.KIT_HTTP_PORT}{graspsim_env.WEBRTC_CLIENT_PATH}'
        while proc.poll() is None:
            try:
                with urllib.request.urlopen(url, timeout=2) as response:
                    ready = response.status == 200
            except OSError:
                ready = False
            with self._lock:
                if proc is not self._proc or proc.poll() is not None:
                    return
                if ready and not self.stream_ready:
                    self._append(f'Livestream bereit (WebRTC, Port {graspsim_env.KIT_HTTP_PORT}).')
                self.stream_ready = ready
            time.sleep(STREAM_PROBE_S)

    def _read_output(self, proc: subprocess.Popen) -> None:
        buffer = b''
        while True:
            chunk = proc.stdout.read1(65536)
            if not chunk:
                break
            buffer += chunk
            *lines, buffer = re.split(rb'\r\n|\r|\n', buffer)
            for raw in lines:
                self._handle_line(raw.decode('utf-8', errors='replace'))
        if buffer:
            self._handle_line(buffer.decode('utf-8', errors='replace'))

    def _handle_line(self, line: str) -> None:
        line = _ANSI_RE.sub('', line).rstrip()
        if not line.strip():
            return
        with self._lock:
            if line.startswith(run_status.PREFIX):
                try:
                    status = json.loads(line[len(run_status.PREFIX):])
                except ValueError:
                    status = None
                if isinstance(status, dict):
                    self._on_status(status)
                    return
            self._append(line)
            text = line.strip()
            if line.startswith(_TRACEBACK):
                self._in_traceback = True
                return
            if self._in_traceback and _EXCEPTION_RE.match(line):
                self._in_traceback = False
                self.error = text
                return
            if self._expect_scene_list and text.startswith('['):
                self._expect_scene_list = False
                try:
                    self.scenes = [str(p) for p in ast.literal_eval(text)]
                except (ValueError, SyntaxError):
                    pass
                return
            if text == _SCENE_LIST_HEADER:
                self._expect_scene_list = True
            elif _APP_READY in text:
                self.app_ready = True
                if self.livestream == 'native':
                    self.stream_ready = True
            elif text == _NOTHING_TO_DO:
                self.all_done = True
            elif text == _ALL_DONE:
                self.all_done = True
                if self.scenes is not None:
                    self.scenes_done = len(self.scenes)
            elif match := _SCENE_DONE_RE.match(text):
                self.scenes_done = max(self.scenes_done, int(match.group(1)) + 1)
                if self.sim is not None and self.sim['scene']['index'] == int(match.group(1)):
                    self.sim['phase'] = 'done'
            elif match := _ROBOT_RE.match(text):
                self.robot = match.group(1)

    def _on_status(self, status: dict) -> None:
        """What a GRASPSIM_STATUS line says about the current scene (run_status.py)."""
        kind = status.get('kind')
        if kind == 'test_set':
            self.test_set = {k: status.get(k) for k in ('name', 'tests', 'trial')}
            return
        if kind == 'scene':
            path = str(status.get('path', ''))
            self.sim = {
                'scene': {
                    'index': status.get('index'),
                    'total': status.get('total'),
                    'name': os.path.basename(os.path.dirname(path)),
                    'path': path,
                    # The sampler's file the grasp poses come from (graspsim/grasp_files.py)
                    'grasps': status.get('grasps'),
                },
                # loading -> planning -> planned -> testing -> done
                'phase': 'loading',
                'object': None,
                'objects': [
                    {'name': o.get('name'), 'poses': o.get('poses', 0), 'planning': None,
                     'trajectories': None, 'source': None, 'tests': None}
                    for o in status.get('objects', [])
                ],
                'envs': [],
            }
            return
        sim = self.sim
        if sim is None:
            return
        objects = sim['objects']
        index = status.get('object')
        obj = objects[index] if isinstance(index, int) and 0 <= index < len(objects) else None
        if kind == 'planning' and obj is not None:
            obj['planning'] = {k: status.get(k) for k in ('tried', 'found', 'done')}
            sim['phase'] = 'planning'
            sim['object'] = index
        elif kind == 'trajectories':
            for o, count in zip(objects, status.get('counts', [])):
                o['trajectories'] = count
                o['source'] = status.get('source')
            sim['phase'] = 'planned'
            sim['object'] = None
        elif kind == 'tests' and obj is not None:
            obj['tests'] = {'tested': status.get('tested'), 'stages': status.get('stages', {})}
            sim['phase'] = 'testing'
            sim['object'] = index
        elif kind == 'envs':
            sim['envs'] = status.get('envs', [])
            if sim['phase'] != 'done':
                sim['phase'] = 'testing'
                sim['object'] = index

    def scene_state(self, scene_file: str) -> dict | None:
        """A scene's state in the current or last run - done, running, pending, cancelled - from
        the scenes it set out to do; None if it is not one of them (skipped as done, or another
        directory)."""
        with self._lock:
            if self.scenes is None:
                return None
            paths = [os.path.normpath(p) for p in self.scenes]
            try:
                index = paths.index(os.path.normpath(scene_file))
            except ValueError:
                return None
            if index < self.scenes_done:
                return {'state': 'done'}
            if self.running:
                return {'state': 'running' if index == self.scenes_done else 'pending'}
            return {'state': 'cancelled'}

    def _append(self, line: str) -> None:
        self._output.append((next(_seq), line))

    def snapshot(self, after: int = 0) -> dict:
        with self._lock:
            scenes = self.scenes
            current = None
            if self.running and scenes and self.scenes_done < len(scenes):
                current = os.path.basename(os.path.dirname(scenes[self.scenes_done]))
            return {
                'job_id': self.job_id,
                'state': self.state,
                'argv': self.argv,
                'started_at': self.started_at,
                'finished_at': self.finished_at,
                'return_code': self.return_code,
                'error': self.error,
                'app_ready': self.app_ready,
                'robot': self.robot,
                'scenes_total': len(scenes) if scenes is not None else None,
                'scenes_done': self.scenes_done,
                'scene_current': current,
                'sim': copy.deepcopy(self.sim),
                'test_set': copy.deepcopy(self.test_set),
                'livestream': {
                    'mode': self.livestream,
                    'ready': self.stream_ready,
                    'host': graspsim_env.stream_host(),
                    'port': graspsim_env.KIT_HTTP_PORT,
                    'path': graspsim_env.WEBRTC_CLIENT_PATH,
                },
                'output': [{'seq': seq, 'line': line} for seq, line in self._output if seq > after],
            }
