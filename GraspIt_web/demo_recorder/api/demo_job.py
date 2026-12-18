"""One demo setup at a time: started, watched and stopped from the page.

The run is demo_setup.py itself - python.sh demo_setup.py <options> - in its own process group;
stopping is Ctrl+C (SIGINT), SIGKILL if Kit hangs while closing. Process handling as in graspsim's
API (graspsim/api/graspsim_job.py).

What the setup looks like comes from its "DEMO_STATUS {json}" lines, and so does a recording's
progress - which scene, which object, how many episodes; the camera's latest frames from the
preview directory it writes them to.

A recording that reported "finished" is done, whatever its exit code: with the livestream on, Isaac
Sim crashed while closing (a segfault in simulation_app.close(), python.sh then exits with 1) -
after every episode and summary was written. demo_setup.close switches the livestream off first
now; should Kit still crash there, the recording is not lost for it.
"""

import itertools
import json
import os
import re
import shlex
import shutil
import signal
import subprocess
import threading
import time
import urllib.request
from collections import deque

import demo_env

# Below the preview directory: a directory per camera (scene_camera.PREVIEW_CAMERAS, which needs
# Isaac Sim to import)
PREVIEW_CAMERAS = 'cameras'

MAX_OUTPUT_LINES = 5000
STOP_GRACE_S = 20.0
STREAM_PROBE_S = 2.0
OUTPUT_DRAIN_S = 3.0

_ANSI_RE = re.compile(r'\x1b\[[0-9;?]*[ -/]*[@-~]')
_APP_READY = 'Simulation App Startup Complete'
_STATUS_PREFIX = 'DEMO_STATUS '
_TRACEBACK = 'Traceback (most recent call last):'
_EXCEPTION_RE = re.compile(r'^[A-Za-z_][\w.]*(:|$)')

_seq = itertools.count(1)


class DemoJob:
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
        self.phase: str | None = None
        self.setup: dict | None = None
        self.error: str | None = None
        self._in_traceback = False
        # A recording got through all its scenes (DEMO_STATUS "finished")
        self.completed = False
        # A recording's progress: its scenes (directories), each one's state, the episode at hand
        self.record = False
        self.scenes: list[str] | None = None
        self.scene_states: dict[str, dict] = {}
        self.episode: dict | None = None
        self.counts = {'episodes': 0, 'failed': 0}

    @property
    def running(self) -> bool:
        return self.state == 'running'

    def start(self, argv: list[str], livestream: str) -> None:
        with self._lock:
            if self.running:
                raise RuntimeError('Das Demo-Setup läuft bereits.')
            if livestream != 'none' and demo_env.livestream_busy():
                raise RuntimeError(
                    f'Port {demo_env.SIGNALING_PORT} ist belegt: Es streamt schon ein Isaac Sim '
                    '(GraspSim?). Erst dort stoppen oder ohne Livestream starten.')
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
            # The previous run's frames are not this one's.
            shutil.rmtree(demo_env.PREVIEW_DIR, ignore_errors=True)
            command = [demo_env.ISAAC_PYTHON, 'demo_setup.py', *argv]
            self._append(f'$ {shlex.join(command)}')
            try:
                self._proc = subprocess.Popen(
                    command,
                    cwd=demo_env.DEMO_DIR,
                    env={**os.environ, 'PYTHONUNBUFFERED': '1', 'DEMO_PREVIEW_DIR': str(demo_env.PREVIEW_DIR)},
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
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
            self._append('Stopp angefordert (SIGINT an demo_setup.py) ...')
        self._signal(proc, signal.SIGINT)
        threading.Timer(STOP_GRACE_S, self._signal, args=(proc, signal.SIGKILL)).start()
        return True

    def shutdown(self) -> None:
        """The container is stopping: end a run first."""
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
            if self._stop_requested:
                self.state = 'stopped'
            elif self.error or (code != 0 and not self.completed):
                self.state = 'failed'
            else:
                self.state = 'finished'
            self.app_ready = False
            self.stream_ready = False
            self._append(f'Prozess beendet (Exit-Code {code}).')
            if code != 0 and self.state == 'finished':
                self._append('Isaac Sim ist erst beim Beenden abgestürzt, nach der fertigen Aufnahme: '
                             'Episoden und summary.json sind vollständig.')

    def _probe_stream(self, proc: subprocess.Popen) -> None:
        """The WebRTC client is ready once Kit's HTTP server serves its page."""
        url = f'http://127.0.0.1:{demo_env.KIT_HTTP_PORT}{demo_env.WEBRTC_CLIENT_PATH}'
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
                    self._append(f'Livestream bereit (WebRTC, Port {demo_env.KIT_HTTP_PORT}).')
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
            self._append(line)
            if line.startswith(_STATUS_PREFIX):
                try:
                    status = json.loads(line[len(_STATUS_PREFIX):])
                except ValueError:
                    return
                self.phase = status.pop('phase', self.phase)
                self._on_status(self.phase, status)
                return
            if line.startswith(_TRACEBACK):
                self._in_traceback = True
                return
            if self._in_traceback and _EXCEPTION_RE.match(line):
                self._in_traceback = False
                self.error = line.strip()
                return
            if _APP_READY in line:
                self.app_ready = True
                if self.livestream == 'native':
                    self.stream_ready = True

    def _on_status(self, phase: str, status: dict) -> None:
        """What a DEMO_STATUS line says about the setup or a recording's progress."""
        if phase == 'ready':
            self.setup = status
        elif phase == 'scenes':
            self.record = bool(status.get('record'))
            self.scenes = [str(s) for s in status.get('scenes', [])]
            self.scene_states = {}
        elif phase == 'scene_start':
            self.scene_states[status.get('scene')] = {'state': 'running'}
        elif phase == 'scene_done':
            self.scene_states[status.get('scene')] = {
                'state': status.get('status'),
                'reason': status.get('reason'),
                'episodes': status.get('episodes'),
                'failed': status.get('failed'),
            }
            self.episode = None
        elif phase in ('episode', 'episode_done'):
            self.episode = {**status, 'done': phase == 'episode_done'}
            self.counts = {'episodes': status.get('saved', 0), 'failed': status.get('failed', 0)}
        elif phase == 'finished':
            self.completed = True
            self.counts = {'episodes': status.get('episodes', 0), 'failed': status.get('failed', 0)}
            self.episode = None

    def scene_state(self, scene_dir: str) -> dict | None:
        """A scene's state in the current or last recording: running, done, skipped, cancelled,
        pending - None if it is not one of its scenes."""
        with self._lock:
            if self.scenes is None or scene_dir not in self.scenes:
                return None
            state = self.scene_states.get(scene_dir)
            if state is None:
                return {'state': 'pending' if self.running else 'cancelled'}
            if state.get('state') == 'running' and not self.running:
                return {**state, 'state': 'cancelled'}
            return dict(state)

    def _recording(self) -> dict | None:
        if not self.record or self.scenes is None:
            return None
        finished = sum(1 for s in self.scene_states.values() if s.get('state') in ('done', 'skipped'))
        current = next((scene for scene, s in self.scene_states.items() if s.get('state') == 'running'), None)
        return {
            'scenes_total': len(self.scenes),
            'scenes_done': finished,
            'scene_current': os.path.basename(current) if current and self.running else None,
            'episode': self.episode if self.running else None,
            'episodes': self.counts['episodes'],
            'failed': self.counts['failed'],
        }

    def _append(self, line: str) -> None:
        self._output.append((next(_seq), line))

    @staticmethod
    def _cameras() -> list[dict]:
        """The cameras' latest frames as demo_setup.py describes them (camera.json in a directory
        of each below PREVIEW_DIR/cameras: scene_camera.SceneCamera.export_preview), in their
        order - the first one the main camera."""
        found = []
        for path in sorted((demo_env.PREVIEW_DIR / PREVIEW_CAMERAS).glob('*/camera.json')):
            try:
                found.append(json.loads(path.read_text()))
            except (OSError, ValueError):
                continue
        return sorted(found, key=lambda c: c.get('index', 0))

    def snapshot(self, after: int = 0) -> dict:
        cameras = self._cameras() if self.running else []
        with self._lock:
            return {
                'job_id': self.job_id,
                'state': self.state,
                'argv': self.argv,
                'started_at': self.started_at,
                'finished_at': self.finished_at,
                'return_code': self.return_code,
                'error': self.error,
                'app_ready': self.app_ready,
                'phase': self.phase,
                'setup': self.setup,
                'recording': self._recording(),
                # The main camera, as before there could be several, and all of them
                'camera': (cameras[0] if cameras else None),
                'cameras': cameras,
                'livestream': {
                    'mode': self.livestream,
                    'ready': self.stream_ready,
                    'host': demo_env.stream_host(),
                    'port': demo_env.KIT_HTTP_PORT,
                    'path': demo_env.WEBRTC_CLIENT_PATH,
                },
                'output': [{'seq': seq, 'line': line} for seq, line in self._output if seq > after],
            }

    def camera_image(self, name: str, camera: str = '') -> bytes | None:
        """The latest rgb.png / depth.png of the running setup: of the camera of that name, without
        one of the main camera."""
        if not self.running:
            return None
        if not camera:
            cameras = self._cameras()
            camera = cameras[0].get('name', '') if cameras else ''
        if not camera or '/' in camera or camera.startswith('.'):
            return None
        try:
            return (demo_env.PREVIEW_DIR / PREVIEW_CAMERAS / camera / name).read_bytes()
        except OSError:
            return None
