"""One sampler run at a time: started, watched and stopped from the GUI.

The run is grasp_sampler/main.py itself, as a child process (through run_sampler.py), not an
import of it: main.py forks its worker pool, owns its process group and SIGKILLs that group on
SIGINT, and all of that keeps working unchanged. Stopping from the GUI is the same Ctrl+C.

Progress is read off main.py's own console output - the "[OK] / [SKIP] / [ERROR] scene" line it
prints per finished scene, and tqdm's bar - so nothing in the sampler had to change for it.
"""

import itertools
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

import sampler_env
from main import LOG_DIR

RUNNER = Path(__file__).resolve().parent / 'run_sampler.py'
MAX_OUTPUT_LINES = 5000
# After SIGINT, main.py kills its whole group itself; this is only for a run that did not get
# that far (still importing, or hung).
STOP_GRACE_S = 5.0

# main.py's _log_result(): "[OK]    scene_3 (scenes/scene_3/scene.yaml) -> Log: logs/scene_3.log"
_RESULT_RE = re.compile(r'^\[(OK|SKIP|ERROR)\]\s+\S+ \((.*)\) -> Log: ')
_RESULT_STATUS = {'OK': 'done', 'SKIP': 'skipped', 'ERROR': 'error'}
_ERROR_RE = re.compile(r'^\s+Error: (.*)$')
# tqdm's bar, "Sampling scenes:  50%|█████     | 1/2 [00:13<00:13, 13.25s/it]". It is redrawn with
# \r and never ends its line, so main.py's next print lands on the same line right after it.
_PROGRESS_RE = re.compile(r'^Sampling scenes:.*?\| *\d+/\d+ \[[^\]]*\]')
_seq = itertools.count(1)


def _key(path: str) -> str:
    return os.path.realpath(path)


class SamplerJob:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._proc: subprocess.Popen | None = None
        self.job_id = 0
        self.state = 'idle'            # idle | running | finished | failed | stopped
        self.argv: list[str] = []
        self.gripper = 'franka'        # the run's --gripper: whose grasps are live
        self.started_at: float | None = None
        self.finished_at: float | None = None
        self.return_code: int | None = None
        self.live_dir: Path | None = None
        self._stop_requested = False
        self._scenes: dict[str, dict] = {}   # realpath -> {path, name, status, error}
        self._output: deque[tuple[int, str]] = deque(maxlen=MAX_OUTPUT_LINES)
        self._progress = ''
        self._last_error_key: str | None = None

    @property
    def running(self) -> bool:
        return self.state == 'running'

    def start(self, argv: list[str], scene_paths: list[str], gripper: str = 'franka') -> None:
        with self._lock:
            if self.running:
                raise RuntimeError('Es läuft bereits ein Sampling.')
            self.job_id += 1
            self.state = 'running'
            self.argv = argv
            self.gripper = gripper
            self.started_at = time.time()
            self.finished_at = None
            self.return_code = None
            self._stop_requested = False
            self._scenes = {
                _key(p): {'path': p, 'name': os.path.basename(os.path.dirname(p)), 'status': 'pending', 'error': None}
                for p in scene_paths
            }
            self._output.clear()
            self._progress = ''
            self._last_error_key = None
            # Only this run's grasps are live: the previous run's files go.
            shutil.rmtree(sampler_env.LIVE_ROOT, ignore_errors=True)
            self.live_dir = sampler_env.LIVE_ROOT / f'run_{self.job_id}'
            self.live_dir.mkdir(parents=True)
            self._append(f'$ python main.py {shlex.join(argv)}')
            try:
                self._proc = subprocess.Popen(
                    [sys.executable, '-u', str(RUNNER), *argv],
                    cwd=sampler_env.WORK_DIR,
                    env={**os.environ, 'PYTHONUNBUFFERED': '1', 'GSW_LIVE_DIR': str(self.live_dir)},
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    # Its own process group from the first instruction on, so a stop reaches the
                    # whole pool even before main.py's own os.setpgrp() has run.
                    process_group=0,
                )
            except OSError as e:
                self.state = 'failed'
                self.finished_at = time.time()
                self._append(f'Start fehlgeschlagen: {e}')
                raise
            proc = self._proc
        threading.Thread(target=self._run, args=(proc,), daemon=True).start()

    def stop(self) -> bool:
        with self._lock:
            if not self.running or self._proc is None:
                return False
            self._stop_requested = True
            proc = self._proc
            self._append('Stopp angefordert (SIGINT an die Prozessgruppe) ...')
        self._signal(proc, signal.SIGINT)
        threading.Timer(STOP_GRACE_S, self._signal, args=(proc, signal.SIGKILL)).start()
        return True

    @staticmethod
    def _signal(proc: subprocess.Popen, sig: int) -> None:
        if proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, sig)
        except ProcessLookupError:
            pass

    def _run(self, proc: subprocess.Popen) -> None:
        # Output first, to its end: main.py's last result lines must be counted before the run
        # is declared over.
        self._read_output(proc)
        code = proc.wait()
        with self._lock:
            if proc is not self._proc:
                return
            self.return_code = code
            self.finished_at = time.time()
            if self._stop_requested:
                self.state = 'stopped'
            else:
                self.state = 'finished' if code == 0 else 'failed'
            # Whatever main.py never reported on did not finish in this run - stopped, or main.py
            # itself died before getting to it.
            for scene in self._scenes.values():
                if scene['status'] in ('pending', 'running'):
                    scene['status'] = 'cancelled'
            self._append(f'Prozess beendet (Exit-Code {code}).')

    def _read_output(self, proc: subprocess.Popen) -> None:
        # tqdm redraws its bar with \r, everything else ends in \n - both end a line here.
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
        if not line.strip():
            return
        with self._lock:
            match = _PROGRESS_RE.match(line)
            if match:
                self._progress = match.group(0)
                # tqdm pads a bar that got shorter than its last draw with spaces, so the print
                # behind it can start with some: " [OK]    scene_2 (...)".
                line = line[match.end():].lstrip()
                if not line.strip():
                    return
            self._append(line)
            match = _RESULT_RE.match(line)
            if match:
                key = _key(match.group(2))
                if key in self._scenes:
                    self._scenes[key]['status'] = _RESULT_STATUS[match.group(1)]
                self._last_error_key = key if match.group(1) == 'ERROR' else None
                return
            match = _ERROR_RE.match(line)
            if match and self._last_error_key in self._scenes:
                self._scenes[self._last_error_key]['error'] = match.group(1)
            self._last_error_key = None

    def _append(self, line: str) -> None:
        self._output.append((next(_seq), line))

    def _live_status(self, scene: dict) -> str:
        """A scene main.py has not reported on yet is running if its worker has opened its log
        file since this run started - process_scene() does that before anything else."""
        if scene['status'] != 'pending' or not self.running:
            return scene['status']
        log = sampler_env.WORK_DIR / LOG_DIR / f"{scene['name']}.log"
        try:
            return 'running' if log.stat().st_mtime >= self.started_at else 'pending'
        except FileNotFoundError:
            return 'pending'

    def scene_status(self, path: str) -> str | None:
        with self._lock:
            scene = self._scenes.get(_key(path))
            return self._live_status(scene) if scene else None

    def snapshot(self, after: int = 0) -> dict:
        with self._lock:
            scenes = [{**s, 'status': self._live_status(s)} for s in self._scenes.values()]
            counts: dict[str, int] = {}
            for s in scenes:
                counts[s['status']] = counts.get(s['status'], 0) + 1
            return {
                'job_id': self.job_id,
                'state': self.state,
                'argv': self.argv,
                'started_at': self.started_at,
                'finished_at': self.finished_at,
                'return_code': self.return_code,
                'total': len(scenes),
                'counts': counts,
                'progress': self._progress,
                'scenes': scenes,
                'output': [{'seq': seq, 'line': line} for seq, line in self._output if seq > after],
            }
