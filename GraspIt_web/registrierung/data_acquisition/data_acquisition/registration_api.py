#!/usr/bin/env python3
"""Routes for registering a calibration capture, under /api/calib/registration.

From the calibration tab: pick a captures/<run> folder, and this copies it to the GraspIt drive as
scene_<NNNN> and runs the RegistrationPipeline's own compose file with INDEX=<NNNN> - SAM-6D
registration first, then the Isaac Sim check (compose's depends_on runs the second only if the
first exits 0). The pipeline itself is not changed; see registration.py for the file contract.

Mounted only when DATA_ACQUIS_REGISTRATION is on (and the calibration tab). Needs, mounted into
this container at the host's own paths so compose resolves them the same way as on the host:

    /var/run/docker.sock                    root on the host - this API runs only the two
                                            services of that one compose file, nothing else
    docker-compose                          the host's static compose plugin binary
    DATA_ACQUIS_REG_COMPOSE                 ~/RegistrationPipeline/compose.yaml (read only)
    DATA_ACQUIS_REG_RUNS, _TEMPLATES        ~/Registration/Runs and templates/objects (read only)
    DATA_ACQUIS_REG_DRIVE                   GraspIt on the drive, which must be MOUNTED: otherwise
                                            the folder is just an empty directory on the system
                                            disk, and a scene copied into it would be one the
                                            pipeline's containers cannot see either.

After a run that went through, the simulation's poses of the objects picked for the capture
become a scene for the Grasp Sampler and graspsim: DATA_ACQUIS_REG_REAL_SCENES/scene_<k>/ with
scene.yaml (T_sim) and registration_poses.yaml (for graspsim's pendant export) - see
registration.write_real_scene. scene_<k> is remembered in registration.json like the scene number.

One run at a time, and none while the pipeline is running from a shell. compose runs as a child of
this process: if this container restarts during a run, the running service finishes, but compose
is gone and does not start the simulation after it - start again.
"""
import os
import subprocess
import threading
import time
from pathlib import Path
from typing import Dict, Optional

from data_acquisition import registration as reg
from data_acquisition.calib_session import CAPTURE_DIR, own_like
from fastapi import APIRouter, HTTPException
from pydantic import BaseModel
import yaml

CALIB_DIR = Path(os.environ.get('DATA_ACQUIS_CALIB_DIR', '') or '/calib_data')
CAPTURES = CALIB_DIR / CAPTURE_DIR


def _env_path(name: str, default: str) -> Path:
    return Path(os.environ.get(name, '').strip() or default)


COMPOSE_FILE = _env_path('DATA_ACQUIS_REG_COMPOSE',
                         os.path.expanduser('~/RegistrationPipeline/compose.yaml'))
COMPOSE_BIN = os.environ.get('DATA_ACQUIS_REG_COMPOSE_BIN', '').strip() or 'docker-compose'
DRIVE = _env_path('DATA_ACQUIS_REG_DRIVE', '/mnt/data/GraspIt')
SCENES = _env_path('DATA_ACQUIS_REG_SCENES', str(DRIVE / 'scenes'))
MESHES = _env_path('DATA_ACQUIS_REG_MESHES', str(DRIVE / 'realassets_scaled'))
RUNS = _env_path('DATA_ACQUIS_REG_RUNS', os.path.expanduser('~/Registration/Runs'))
TEMPLATES = _env_path('DATA_ACQUIS_REG_TEMPLATES', os.path.expanduser('~/Registration/templates/objects'))
# Scene numbers for captures start here; the GraspIt scenes and their runs use 0-100 and 9998/9.
FIRST_INDEX = int(os.environ.get('DATA_ACQUIS_REG_FIRST_INDEX', '') or 1000)
# After a run, the registered scene for the Grasp Sampler and graspsim (registration.py,
# write_real_scene): <REAL_SCENES>/scene_<k>/scene.yaml naming <REAL_ASSETS>/<label>/scaled_mesh.usd.
# Both at the paths those services see (/share), which this container mounts the same way, as
# DATA_ACQUIS_REG_REAL_UID/GID (the host user, as whom the sampler writes its grasps.hdf5 there).
REAL_SCENES = _env_path('DATA_ACQUIS_REG_REAL_SCENES', '/share/real_scenes')
REAL_ASSETS = _env_path('DATA_ACQUIS_REG_REAL_ASSETS', '/share/realassets_scaled')
_REAL_UID = os.environ.get('DATA_ACQUIS_REG_REAL_UID', '').strip()
_REAL_GID = os.environ.get('DATA_ACQUIS_REG_REAL_GID', '').strip()

SERVICES = ('registration', 'simulation')
PS_FORMAT = '{{.Service}}\t{{.State}}\t{{.ExitCode}}\t{{.Status}}'
PS_CACHE_S = 1.5
PS_TIMEOUT_S = 15.0
STOP_TIMEOUT_S = 90.0
LOG_LINES = 14
RUN_LOG_LINES = 6

router = APIRouter(prefix='/api/calib/registration', tags=['registration'])

_lock = threading.Lock()
# state: idle | starting | copying | running | stopping. Survives the run as the last outcome.
_job: Dict = {
    'state': 'idle', 'run': None, 'scene_index': None, 'started': None, 'finished': None,
    'ok': None, 'message': '',
}
_proc: Optional[subprocess.Popen] = None
_stop_requested = False
# time.time() of the last start request: the GUI's running clock counts from the button press,
# in this container's time (job['elapsed_s']), so a browser with its clock off still shows it right.
_started_at: Optional[float] = None
_ps_cache = {'at': 0.0, 'value': None}


class RunIn(BaseModel):
    run: str


# --- docker compose ------------------------------------------------------------------------


def _compose_env(index: Optional[int]) -> Dict[str, str]:
    """A clean environment: the compose file needs INDEX (`:?`), and nothing of this container's.

    Even `ps` and `stop` interpolate the whole file, so they get an INDEX too; containers are
    found by their project and service labels, not by it.
    """
    env = {
        'PATH': os.environ.get('PATH', '/usr/local/bin:/usr/bin:/bin'),
        'HOME': os.environ.get('HOME', '/root'),
        'INDEX': str(index if index is not None else 0),
    }
    for name in ('DOCKER_HOST', 'PRIVACY_EMAIL'):
        if os.environ.get(name):
            env[name] = os.environ[name]
    return env


def _compose_cmd(*args: str):
    return [COMPOSE_BIN, '-f', str(COMPOSE_FILE), *args]


def _containers(fresh: bool = False) -> Dict:
    """{'services': {service: {state, exit_code, status}}, 'error': text or None}, cached briefly.

    Polled by every open GUI every two seconds, hence the cache: each call is a process.
    """
    now = time.monotonic()
    if not fresh and _ps_cache['value'] is not None and now - _ps_cache['at'] < PS_CACHE_S:
        return _ps_cache['value']
    value = {'services': {}, 'error': None}
    try:
        out = subprocess.run(
            _compose_cmd('ps', '-a', '--format', PS_FORMAT), env=_compose_env(None),
            capture_output=True, text=True, timeout=PS_TIMEOUT_S)
        if out.returncode != 0:
            value['error'] = (out.stderr or out.stdout).strip()[-300:] or f'Exit {out.returncode}'
        for line in out.stdout.splitlines():
            parts = line.split('\t')
            if len(parts) == 4 and parts[0] in SERVICES:
                try:
                    code = int(parts[2])
                except ValueError:
                    code = None
                value['services'][parts[0]] = {
                    'state': parts[1], 'exit_code': code, 'status': parts[3]}
    except (OSError, subprocess.SubprocessError) as e:
        value['error'] = f'docker-compose nicht ausführbar: {e}'
    _ps_cache.update(at=time.monotonic(), value=value)
    return value


def _running_services(containers: Dict):
    services = containers['services']
    return [s for s, c in services.items() if c['state'] in ('running', 'restarting')]


# --- the run -------------------------------------------------------------------------------


def _drive_mounted() -> bool:
    """Whether DRIVE is on the drive rather than on the system disk.

    Not os.path.ismount(DRIVE): the drive is mounted at /mnt/data and GraspIt is a folder on
    it. Without the drive, DRIVE is an empty folder on the system disk (docker creates one when
    the pipeline is started by hand) - the same filesystem as this GUI's calib_data.
    """
    try:
        return DRIVE.is_dir() and os.stat(DRIVE).st_dev != os.stat(CALIB_DIR).st_dev
    except OSError:
        return False


def _check(run_dir: Path) -> Dict:
    return reg.check_capture(run_dir, TEMPLATES, MESHES, _drive_mounted())


def _update(**fields) -> None:
    with _lock:
        _job.update(fields)


def _finish(run_dir: Path, ok: bool, message: str, **extra) -> None:
    global _proc
    finished = reg.now_iso()
    try:
        info = reg.load_info(run_dir)
        info.update(status='ok' if ok else 'failed', finished=finished, message=message, **extra)
        reg.save_info(run_dir, info, CALIB_DIR)
    except (OSError, TypeError, ValueError):
        pass
    with _lock:
        _job.update(state='idle', finished=finished, ok=ok, message=message)
        _proc = None


def _own_real(path: Path) -> None:
    """A folder or file under REAL_SCENES to the host user (the sampler writes there as that user)."""
    try:
        if _REAL_UID:
            os.chown(path, int(_REAL_UID), int(_REAL_GID or _REAL_UID))
        else:
            own_like(path, REAL_SCENES.parent)
    except (OSError, ValueError):
        pass


def _real_scene(run_dir: Path, scene_dir: Path, not_before: float) -> Dict:
    """This run's poses as REAL_SCENES/scene_<k>: {'index', 'dir', 'objects', 'warnings'}.

    The objects are the ones picked for the capture (its metadata.json). Raises when the simulation
    left no synth/scene.yaml of its own.
    """
    synth = scene_dir / reg.SYNTH_POSES
    if not synth.is_file():
        raise ValueError(f'{synth} fehlt')
    if synth.stat().st_mtime < not_before - 2:
        raise ValueError(f'{synth} ist von einem früheren Lauf')
    info = reg.load_info(run_dir)
    index = reg.assign_real_scene(info, REAL_SCENES)
    result = reg.write_real_scene(synth, reg.read_labels(run_dir),
                                  REAL_SCENES / reg.real_scene_name(index), REAL_ASSETS, _own_real)
    result['index'] = index
    return result


def _worker(run_dir: Path, index: int) -> None:
    global _proc
    scene_dir = SCENES / reg.scene_name(index)
    with _lock:
        started = _job['started']
    try:
        info = reg.load_info(run_dir)
        # started: the button press, like the GUI's clock - finished minus started is the run's time.
        info.update(scene_index=index, scene_dir=str(scene_dir), started=started or reg.now_iso(),
                    finished=None, status='running', message='')
        reg.save_info(run_dir, info, CALIB_DIR)
        _update(state='copying', message=f'Kopiere Aufnahme nach {scene_dir} …')
        copied = reg.export_scene(run_dir, scene_dir, SCENES)
    except (OSError, TypeError, ValueError) as e:
        _finish(run_dir, False, f'Kopieren nach {scene_dir} fehlgeschlagen: {e}')
        return

    log_path = run_dir / reg.LOG_NAME
    # The simulation's synth/scene.yaml must be newer than this to count as this run's.
    pipeline_started = time.time()
    try:
        with open(log_path, 'w', encoding='utf-8') as log:
            command = ' '.join(_compose_cmd('up', '--force-recreate', '--no-color'))
            log.write(f'# {reg.now_iso()}  {run_dir.name} -> {scene_dir} '
                      f'({copied} Dateien kopiert)\n# {command}  INDEX={index}\n')
            log.flush()
            own_like(log_path, CALIB_DIR)
            with _lock:
                if _stop_requested:
                    raise InterruptedError
                _proc = subprocess.Popen(
                    _compose_cmd('up', '--force-recreate', '--no-color'), env=_compose_env(index),
                    stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)
                _job.update(state='running', message='Pipeline läuft …')
            rc = _proc.wait()
    except InterruptedError:
        _finish(run_dir, False, 'Abgebrochen.')
        return
    except OSError as e:
        _finish(run_dir, False, f'Pipeline nicht gestartet: {e}')
        return

    services = _containers(fresh=True)['services']
    codes = {s: services.get(s, {}).get('exit_code') for s in SERVICES}
    results = reg.read_poses(RUNS, index)
    if _stop_requested:
        _finish(run_dir, False, 'Abgebrochen.')
    elif rc == 0 and all(code == 0 for code in codes.values()):
        count = len(results) if results else 0
        done = f'{count} Objekte registriert und in der Simulation geprüft'
        try:
            real = _real_scene(run_dir, scene_dir, pipeline_started)
        except (OSError, ValueError, yaml.YAMLError) as e:
            _finish(run_dir, False, f'{done}, aber die scene.yaml für Sampler und GraspSim wurde '
                                    f'nicht geschrieben: {e}')
            return
        notes = ''.join(f' Achtung: {w}.' for w in real['warnings'])
        _finish(run_dir, True,
                f'Fertig: {done}. scene.yaml: {real["dir"]}.{notes}',
                real_scene_index=real['index'], real_scene_dir=real['dir'])
    elif codes['registration'] not in (0, None):
        _finish(run_dir, False, f'Registrierung fehlgeschlagen (Exit {codes["registration"]}) - '
                                f'siehe Log und {RUNS / reg.run_name(index) / "Run.log"}.')
    elif codes['simulation'] not in (0, None):
        _finish(run_dir, False, f'Registrierung ok, Simulation fehlgeschlagen '
                                f'(Exit {codes["simulation"]}) - siehe Log.')
    else:
        _finish(run_dir, False, f'docker-compose beendet mit Exit {rc} - siehe Log.')


def _run_dir(run: str) -> Path:
    try:
        return reg.capture_dir(CAPTURES, run)
    except ValueError as e:
        raise HTTPException(status_code=404, detail=str(e))


# --- routes --------------------------------------------------------------------------------


@router.get('')
def get_state(run: Optional[str] = None):
    """The pipeline's state, and with `run` that capture's check, scene number, log and results."""
    containers = _containers()
    running = _running_services(containers)
    with _lock:
        job = dict(_job)
        started_at = _started_at
    # Seconds since the start button, while a run of ours is on.
    job['elapsed_s'] = (int(time.time() - started_at)
                        if job['state'] != 'idle' and started_at is not None else None)
    out = {
        'drive': {'path': str(DRIVE), 'mounted': _drive_mounted()},
        'compose_file': str(COMPOSE_FILE),
        'compose_found': COMPOSE_FILE.is_file(),
        'containers': containers['services'],
        'docker_error': containers['error'],
        'running': running,
        # Containers running with no run of ours behind them: started from a shell.
        'external': bool(running) and job['state'] == 'idle',
        'job': job,
        'run': None,
    }
    if not run:
        return out
    run_dir = _run_dir(run)
    info = reg.load_info(run_dir)
    index = info.get('scene_index')
    current = job['run'] == run and job['state'] != 'idle'
    status = info.get('status')
    if status == 'running' and not current:
        # registration.json says running, but no run of ours is: this container restarted.
        status = 'interrupted'
    result = {
        'name': run,
        'check': _check(run_dir),
        'scene_index': index,
        'scene_dir': info.get('scene_dir'),
        # The registered scene for the sampler and graspsim, after a finished run.
        'real_scene_dir': info.get('real_scene_dir'),
        'status': status,
        'started': info.get('started'),
        'finished': info.get('finished'),
        'message': info.get('message', ''),
        'current': current,
        'log': reg.tail(run_dir / reg.LOG_NAME, LOG_LINES),
        'run_log': [],
        'results': None,
        'drift': None,
    }
    if isinstance(index, int):
        result['run_log'] = reg.tail(RUNS / reg.run_name(index) / 'Run.log', RUN_LOG_LINES)
        result['results'] = reg.read_poses(RUNS, index)
        if out['drive']['mounted']:
            result['drift'] = reg.read_drift(SCENES / reg.scene_name(index))
    out['run'] = result
    return out


@router.post('/start')
def start(body: RunIn):
    """Copy the capture to the drive and run the pipeline on it, in the background."""
    global _stop_requested, _started_at
    run_dir = _run_dir(body.run)
    with _lock:
        if _job['state'] != 'idle':
            raise HTTPException(status_code=409, detail=f'Es läuft schon eine Registrierung '
                                                        f'({_job["run"]}).')
        _job.update(state='starting', run=body.run, scene_index=None, started=reg.now_iso(),
                    finished=None, ok=None, message='Prüfe …')
        _started_at = time.time()
        _stop_requested = False
    try:
        if not COMPOSE_FILE.is_file():
            raise HTTPException(status_code=409, detail=f'{COMPOSE_FILE} nicht gefunden.')
        containers = _containers(fresh=True)
        if containers['error']:
            raise HTTPException(status_code=409, detail=f'Docker nicht erreichbar: '
                                                        f'{containers["error"]}')
        running = _running_services(containers)
        if running:
            raise HTTPException(status_code=409, detail=(
                f'Die Pipeline läuft bereits ({", ".join(running)}) - von Hand gestartet?'))
        check = _check(run_dir)
        if check['problems']:
            raise HTTPException(status_code=409, detail=' '.join(check['problems']))
        index = reg.assign_index(run_dir, SCENES, RUNS, FIRST_INDEX)
    except HTTPException as e:
        _update(state='idle', ok=False, finished=reg.now_iso(), message=str(e.detail))
        raise
    except OSError as e:
        _update(state='idle', ok=False, finished=reg.now_iso(), message=str(e))
        raise HTTPException(status_code=500, detail=str(e))
    _update(scene_index=index)
    threading.Thread(target=_worker, args=(run_dir, index), daemon=True).start()
    return {'started': True, 'scene_index': index,
            'message': f'{body.run} läuft als {reg.scene_name(index)}.'}


@router.post('/stop')
def stop():
    """Stop the pipeline's containers - ours, or one started from a shell."""
    global _stop_requested
    with _lock:
        _stop_requested = True
        if _job['state'] != 'idle':
            _job.update(state='stopping', message='Wird abgebrochen …')
    try:
        out = subprocess.run(_compose_cmd('stop', '-t', '10'), env=_compose_env(None),
                             capture_output=True, text=True, timeout=STOP_TIMEOUT_S)
    except (OSError, subprocess.SubprocessError) as e:
        raise HTTPException(status_code=500, detail=f'Stoppen fehlgeschlagen: {e}')
    if out.returncode != 0:
        raise HTTPException(status_code=500, detail=(out.stderr or out.stdout).strip()[-300:])
    with _lock:
        if _proc is not None and _proc.poll() is None:
            # compose up returns by itself once its containers are stopped; this is the fallback.
            _proc.terminate()
    _containers(fresh=True)
    return {'stopped': True, 'message': 'Pipeline gestoppt.'}
