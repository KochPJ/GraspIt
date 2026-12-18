"""HTTP API of the grasp sampler: main.py's options, runs started and stopped, and every scene
with its grasps for the 3D view - drawn while they are being found.

    python api/server.py [--host 0.0.0.0] [--port 5050]

API only, under /api. The page itself is the web service (../web), which forwards
/api/sampler/* to /api/* here.
"""

import argparse
import os
from typing import Any

from fastapi import FastAPI, HTTPException, Query
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import PlainTextResponse
from pydantic import BaseModel

import sampler_env
import sampler_options
import scene_data
from sampler_job import SamplerJob

app = FastAPI(title='GraspIt Grasp Sampler')
# Scene meshes are a few MB of base64; gzip takes about a quarter off.
app.add_middleware(GZipMiddleware, minimum_size=4096)
job = SamplerJob()


class RunRequest(BaseModel):
    options: dict[str, Any] = {}


@app.get('/api/options')
def get_options():
    return {
        'options': sampler_options.OPTIONS,
        'roots': sampler_env.visible_roots(),
        # The share's scene directories (/share/scenes_3 ...), for the scene directory's choice.
        'scene_dirs': sampler_env.scene_dirs(),
    }


def _gripper(gripper: str) -> str:
    """A gripper's key (scene_data.GRIPPERS) or a variant's with longer fingers (hand_e_finger20mm)."""
    try:
        scene_data.parse_key(gripper)
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    return gripper


@app.get('/api/scenes')
def get_scenes(scenes_path_yml: str = '', indices: str = '', gripper: str = scene_data.DEFAULT_GRIPPER):
    """The scenes, each with the run's status and the grasps file of `gripper`."""
    gripper = _gripper(gripper)
    try:
        paths = scene_data.scene_paths(scenes_path_yml, indices)
    except (ValueError, IndexError) as e:
        raise HTTPException(status_code=400, detail=str(e))
    return {
        'directory': sampler_env.to_sampler_path(scenes_path_yml),
        'scenes': [scene_data.scene_entry(p, job.scene_status(p), gripper) for p in paths],
    }


def _scene_call(fn, path: str):
    try:
        return fn(path)
    except FileNotFoundError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except Exception as e:  # a broken YAML or mesh: say which, rather than a bare 500
        raise HTTPException(status_code=422, detail=f'{type(e).__name__}: {e}')


def _mesh_detail(detail: str) -> str:
    """main.py's --mesh_detail: full or simplified."""
    if detail not in scene_data.mesh_detail.CHOICES:
        raise HTTPException(status_code=400, detail=f'Unbekannte Mesh-Variante: {detail}')
    return detail


@app.get('/api/scene/geometry')
def get_scene_geometry(path: str, mesh_detail: str = 'full'):
    detail = _mesh_detail(mesh_detail)
    return _scene_call(lambda p: scene_data.scene_geometry(p, detail), path)


@app.get('/api/scene/table')
def get_scene_table(path: str):
    return _scene_call(scene_data.scene_table, path)


@app.get('/api/scene/grasps')
def get_scene_grasps(path: str, after: int = 0, gripper: str = scene_data.DEFAULT_GRIPPER):
    """While a run for this gripper has the scene - waiting for a worker, or being sampled - only
    what this run found: nothing at first, then each grasp as it is found. Otherwise the gripper's
    grasps file (grasps.hdf5, grasps_hand_e.hdf5): the fresh one once the scene is done, and the
    one from before when the run never saved one (stopped, failed, skipped) - the sampler writes
    it only when a scene is finished, so until then the earlier file is untouched."""
    gripper = _gripper(gripper)
    status = job.scene_status(path)
    if status in ('pending', 'running') and job.gripper == gripper:
        live_dir = job.live_dir
        data = _scene_call(lambda p: scene_data.live_grasps(p, live_dir, after), path)
    else:
        data = _scene_call(lambda p: scene_data.scene_grasps(p, gripper), path)
    return {**data, 'job_id': job.job_id, 'status': status}


@app.get('/api/scene/object_preview')
def get_object_preview(path: str, index: int = 0, num_points: int = 10_000, seed: int = 0,
                       gripper: str = scene_data.DEFAULT_GRIPPER, mesh_detail: str = 'full',
                       normal_radius: float = 0.0, contact_point: str = 'sampled'):
    gripper = _gripper(gripper)
    detail = _mesh_detail(mesh_detail)
    if contact_point not in sampler_options.CONTACT_CHOICES:
        raise HTTPException(status_code=400, detail=f'Unbekannter Kontaktpunkt: {contact_point}')
    return _scene_call(
        lambda p: scene_data.object_preview(p, index, num_points, seed, gripper, detail, normal_radius,
                                            contact_point), path)


@app.get('/api/scene/log', response_class=PlainTextResponse)
def get_scene_log(path: str):
    log = scene_data.scene_log(path)
    if log is None:
        raise HTTPException(status_code=404, detail='Für diese Szene gibt es noch kein Log.')
    return log


@app.get('/api/grippers')
def get_grippers(variant: list[str] = Query(default=[])):
    """The grippers, and the variants with longer fingers asked for (variant=hand_e_finger20mm)."""
    try:
        return scene_data.grippers(tuple(_gripper(key) for key in variant))
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post('/api/run')
def run(request: RunRequest):
    try:
        argv, args = sampler_options.to_argv(request.options)
        paths = scene_data.scene_paths(args.scenes_path_yml, args.indices)
    except (ValueError, IndexError) as e:
        raise HTTPException(status_code=400, detail=str(e))
    if not paths:
        raise HTTPException(status_code=400, detail=f"Keine scene.yaml unter '{args.scenes_path_yml}' gefunden.")
    try:
        # Whose grasps are live: the gripper's, or its variant's (--finger_extension)
        job.start(argv, paths, scene_data.variant_key(args.gripper, args.finger_extension))
    except RuntimeError as e:
        raise HTTPException(status_code=409, detail=str(e))
    return {'message': f'Sampling für {len(paths)} Szene(n) gestartet', 'job_id': job.job_id}


@app.post('/api/stop')
def stop():
    if not job.stop():
        raise HTTPException(status_code=409, detail='Es läuft kein Sampling.')
    return {'message': 'Sampling wird gestoppt'}


@app.get('/api/status')
def get_status(after: int = 0):
    return job.snapshot(after)


@app.get('/', response_class=PlainTextResponse)
def index():
    return 'GraspIt Grasp Sampler API - die Oberfläche liefert der web-Dienst aus.'


def main() -> None:
    parser = argparse.ArgumentParser(description='HTTP API of the grasp sampler')
    parser.add_argument('--host', default=os.environ.get('GSW_HOST', '0.0.0.0'))
    parser.add_argument('--port', type=int, default=int(os.environ.get('GSW_PORT', 5050)))
    args = parser.parse_args()

    import uvicorn
    print(f'Grasp sampler API on http://{args.host}:{args.port}  '
          f'(code: {sampler_env.SAMPLER_DIR}, working directory: {sampler_env.WORK_DIR})')
    uvicorn.run(app, host=args.host, port=args.port, access_log=False, log_level='warning')


if __name__ == '__main__':
    main()
