"""HTTP API of robot_spheres: cuRobo's robot configs with their collision spheres for the page's
sphere editor, the URDFs and meshes they name, and the edited spheres saved back.

    python api/server.py [--host 0.0.0.0] [--port 5070]

API only, under /api. The page is the web service (../web), which forwards /api/spheres/* to
/api/* here.
"""

import argparse
import os
from typing import Any

import yaml
from fastapi import FastAPI, HTTPException
from fastapi.middleware.gzip import GZipMiddleware
from fastapi.responses import PlainTextResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

import spheres_env
import curobo_configs

app = FastAPI(title='GraspIt Robot Spheres')
# Collada meshes are XML: gzip takes about three quarters off.
app.add_middleware(GZipMiddleware, minimum_size=4096)


class SaveRequest(BaseModel):
    name: str
    # The version the page loaded - a file changed since is not overwritten.
    version: str
    spheres: dict[str, Any]


def _call(fn, *args):
    try:
        return fn(*args)
    except FileNotFoundError as e:
        raise HTTPException(status_code=404, detail=str(e))
    except curobo_configs.Conflict as e:
        raise HTTPException(status_code=409, detail=str(e))
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    except (curobo_configs.ConfigError, yaml.YAMLError) as e:
        raise HTTPException(status_code=422, detail=str(e))


@app.get('/api/health')
def health():
    return {'ok': True}


@app.get('/api/configs')
def get_configs():
    return _call(curobo_configs.list_configs)


@app.get('/api/config')
def get_config(name: str):
    return _call(curobo_configs.load_config, name)


@app.post('/api/spheres')
def save_spheres(request: SaveRequest):
    return _call(curobo_configs.save_spheres, request.name, request.version, request.spheres)


class AssetFiles(StaticFiles):
    """cuRobo's assets (URDFs, meshes) under their own path, so that relative references in a file -
    a Collada file's textures - resolve next to it. Revalidated on every load: a changed URDF shows
    up at once, an unchanged mesh costs a 304."""

    def file_response(self, *args, **kwargs):
        response = super().file_response(*args, **kwargs)
        response.headers['Cache-Control'] = 'no-cache'
        return response


app.mount('/api/asset', AssetFiles(directory=spheres_env.ASSETS_DIR, check_dir=False), name='asset')


@app.get('/', response_class=PlainTextResponse)
def index():
    return 'GraspIt Robot Spheres API - die Oberfläche liefert der web-Dienst aus.'


def main() -> None:
    parser = argparse.ArgumentParser(description='HTTP API of robot_spheres')
    parser.add_argument('--host', default=os.environ.get('SPHERES_HOST', '0.0.0.0'))
    parser.add_argument('--port', type=int, default=int(os.environ.get('SPHERES_PORT', 5070)))
    args = parser.parse_args()

    import uvicorn
    print(f'Robot spheres API on http://{args.host}:{args.port}  (cuRobo: {spheres_env.HOST_CONTENT_DIR}, '
          f'backups: {spheres_env.BACKUP_DIR})')
    uvicorn.run(app, host=args.host, port=args.port, access_log=False, log_level='warning')


if __name__ == '__main__':
    main()
