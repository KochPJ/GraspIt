#!/usr/bin/env python3
"""The demo tab's one switch: let a diffusion policy drive the robot, or not.

Chosen by DATA_ACQUIS_POLICY in docker-compose:

    off  (default)  no policy; the demo tab shows no policy button.
    mock            a stand-in that only remembers the switch. Nothing reaches the robot. For
                    building and rehearsing the demo without the inference machine.

DATA_ACQUIS_POLICY_MODEL names the fallback model label shown before the real backend has
answered even once (see InferenzSteribotBackend below).

    inferenz_steribot   talks to policylearning's inferenz_steribot dashboard over HTTP.
                         DATA_ACQUIS_POLICY_URL points at it (default http://localhost:9000).

policylearning's inferenz_steribot (inferenz_steribot_thor.sh) runs a Flask-SocketIO dashboard
on port 9000 that also exposes a small REST API: `GET/PUT /api/inference` for an idempotent
on/off switch (no more read-then-toggle-if-different dance - PUT sets the exact state wanted),
`GET /api/model` for the currently loaded checkpoint, and `GET /api/models` / `POST /api/model`
for listing and hot-swapping checkpoints. InferenzSteribotBackend wraps all four; list_models()/
set_model() are optional on PolicyBackend (base: no models, switching unsupported), so
demo_api.py's /api/demo/models and /api/demo/model routes degrade to an empty picker for off/
mock without any special-casing. A new backend subclasses PolicyBackend and is added to
policy_backend_from_env - the routes and the GUI do not change.
"""
import json
import os
import threading
import time
import urllib.error
import urllib.request
from typing import Dict, Mapping, Optional

OFF_VALUES = ('', 'off', '0', 'false', 'no', 'none')
MOCK_DEFAULT_MODEL = 'diffusion policy'


class PolicyError(Exception):
    """The backend could not carry out a switch: unreachable, refused, or not configured."""


class PolicyBackend:
    """No policy configured. Also the base class every real backend extends."""

    name = 'off'
    available = False

    def __init__(self, detail: str = ''):
        """Build the off backend; `detail` says why, when it is off because of a bad setting."""
        self.detail = detail

    def status(self) -> Dict:
        """Report what the policy button shows."""
        return {
            'available': False,
            'backend': self.name,
            'model': None,
            'connected': False,
            'executing': False,
            'executing_since': None,
            'detail': self.detail or 'No diffusion policy configured (DATA_ACQUIS_POLICY=off)',
        }

    def set_executing(self, executing: bool) -> Dict:
        """Switch execution on or off and return the new status."""
        raise PolicyError(self.status()['detail'])

    def list_models(self) -> Dict:
        """Checkpoints this backend can switch to. Base: none - the demo tab hides the picker."""
        return {'models': [], 'recommended_id': None}

    def set_model(self, ckpt_path: str) -> Dict:
        """Switch the loaded checkpoint and return the new status."""
        raise PolicyError('model switching is not supported by this backend')


class MockPolicyBackend(PolicyBackend):
    """Remembers the switch and does nothing else."""

    name = 'mock'
    available = True

    def __init__(self, model: str = ''):
        """Build a mock for the model named `model`."""
        super().__init__()
        self.model = model or MOCK_DEFAULT_MODEL
        self._lock = threading.Lock()
        self._executing = False
        self._since: Optional[float] = None

    def status(self) -> Dict:
        """Report what the policy button shows."""
        with self._lock:
            executing, since = self._executing, self._since
        return {
            'available': True,
            'backend': self.name,
            'model': self.model,
            'connected': True,
            'executing': executing,
            'executing_since': since,
            'detail': 'Mock - the switch is remembered, nothing is sent to the robot',
        }

    def set_executing(self, executing: bool) -> Dict:
        """Switch execution on or off and return the new status."""
        with self._lock:
            if bool(executing) != self._executing:
                self._executing = bool(executing)
                self._since = time.time() if self._executing else None
        return self.status()


class InferenzSteribotBackend(PolicyBackend):
    """Talks to policylearning's inferenz_steribot dashboard over HTTP.

    Never raises out of status(): a network hiccup means "not connected", not a broken demo
    tab. set_executing() does raise PolicyError on failure, per the base class contract.
    """

    name = 'inferenz_steribot'
    available = True

    def __init__(self, base_url: str, fallback_model: str = '', timeout_s: float = 1.5):
        super().__init__()
        self.base_url = base_url.rstrip('/')
        self.timeout_s = timeout_s
        self._lock = threading.Lock()
        self._last_known_model = fallback_model or MOCK_DEFAULT_MODEL
        self._since: Optional[float] = None
        self._was_executing = False

    def _get(self, path: str) -> dict:
        with urllib.request.urlopen(f'{self.base_url}{path}', timeout=self.timeout_s) as resp:
            return json.loads(resp.read())

    def _put(self, path: str, body: dict) -> dict:
        return self._send('PUT', path, body)

    def _post(self, path: str, body: dict) -> dict:
        return self._send('POST', path, body)

    def _send(self, method: str, path: str, body: dict) -> dict:
        data = json.dumps(body).encode()
        req = urllib.request.Request(
            f'{self.base_url}{path}', data=data, method=method,
            headers={'Content-Type': 'application/json'})
        try:
            with urllib.request.urlopen(req, timeout=self.timeout_s) as resp:
                return json.loads(resp.read())
        except urllib.error.HTTPError as exc:
            # 404 (bad ckpt_path) / 409 (already switching) carry a useful {"error": ...} body -
            # surface that instead of a bare "HTTP Error 404: NOT FOUND".
            detail = str(exc)
            try:
                detail = json.loads(exc.read()).get('error', detail)
            except (ValueError, AttributeError):
                pass
            raise RuntimeError(detail) from exc

    @staticmethod
    def _model_label(ckpt_path: Optional[str]) -> Optional[str]:
        if not ckpt_path:
            return None
        run_dir, filename = os.path.split(ckpt_path)
        return f'{os.path.basename(run_dir)}/{filename}' if run_dir else filename

    def status(self) -> Dict:
        try:
            model_status = self._get('/api/model')
            inference = self._get('/api/inference')
        except (urllib.error.URLError, OSError, ValueError) as exc:
            with self._lock:
                model = self._last_known_model
            return {
                'available': True,
                'backend': self.name,
                'model': model,
                'ckpt_path': None,
                'connected': False,
                'executing': False,
                'executing_since': None,
                'switching': False,
                'detail': f'inferenz_steribot unreachable at {self.base_url}: {exc}',
            }

        ckpt_path = model_status.get('ckpt_path')
        label = self._model_label(ckpt_path) or self._last_known_model
        executing = bool(inference.get('enabled', False))
        with self._lock:
            self._last_known_model = label
            if executing and not self._was_executing:
                self._since = time.time()
            elif not executing:
                self._since = None
            self._was_executing = executing
            since = self._since

        detail = model_status.get('error') or ''
        if model_status.get('loading'):
            detail = 'loading new model...'

        return {
            'available': True,
            'backend': self.name,
            'model': label,
            'ckpt_path': ckpt_path,
            'connected': True,
            'executing': executing,
            'executing_since': since,
            'switching': bool(model_status.get('loading', False)),
            'detail': detail,
        }

    def set_executing(self, executing: bool) -> Dict:
        try:
            self._put('/api/inference', {'enabled': bool(executing)})
        except (urllib.error.URLError, OSError, ValueError, RuntimeError) as exc:
            raise PolicyError(f'inferenz_steribot unreachable at {self.base_url}: {exc}') from exc
        return self.status()

    def list_models(self) -> Dict:
        try:
            return self._get('/api/models')
        except (urllib.error.URLError, OSError, ValueError) as exc:
            return {'models': [], 'recommended_id': None,
                    'detail': f'inferenz_steribot unreachable at {self.base_url}: {exc}'}

    def set_model(self, ckpt_path: str) -> Dict:
        try:
            self._post('/api/model', {'ckpt_path': ckpt_path})
        except (urllib.error.URLError, OSError, ValueError, RuntimeError) as exc:
            raise PolicyError(str(exc)) from exc
        return self.status()


def policy_backend_from_env(environ: Optional[Mapping[str, str]] = None) -> PolicyBackend:
    """Build the backend DATA_ACQUIS_POLICY asks for.

    An unknown value falls back to off, with the reason in the status, rather than failing the
    whole backend: a typo in docker-compose should cost the demo its button, not its GUI.
    """
    env = os.environ if environ is None else environ
    mode = str(env.get('DATA_ACQUIS_POLICY', '')).strip().lower()
    model = str(env.get('DATA_ACQUIS_POLICY_MODEL', '')).strip()
    if mode in OFF_VALUES:
        return PolicyBackend()
    if mode == 'mock':
        return MockPolicyBackend(model)
    if mode == 'inferenz_steribot':
        base_url = str(env.get('DATA_ACQUIS_POLICY_URL', '') or 'http://localhost:9000').strip()
        return InferenzSteribotBackend(base_url, fallback_model=model)
    return PolicyBackend(
        detail=f"Unknown DATA_ACQUIS_POLICY '{mode}' - use off, mock, or inferenz_steribot")
