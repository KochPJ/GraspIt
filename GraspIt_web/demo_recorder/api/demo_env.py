"""Where demo_recorder is, how its setup is started, where the camera previews and the livestream are.

Imported first by every other API module. The API runs on Isaac Sim's own Python (3.10, standard
library only) in the demo_recorder container, next to the simulation it starts.
"""

import os
import socket
import sys
from pathlib import Path

# demo_setup.py and its modules: the directory above api/ (the container: /demo_recorder).
DEMO_DIR = Path(os.environ.get('DEMO_DIR', Path(__file__).resolve().parents[1])).resolve()

# python.sh sets up Kit's environment and then runs Isaac Sim's Python.
ISAAC_PATH = Path(os.environ.get('ISAAC_PATH', '/isaac-sim'))
ISAAC_PYTHON = os.environ.get('DEMO_PYTHON', str(ISAAC_PATH / 'python.sh'))

if not (DEMO_DIR / 'demo_setup.py').is_file():
    raise RuntimeError(f'No demo_setup.py in {DEMO_DIR} - set DEMO_DIR to the demo_recorder directory.')

if str(DEMO_DIR) not in sys.path:
    sys.path.insert(0, str(DEMO_DIR))

# graspsim next to demo_recorder (the container: /graspsim, read only): the robots' cuRobo configs
# are graspsim's (demo_options.sphere_configs), and so are the setups (its setups.py, placement.py).
GRASPSIM_DIR = Path(os.environ.get('DEMO_GRASPSIM_DIR', DEMO_DIR.parent / 'graspsim')).resolve()
if str(GRASPSIM_DIR) not in sys.path:
    sys.path.append(str(GRASPSIM_DIR))

# Who a setup file saved from the page belongs to (SETUPS_UID, SETUPS_GID): the API runs as root.
SETUPS_OWNER = (
    (int(os.environ['SETUPS_UID']), int(os.environ.get('SETUPS_GID', os.environ['SETUPS_UID'])))
    if os.environ.get('SETUPS_UID') else None
)

# Where demo_setup.py keeps the camera's latest frames (DEMO_PREVIEW_DIR) for the page.
PREVIEW_DIR = Path(os.environ.get('DEMO_PREVIEW_DIR', '/tmp/demo_recorder_preview'))

# The share, as in all three containers (docker-compose.yml): the scene directories (SCENES_DIR of
# .env: scenes_3/scene_0/scene.yaml ...), and in it assets/, textures/ and demos/.
SHARE_DIR = Path(os.environ.get('DEMO_SHARE_DIR', '/share'))

# The real cell's bags (REAL_DEMOS_DIR of .env: <task>/bag_<stamp>/), below the share as every episode
# the page reads; and the registration's data (registrierung/calib_data), where the grasps came from
# that they were recorded with.
REAL_DEMOS_DIR = Path(os.environ.get('DEMO_REAL_DEMOS_DIR', SHARE_DIR / 'demos_real'))
CALIB_DATA_DIR = Path(os.environ.get('DEMO_CALIB_DATA_DIR', '/calib_data'))

# The texture images for --textures: TEXTURES_DIR of .env, /share/textures in the container. The page
# puts it in by default when there are images in it.
TEXTURES_DIR = os.environ.get('DEMO_TEXTURES_DIR', '')

# Kit's HTTP server with the WebRTC client, and the stream's signaling port - the same for every
# Isaac Sim on this host: graspsim and demo_recorder cannot stream at the same time.
KIT_HTTP_PORT = 8211
WEBRTC_CLIENT_PATH = '/streaming/webrtc-demo/'
SIGNALING_PORT = 49100


def stream_host() -> str:
    """The IP address a browser reaches this machine's livestream on: DEMO_STREAM_HOST, or the
    address of the interface with the default route. The WebRTC client refuses 127.0.0.1."""
    configured = os.environ.get('DEMO_STREAM_HOST', '').strip()
    if configured:
        return configured
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        try:
            # Sends nothing: a UDP connect only picks the outgoing interface.
            s.connect(('10.255.255.255', 1))
            return s.getsockname()[0]
        except OSError:
            return ''


def livestream_busy() -> bool:
    """Whether some Isaac Sim on this host already streams (its signaling port is taken)."""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        # Connections of an ended stream (TIME_WAIT) don't count, only a listener.
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind(('0.0.0.0', SIGNALING_PORT))
        except OSError:
            return True
    return False
