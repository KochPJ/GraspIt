"""Where graspsim is, how it is started, and where its livestream can be reached.

Imported first by every other API module. The API runs on Isaac Sim's own Python (3.10, standard
library only) in the graspsim container, next to the simulation it starts.
"""

import os
import socket
import sys
from pathlib import Path

# graspsim.py and the rest of the simulation: the directory above api/ (the container: /graspsim).
GRASPSIM_DIR = Path(os.environ.get('GRASPSIM_DIR', Path(__file__).resolve().parents[1])).resolve()

# python.sh sets up Kit's environment and then runs Isaac Sim's Python - the way graspsim.py is
# always started (omni_python in the docker scripts).
ISAAC_PATH = Path(os.environ.get('ISAAC_PATH', '/isaac-sim'))
ISAAC_PYTHON = os.environ.get('GRASPSIM_PYTHON', str(ISAAC_PATH / 'python.sh'))

# The share: the scene directories (SCENES_DIR of .env) and in it assets/ and textures/
# (docker-compose.yml) - the same in all three containers.
SHARE_DIR = Path(os.environ.get('GRASPSIM_SHARE_DIR', '/share'))

# Who a test set saved from the page belongs to (SETUPS_UID, SETUPS_GID): the API runs as root.
FILES_OWNER = (
    (int(os.environ['SETUPS_UID']), int(os.environ.get('SETUPS_GID', os.environ['SETUPS_UID'])))
    if os.environ.get('SETUPS_UID') else None
)

# A trial run's test set - the editor's draft, not saved (server.post_trial).
TRIAL_TESTS = Path(os.environ.get('GRASPSIM_TRIAL_TESTS', '/tmp/graspsim_trial_tests.json'))

if not (GRASPSIM_DIR / 'graspsim.py').is_file():
    raise RuntimeError(f'No graspsim.py in {GRASPSIM_DIR} - set GRASPSIM_DIR to the graspsim directory.')

if str(GRASPSIM_DIR) not in sys.path:
    sys.path.insert(0, str(GRASPSIM_DIR))

# Kit's HTTP server (omni.services.transport.server.http): Isaac Sim's apps put it on 8211. The
# WebRTC browser client is served there; the stream itself signals on 49100 and sends its media
# on 47995-48012 and 49000-49007 - which is why the container shares the host's network.
KIT_HTTP_PORT = 8211
WEBRTC_CLIENT_PATH = '/streaming/webrtc-demo/'
# The same for every Isaac Sim on this host: graspsim and demo_recorder cannot stream at once.
SIGNALING_PORT = 49100


def stream_host() -> str:
    """The IP address a browser reaches this machine's livestream on: GRASPSIM_STREAM_HOST, or
    the address of the interface with the default route. The WebRTC client refuses 127.0.0.1."""
    configured = os.environ.get('GRASPSIM_STREAM_HOST', '').strip()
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

