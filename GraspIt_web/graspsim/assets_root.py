"""Where Isaac Sim takes its own assets from - the robots' USDs (/Isaac/Robots/...; the Hand-E is
graspsim's own, assets/robotiq_hand_e/): OMNI_SERVER where it is set, as Isaac's run scripts take
it (runapp.sh). Unset, Isaac looks on a local Nucleus (omniverse://localhost/NVIDIA/Assets/Isaac/
2023.1.0) first, then in NVIDIA's cloud - without a Nucleus that first look takes about 2 minutes,
each time a robot is built (measured: 132 s).

Shared by graspsim.py and demo_recorder's demo_setup.py. Standard library only.
"""

import os

ASSETS_ROOT_SETTING = "/persistent/isaac/asset_root/default"


def apply(simulation_app) -> None:
    """Point Isaac at OMNI_SERVER, if set. Only once the app is up: omni.isaac.core's own default
    replaces the setting given on the command line."""
    server = os.environ.get("OMNI_SERVER", "").strip().rstrip("/")
    if server:
        simulation_app.set_setting(ASSETS_ROOT_SETTING, server)
