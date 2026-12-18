"""What a graspsim run is doing, for GraspIt_web's page: "GRASPSIM_STATUS {json}" lines on stdout,
which its API (api/graspsim_job.py) takes out of the output and shows beside it. Only with
GRASPSIM_STATUS=1 in the environment (the API sets it) - on a console they would only be in the way.

    {"kind": "test_set", "name": "standard", "tests": [{"name": "lift", "type": "lift"}, ...],
     "trial": false}                                           the tests the run puts grasps through
    {"kind": "scene", "index": 0, "total": 3, "path": ".../scene.yaml",
     "objects": [{"name": "banana", "poses": 120}, ...]}       a scene is planned or loaded
    {"kind": "planning", "object": 1, "poses": 120, "tried": 40, "found": 31, "done": false}
                                                               after each batch cuRobo planned
    {"kind": "trajectories", "counts": [31, 0, ...], "source": "planned" | "loaded"}
                                                               what the grasp test will test
    {"kind": "tests", "object": 1, "trajectories": 31, "tested": 12,
     "stages": {"lift": 10, "linear": 8, "pendulum": 8}}       after each tested grasp, by test name
    {"kind": "envs", "object": 1, "envs": [{"env": "running", "robot": "testing", "test": "linear",
     "grasp": 18}, ...]}                                       the environments, when they change

Standard library only.
"""

from __future__ import annotations

import json
import os

PREFIX = "GRASPSIM_STATUS "
ENABLED = os.environ.get("GRASPSIM_STATUS") == "1"


def emit(kind: str, **data) -> None:
    if ENABLED:
        print(PREFIX + json.dumps({"kind": kind, **data}), flush=True)
