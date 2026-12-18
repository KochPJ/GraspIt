"""Full or simplified object meshes: graspsim.py's --mesh_detail.

The simplified copies come from the grasp sampler. grasp_sampler/sampler/mesh_detail.py explains
them and makes them: a sampler run with --mesh_detail simplified, or that file's command line,
writes <stem>_simplified.usd next to an object's <stem>.usd. It has about 50,000 triangles, keeps
the units, frame and materials, and its texture fits the new triangles.

GraspSim only uses them. With --mesh_detail simplified, an object takes its copy wherever a copy
exists that is not older than its USD. Every other object keeps its full mesh. The scene's
convex decomposition, cuRobo's collision meshes and the picture in the livestream all come from
whichever mesh was loaded.
"""

import os
from typing import Optional

FULL = "full"
SIMPLIFIED = "simplified"
CHOICES = (FULL, SIMPLIFIED)
# As in grasp_sampler/sampler/mesh_detail.py
SUFFIX = "_simplified"


def simplified(usd_path: str) -> Optional[str]:
    """The simplified copy of the USD at `usd_path`, or None if it has none or the USD changed
    after the copy was made."""
    root, _ = os.path.splitext(usd_path)
    if "://" in usd_path or root.endswith(SUFFIX):
        return None
    copy = root + SUFFIX + ".usd"
    if not os.path.isfile(copy) or not os.path.isfile(usd_path):
        return None
    if os.path.getmtime(usd_path) > os.path.getmtime(copy):
        return None
    return copy
