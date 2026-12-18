"""Episodes as they were recorded until 2026-12-16 (versions 1 to 3): one HDF5 file each. Read only,
for the page's episode view, with demo_dataset.Episode's methods - new ones are ROS bags.

    /obs/cameras/<name>/rgb, depth [mm], target_mask, camera_pose    by camera (version 3)
    /obs/rgb, /obs/depth, /obs/target_mask, /obs/camera_pose         the main camera's; alone in
                                                                     versions 1 and 2
    /obs/joint_pos, joint_vel, gripper_width, tcp_pose, object_pose
    /action/joint_pos, tcp_pose, gripper      the target for step t+1 (version 1: 1/60 s after step t)
    /time
    attributes: format, version, meta (JSON), cameras (JSON: the names)
"""

from __future__ import annotations

import io
import json
from typing import Dict, Tuple

import h5py
import numpy as np
from PIL import Image

FORMAT = "graspit-demo"
JPEG_QUALITY = 90
_VALUES = (
    "time", "obs/joint_pos", "obs/joint_vel", "obs/gripper_width", "obs/tcp_pose", "obs/camera_pose",
    "obs/object_pose", "action/joint_pos", "action/tcp_pose", "action/gripper",
)


class Episode:
    """`cameras`: their names, the main one first; none (versions 1 and 2) is the one camera ""."""

    def __init__(self, path: str):
        self.file = h5py.File(path, "r")
        attributes = self.file.attrs
        if attributes.get("format") != FORMAT:
            self.file.close()
            raise PermissionError(f"{path} ist keine Episode des demo_recorders.")
        self.meta = json.loads(attributes.get("meta", "{}"))
        self.version = int(attributes.get("version", 0))
        names = attributes.get("cameras")
        self._names = json.loads(names) if names else list(self.file.get("obs/cameras", {}))
        self.cameras = self._names or [""]
        self.steps = self.file["obs/rgb"].shape[0]

    def __enter__(self) -> "Episode":
        return self

    def __exit__(self, *_exc) -> None:
        self.file.close()

    def _data(self, camera: str, kind: str):
        if not camera or not self._names:
            return self.file[f"obs/{kind}"]
        if camera not in self._names:
            raise ValueError(f"Kamera {camera} gibt es in der Episode nicht ({', '.join(self._names)})")
        return self.file[f"obs/cameras/{camera}/{kind}"]

    def _image(self, camera: str, kind: str, step: int) -> np.ndarray:
        if not 0 <= step < self.steps:
            raise ValueError(f"Schritt {step} gibt es nicht (0 bis {self.steps - 1}).")
        return self._data(camera, kind)[step]

    def size(self, camera: str = "") -> Tuple[int, int]:
        return tuple(self._data(camera, "rgb").shape[1:3])

    def rgb(self, step: int, camera: str = "") -> np.ndarray:
        return self._image(camera, "rgb", step)

    def jpeg(self, step: int, camera: str = "") -> bytes:
        buffer = io.BytesIO()
        Image.fromarray(self.rgb(step, camera)).save(buffer, format="JPEG", quality=JPEG_QUALITY)
        return buffer.getvalue()

    def depth(self, step: int, camera: str = "") -> np.ndarray:
        return self._image(camera, "depth", step)

    def mask(self, step: int, camera: str = "") -> np.ndarray:
        return self._image(camera, "target_mask", step).astype(bool)

    def camera_pose(self, step: int, camera: str = "") -> np.ndarray:
        return self._image(camera, "camera_pose", step)

    def camera_poses(self, camera: str = "") -> np.ndarray:
        return self._data(camera, "camera_pose")[()]

    def values(self) -> Dict[str, np.ndarray]:
        return {name: self.file[name][()] for name in _VALUES if name in self.file}
