"""The scene camera: colour image and depth image, as the scene_sampler takes them.

The real camera's field of view (real_camera.py): its fx at its resolution and its principal
point, as a pinhole camera with square pixels - the lens shifted by the aperture offset until the
optical axis meets the image where the real camera's does (tested on 2026-11-13 with cam45.json's
448x448 crop, principal point 65 and 79 px off the middle: markers within 0.4 px of the real K).
At another aspect ratio the middle of its picture (real_camera.render_fx,
render_principal_point). Only the lens distortion is left for the real images' remap (README).
Without a real camera, the scene_sampler's lens (focal length 24, horizontal aperture 20.955 -
its camera_params_*.json). The depth is the scene_sampler's: distance_to_image_plane, in metres,
which is the z depth a RealSense gives. Built on Isaac Sim's Camera sensor as in
graspsim/pl/pl.py. View hand: a setup's camera on the robot's flange, where its hand-eye
calibration puts it, moving with the arm; view fixed: a setup's fixed camera, where its pose from
the robot's origin along the world's axes puts it, scattered per scene (fixed_camera.py).

A demo may record with several cameras (the setup's, demo_setup.py --cameras): each
has a name - the images' in an episode - and its own prim. export_preview() writes the latest
frames for the page to show, each camera into PREVIEW_CAMERAS/<name>/ below the preview directory;
a recording takes them with grab() - with the target object's mask from the instance segmentation
(add_target_mask).
"""

from __future__ import annotations

import json
import os
import time
from typing import Optional, Tuple

import numpy as np
from PIL import Image

from omni.isaac.sensor import Camera

from demo_dataset import DEPTH_SCALE_LIMIT, HAND_DEPTH_LIMIT, depth_colors
from real_camera import FIXED_VIEW, HAND_VIEW, RealCamera, render_fx, render_principal_point

# View fixed: a setup's fixed camera, this and the camera's index
FIXED_CAMERA_PATH = "/World/FixedCamera"
# View hand: the camera prims below the flange link, this and the camera's index
HAND_CAMERA_NAME = "HandCamera"
# Below the preview directory: a directory per camera, by its name
PREVIEW_CAMERAS = "cameras"

# scene_sampler: rep.create.camera defaults, see its camera_params_*.json
FOCAL_LENGTH = 2.4
HORIZONTAL_APERTURE = 2.0955
CLIPPING_RANGE = (0.01, 10.0)


class SceneCamera:
    def __init__(
        self, view: str, resolution: Tuple[int, int], real: Optional[RealCamera] = None,
        flange: Optional[str] = None, name: str = "camera", index: int = 0, placed=None,
    ):
        """`view`: real_camera.HAND_VIEW or FIXED_VIEW. `flange`: the prim of the robot's flange
        link, which view hand mounts the camera on - with the real camera's hand_eye
        (real_camera.check_hand). `name`: its images' in an episode (real_camera.Recorded),
        `index`: its place among the demo's cameras. `placed`: view fixed - where the scene has it
        (fixed_camera.place)."""
        if view not in (HAND_VIEW, FIXED_VIEW):
            raise ValueError(f"Kameraposition {view!r}: {HAND_VIEW} oder {FIXED_VIEW}")
        self.view = view
        self.real = real
        self.name = name
        self.index = index
        self.placed = placed
        # fx = width * focal length / horizontal aperture, fx as render_fx scales it to the
        # resolution (at another aspect ratio the middle of the real camera's picture).
        self.aperture = resolution[0] * FOCAL_LENGTH / render_fx(real, resolution) if real else HORIZONTAL_APERTURE
        # Where the optical axis meets the image [px]: the real camera's, else the middle
        self.principal = (render_principal_point(real, resolution) if real
                          else (resolution[0] / 2, resolution[1] / 2))
        if view == HAND_VIEW:
            self.mount = flange
            self.eye = self.target = None
            self.camera = Camera(prim_path=f"{flange}/{HAND_CAMERA_NAME}_{index}", name=f"demo_camera_{index}",
                                 resolution=resolution)
            # The hand-eye transform is the optical frame's - Isaac's "ros" camera axes.
            self.camera.set_local_pose(
                np.array(real.hand_eye.position), np.array(real.hand_eye.orientation_wxyz()), camera_axes="ros"
            )
            self.depth_limit = HAND_DEPTH_LIMIT
        else:
            self.mount = None
            self.eye, self.target = np.asarray(placed.position), np.asarray(placed.target)
            self.camera = Camera(prim_path=f"{FIXED_CAMERA_PATH}_{index}", name=f"demo_camera_{index}",
                                 resolution=resolution)
            # The pose is the optical frame's - Isaac's "ros" camera axes, as on the hand.
            self.camera.set_world_pose(self.eye, np.asarray(placed.orientation_wxyz), camera_axes="ros")
            self.depth_limit = DEPTH_SCALE_LIMIT * float(np.linalg.norm(self.target - self.eye))
        self.camera.set_clipping_range(*CLIPPING_RANGE)
        self.frame = 0

    def initialize(self) -> None:
        """After world.reset(). The lens only then: the aperture's height follows the resolution
        of the render product, which initialize() creates."""
        self.camera.initialize()
        self.camera.set_focal_length(FOCAL_LENGTH)
        # Also the vertical aperture: height/width of it, square pixels.
        self.camera.set_horizontal_aperture(self.aperture)
        self._shift_lens()
        self.camera.add_distance_to_image_plane_to_frame()

    def _shift_lens(self) -> None:
        """The principal point where it is: the apertures shifted by its distance from the middle, in
        the apertures' own units (Isaac Sim keeps them in tenths of a stage unit) - horizontally the
        other way round than the pixels count (measured: a positive offset moves the image's
        content left), vertically the same."""
        width, height = self.camera.get_resolution()
        prim = self.camera.prim
        horizontal = prim.GetAttribute("horizontalAperture").Get()
        vertical = prim.GetAttribute("verticalAperture").Get()
        cx, cy = self.principal
        prim.GetAttribute("horizontalApertureOffset").Set(float(-(cx - width / 2) * horizontal / width))
        prim.GetAttribute("verticalApertureOffset").Set(float((cy - height / 2) * vertical / height))

    def add_target_mask(self) -> None:
        """The instance segmentation for grab()'s target mask. It tells objects apart by the
        prim below which it finds a semantic label (scene_setup.label_objects); instance ID
        segmentation, which would not need them, returns nothing usable in Isaac Sim 2023.1."""
        self.camera.add_instance_segmentation_to_frame()

    def grab(self, target_prim: Optional[str] = None):
        """The latest frame: (rgb HxWx3 uint8, depth HxW float32 [m, inf where nothing was hit],
        mask of `target_prim` HxW bool or None), or None while there is none."""
        current = self.camera.get_current_frame()
        rgba, depth = current.get("rgba"), current.get("distance_to_image_plane")
        if rgba is None or depth is None or np.ndim(rgba) != 3 or np.ndim(depth) < 2:
            return None
        rgb = np.asarray(rgba[..., :3], dtype=np.uint8)
        depth = np.asarray(depth, dtype=np.float32).reshape(depth.shape[:2])
        mask = None
        if target_prim is not None:
            segmentation = current.get("instance_segmentation")
            mask = np.zeros(depth.shape, dtype=bool)
            if segmentation is not None and np.ndim(segmentation.get("data")) >= 2:
                labels = segmentation.get("info", {}).get("idToLabels", {})
                ids = [int(i) for i, path in labels.items() if path == target_prim]
                data = np.asarray(segmentation["data"]).reshape(depth.shape)
                mask = np.isin(data, ids)
        return rgb, depth, mask

    def world_pose(self) -> Tuple[np.ndarray, np.ndarray]:
        """Position and orientation (w, x, y, z) of the optical frame (OpenCV: x right, y down,
        z along the view) in the world."""
        position, orientation = self.camera.get_world_pose(camera_axes="ros")
        return np.asarray(position, dtype=float), np.asarray(orientation, dtype=float)

    def release(self) -> None:
        """Annotators and render product gone before the stage they render goes: a new stage
        (the next scene) otherwise leaves Kit rendering a product that is no more, and it hangs
        when it closes."""
        camera = self.camera
        for annotator in camera.supported_annotators:
            getattr(camera, f"remove_{annotator}_from_frame")()
        camera.pause()
        if getattr(camera, "_render_product", None) is not None:
            camera._render_product.destroy()
            camera._render_product = None

    def intrinsics(self) -> np.ndarray:
        """K of the pinhole camera, its principal point as _shift_lens put it. Not
        Camera.get_intrinsics_matrix(): in Isaac Sim 2023.1 its vertical aperture is width/height
        instead of height/width times the horizontal one, so fy comes out wrong, and it knows no
        offset. The renderer keeps pixels square (the scene_sampler's fx == fy)."""
        width, _height = self.camera.get_resolution()
        f = width * FOCAL_LENGTH / self.aperture
        cx, cy = self.principal
        return np.array([[f, 0.0, cx], [0.0, f, cy], [0.0, 0.0, 1.0]])

    def info(self) -> dict:
        width, height = self.camera.get_resolution()
        # On the hand, where the arm has it now; it looks wherever the hand points.
        eye = self.camera.get_world_pose()[0] if self.mount else self.eye
        return {
            "name": self.name,
            "index": self.index,
            "view": self.view,
            "resolution": [width, height],
            "intrinsics": self.intrinsics().round(3).tolist(),
            "eye": np.round(eye, 3).tolist(),
            "target": None if self.target is None else self.target.round(3).tolist(),
            "mount": self.mount,
            # What the real images are remapped from to `intrinsics` (README).
            "real_camera": self.real.info() if self.real else None,
            # View fixed: its pose from the robot's origin along the world's axes as given, as
            # scattered, and the scatter
            **({"fixed": self.placed.relative} if self.placed is not None else {}),
        }

    def export_preview(self, preview_dir: str) -> bool:
        """The current colour and depth image as rgb.png and depth.png (colour-coded, near =
        warm), with camera.json beside them, in PREVIEW_CAMERAS/<name>/ below `preview_dir`.
        False while the camera has no frame yet."""
        out_dir = os.path.join(preview_dir, PREVIEW_CAMERAS, self.name)
        # Both from the same frame - and without Camera.get_depth(), which warns until the
        # first one is there.
        current = self.camera.get_current_frame()
        rgba, depth = current.get("rgba"), current.get("distance_to_image_plane")
        if rgba is None or depth is None or np.ndim(rgba) != 3 or np.ndim(depth) < 2:
            return False
        depth = np.asarray(depth, dtype=np.float32).reshape(depth.shape[:2])

        self.frame += 1
        os.makedirs(out_dir, exist_ok=True)
        _save_png(Image.fromarray(np.asarray(rgba[..., :3], dtype=np.uint8)), out_dir, "rgb.png")
        # The scale covers the scene, not the ground plane out to the horizon.
        colored, depth_range, valid = _colorize_depth(depth, far_limit=self.depth_limit)
        _save_png(Image.fromarray(colored), out_dir, "depth.png")
        meta = {
            **self.info(),
            "frame": self.frame,
            "time": time.time(),
            "depth_range": depth_range,
            "depth_valid": round(valid, 4),
        }
        _replace(out_dir, "camera.json", json.dumps(meta).encode("utf-8"))
        return True


def _colorize_depth(depth: np.ndarray, far_limit: float) -> Tuple[np.ndarray, Optional[list], float]:
    """Depth colour-coded between its 1st and 99th percentile (at most far_limit, beyond it
    the far colour); nothing hit (inf) in black."""
    valid = np.isfinite(depth) & (depth > 0)
    if not valid.any():
        return np.zeros((*depth.shape, 3), dtype=np.uint8), None, 0.0
    near, far = np.percentile(depth[valid], [1, 99])
    far = min(far, far_limit)
    return depth_colors(depth, near, far), [round(float(near), 3), round(float(far), 3)], float(valid.mean())


def _save_png(image: Image.Image, out_dir: str, name: str) -> None:
    path = os.path.join(out_dir, name)
    image.save(path + ".tmp", format="PNG")
    os.replace(path + ".tmp", path)


def _replace(out_dir: str, name: str, data: bytes) -> None:
    """Written beside, then renamed: the API never serves a half-written file."""
    path = os.path.join(out_dir, name)
    with open(path + ".tmp", "wb") as f:
        f.write(data)
    os.replace(path + ".tmp", path)
