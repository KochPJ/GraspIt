"""The recorded episodes for the page's episode view (web: EpisodeDialog): a scene's episodes, one
episode's values, its camera frames as images and its depth as a point cloud - read straight from
the bags (demo_dataset.py; demo_hdf5.py for those recorded before), without Isaac Sim.

Only episodes below the share are read (/share - DEMOS_DIR is /share/demos): bags whose grasp.json
says the demo recorder made them, or HDF5 files whose attribute "format" does - and the real cell's
bags below demo_env.REAL_DEMOS_DIR (real_episode.py; which there are: real_episodes.py).
"""

import io
import os
from functools import lru_cache

import numpy as np
from PIL import Image

import demo_dataset
import demo_env
import demo_hdf5
import demo_options
import demo_plan
import real_episode
import ros_bag

# The image kinds the page asks for
FRAMES = ("rgb", "depth", "mask")
JPEG_QUALITY = 90
# The target mask, laid over the colour image: this colour, this opaque
MASK_RGBA = (255, 0, 200, 120)
# The depth's colour scale is the same for every frame of an episode: from this many frames
DEPTH_SAMPLES = 12
# The point cloud: about this many columns of the image, no farther than this [m]
CLOUD_COLUMNS = 160
CLOUD_MAX_DEPTH = 3.0


def scene_episodes(values: dict, scene_dir: str) -> dict:
    """The episodes of a scene where a recording with the form's options puts them (summary.json
    in demo_plan.scene_output_dir), each with its file's path, and the attempts that failed."""
    _argv, namespace = demo_options.parse(values)
    if namespace.setup is None:
        raise ValueError("Ohne Aufstellung keine Episoden: sie liegen unter dem Namen der Aufstellung.")
    directory = demo_plan.scene_output_dir(namespace.output_dir, namespace.setup.name, scene_dir)
    summary = demo_plan.read_summary(directory)
    if summary is None:
        raise ValueError(f"Für {os.path.basename(os.path.normpath(scene_dir))} ist mit der Aufstellung "
                         f"{namespace.setup.name} nichts aufgenommen ({directory}).")
    episodes = []
    for episode in summary.get("episodes", []):
        path = os.path.join(directory, os.path.basename(str(episode.get("file", ""))))
        episodes.append({**episode, "path": path, "missing": not demo_plan.is_episode(path)})
    return {
        "directory": directory,
        "scene": scene_dir,
        "setup": namespace.setup.name,
        "complete": bool(summary.get("complete")),
        "episodes": episodes,
        "failed": [
            {key: a.get(key) for key in ("object", "trajectory", "graspsim_stage", "reason", "lift")}
            for a in summary.get("attempts", []) if not a.get("success")
        ],
    }


def delete_episode(values: dict, scene_dir: str, path: str, busy: bool) -> dict:
    """Deletes one of a scene's episodes (`path`, as scene_episodes lists it): its bag, and its entry
    from summary.json - kept there under "deleted", its attempt marked so - and from the setup's
    index.json. The scene stays as recorded as it was: a recording skips it as before, and only one
    that records it anew (other settings, --rerecord) brings the episode back. `busy`: a recording is
    at this scene now - it writes summary.json after each episode, from what it holds - so not then.
    Returns the scene's episodes as they are now (scene_episodes)."""
    import datetime

    if busy:
        raise RuntimeError("Die Aufnahme ist gerade bei dieser Szene – erst danach löschen.")
    _argv, namespace = demo_options.parse(values)
    if namespace.setup is None:
        raise ValueError("Ohne Aufstellung keine Episoden: sie liegen unter dem Namen der Aufstellung.")
    directory = demo_plan.scene_output_dir(namespace.output_dir, namespace.setup.name, scene_dir)
    real = os.path.realpath(path or "")
    share = os.path.realpath(demo_env.SHARE_DIR)
    if os.path.commonpath([real, share]) != share or os.path.dirname(real) != os.path.realpath(directory):
        raise PermissionError(f"{path} ist keine Episode von {os.path.basename(os.path.normpath(scene_dir))} "
                              f"({directory}).")
    summary = demo_plan.read_summary(directory)
    name = os.path.basename(real)
    entry = next((e for e in (summary or {}).get("episodes", [])
                  if os.path.basename(str(e.get("file", ""))) == name), None)
    if entry is None:
        raise FileNotFoundError(f"{name} steht nicht (mehr) in {os.path.join(directory, demo_plan.SUMMARY)}.")

    # Only what is a demo_recorder episode goes; one already gone leaves just its entry.
    if demo_plan.is_episode(real):
        with _open(real):
            pass
        demo_plan.remove_episode(real)
    summary["episodes"] = [e for e in summary["episodes"] if e is not entry]
    for attempt in summary.get("attempts", []):
        if attempt.get("success") and os.path.basename(str(attempt.get("file", ""))) == name:
            attempt["deleted"] = True
    summary.setdefault("deleted", []).append({
        **entry, "deleted_at": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
    })
    demo_plan.write_json(os.path.join(directory, demo_plan.SUMMARY), summary)
    setup_dir = os.path.join(namespace.output_dir, namespace.setup.name)
    if os.path.isfile(os.path.join(setup_dir, demo_plan.INDEX)):
        demo_plan.write_json(os.path.join(setup_dir, demo_plan.INDEX), demo_plan.index(setup_dir))
    return {"message": f"{name} gelöscht", **scene_episodes(values, scene_dir)}


def _episode_file(path: str) -> str:
    real = os.path.realpath(path or "")
    share = os.path.realpath(demo_env.SHARE_DIR)
    if os.path.commonpath([real, share]) != share:
        raise PermissionError(f"{path} ist keine Episode unter {demo_env.SHARE_DIR}.")
    if not os.path.exists(real):
        raise FileNotFoundError(f"{path} gibt es nicht (mehr) - neu aufgenommen?")
    if not demo_plan.is_episode(real):
        raise PermissionError(f"{path} ist keine Episode.")
    return real


def is_real(real: str) -> bool:
    """Whether the episode is one of the real cell's."""
    directory = os.path.realpath(demo_env.REAL_DEMOS_DIR)
    return os.path.commonpath([real, directory]) == directory


def _open(real: str):
    """The episode, a bag's, a real bag's or an HDF5 file's (the classes read alike)."""
    if is_real(real):
        return real_episode.Episode(real, (str(demo_env.CALIB_DATA_DIR), str(demo_env.SHARE_DIR)))
    return demo_dataset.Episode(real) if os.path.isdir(real) else demo_hdf5.Episode(real)


def _mtime(real: str) -> int:
    """When the episode was written, as its version."""
    return os.stat(ros_bag.database(real) if os.path.isdir(real) else real).st_mtime_ns


def _list(array: np.ndarray) -> list:
    return np.round(array.astype(np.float64), 6).tolist() if array.dtype.kind == "f" else array.tolist()


def _camera_info(e, name: str) -> dict:
    """A camera's description in the meta ("cameras"; of old the one "camera"), without a name the
    main camera's."""
    infos = {c.get("name"): c for c in e.meta.get("cameras") or []}
    return infos.get(name or e.cameras[0]) or e.meta.get("camera") or {}


def episode(path: str) -> dict:
    """An episode's description (meta) and values (demo_dataset.Episode.values, as lists), its cameras - each one's
    name, images' size, kinds (FRAMES) and depth colour scale, its poses where they are known, the main one
    first -, and its version - a new one
    whenever it is recorded again (the frames' URLs carry it). width, height and
    depth_range: the main camera's, as before there could be several."""
    real = _episode_file(path)
    mtime = _mtime(real)
    with _open(real) as e:
        cameras = []
        for name in e.cameras:
            height, width = e.size(name)
            poses = e.camera_poses(name)
            cameras.append({
                "name": name, "steps": e.steps, "height": height, "width": width,
                # A real camera has no mask, and may have been recorded without its depth
                "frames": e.frames(name) if is_real(real) else list(FRAMES),
                "depth_range": list(_depth_scale(real, mtime, name)), "info": _camera_info(e, name) or None,
                "poses": None if poses is None else _list(poses),
            })
        return {
            "path": path,
            "version": str(mtime),
            "format_version": e.version,
            "steps": e.steps,
            "width": cameras[0]["width"],
            "height": cameras[0]["height"],
            "depth_range": cameras[0]["depth_range"],
            "cameras": cameras,
            "meta": e.meta,
            "values": {name: _list(value) for name, value in e.values().items()},
        }


def _depth_limit(camera: dict) -> float:
    """Where the depth's colour scale ends at most - as the camera preview's (scene_camera.py)."""
    eye, target = camera.get("eye"), camera.get("target")
    if camera.get("view") != "hand" and eye and target:
        return demo_dataset.DEPTH_SCALE_LIMIT * float(np.linalg.norm(np.subtract(target, eye)))
    return demo_dataset.HAND_DEPTH_LIMIT


@lru_cache(maxsize=64)
def _depth_scale(real: str, _version: int, camera: str = "") -> tuple:
    """(near, far) [m] of the depth colours of an episode's camera (without one the main camera):
    the 1st and 99th percentile of what it hit over a few frames, at most up to _depth_limit."""
    with _open(real) as e:
        picks = np.unique(np.linspace(0, e.steps - 1, DEPTH_SAMPLES).round().astype(int))
        hit = [image[image > 0] for image in (e.depth(int(i), camera) for i in picks)]
        info = _camera_info(e, camera)
    hit = np.concatenate(hit) / 1000.0 if hit else np.zeros(0)
    if not hit.size:
        return 0.0, 1.0
    near, far = np.percentile(hit, [1, 99])
    far = min(float(far), _depth_limit(info))
    return round(float(near), 3), round(max(far, float(near) + 0.01), 3)


def _encode(array: np.ndarray, kind: str) -> bytes:
    buffer = io.BytesIO()
    if kind == "jpeg":
        Image.fromarray(array).save(buffer, format="JPEG", quality=JPEG_QUALITY)
    else:
        Image.fromarray(array).save(buffer, format="PNG")
    return buffer.getvalue()


def frame(path: str, step: int, kind: str, camera: str = "") -> tuple:
    """One frame of a camera (without one the main camera) as an image: (bytes, content type).
    rgb the colour image (JPEG), depth the depth in colour on the episode's logarithmic scale
    (JPEG), mask the target object's pixels in colour and the rest transparent (PNG), to lay over
    the colour image."""
    if kind not in FRAMES:
        raise ValueError(f"kind ist {', '.join(FRAMES)}.")
    real = _episode_file(path)
    with _open(real) as e:
        if kind == "rgb":
            return e.jpeg(step, camera), "image/jpeg"
        if kind == "mask":
            mask = e.mask(step, camera)
            rgba = np.zeros((*mask.shape, 4), dtype=np.uint8)
            rgba[mask] = MASK_RGBA
            return _encode(rgba, "png"), "image/png"
        depth = e.depth(step, camera)
    near, far = _depth_scale(real, _mtime(real), camera)
    colors = demo_dataset.depth_colors(depth.astype(np.float32) / 1000.0, near, far, log=True)
    return _encode(colors, "jpeg"), "image/jpeg"


def _undistorted(x: np.ndarray, y: np.ndarray, coeffs) -> tuple:
    """Where the rays of a lens with OpenCV's plumb_bob coefficients (k1, k2, p1, p2, k3) go, from where
    they meet the image (both at z = 1). The simulation's images have none."""
    if not any(coeffs):
        return x, y
    k1, k2, p1, p2, k3 = (*coeffs, 0.0, 0.0, 0.0, 0.0, 0.0)[:5]
    u, v = x, y
    for _ in range(8):
        r2 = u * u + v * v
        radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
        u, v = ((x - 2 * p1 * u * v - p2 * (r2 + 2 * u * u)) / radial,
                (y - p1 * (r2 + 2 * v * v) - 2 * p2 * u * v) / radial)
    return u, v


def cloud(path: str, step: int, camera: str = "") -> bytes:
    """The depth of one frame of a camera (without one the main camera) as points in the robot's
    base frame, like the poses - every few pixels (CLOUD_COLUMNS), up to CLOUD_MAX_DEPTH:
    little-endian uint32 N, N x 3 float32 positions, N x 3 uint8 colours, N uint8 1 on the
    target object."""
    real = _episode_file(path)
    with _open(real) as e:
        depth = e.depth(step, camera)
        rgb = e.rgb(step, camera)
        mask = e.mask(step, camera)
        pose = e.camera_pose(step, camera)
        info = _camera_info(e, camera)
        centre = getattr(e, "PIXEL_CENTRE", 0.5)
    if info.get("intrinsics") is None:
        raise ValueError("Ohne camera_info der Kamera im Bag gibt es keine Punktwolke.")
    if rgb.shape[:2] != depth.shape:
        raise ValueError(f"Farb- und Tiefenbild sind verschieden groß ({rgb.shape[:2]}, {depth.shape}).")
    intrinsics = np.asarray(info["intrinsics"], dtype=np.float64)
    stride = max(1, round(depth.shape[1] / CLOUD_COLUMNS))
    rows, columns = np.mgrid[0:depth.shape[0]:stride, 0:depth.shape[1]:stride]
    z = depth[::stride, ::stride].astype(np.float64) / 1000.0
    keep = (z > 0) & (z <= CLOUD_MAX_DEPTH)
    z = z[keep]
    # Pixel centres; the camera's optical frame has OpenCV's axes (x right, y down, z ahead)
    x, y = _undistorted((columns[keep] + centre - intrinsics[0, 2]) / intrinsics[0, 0],
                        (rows[keep] + centre - intrinsics[1, 2]) / intrinsics[1, 1], info.get("distortion") or ())
    points = np.stack([x * z, y * z, z], axis=1) @ demo_dataset.matrix(pose[:3], pose[3:])[:3, :3].T + pose[:3]
    return b"".join([
        np.array([len(points)], dtype="<u4").tobytes(),
        points.astype("<f4").tobytes(),
        rgb[::stride, ::stride][keep].astype(np.uint8).tobytes(),
        mask[::stride, ::stride][keep].astype(np.uint8).tobytes(),
    ])
