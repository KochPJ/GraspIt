"""Main script for parallel grasp sampling across multiple scenes."""

import argparse
import contextlib
import logging
import multiprocessing as mp
import os
import signal
import traceback
from typing import List, Tuple, Union

from tqdm import tqdm

import mesh_detail
from gripper import (
    DEFAULT_GRIPPER, FINGER_GRIPPER, GRIPPERS, MAX_FINGER_EXTENSION, MIN_FINGER_EXTENSION, check_extension,
)
from sampler import (CONTACT_CHOICES, CONTACT_SAMPLED, DEFAULT_FINGERTIP_GRIP, DEFAULT_MAX_MISSES, GRASP_FILENAMES,
                     MAX_TILT_ANY, SEARCH_CHOICES, SEARCH_FOCUSED, GraspSampler)
from scene import Scene
from utlis import get_scene_paths, load_yaml, print_options

logger = logging.getLogger(__name__)

# Constants
SKIP_TABLE_NAME = "Dellwood_DiningTable"
LOG_DIR = "logs"

# Type alias for worker results
StatusResult = Union[
    Tuple[str, str, str],        # ("done"/"skipped", path, log_path)
    Tuple[str, str, str, str],   # ("error", path, log_path, error_msg)
]


def hard_exit(sig, frame) -> None:
    """Kills the entire process group upon receiving SIGINT."""
    print("\nSIGINT received, killing entire process group ...", flush=True)
    os.killpg(os.getpgrp(), signal.SIGKILL)


def parse_arguments() -> argparse.Namespace:
    """
    Parses command-line arguments.

    Returns:
        Namespace containing all configuration parameters.
    """
    parser = argparse.ArgumentParser(
        description="Grasp sampling for scenes with parallel processing."
    )

    parser.add_argument(
        "-np", "--num_points",
        type=int,
        default=10_000,
        help="Number of points to sample on the mesh.",
    )

    parser.add_argument(
        "-nc", "--num_contacts",
        type=int,
        default=2500,
        help=(
            "Surface points tried as the first contact, per object (at most --num_points): each "
            "with the second contact opposite it, and of a pair that holds up to --max_rotations "
            "turns of the gripper about it, each one a grasp - so up to num_contacts x "
            "max_rotations grasps. More: the object covered more densely, the sampling longer - "
            "with --max_grasps the most that are tried, an object done once it has them."
        ),
    )

    parser.add_argument(
        "-mg", "--max_grasps",
        type=int,
        default=0,
        help=(
            "At most this many grasps per object (each with its copy turned half a turn about the "
            "approach): the object's sampling stops once it has them, the rest of --num_contacts "
            "untried - the contact points come in random order, so the grasps spread over the "
            "whole object all the same. 0: all of --num_contacts tried."
        ),
    )

    parser.add_argument(
        "-mr", "--max_rotations",
        type=int,
        default=4,
        help=(
            "Number of maximal rotations per grasp: turns of the gripper about the contact pair's "
            "axis, spread over the turns allowed (--max_tilt) - one at random in each of that "
            "many equal parts of them, so a pair's grasps differ. Those in collision are dropped."
        ),
    )

    parser.add_argument(
        "-f", "--friction",
        type=float,
        default=0.4,
        help="Set the friction coefficient.",
    )

    parser.add_argument(
        "-mt", "--max_tilt",
        type=float,
        default=MAX_TILT_ANY,
        help=(
            "Maximal angle in degrees between the approach and straight down: 0 = only from "
            "straight above, 90 = from above down to the side, 180 = from any direction. Only the "
            "rotations within it are tried; contact pairs that allow none are passed over."
        ),
    )

    parser.add_argument(
        "-ft", "--fingertip_grip",
        type=float,
        default=DEFAULT_FINGERTIP_GRIP,
        help=(
            "Fingertip grasps, for flat and low objects (mm): a grasp whose fingertips would come "
            "closer to the table than the clearance is moved back along its approach just so far "
            "that they do not - kept only where its contacts then stay at least this deep inside "
            "the fingers from their tips, so that the fingers close on the object and not on the "
            "air below it (the tips reach 6.75 mm beyond the grasp point on the Hand-E, 9.81 mm on "
            "the Franka). 0: no fingertip grasps."
        ),
    )

    parser.add_argument(
        "-g", "--gripper",
        default=DEFAULT_GRIPPER,
        choices=list(GRIPPERS),
        help=(
            "Gripper the grasps are for: "
            + ", ".join(f"{key} ({spec['label']}, {spec['width'] * 1000:.0f} mm, {GRASP_FILENAMES[key]})"
                        for key, spec in GRIPPERS.items())
            + "."
        ),
    )

    parser.add_argument(
        "-fe", "--finger_extension",
        type=int,
        default=0,
        help=(
            f"Only with --gripper {FINGER_GRIPPER}: its fingers that many mm longer "
            f"({MIN_FINGER_EXTENSION} to {MAX_FINGER_EXTENSION}), stretched as a setup's finger "
            "length (Roboter am Tisch) stretches them in GraspSim and the demo recorder. Its "
            f"grasps go into a file of their own, grasps_{FINGER_GRIPPER}_finger<mm>mm.hdf5."
        ),
    )

    parser.add_argument(
        "-nr", "--normal_radius",
        type=float,
        default=0.0,
        help=(
            "Contact normals averaged over the surface within this radius [mm], as a flat finger "
            "pad of about that size touches it: the gripper then closes across a threaded shaft, "
            "a knurl or a noisy scan along the normal of its envelope instead of tilted along the "
            "flank a contact point happens to lie on. About the thread's pitch (Schraube_1: 5); "
            "much more smooths the object's own shape away. 0: the face normals as they are."
        ),
    )

    parser.add_argument(
        "-cs", "--contact_search",
        default=SEARCH_FOCUSED,
        choices=list(SEARCH_CHOICES),
        help=(
            "Where first contacts are looked for. focused: only on the sides of an object a grasp "
            "within --max_tilt can hold, sloping ones included as far as friction (--friction) "
            "holds them, the fingers then closing nearly level - more grasps with a small "
            "--max_tilt, above all on flat objects. surface: anywhere on the object, the fingers "
            "closing along the normal there - as always."
        ),
    )

    parser.add_argument(
        "-mm", "--max_misses",
        type=int,
        default=DEFAULT_MAX_MISSES,
        help=(
            "An object is given up after this many contact pairs the gripper could hold but has no "
            "room at, if not one gave a grasp. Once there is a single grasp, all of --num_contacts "
            "are tried. 0: never given up. (On 171 objects of scenes_4 the latest first grasp came "
            "after 276 pairs.)"
        ),
    )

    parser.add_argument(
        "-cp", "--contact_point",
        default=CONTACT_SAMPLED,
        choices=list(CONTACT_CHOICES),
        help=(
            "Only with --contact_search surface (focused is always exact): "
            "the second contact point, where the ray along the first contact's inward normal last "
            "leaves the object. sampled: the surface point drawn (--num_points) nearest to it, "
            "with that point's normal - as always. Those lie a few mm apart, so across a thin "
            "wall it is mostly the first contact itself or a point on the wrong side. exact: the "
            "point itself, with the normal there; pairs thinner than 0.5 mm are passed over (the "
            "doubled surface of a scan)."
        ),
    )

    parser.add_argument(
        "-md", "--mesh_detail",
        default=mesh_detail.FULL,
        choices=list(mesh_detail.CHOICES),
        help=(
            "The objects' meshes: full, or simplified - each object's simplified copy "
            f"(<mesh>{mesh_detail.SUFFIX}.obj and .usd next to its mesh, about "
            f"{mesh_detail.TARGET_FACES} triangles) where its mesh has more triangles than that, "
            "made first where there is none yet. GraspSim takes the same copies with its "
            "--mesh_detail simplified. The grasps file records which objects had one (mesh_detail)."
        ),
    )

    parser.add_argument(
        "-vs", "--visualize_single",
        action="store_true",
        help=(
            "Visualize a single result. "
            "Recommended only for single-scene processing."
        ),
    )

    parser.add_argument(
        "-va", "--visualize_all",
        action="store_true",
        help=(
            "Visualize all results. "
            "Recommended only for single-scene processing."
        ),
    )

    parser.add_argument(
        "-s", "--scenes_path_yml",
        default="scenes/",
        type=str,
        help="Path to scene yml configuration directory.",
    )

    parser.add_argument(
        "-i", "--indices",
        default="",
        type=str,
        help="Index range of scenes, e.g. '0-5' for a range or '1,3,5' for specific indices.",
    )

    parser.add_argument(
        "-nw", "--num_workers",
        type=int,
        default=os.cpu_count(),
        help="Number of worker processes (default: number of CPU cores).",
    )

    args = parser.parse_args()
    try:
        check_extension(args.gripper, args.finger_extension)
    except ValueError as e:
        parser.error(str(e))
    if args.normal_radius < 0:
        parser.error(f"--normal_radius {args.normal_radius}: nicht negativ")
    if args.max_misses < 0:
        parser.error(f"--max_misses {args.max_misses}: nicht negativ")
    return args


def process_scene(args_and_path: Tuple[argparse.Namespace, str]) -> StatusResult:
    """
    Processes a single scene: loads it, samples grasps, and saves results.

    Stdout/stderr are redirected to a log file.

    Args:
        args_and_path: Tuple of (configuration arguments, path to scene YAML).

    Returns:
        Status tuple containing result status, path, and log path.
    """
    args, path = args_and_path

    scene_dir = os.path.dirname(path)
    scene_name = os.path.basename(scene_dir)
    log_path = os.path.join(LOG_DIR, f"{scene_name}.log")

    os.makedirs(LOG_DIR, exist_ok=True)

    with open(log_path, "w", buffering=1) as log_file, \
         contextlib.redirect_stdout(log_file), \
         contextlib.redirect_stderr(log_file):

        scene = None
        sampler = None

        try:
            config = load_yaml(path)

            if config["table"]["name"] == SKIP_TABLE_NAME:
                print(f"Skipping due to {SKIP_TABLE_NAME}: {path}")
                return ("skipped", path, log_path)

            print(f"Starting sampling for {path}")
            simplified = mesh_detail.apply(config, args.mesh_detail, make=True)
            if args.mesh_detail == mesh_detail.SIMPLIFIED:
                print(f"Simplified meshes: {', '.join(simplified) or 'none'}")
            scene = Scene.from_dict(config)
            scene.simplified = simplified
            print(f"Table at {scene.table_height * 1000:.1f} mm")
            scene.show()

            sampler = GraspSampler(args, scene, scene_path_yml=path)
            sampler.sample()

            print(f"Successfully completed for {path}")
            return ("done", path, log_path)

        except Exception as e:
            print(f"ERROR at {path}: {repr(e)}")
            traceback.print_exc()
            return ("error", path, log_path, repr(e))

        finally:
            del scene
            del sampler


def run_parallel(args: argparse.Namespace, scene_paths: List[str]) -> None:
    """
    Runs grasp sampling in parallel for all scenes.

    Args:
        args: Configuration arguments.
        scene_paths: List of paths to scene YAML files.
    """
    n_scenes = len(scene_paths)
    num_workers = min(args.num_workers, n_scenes)
    print(f"Starting with {num_workers} processes for {n_scenes} scenes.")

    work_items = [(args, path) for path in scene_paths]

    with mp.Pool(processes=num_workers) as pool:
        results = pool.imap_unordered(process_scene, work_items, chunksize=1)

        for res in tqdm(results, total=n_scenes, desc="Sampling scenes"):
            _log_result(res)


def _log_result(res: StatusResult) -> None:
    """
    Prints the result of a processed scene to the console.

    Args:
        res: Status tuple from the worker.
    """
    status = res[0]
    path = res[1]
    log_path = res[2]
    scene_name = os.path.basename(os.path.dirname(path))

    if status == "done":
        print(f"[OK]    {scene_name} ({path}) -> Log: {log_path}")
    elif status == "skipped":
        print(f"[SKIP]  {scene_name} ({path}) -> Log: {log_path}")
    elif status == "error":
        err = res[3]
        print(f"[ERROR] {scene_name} ({path}) -> Log: {log_path}")
        print(f"        Error: {err}")


if __name__ == "__main__":
    # Create own process group for this script and all child processes
    os.setpgrp()
    signal.signal(signal.SIGINT, hard_exit)

    args = parse_arguments()
    print_options(args)

    scene_paths = get_scene_paths(args.scenes_path_yml, args.indices)
    n_scenes = len(scene_paths)
    print(f"{n_scenes} scenes found.")

    if not scene_paths:
        raise RuntimeError("No scenes found.")

    run_parallel(args, scene_paths)