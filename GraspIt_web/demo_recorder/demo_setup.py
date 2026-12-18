"""Recording grasp demonstrations for policy learning - one environment, no cloner.

    omni_python demo_setup.py --scene_paths /share/scenes_3 --setup ur5e_ecke [--livestream webrtc]
    omni_python demo_setup.py --scene_paths /share/scenes_3 --setup ur5e_ecke --record

Builds the scene of a scene_sampler scene.yaml (table and objects, all where it puts them), moved
as a whole so that the robot at the world origin stands where its setup puts it on the table
(--setup, graspsim's setups.py and placement.py; without one on a corner, diagonally across the
table towards -x and +y), and the setup's cameras with colour and depth image (scene_camera.py) -
each with the resolution and focal length of its real camera (real_camera.py, cameras/), on the
hand where its hand-eye calibration puts it or next to the robot where the setup puts it. Without
a setup, or with one that has no camera, there is no camera: --record needs one.

Without --record it builds one scene (--scene, else the first of --scene_paths) and holds still.
With --record it goes through the scenes of --scene_paths one after the other and records
demonstrations of graspsim's best grasps for the setup: approach, close and lift as one skill
(demo_plan.py chooses, recording.py drives and records, demo_dataset.py writes ROS bags). With
--textures every object gets a random image of a directory as its texture (textures.py).

The setups and their placement are graspsim's, which plans and tests the grasps for the same ones.

On the way it prints "DEMO_STATUS {json}" lines, which the API (api/demo_job.py) shows on the page;
with DEMO_PREVIEW_DIR set it keeps the camera's latest frames there.
"""

import argparse
import json
import os
import sys
import time
import traceback
from dataclasses import dataclass

# graspsim next to this directory (the container: /graspsim, read only): its setups.py and
# placement.py, shared with it.
GRASPSIM_DIR = os.environ.get(
    "DEMO_GRASPSIM_DIR",
    os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "graspsim"),
)
if GRASPSIM_DIR not in sys.path:
    sys.path.append(GRASPSIM_DIR)

# No Omni imports in these: the API reads the options below without Isaac Sim.
import assets_root
import demo_plan
import fixed_camera
import gpu as gpus
import grasp_results
import light_rig
import motion_gen_settings
import placement
import real_camera
import robot_specs
import scene_list
import setups
import test_sets

# Isaac Sim installation. python.sh exports ISAAC_PATH (/isaac-sim in the docker container).
ISAAC_PATH = os.environ.get(
    "ISAAC_PATH", os.path.expanduser("~/.local/share/ov/pkg/isaac-sim-2023.1.0-hotfix.1")
)
ISAAC_EXTS_DIR = os.path.join(ISAAC_PATH, "exts")

# Livestream (--livestream), as in standalone_examples/api/omni.isaac.kit/livestream.py and
# graspsim.py.
LIVESTREAM_EXTENSIONS = {
    "webrtc": "omni.services.streamclient.webrtc",
    "native": "omni.kit.livestream.native",
}
LIVESTREAM_CONFIG = {
    "width": 1280,
    "height": 720,
    "window_width": 1920,
    "window_height": 1080,
    "display_options": 3286,
}
# Switched off before closing (close()), the ones depending on the others first
LIVESTREAM_SHUTDOWN = {
    "webrtc": ("omni.services.streamclient.webrtc", "omni.services.streaming.manager",
               "omni.kit.livestream.webrtc"),
    "native": ("omni.kit.livestream.native",),
}

ROBOT_NAMES = tuple(robot_specs.ROBOTS)
DEFAULT_ROBOT = "franka"
PHYSICS_DT = 1.0 / 60.0
# How often the camera's latest frames are written for the page
PREVIEW_INTERVAL_S = 0.1


def resolutions(value: str) -> real_camera.Resolutions:
    """--resolution: "640x360" for every camera, "cam94=224x224,fixed_1=640x360" per camera, or
    both (real_camera.parse_resolutions)."""
    try:
        return real_camera.parse_resolutions(value)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e)) from None


def positive_float(text: str) -> float:
    """An argparse type: a number above 0."""
    value = float(text)
    if not value > 0:
        raise argparse.ArgumentTypeError(f"muss größer als 0 sein, nicht {value}")
    return value


def setup_file(value: str):
    """--setup: a setup's name in setups/ or the path to its JSON, loaded (None: no setup)."""
    if not value:
        return None
    try:
        return setups.load(value)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e)) from None


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Setup for grasp demonstrations (policy learning)")
    parser.add_argument(
        "--headless",
        help="Run without a window",
        default=False,
        action=argparse.BooleanOptionalAction,
    )
    parser.add_argument(
        "-sp",
        "--scene_paths",
        default="/share/scenes",
        help="Directory of the scenes (scene_*/scene.yaml anywhere below it), as graspsim takes "
        "it: --record goes through them in graspsim's order.",
    )
    parser.add_argument(
        "-i",
        "--indices",
        default="",
        help="Which of the scenes: '0-5' (from 0 up to 5, 5 not included) or '1,3,5'. Empty: all.",
    )
    parser.add_argument(
        "--scene",
        default="",
        help="The scene built without --record (a scene directory or its scene.yaml). Empty: the "
        "first of --scene_paths.",
    )
    parser.add_argument(
        "--robot",
        default=None,
        choices=ROBOT_NAMES,
        help="Robot to set up (default: franka). With --setup the setup's robot.",
    )
    parser.add_argument(
        "--setup",
        default="",
        type=setup_file,
        help="Setup (a name in setups/ or the path to its JSON, saved from the page's placement "
        "view): the robot, which way it looks, where on the table it stands and its start "
        "joints - graspsim plans and tests the grasps for the same one. Empty: the robot on the "
        "table's corner at the largest x and smallest y, looking towards -x/+y.",
    )
    parser.add_argument(
        "--cameras",
        default=real_camera.ALL_CAMERAS,
        help="Which of the setup's cameras record - all, or their names, comma-separated: those on "
        "the hand (files in cameras/, with or without .json), where their hand-eye calibration "
        "puts them, and its fixed ones (their names), where the setup puts them. Each one has its "
        "own file's resolution and focal length; its colour and depth image go into every episode.",
    )
    parser.add_argument(
        "--resolution",
        default=None,
        type=resolutions,
        help="Camera resolution WIDTHxHEIGHT - of every camera, or of one camera as NAME=WIDTHxHEIGHT "
        "(its name as --cameras has it), comma-separated: 'cam94=224x224,fixed_1=640x360'; both "
        "together, the named ones theirs and the others the one without a name. Empty (or a camera "
        "not named): each real camera's own. "
        "With the real camera's aspect ratio its whole field of view; another one sees the middle "
        "of its picture - 224x224 from 1280x720 its middle 720x720, scaled down.",
    )
    parser.add_argument(
        "--livestream",
        default="none",
        choices=["none", *LIVESTREAM_EXTENSIONS],
        help="Stream the simulation (implies --headless). webrtc: in the browser, native: "
        "Omniverse Streaming Client.",
    )
    parser.add_argument(
        "--gpu",
        default=gpus.default(),
        type=motion_gen_settings.non_negative_int,
        help="The GPU to run on, its index as nvidia-smi counts them: Isaac Sim's renderer and its "
        "physics, both on this one. Default: GRASPSIM_GPU, else 0.",
    )
    parser.add_argument(
        "--light_rig",
        default=light_rig.DEFAULT,
        choices=light_rig.CHOICES,
        help="The lighting, for the scene camera and the livestream alike, as the viewport's "
        "lighting menu sets it (Light Rigs): a rig in place of the stage's own lights, or stage: "
        "those alone (the sphere light of the ground plane). Set for every scene - Kit itself "
        "sets no rig for the stages built here (graspsim's light_rig.py).",
    )
    recording = parser.add_argument_group(
        "recording",
        "With --record: of each scene graspsim's grasps for the setup, tested with --tests, that "
        "passed --min_stage of its tests and whose trajectory goes straight to the grasp "
        "(--max_joint_turn, --max_arc), of those the ones that slipped least (--safe_share), the shortest way "
        "of the joints first - with --stage_fallback then those of one test less, down to the "
        "first - (--grasp_order pendant: those graspsim's pendant export lists), driven with the "
        "robot - approach, close, lift - and recorded as HDF5, one file per episode in "
        "<output_dir>/<setup>/<scenes directory>/<scene>/. Only episodes in which the object is "
        "lifted are kept; one that fails is replaced by the object's next grasp. A scene "
        "recorded with the same settings is skipped (--rerecord: recorded again).",
    )
    recording.add_argument(
        "--record",
        default=False,
        action=argparse.BooleanOptionalAction,
        help="Record demonstrations of every scene of --scene_paths (needs --setup); without it "
        "one scene is only built.",
    )
    recording.add_argument(
        "--rerecord",
        default=False,
        action=argparse.BooleanOptionalAction,
        help="Record the scenes recorded with the same settings again as well, instead of "
        "skipping them: their episodes are replaced. --indices picks which scenes.",
    )
    recording.add_argument(
        "--output_dir",
        default="/share/demos",
        help="Where the episodes go: <output_dir>/<setup>/..., with index.json listing them all.",
    )
    recording.add_argument(
        "--tests",
        default=test_sets.STANDARD,
        help="graspsim's test set whose results are recorded from (graspsim.py --tests, a name in "
        "test_sets/): standard, the tests graspsim always ran - lift, linear, pendulum.",
    )
    recording.add_argument(
        "--min_stage",
        default=demo_plan.ALL_STAGES,
        help="The test a grasp must have passed at least, by its name in --tests' test set - in "
        "the standard set lift, then linear (shaking), then pendulum (the last) -, or all: every "
        "test of the set. Grasping comes before all of them. With --stage_fallback the grasps "
        "of the tests below follow, one test at a time.",
    )
    recording.add_argument(
        "--stage_fallback",
        default=True,
        action=argparse.BooleanOptionalAction,
        help="Where an object has too few grasps of --min_stage for --grasps_per_object episodes, "
        "or their demos fail: go on with its grasps of one test less (chosen the same way), then "
        "of one less again, down to the first test of the set - there it ends. An object without "
        "a grasp of --min_stage is recorded with those of the tests below. --no-stage_fallback: "
        "only grasps of --min_stage.",
    )
    recording.add_argument(
        "--objects_per_scene",
        default=0,
        type=motion_gen_settings.non_negative_int,
        help="Objects of a scene recorded, chosen at random (the same ones for the same "
        "--seed) among those with a grasp of --min_stage. 0: all of them.",
    )
    recording.add_argument(
        "--grasps_per_object",
        default=3,
        type=motion_gen_settings.positive_int,
        help="Episodes per object: its best grasps; one whose demonstration fails is replaced by "
        "the next.",
    )
    recording.add_argument(
        "--grasp_order",
        default=demo_plan.PATH_ORDER,
        choices=demo_plan.GRASP_ORDERS,
        help="Which grasps of an object are recorded. path: as --safe_share, --max_joint_turn and "
        "--max_arc choose them, the shortest way of the joints first; a failed demo is replaced by "
        "the next. pendant: the ones graspsim's pendant export lists, ranked alike - the furthest "
        "test, then the least slip in the tests -, exactly its ranks 1 to --grasps_per_object: "
        "none filtered out, a failed demo not replaced. --min_stage all without --stage_fallback "
        "matches the export's \"only grasps that passed all tests\".",
    )
    recording.add_argument(
        "--safe_share",
        default=0.5,
        type=share,
        help="Of an object's grasps (those of --min_stage, --max_joint_turn) the share that held "
        "best is recorded: the furthest test, then the least slip in graspsim's tests - the mean "
        "rank in position and in orientation slip, closing included. At least twice "
        "--grasps_per_object, as spares for failed demos. 1: all of them. Of those the shortest "
        "way of the joints first (the shortest episodes), then the smallest turn, then the least "
        "slip.",
    )
    recording.add_argument(
        "--max_joint_turn",
        default=90.0,
        type=motion_gen_settings.non_negative_float,
        help="Largest turn [deg] of the base, the elbow or the flange (UR5e: shoulder_pan, elbow, "
        "wrist_3; Franka: joints 1 and 7) away from where the trajectory starts: a grasp whose "
        "trajectory turns one of them further - the arm going round instead of straight to the "
        "grasp - is not recorded. 0: no limit. The sampler stores each grasp twice, turned by "
        "180° about the approach axis; of the two only the one with the shorter way of the joints "
        "is recorded.",
    )
    recording.add_argument(
        "--max_arc",
        default=10.0,
        type=motion_gen_settings.non_negative_float,
        help="Largest arc [cm] of the TCP's way to the grasp: how far it may go away from the "
        "straight line from its start to the grasp. cuRobo plans in joint space - a straight line "
        "there is a curve for the TCP, and the joints do not all keep pace -, so many trajectories "
        "swing round in an arc: a grasp whose trajectory bends further is not recorded. 0: no "
        "limit.",
    )
    recording.add_argument(
        "--record_hz",
        default=15,
        type=int,
        choices=demo_plan.RECORD_RATES,
        help="Recorded frames per second (physics runs at 60 Hz). With the image size it decides "
        "how large an episode gets: one of 3-4 s took 8-12 MB at 640x360 and 15 Hz, about 38 MB "
        "at 1280x720.",
    )
    recording.add_argument(
        "--lift_height",
        default=0.15,
        type=positive_float,
        help="How far the TCP is lifted straight up after closing [m]; the object must rise "
        "by at least half of it.",
    )
    recording.add_argument(
        "--seed",
        default=0,
        type=int,
        help="Seed of the choice of objects (--objects_per_scene), of the textures "
        "(--textures) and of the fixed cameras' scatter: with the same seed a scene gets the same "
        "ones.",
    )
    textures = parser.add_argument_group(
        "textures",
        "Random textures on the objects: each object of a scene gets an image of --textures at "
        "random in place of its own material, once for the scene - all its episodes see the same "
        "ones, the next scene others (the same ones for the same --seed). The objects have no UV "
        "coordinates: the image is projected in the object's own frame (it moves with it), "
        "repeated every --texture_size metres, turned and shifted at random. Every episode's meta "
        "and the scene's summary.json say which image each object got.",
    )
    textures.add_argument(
        "--textures",
        default="",
        help="Directory of texture images (.jpg, .jpeg, .png - those right in it). Empty: the "
        "objects keep their own materials.",
    )
    textures.add_argument(
        "--texture_size",
        default=0.1,
        type=positive_float,
        help="How large one texture image is on an object [m]: it repeats every this many metres.",
    )
    args = parser.parse_args()
    check_setup(args, parser.error)
    check_textures(args, parser.error)
    check_tests(args, parser.error)
    return args


def check_setup(args: argparse.Namespace, error) -> None:
    """A setup names its own robot: --robot may only say the same. A recording needs a setup:
    graspsim's trajectories are for one - and a camera of it. The cameras to record with
    (real_camera.recorded): the setup's chosen ones - on the hand, which graspsim keeps clear
    (graspsim/camera_mount.py), and fixed next to the robot - each with its own file's lens, as
    args.recorded_cameras."""
    if args.setup is not None and args.robot not in (None, args.setup.robot):
        error(f"--robot {args.robot}: die Aufstellung {args.setup.name} ist für {args.setup.robot}")
    if args.record and args.setup is None:
        error("--record braucht eine Aufstellung (--setup): GraspSims Trajektorien gelten für eine")
    try:
        args.recorded_cameras = real_camera.recorded(args.setup, args.cameras)
        real_camera.check_resolutions(args.resolution, args.setup)
    except ValueError as e:
        error(str(e))
    if args.record and not args.recorded_cameras:
        error(f"--record braucht eine Kamera: die Aufstellung {args.setup.name} hat keine - weder an der "
              "Hand noch fest daneben (Seite Robot Config)")


def share(text: str) -> float:
    """A share: more than 0, at most 1."""
    value = float(text)
    if not 0 < value <= 1:
        raise argparse.ArgumentTypeError(f"{text}: ein Anteil über 0 bis 1")
    return value


def check_tests(args: argparse.Namespace, error) -> None:
    """--tests: a test set there is; --min_stage: one of its tests, or all."""
    try:
        test_set = test_sets.load(args.tests)
        demo_plan.min_stage_number(test_set, args.min_stage)
    except ValueError as e:
        error(f"--tests {args.tests} / --min_stage {args.min_stage}: {e}")


def check_textures(args: argparse.Namespace, error) -> None:
    """--textures: a directory with images in it."""
    if args.textures and not demo_plan.texture_images(args.textures):
        error(f"--textures {args.textures}: keine Bilder ({', '.join(demo_plan.TEXTURE_SUFFIXES)}) darin "
              f"- oder das Verzeichnis gibt es nicht")


def scene_files(args: argparse.Namespace) -> list:
    """The scene.yaml files of --scene_paths and --indices (graspsim's order)."""
    return scene_list.find_scenes(args.scene_paths, args.indices)


def preview_scene(args: argparse.Namespace) -> str:
    """The scene.yaml built without --record: --scene, else the first of --scene_paths."""
    if args.scene:
        return resolve_scene_file(args.scene)
    found = scene_files(args)
    if not found:
        raise ValueError(f"Keine Szene (scene.yaml) in {args.scene_paths}")
    return found[0]


def resolve_scene_file(path: str) -> str:
    """A scene directory (with scene.yaml) or the scene.yaml itself."""
    return os.path.join(path, scene_list.SCENE_FILE) if os.path.isdir(path) else path


def placement_of(args: argparse.Namespace):
    """(robot spec, placement, start joints) as the setup has them, or the default ones."""
    if args.setup is None:
        spec = robot_specs.ROBOTS[args.robot or DEFAULT_ROBOT]
        where = placement.Placement.resolve(
            placement.DEFAULT_YAW_DEG, placement.AUTO, None, spec.base_inset
        )
        return spec, where, spec.home
    spec = robot_specs.ROBOTS[args.setup.robot]
    return spec, args.setup.where, tuple(args.setup.home_positions(spec.joint_names))


def create_simulation_app(headless: bool, livestream: str, gpu: int = 0):
    """Isaac Sim on GPU `gpu` alone (graspsim's gpu.py), its assets from OMNI_SERVER where set
    (graspsim's assets_root.py)."""
    # Before Isaac's import: CUDA must not have started before gpu.py says which GPU it sees
    gpu_config = gpus.app_config(gpu)
    from omni.isaac.kit import SimulationApp

    config = {"renderer": "RayTracedLighting", "headless": headless, **gpu_config}
    if livestream != "none":
        config.update(LIVESTREAM_CONFIG, headless=True)
    simulation_app = SimulationApp(config)
    assets_root.apply(simulation_app)
    return simulation_app


def enable_extensions(simulation_app, livestream: str) -> None:
    """The livestream (settings of livestream.py, as graspsim.py), and the robot assembler the
    UR5e + Hand-E is built with."""
    import omni.kit.app
    from omni.isaac.core.utils.extensions import enable_extension

    if livestream != "none":
        simulation_app.set_setting("/app/window/drawMouse", True)
        simulation_app.set_setting("/app/livestream/proto", "ws")
        simulation_app.set_setting("/app/livestream/websocket/framerate_limit", 120)
        simulation_app.set_setting("/ngx/enabled", False)
        # The window follows the size the stream client asks for (the page's player).
        simulation_app.set_setting("/app/livestream/allowResize", True)
        enable_extension(LIVESTREAM_EXTENSIONS[livestream])

    manager = omni.kit.app.get_app().get_extension_manager()
    manager.add_path(ISAAC_EXTS_DIR)
    manager.set_extension_enabled_immediate("omni.isaac.robot_assembler", True)


def close(simulation_app, livestream: str) -> None:
    """simulation_app.close(), the livestream switched off first: closing with it on, Kit segfaults
    (measured with WebRTC, with and without a viewer) - after everything is written, but python.sh
    then exits with 1 and the page showed the recording as failed."""
    extensions = LIVESTREAM_SHUTDOWN.get(livestream, ())
    if extensions:
        import omni.kit.app

        manager = omni.kit.app.get_app().get_extension_manager()
        for extension in extensions:
            manager.set_extension_enabled_immediate(extension, False)
        for _ in range(5):
            simulation_app.update()
    simulation_app.close()


def report(phase: str, **details) -> None:
    """One status line for the API: phase plus whatever is known about the setup."""
    print("DEMO_STATUS " + json.dumps({"phase": phase, **details}), flush=True)


@dataclass
class Built:
    """A scene built on the stage (build), before world.reset()."""
    world: object
    robot: object
    # The scene cameras (scene_camera.SceneCamera), as args.recorded_cameras has them
    cameras: list
    summary: dict
    spec: robot_specs.RobotSpec
    home: tuple
    # The robot's base: position on the table top and yaw
    base: object
    yaw: float
    # The objects' rigid bodies by name (in the world's scene with record)
    bodies: dict
    # --textures: the objects' materials (textures.ObjectTextures), else None
    textures: object = None


def build(args, scene_file: str, record: bool = False) -> Built:
    """The whole setup for a scene on the stage, before world.reset(). With `record` the objects
    are in the world's scene (world.reset() sets them up for an episode's reset) and labelled for
    the camera's target mask."""
    import numpy as np
    from omni.isaac.core import World
    from omni.isaac.core.utils.viewports import set_camera_view

    import robots
    import scene_setup
    from scene_camera import SceneCamera

    report("scene", scene=scene_file)

    world = World(stage_units_in_meters=1.0, physics_dt=PHYSICS_DT, rendering_dt=PHYSICS_DT)
    world.scene.add_default_ground_plane()

    content = scene_setup.load_scene(scene_file)
    spec, where, home = placement_of(args)
    # The robot stands at the origin: the whole scene moves until its spot on the table is there.
    shift = where.scene_shift(scene_setup.table_top(content))
    scene_setup.move_scene(shift)
    table = scene_setup.table_top(content)
    bodies = scene_setup.add_physics(content, table)
    if record:
        for body in bodies.values():
            world.scene.add(body)
        scene_setup.label_objects(content)
    object_textures = None
    if args.textures:
        import textures

        object_textures = textures.ObjectTextures(args.textures, bodies, args.texture_size)
        # Once for the scene: all its episodes see the same ones
        object_textures.randomize(textures.scene_rng(args.seed, os.path.dirname(scene_file)))

    base = np.array([*placement.BASE, table.z])
    gripper_yaw = args.setup.gripper_yaw if args.setup is not None else 0.0
    finger_extension = args.setup.finger_extension if args.setup is not None else 0
    robot = robots.create_robot(spec, base, where.yaw, home, gripper_yaw, finger_extension)
    world.scene.add(robot)

    cameras = []
    for index, recorded in enumerate(args.recorded_cameras):
        placed = None
        if recorded.view == real_camera.FIXED_VIEW:
            # Where the setup has it next to the robot, scattered for this scene
            rng = fixed_camera.scatter_rng(args.seed, os.path.dirname(scene_file), recorded.name)
            placed = fixed_camera.place(recorded.fixed, rng, base)
        cameras.append(SceneCamera(
            recorded.view, real_camera.render_resolution(recorded.real, real_camera.asked_resolution(args.resolution, recorded.name)),
            recorded.real,
            robots.flange_path(spec), name=recorded.name, index=index, placed=placed,
        ))

    # The livestream's viewport: diagonally from the front, robot and table in sight.
    forward = np.array([*where.forward, 0.0])
    left = np.array([-forward[1], forward[0], 0.0])
    center = np.array([*table.center, table.z])
    set_camera_view(
        eye=center + forward * 1.3 + left * 0.9 + np.array([0.0, 0.0, 0.9]),
        target=center,
        camera_prim_path="/OmniverseKit_Persp",
    )
    # Each scene is a new stage: its light rig anew, now that the ground plane (its light) is there
    light_rig.apply(args.light_rig)

    summary = {
        "scene": scene_file,
        "robot": spec.name,
        "robot_label": spec.label,
        "setup": args.setup.name if args.setup is not None else None,
        "scene_offset": [round(float(v), 3) for v in shift],
        "table_anchor": where.anchor,
        "table_offset": [round(v, 3) for v in where.offset],
        "table": {
            "size": [round(v, 3) for v in table.size],
            "height": round(table.z, 3),
        },
        "base": [round(float(v), 3) for v in base],
        "yaw_deg": round(float(np.degrees(where.yaw)), 1),
        "objects": sorted(content.objects),
    }
    return Built(world, robot, cameras, summary, spec, home, base, where.yaw, bodies, object_textures)


def start(built: Built, record: bool = False) -> None:
    """world.reset(), the camera up and its first frames, and the "ready" line."""
    built.world.reset()
    for camera in built.cameras:
        camera.initialize()
        if record:
            camera.add_target_mask()
    for _ in range(14):
        # Textures and the cameras' first frames
        built.world.render()
    infos = [camera.info() for camera in built.cameras]
    # Without a camera (no setup, or one without): the scene alone
    report("ready", **built.summary, camera=infos[0] if infos else None, cameras=infos)


def export_previews(cameras, preview_dir: str) -> None:
    """The cameras' latest frames for the page, each in a directory of its own below
    `preview_dir` (scene_camera.SceneCamera.export_preview)."""
    for camera in cameras:
        camera.export_preview(preview_dir)


def teardown(built: Built, simulation_app) -> None:
    """The scene off the stage, for the next one: the camera's render product first, then a new
    stage and a new World (World is a singleton)."""
    import omni.usd
    from omni.isaac.core import World

    for camera in built.cameras:
        camera.release()
    built.world.stop()
    World.clear_instance()
    omni.usd.get_context().new_stage()
    simulation_app.update()


def preview(args, simulation_app) -> None:
    """Without --record: one scene built, then held still with the camera's preview."""
    built = build(args, preview_scene(args))
    start(built)

    preview_dir = os.environ.get("DEMO_PREVIEW_DIR")
    next_preview = 0.0
    try:
        while simulation_app.is_running():
            built.world.step(render=True)
            if preview_dir and time.monotonic() >= next_preview:
                next_preview = time.monotonic() + PREVIEW_INTERVAL_S
                export_previews(built.cameras, preview_dir)
    finally:
        for camera in built.cameras:
            camera.release()
        close(simulation_app, args.livestream)


def _jsonable(value):
    """numpy values in what is written as JSON."""
    if hasattr(value, "tolist"):
        return value.tolist()
    raise TypeError(f"{type(value).__name__} is not JSON serializable")


def record_scene(args, simulation_app, scene_file: str, plan, out_dir: str, scene_settings: dict,
                 counts: dict) -> dict:
    """The episodes of one scene (demo_plan.plan_scene), its summary.json written after each.
    Returns the summary; "complete" only if every object was done."""
    import datetime

    import recording

    scene_dir = os.path.dirname(scene_file)
    trajectories = grasp_results.load_trajectories(plan.results)

    # Recorded before with other settings (or stopped): those episodes go.
    old = demo_plan.read_summary(out_dir) or {}
    for episode in old.get("episodes", []):
        try:
            demo_plan.remove_episode(os.path.join(out_dir, os.path.basename(str(episode.get("file", "")))))
        except OSError as e:
            print(f"Alte Episode nicht gelöscht: {e}", flush=True)
    demo_plan.makedirs(out_dir, args.output_dir)
    demo_plan.remove_unfinished(out_dir)

    summary = {
        "scene": scene_dir,
        "setup": args.setup.name,
        "settings": scene_settings,
        "objects": [p.name for p in plan.objects],
        "candidates": plan.candidates,
        # Grasps left out: turning too far, the other one of a pair, slipping more than the safer
        # share, bending too far (choose_grasps)
        "left_out": {"turned": plan.turned, "partners": plan.partners, "unsafe": plan.unsafe,
                     "curved": plan.curved},
        # Objects whose planned episodes go below --min_stage (--stage_fallback): the lowest test
        "lower": demo_plan.lower_stages(plan, args.grasps_per_object),
        "episodes": [],
        "attempts": [],
        "complete": False,
        "started_at": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
    }

    def write_summary():
        demo_plan.write_json(os.path.join(out_dir, demo_plan.SUMMARY), json.loads(json.dumps(summary, default=_jsonable)))

    built = build(args, scene_file, record=True)
    try:
        start(built, record=True)
        recorder = recording.Recorder(
            built.world, built.robot, built.cameras, built.bodies, built.spec, built.home,
            recording.BaseFrame(built.base, built.yaw), args, os.environ.get("DEMO_PREVIEW_DIR"),
            is_running=simulation_app.is_running,
        )
        shared = {
            **recorder.describe(),
            "scene": scene_dir,
            "scene_name": os.path.basename(scene_dir),
            "setup": args.setup.name,
            "setup_definition": args.setup.describe(),
            "robot": built.spec.name,
            "scene_offset": built.summary["scene_offset"],
            "table": built.summary["table"],
            # GraspSim's output, and the sampler's grasps it was made from (graspsim/grasp_files.py)
            "graspsim_files": {"directory": plan.results.directory, "dataset": plan.results.dataset,
                               "trajectories": plan.results.trajectories, "grasps": plan.results.grasp_file},
            "start_variance": trajectories.get("start_variance"),
            "settings": scene_settings,
        }
        if built.textures is not None:
            shared["texture_source"] = built.textures.describe(args.textures)
            shared["textures"] = built.textures.chosen
            summary["textures"] = built.textures.chosen
        pendant = args.grasp_order == demo_plan.PENDANT_ORDER
        for obj in plan.objects:
            saved = 0
            for rank, grasp in enumerate(obj.grasps, start=1):
                if saved >= args.grasps_per_object:
                    break
                if not simulation_app.is_running():
                    return summary
                waypoints = trajectories["cmd_plans"][obj.index][grasp.trajectory]
                grasp_index = trajectories["idx_lists"][obj.index][grasp.trajectory]
                stage = plan.results.test_set.names[grasp.stage - 1]
                meta = {
                    **shared,
                    "object": obj.name,
                    "object_index": obj.index,
                    "object_file": obj.file_path,
                    "object_prim": built.bodies[obj.name].prim_path,
                    "trajectory": grasp.trajectory,
                    "grasp_index": grasp_index,
                    "graspsim_stage": stage,
                    # In the tests: since the lift began ("since": "lift"), in datasets before
                    # 2026-12-03 since closing began ("close"); "closing": while closing
                    "graspsim_slip": {"position": round(grasp.slip_position, 5),
                                      "orientation": round(grasp.slip_orientation, 3),
                                      "since": "lift" if grasp.slip_from_lift else "close",
                                      "closing": {"position": round(grasp.closing_position, 5),
                                                  "orientation": round(grasp.closing_orientation, 3)}},
                    "graspsim_grasp_pose": grasp.pose,
                    # --grasp_order pendant: its rank in graspsim's pendant export
                    **({"pendant_rank": rank} if pendant else {}),
                    "start_joints": waypoints[0]["joint_positions"][: recorder.num_arm],
                    "recorded_at": datetime.datetime.now().astimezone().isoformat(timespec="seconds"),
                }
                report("episode", scene=scene_dir, object=obj.name, trajectory=grasp.trajectory,
                       stage=stage, saved=counts["episodes"], failed=counts["failed"])
                try:
                    episode = recorder.run(obj.name, grasp.trajectory, waypoints, out_dir,
                                           json.loads(json.dumps(meta, default=_jsonable)))
                except recording.Stopped:
                    return summary
                summary["attempts"].append({
                    "object": obj.name, "trajectory": grasp.trajectory, "grasp_index": grasp_index,
                    "graspsim_stage": stage, "success": episode.success, "reason": episode.reason,
                    "lift": round(episode.lift, 4), "file": episode.file,
                    **({"pendant_rank": rank} if pendant else {}),
                })
                if episode.success:
                    saved += 1
                    counts["episodes"] += 1
                    summary["episodes"].append({
                        "file": episode.file, "object": obj.name, "trajectory": grasp.trajectory,
                        "grasp_index": grasp_index, "graspsim_stage": stage,
                        "lift": round(episode.lift, 4), "steps": episode.steps,
                        "duration": episode.meta.get("duration"),
                        **({"pendant_rank": rank} if pendant else {}),
                    })
                else:
                    counts["failed"] += 1
                report("episode_done", scene=scene_dir, object=obj.name, trajectory=grasp.trajectory,
                       success=episode.success, reason=episode.reason, lift=round(episode.lift, 4),
                       saved=counts["episodes"], failed=counts["failed"])
                write_summary()
        summary["complete"] = True
        summary["finished_at"] = datetime.datetime.now().astimezone().isoformat(timespec="seconds")
        return summary
    finally:
        write_summary()
        if summary["complete"]:
            teardown(built, simulation_app)
        else:
            for camera in built.cameras:
                camera.release()


def record(args, simulation_app) -> None:
    """--record: every scene of --scene_paths, one after the other."""
    found = scene_files(args)
    setup_dir = os.path.join(args.output_dir, args.setup.name)
    report("scenes", scenes=[os.path.dirname(f) for f in found], record=True)
    counts = {"episodes": 0, "failed": 0, "scenes": 0, "skipped": 0}
    try:
        for index, scene_file in enumerate(found):
            if not simulation_app.is_running():
                break
            scene_dir = os.path.dirname(scene_file)
            plan = demo_plan.plan_scene(scene_file, args.setup, args.min_stage, args.objects_per_scene, args.seed,
                                        args.max_joint_turn, args.tests, args.safe_share, args.grasps_per_object,
                                        args.stage_fallback, args.max_arc, args.grasp_order)
            if plan.problem:
                counts["skipped"] += 1
                report("scene_done", scene=scene_dir, index=index, status="skipped", reason=plan.problem)
                continue
            out_dir = demo_plan.scene_output_dir(args.output_dir, args.setup.name, scene_dir)
            scene_settings = demo_plan.settings(args, plan.results)
            if not args.rerecord and demo_plan.recorded(out_dir, scene_settings):
                counts["skipped"] += 1
                done = len((demo_plan.read_summary(out_dir) or {}).get("episodes", []))
                report("scene_done", scene=scene_dir, index=index, status="skipped",
                       reason=f"schon aufgenommen ({done} Episoden)", episodes=done)
                continue
            report("scene_start", scene=scene_dir, index=index, total=len(found),
                   objects=[p.name for p in plan.objects])
            summary = record_scene(args, simulation_app, scene_file, plan, out_dir, scene_settings, counts)
            demo_plan.write_json(os.path.join(setup_dir, demo_plan.INDEX), demo_plan.index(setup_dir))
            if not summary["complete"]:
                report("scene_done", scene=scene_dir, index=index, status="cancelled",
                       episodes=len(summary["episodes"]))
                break
            counts["scenes"] += 1
            report("scene_done", scene=scene_dir, index=index, status="done",
                   episodes=len(summary["episodes"]),
                   failed=sum(1 for a in summary["attempts"] if not a["success"]))
        report("finished", **counts)
    except BaseException:
        # close() ends the process: the traceback would never be printed.
        traceback.print_exc()
        sys.stdout.flush()
        raise
    finally:
        close(simulation_app, args.livestream)


def main(args, simulation_app) -> None:
    if args.record:
        record(args, simulation_app)
    else:
        preview(args, simulation_app)


if __name__ == "__main__":
    args = parse_args()
    simulation_app = create_simulation_app(args.headless, args.livestream, args.gpu)
    enable_extensions(simulation_app, args.livestream)
    main(args, simulation_app)
