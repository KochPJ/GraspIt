"""Simulation Viewer for Isaac Sim scenes."""

import argparse
import os
import re
import sys
import traceback
from typing import Optional

# No Omni imports in these: they only give the options below their defaults, and say which scenes
# are done (scene_done).
import assets_root
import gpu as gpus
import grasp_files
import grasp_results
import light_rig
import mesh_detail
import motion_gen_settings
import setups
import test_sets
from constants import CONTROLLER_BATCH_SIZE, MAX_ENV, RENDER_EVERY, TRAJECTORIES_FILENAME


# NOTE: Isaac Sim requires SimulationApp to be instantiated before any other Omni imports.
# Therefore, argument parsing and app creation happen before the remaining imports.

# Isaac Sim installation. python.sh exports ISAAC_PATH (/isaac-sim in the docker container).
ISAAC_PATH = os.environ.get(
    "ISAAC_PATH", os.path.expanduser("~/.local/share/ov/pkg/isaac-sim-2023.1.0-hotfix.1")
)
ISAAC_EXTS_DIR = os.path.join(ISAAC_PATH, "exts")

# Livestream (--livestream), as in standalone_examples/api/omni.isaac.kit/livestream.py.
# Only one livestream extension can be enabled at a time.
LIVESTREAM_EXTENSIONS = {
    # Browser client: http://<host>:8211/streaming/webrtc-client/
    "webrtc": "omni.services.streamclient.webrtc",
    # Streaming Client from the Omniverse Launcher
    "native": "omni.kit.livestream.native",
}
LIVESTREAM_CONFIG = {
    "width": 1280,
    "height": 720,
    "window_width": 1920,
    "window_height": 1080,
    "display_options": 3286,  # Set display options to show default grid
}


def setup_file(value: str):
    """--setup: a setup's name in setups/ or the path to its JSON, loaded (None: no setup)."""
    if not value:
        return None
    try:
        return setups.load(value)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e)) from None


def test_set_file(value: str):
    """--tests: a test set's name in test_sets/ or the path to its JSON, loaded; "standard" (or
    nothing) the built-in one."""
    try:
        return test_sets.load(value)
    except ValueError as e:
        raise argparse.ArgumentTypeError(str(e)) from None


def parse_args() -> argparse.Namespace:
    """Parse command-line arguments for the simulation viewer."""
    parser = argparse.ArgumentParser(description="Isaac Sim Scene Viewer")

    parser.add_argument(
        "--headless",
        help="Running program in headless mode",
        default=False,
        action=argparse.BooleanOptionalAction,
    )
    parser.add_argument(
        "-sp",
        "--scene_paths",
        default="/share/scenes",
        type=str,
        help="Paths to scenes.",
    )
    parser.add_argument(
        "-i",
        "--indices",
        default="",
        type=str,
        help="Index range of scenes.",
    )
    parser.add_argument(
        "-r",
        "--robot_config",
        default="",
        type=str,
        help="Path to the robot config file.",
    )
    parser.add_argument(
        "--robot",
        default=None,
        choices=["franka", "ur5e"],
        help="Robot to simulate. Overrides 'robot' from the robot config (default: franka). "
        "With --setup the setup's robot.",
    )
    parser.add_argument(
        "--setup",
        default="",
        type=setup_file,
        help="Setup (a name in setups/ or the path to its JSON, saved from the demo recorder's "
        "page): the robot, where it stands on the table and its start joints - planned and "
        "tested as the demo recorder sets it up, the output in setups/<name>/ next to each "
        "scene.yaml. Empty: graspsim's own placement (the Franka tilted by 90 degrees, moved to "
        "each object).",
    )
    parser.add_argument(
        "--tests",
        default=test_sets.STANDARD,
        type=test_set_file,
        help="Test set (a name in test_sets/ or the path to its JSON, made on GraspIt_web's page): "
        "the tests after closing - lift first, then linear, pendulum, hold, rotate, shake as it "
        "has them. standard: the tests graspsim always ran (lift, linear, pendulum), its results "
        "dataset.json; any other set's go into dataset.<set>.json, so each set keeps its own.",
    )
    parser.add_argument(
        "--mesh_detail",
        default=mesh_detail.FULL,
        choices=list(mesh_detail.CHOICES),
        help="The objects' meshes: full, or simplified - each object's simplified copy "
        f"(<mesh>{mesh_detail.SUFFIX}.usd next to its USD, about 50,000 triangles, made by the "
        "grasp sampler's --mesh_detail simplified) where it has one, its full mesh otherwise. "
        "The output records which objects had one (simplified_meshes); a scene done with the "
        "other meshes counts as done all the same - --rerun or --retest runs it again.",
    )
    parser.add_argument(
        "--plan_only",
        default=False,
        action=argparse.BooleanOptionalAction,
        help="Only plan and save the trajectories of each scene, without executing and testing "
        "the grasps (no dataset.json).",
    )
    parser.add_argument(
        "--max_trajectories",
        default=0,
        type=motion_gen_settings.non_negative_int,
        help="At most this many trajectories per object, of grasps picked at random - planning "
        "tries an object's grasps in random order, moves on to the next object once it has found "
        "them, and only those are tested. The output gets "
        "_max<N> in its name (trajectorys_max5.json, dataset_max5.json): a full run neither takes "
        "it for its own nor is it overwritten by one. Where a full run's trajectories are there "
        "already, N of them picked at random are used. 0: all.",
    )
    parser.add_argument(
        "--objects",
        default="",
        help="Only these objects of each scene, by their index ('2' or '1,3'): planned and tested; "
        "the others get no trajectories. Empty: all of them.",
    )
    parser.add_argument(
        "--rerun",
        default=False,
        action=argparse.BooleanOptionalAction,
        help="Run the scenes done already as well (scene_done) instead of skipping them, each "
        "planned anew instead of taking its planned trajectories: its trajectories and results "
        "are replaced - e.g. after its grasps were sampled anew under the same file name, which "
        "graspsim does not notice (grasp_files.py). --indices picks which scenes.",
    )
    parser.add_argument(
        "--retest",
        default=False,
        action=argparse.BooleanOptionalAction,
        help="Test the scenes done already as well (scene_done) instead of skipping them, with their "
        "planned trajectories whatever start variance those were planned with (it only matters "
        "for planning; older runs had none): only the results are replaced, e.g. "
        "after the slip was measured otherwise. A scene without trajectories for its grasps (and "
        "setup) is planned as in any run. With --rerun all are planned anew all the same. "
        "--indices picks which scenes.",
    )
    parser.add_argument(
        "--trial",
        default=False,
        action=argparse.BooleanOptionalAction,
        help="A trial run (the page's test set editor): the scenes are run whether done or not, and "
        "nothing is written - neither results nor trajectories (planned ones are only used).",
    )
    parser.add_argument(
        "--debug",
        default=False,
        action=argparse.BooleanOptionalAction,
        help="Load only one environment (robot + scene) without grasp planning/execution.",
    )
    parser.add_argument(
        "--livestream",
        default="none",
        choices=["none", *LIVESTREAM_EXTENSIONS],
        help="Stream the simulation (implies --headless). webrtc: in the browser on "
        "http://<host>:8211/streaming/webrtc-client/, native: Omniverse Streaming Client.",
    )
    parser.add_argument(
        "--render_every",
        default=None,
        type=motion_gen_settings.positive_int,
        help="Render a frame every N physics steps. The frames are only there to watch the "
        "simulation - the tests take physics, contacts and slip from the physics steps -, but "
        "rendering takes about as long as the physics. Empty: every step with a livestream or a "
        f"window (--no-headless), else every {RENDER_EVERY}th.",
    )
    parser.add_argument(
        "--gpu",
        default=gpus.default(),
        type=motion_gen_settings.non_negative_int,
        help="The GPU to run on, its index as nvidia-smi counts them: Isaac Sim's renderer, its "
        "physics and cuRobo, all on this one. Default: GRASPSIM_GPU, else 0.",
    )
    parser.add_argument(
        "--light_rig",
        default=light_rig.DEFAULT,
        choices=light_rig.CHOICES,
        help="The lighting, as the viewport's lighting menu sets it (Light Rigs): a rig in place "
        "of the stage's own lights, or stage: those alone (the sphere light of the ground plane). "
        "Kit itself sets no rig for the stage graspsim builds (light_rig.py).",
    )
    parser.add_argument(
        "--max_env",
        default=MAX_ENV,
        type=motion_gen_settings.positive_int,
        help="Environments (robot and scene) simulated side by side, each executing one grasp "
        "at a time. With --debug always 1.",
    )
    parser.add_argument(
        "--controller_batch_size",
        default=CONTROLLER_BATCH_SIZE,
        type=motion_gen_settings.positive_int,
        help="Grasps cuRobo plans at once (MotionGen.plan_batch); every batch is padded to this size.",
    )
    variance = parser.add_argument_group(
        "start variance",
        "Each trajectory starts from start joints of its own, near the robot's start joints (its "
        "setup's home, else its default joints): their TCP moved by a random offset, uniform "
        "within +-xy along x and y and +-z along z of the world, and turned by up to +-rot about "
        "each of its axes; the joints found by cuRobo's IK starting from the start joints, so the "
        "arm keeps its configuration. The first waypoint of each trajectory is its start. All "
        "three 0: every trajectory starts from the start joints.",
    )
    variance.add_argument(
        "--start_variance_xy",
        default=0.05,
        type=motion_gen_settings.non_negative_float,
        help="Largest offset of the start TCP along x and y [m].",
    )
    variance.add_argument(
        "--start_variance_z",
        default=0.03,
        type=motion_gen_settings.non_negative_float,
        help="Largest offset of the start TCP along z [m].",
    )
    variance.add_argument(
        "--start_variance_rot",
        default=10.0,
        type=motion_gen_settings.non_negative_float,
        help="Largest rotation of the start TCP about each of its axes [deg].",
    )
    variance.add_argument(
        "--start_seed",
        default=0,
        type=int,
        help="Seed of the start variance: with the same seed a scene gets the same starts.",
    )
    motion_gen_settings.add_arguments(parser)

    args = parser.parse_args()
    check_setup(args, parser.error)
    return args


def render_every(args: argparse.Namespace) -> int:
    """--render_every, or by default: every physics step while someone watches (a livestream or a
    window), else every RENDER_EVERY-th."""
    if args.render_every is not None:
        return args.render_every
    return 1 if args.livestream != "none" or not args.headless else RENDER_EVERY


def check_setup(args: argparse.Namespace, error) -> None:
    """A setup names its own robot: --robot may only say the same. --objects: indices."""
    if args.setup is not None and args.robot not in (None, args.setup.robot):
        error(f"--robot {args.robot}: die Aufstellung {args.setup.name} ist für {args.setup.robot}")
    try:
        object_indices(args)
    except ValueError as e:
        error(f"--objects {args.objects}: {e}")


def object_indices(args: argparse.Namespace) -> Optional[set]:
    """--objects as a set of indices, None for all."""
    text = args.objects.replace(" ", "")
    if not text:
        return None
    if not re.fullmatch(r"\d+(,\d+)*", text):
        raise ValueError("Indizes wie '2' oder '1,3'")
    return {int(v) for v in text.split(",")}


def start_variance(args: argparse.Namespace) -> Optional[dict]:
    """A run's start variance as its output records it - None without one."""
    if not (args.start_variance_xy or args.start_variance_z or args.start_variance_rot):
        return None
    return {
        "xy": args.start_variance_xy,
        "z": args.start_variance_z,
        "rot": args.start_variance_rot,
        "seed": args.start_seed,
    }


def _made_from(path: str, grasps: str) -> bool:
    """Whether the output file at `path` was made from the grasps file `grasps` (grasp_files)."""
    try:
        return grasp_files.made_from_file(path) == grasps
    except OSError:
        return False


def scene_done(args: argparse.Namespace, robot: str, scene_dir: str) -> Optional[str]:
    """The output that makes a scene done for a run like this one (its file name), or None: the
    test set's dataset (test_sets.dataset_file) made with exactly this set (test_sets.done), with
    --plan_only the trajectories; with a setup its output made for exactly this setup and start
    variance, without one the robot's own file (dataset_ur5e.json) - and that file made from the
    grasps the robot takes now (grasp_files.for_setup: with the setup's fingers). With --max_trajectories a full run's
    output counts as well: it has every grasp.
    A --trial run is never done. Standard library only - GraspIt_web's API shows with it which
    scenes a run would skip."""
    if getattr(args, "trial", False):
        return None
    filename = TRAJECTORIES_FILENAME if args.plan_only else test_sets.dataset_file(args.tests.name)
    grasps = grasp_files.for_setup(scene_dir, args.setup, robot)
    for limit in sorted({0, args.max_trajectories}):
        if args.setup is None:
            name = grasp_results.file_name(filename, limit, robot)
            path = os.path.join(scene_dir, name)
        else:
            name = grasp_results.file_name(filename, limit, None)
            if not setups.output_done(scene_dir, args.setup, name, start_variance(args)):
                continue
            path = os.path.join(setups.output_dir(scene_dir, args.setup), name)
        if os.path.isfile(path) and not _made_from(path, grasps):
            continue
        if args.plan_only:
            if os.path.isfile(path):
                return name
        elif test_sets.done(path, args.tests):
            return name
    return None


def pending_scenes(args: argparse.Namespace, robot_spec) -> list:
    """The scenes still to do: those without the output of a run like this one (scene_done) - with
    --rerun or --retest all of them."""
    from utils import get_scene_paths

    if args.debug or args.rerun or args.retest:
        # Already processed scenes can be inspected as well - or are run anew
        return get_scene_paths(args.scene_paths, args.indices, dataset_filename=None)

    def done(scene_dir: str) -> bool:
        name = scene_done(args, robot_spec.name, scene_dir)
        if name is not None:
            print(f"Done already: {scene_dir} ({name})")
        return name is not None

    # Prints the pending scenes: GraspIt_web's page counts a run's scenes by that list.
    return get_scene_paths(args.scene_paths, args.indices, done=done)


def create_simulation_app(headless: bool, livestream: str = "none", gpu: int = 0):
    """Create and return the Isaac Sim SimulationApp instance, on GPU `gpu` alone."""
    # Before Isaac's import: CUDA must not have started before gpu.py says which GPU it sees
    gpu_config = gpus.app_config(gpu)
    from omni.isaac.kit import SimulationApp

    config = {"renderer": "RayTracedLighting", "headless": headless, **gpu_config,
              "extra_args": [
                "--ext-folder", ISAAC_EXTS_DIR,
                "--enable", "omni.isaac.robot_assembler"
            ]
              }
    if livestream != "none":
        # The stream replaces the window
        config.update(LIVESTREAM_CONFIG, headless=True)
    simulation_app = SimulationApp(config)
    assets_root.apply(simulation_app)
    # After every physics step PhysX writes each body's pose into the stage - the slip is measured
    # from those (observer.py) - and, as Isaac Sim's app sets it, its velocities too. graspsim never
    # reads those: without them a physics step takes about 15 % less, the results are the same.
    simulation_app.set_setting("/physics/updateVelocitiesToUsd", False)
    return simulation_app


def enable_livestream(simulation_app, livestream: str) -> None:
    """Enable a livestream extension with the default livestream settings of livestream.py."""
    from omni.isaac.core.utils.extensions import enable_extension

    simulation_app.set_setting("/app/window/drawMouse", True)
    simulation_app.set_setting("/app/livestream/proto", "ws")
    simulation_app.set_setting("/app/livestream/websocket/framerate_limit", 120)
    simulation_app.set_setting("/ngx/enabled", False)
    # The window follows the size the stream client asks for (GraspIt_web's player: its panel).
    simulation_app.set_setting("/app/livestream/allowResize", True)
    enable_extension(LIVESTREAM_EXTENSIONS[livestream])


def reset_and_warmup(world, viewer) -> None:
    """Reset world/viewer and render warmup frames to ensure textures are loaded."""
    world.reset()
    viewer.reset()
    
    # Workaround: render frames to ensure textures are loaded
    for _ in range(14):
        world.render()


def main(args: argparse.Namespace, simulation_app) -> None:
    """Run the main simulation loop."""
    import torch
    from omni.isaac.core import World

    from viewer import SimViewer 
    from robot import load_robot_spec

    # cuRobo on the run's GPU too: CUDA sees that one alone, as cuda:0 (gpu.app_config)
    torch.cuda.set_device(0)
    world = World()
    root_path = "/World/Workstation"

    robot_spec = load_robot_spec(
        SimViewer._load_robot_config(args.robot_config),
        args.setup.robot if args.setup is not None else args.robot,
    )
    scene_paths = pending_scenes(args, robot_spec)
    if not scene_paths:
        print("All scenes done already.")
        simulation_app.close()
        return

    motion_gen, plan = motion_gen_settings.from_args(args)
    viewer = SimViewer(
        world=world,
        scene_paths=scene_paths,
        root_path=root_path,
        robot_config=args.robot_config,
        robot=args.robot,
        debug=args.debug,
        max_env=args.max_env,
        controller_batch_size=args.controller_batch_size,
        motion_gen=motion_gen,
        plan=plan,
        setup=args.setup,
        plan_only=args.plan_only,
        max_trajectories=args.max_trajectories,
        start_variance=start_variance(args),
        test_set=args.tests,
        objects=object_indices(args),
        trial=args.trial,
        replan=args.rerun,
        retest=args.retest,
        mesh_detail=args.mesh_detail,
    )
    # The ground plane (its light) is there now: the rig hides it
    light_rig.apply(args.light_rig)

    reset_and_warmup(world, viewer)
    print(viewer.envs[0].robot.dof_properties)

    # A frame every `every` physics steps: physics steps without one still run the physics callback
    # (viewer.physics_step) and move the stage's poses alike.
    every = render_every(args)
    print(f"Rendering a frame every {every} physics steps")
    steps = 0
    failed = False
    try:
        while simulation_app.is_running():
            if world.is_stopped() or viewer.finished():
                print("break")
                break

            if not world.is_playing():
                world.step(render=True)
                viewer.raise_failure()

                if viewer.next_scene():
                    reset_and_warmup(world, viewer)

                continue

            steps += 1
            render = steps % every == 0
            # The observer moves its TCP markers only for a frame
            viewer.robot_observer.render_step = render
            world.step(render=render)
            # What the physics callback could not get past (planning, the GPU's memory) stops the run
            viewer.raise_failure()

            if viewer.next_scene():
                reset_and_warmup(world, viewer)
    except Exception:
        # For the API to show (its last line); then out with exit code 1 - Kit's close() ends the
        # process itself, with 0, so nothing after it would run
        traceback.print_exc()
        sys.stdout.flush()
        sys.stderr.flush()
        failed = True
    finally:
        if not failed:
            simulation_app.close()
    if failed:
        os._exit(1)


if __name__ == "__main__":
    args = parse_args()
    simulation_app = create_simulation_app(args.headless, args.livestream, args.gpu)
    if args.livestream != "none":
        enable_livestream(simulation_app, args.livestream)
    # 2. Omniverse Extension Manager importieren
    import omni.ext

    ext_manager = omni.kit.app.get_app().get_extension_manager()

    # 4. Den spezifischen Suchpfad registrieren (Entspricht --ext-folder)
    ext_folder_path = ISAAC_EXTS_DIR
    ext_manager.add_path(ext_folder_path)

    # 5. Die Extension gezielt zur Laufzeit aktivieren (Entspricht --enable)
    extension_name = "omni.isaac.robot_assembler"
    ext_manager.set_extension_enabled_immediate(extension_name, True)
    main(args, simulation_app)
    