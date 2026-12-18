"""cuRobo's motion generation settings as options of graspsim.py.

How controller.py sets up its planner - MotionGenConfig.load_from_robot_config - and how it plans
each batch of grasps - MotionGenPlanConfig - used to be fixed in controller.py ("TODO: put in
config file"). Those values are the defaults here; graspsim.py takes every setting as an option,
--motion_gen_<name> and --plan_<name>, so GraspIt_web's GraspSim form shows them too.

Not here, as cuRobo 0.7.6 never uses them in graspsim's batched planning (2026-11-10):
MotionGenConfig's num_graph_seeds (kept, never read), num_batch_trajopt_seeds and
num_batch_ik_seeds (kept, never read), and MotionGenPlanConfig's num_graph_seeds (only whether it
is set counts, and batches with the graph planner take 1 seed whatever it is). cuRobo's defaults
stand for them.

Standard library only: GraspIt_web's API reads graspsim.py's options without Isaac Sim or cuRobo.
"""

import argparse
from typing import Any, Dict, NamedTuple, Tuple, Union


def positive_int(text: str) -> int:
    """An argparse type: a whole number of at least 1."""
    value = int(text)
    if value < 1:
        raise argparse.ArgumentTypeError(f"must be at least 1, not {value}")
    return value


def non_negative_float(text: str) -> float:
    """An argparse type: a number of at least 0."""
    value = float(text)
    if not value >= 0:
        raise argparse.ArgumentTypeError(f"must be at least 0, not {value}")
    return value


def positive_float(text: str) -> float:
    """An argparse type: a number above 0."""
    value = float(text)
    if not value > 0:
        raise argparse.ArgumentTypeError(f"must be above 0, not {value}")
    return value


def non_negative_int(text: str) -> int:
    """An argparse type: a whole number of at least 0."""
    value = int(text)
    if value < 0:
        raise argparse.ArgumentTypeError(f"must be at least 0, not {value}")
    return value


class Setting(NamedTuple):
    default: Any
    # The argparse type; bool: --<name> / --no-<name>; a tuple: the choices.
    type: Union[type, Tuple[str, ...], Any]
    help: str


# MotionGenConfig.load_from_robot_config. collision_checker_type names a CollisionCheckerType -
# or ESDF, graspsim's own (esdf.py: cuRobo's VOXEL checker with the objects as a grid, of
# esdf_voxel_size); collision_cache_obb and collision_cache_mesh make up collision_cache.
MOTION_GEN: Dict[str, Setting] = {
    "collision_checker_type": Setting(
        "MESH", ("PRIMITIVE", "MESH", "ESDF"),
        "World collision checker: MESH sees cuboids and meshes, PRIMITIVE only cuboids - the "
        "scene's objects are meshes. ESDF turns the objects' meshes once per scene into a grid of "
        "distances (esdf_voxel_size) that cuRobo looks up instead of searching the triangles: "
        "planning about 10x faster, accurate to about the voxel size. (BLOX needs nvblox, which "
        "graspsim's image does not have.)",
    ),
    "esdf_voxel_size": Setting(
        0.005, positive_float,
        "Voxel size of the ESDF grid [m] (collision_checker_type ESDF). A scene whose objects "
        "would need more than the grid's 33 million voxels gets coarser ones.",
    ),
    "num_trajopt_seeds": Setting(
        12, positive_int,
        "Trajectory optimization seeds per query the planner is set up for. graspsim's batches take "
        "plan_num_trajopt_seeds instead - and 1 whenever the graph planner may run. More seeds use "
        "more memory.",
    ),
    "trajopt_tsteps": Setting(
        32, positive_int, "Waypoints of trajectory optimization.",
    ),
    "optimize_dt": Setting(
        True, bool,
        "Optimize the time step for time-optimal trajectories; without it, trajopt_dt is used as it is.",
    ),
    "trajopt_dt": Setting(
        None, float, "Time step of trajectory optimization [s]. Empty: cuRobo's default.",
    ),
    "maximum_trajectory_dt": Setting(
        0.05, float, "Largest time step trajectory optimization may use [s].",
    ),
    "interpolation_dt": Setting(
        0.01, float, "Time step of the interpolated trajectory the robot executes [s].",
    ),
    "interpolation_steps": Setting(
        500, positive_int, "Buffer size of the interpolated trajectory (waypoints).",
    ),
    "collision_activation_distance": Setting(
        0.013, float, "Distance to obstacles at which the collision cost starts [m].",
    ),
    "collision_cache_obb": Setting(
        1, int, "Cuboids the world collision cache holds (collision_cache obb).",
    ),
    "collision_cache_mesh": Setting(
        25, int, "Meshes the world collision cache holds (collision_cache mesh).",
    ),
}

# MotionGenPlanConfig. reach_full_pose is that of its PoseCostMetric.
PLAN: Dict[str, Setting] = {
    "enable_graph": Setting(
        True, bool, "Use the graph planner for collision-free seeds of trajectory optimization.",
    ),
    "enable_graph_attempt": Setting(
        30, int,
        "Failed attempts after which the graph planner is used - no effect while enable_graph is "
        "on. With enable_graph off and max_attempts at least this, cuRobo plans the batches with "
        "1 trajectory optimization seed all the same.",
    ),
    "max_attempts": Setting(
        60, positive_int, "Attempts per batch of grasps before planning gives up.",
    ),
    "timeout": Setting(
        5.0, float,
        "Time per batch of grasps before planning gives up [s]. cuRobo tries again until every grasp "
        "of the batch is found: one it cannot reach makes the batch take this long. 5 s found about "
        "as many as 10 s in half the time (2026-11-10: 60 %% against 61 %%).",
    ),
    "num_trajopt_seeds": Setting(
        32, positive_int,
        "Trajectory optimization seeds per query (overrides MotionGenConfig's; changing it "
        "invalidates cuRobo's CUDA graphs) - in graspsim's batches only without the graph planner "
        "(enable_graph off, enable_graph_attempt above max_attempts), else cuRobo takes 1.",
    ),
    "enable_finetune_trajopt": Setting(
        True, bool, "Finetune the optimized trajectories: shorter and smoother.",
    ),
    "parallel_finetune": Setting(
        True, bool, "Finetune every seed, not only the first successful one per query.",
    ),
    "reach_full_pose": Setting(
        True, bool, "PoseCostMetric(reach_full_pose): reach the grasp's position and orientation.",
    ),
}

GROUPS = {
    "motion_gen": ("MotionGenConfig", MOTION_GEN,
                   "cuRobo's MotionGenConfig.load_from_robot_config: how the planner is set up."),
    "plan": ("MotionGenPlanConfig", PLAN,
             "cuRobo's MotionGenPlanConfig: how each batch of grasps is planned."),
}


def defaults(settings: Dict[str, Setting]) -> Dict[str, Any]:
    return {name: setting.default for name, setting in settings.items()}


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """One argument group per cuRobo config, one option per setting: --<group>_<name>."""
    for prefix, (title, settings, description) in GROUPS.items():
        group = parser.add_argument_group(title, description)
        for name, setting in settings.items():
            flag = f"--{prefix}_{name}"
            if setting.type is bool:
                group.add_argument(flag, default=setting.default,
                                   action=argparse.BooleanOptionalAction, help=setting.help)
            elif isinstance(setting.type, tuple):
                group.add_argument(flag, default=setting.default, choices=setting.type,
                                   help=setting.help)
            else:
                group.add_argument(flag, default=setting.default, type=setting.type,
                                   help=setting.help)


def from_args(args: argparse.Namespace) -> Tuple[Dict[str, Any], Dict[str, Any]]:
    """The MotionGenConfig and the MotionGenPlanConfig settings parsed out of graspsim.py's options."""
    return tuple(
        {name: getattr(args, f"{prefix}_{name}") for name in settings}
        for prefix, (_title, settings, _description) in GROUPS.items()
    )
