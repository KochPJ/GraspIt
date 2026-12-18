"""Central constants for the sim_viewer package.

All magic numbers and configuration values used across the simulation
are defined here as a single source of truth.

MAX_ENV and CONTROLLER_BATCH_SIZE are the defaults of graspsim.py's --max_env and
--controller_batch_size, RENDER_EVERY that of --render_every without a livestream or window;
cuRobo's planner settings live in motion_gen_settings.py, the tests after closing in a test set
(test_sets.py, --tests).
"""

import numpy as np


# =============================================================================
# Physics
# =============================================================================

PHYSICS_DT: float = 1.0 / 60.0
GRAVITY: float = -9.81

# Default of graspsim.py's --render_every while nobody watches (no livestream, no window): a frame
# every this many physics steps. The tests do not need the frames.
RENDER_EVERY: int = 10


# =============================================================================
# Environment
# =============================================================================

# Default of graspsim.py's --max_env
MAX_ENV: int = 25


# =============================================================================
# Grid Cloner
# =============================================================================

SPACING: float = 2.0
NUM_PER_ROW: int = 5


# =============================================================================
# Camera
# =============================================================================

CAMERA_EYE = [2.0, 0.0, 1.0]
CAMERA_TARGET = [0.0, 0.0, 0.0]
CAMERA_PRIM_PATH = "/OmniverseKit_Persp"


# =============================================================================
# Scene Layout
# =============================================================================

SCENE_SUBPATH = "/scene"

# Shift distance to move scenes in/out of the workspace
SCENE_SHIFT_DISTANCE: float = 40.0
SCENE_SHIFT_FORWARD = np.array([SCENE_SHIFT_DISTANCE, 0.0, 0.0])
SCENE_SHIFT_BACK = np.array([-SCENE_SHIFT_DISTANCE, 0.0, 0.0])

# TODO: Calculate table height dynamically
DEFAULT_TABLE_HEIGHT: float = 0.82436067

TRAJECTORIES_FILENAME = "trajectorys.json"  # NOTE: upstream typo preserved


# =============================================================================
# Robot – Collision Geometry (Convex Decomposition)
#
# Robot-specific names, poses and gripper values live in robot.py (RobotSpec).
# =============================================================================

HULL_VERTEX_LIMIT: int = 64
MAX_CONVEX_HULLS: int = 2048
VOXEL_RESOLUTION: int = 620_000
JOINT_ARMATURE: float = 0.05


# =============================================================================
# Controller
# =============================================================================

# Default of graspsim.py's --controller_batch_size
CONTROLLER_BATCH_SIZE: int = 25


# =============================================================================
# Phase 0 – Move to Target / Settle
# =============================================================================

T_INCREMENT_SETTLE: float = 0.005
MAX_SETTLE_TIME: float = 0.25


# =============================================================================
# Phase 1 – Close Gripper
# =============================================================================

T_INCREMENT_CLOSE: float = 0.005
MAX_CLOSE_TIME: float = 0.25


# =============================================================================
# The tests after closing (test_sets.py, grasp_tests.py)
# =============================================================================

# Lift and linear: Lula's path through a waypoint every this far [m]
PATH_STEP: float = 0.02
# Rotate and shake: Lula's IK per physics step - its tolerances [m, rad], and the largest turn of a
# joint from one step to the next [rad] before the arm counts as jumping to another configuration
IK_POSITION_TOLERANCE: float = 0.001
IK_ORIENTATION_TOLERANCE: float = 0.01
IK_MAX_JUMP: float = 0.2
# The pendulum's turning points stay this far inside the joint's own range [rad]: the joint never
# gets beyond it, so a turning point outside was never reached and the pendulum swung for ever.
PENDULUM_LIMIT_MARGIN: float = 0.1
# A pendulum test not done after this long [s] - or 1.5 times as long as its swings should take,
# where that is longer - failed: something keeps the joint from a turning point, e.g. the object
# against the arm. (The standard pendulum takes about 3 s.)
MAX_PENDULUM_TIME: float = 10.0


# =============================================================================
# GraspIt_web's page (run_status.py)
# =============================================================================

# The environments' states go to the page at most every this many physics steps (0.1 s).
ENV_STATUS_STEPS: int = 6


# =============================================================================
# Debugging / Visualization
# =============================================================================

DEBUG_SPHERE_RADIUS: float = 0.005
DEBUG_SPHERE_SCALE = [0.1, 0.1, 0.1]
DEBUG_SPHERE_COLOR = np.array([0.0, 0.8, 0.2])