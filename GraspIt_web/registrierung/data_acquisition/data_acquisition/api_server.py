### !/usr/bin/env python3
"""
api_server.py

FastAPI backend for the data-acquisition GUI.

#### CARTESIAN WAYPOINT CONVENTION (read this before touching waypoints)
Waypoints are entered exactly as they read off the UR teach pendant with the
"Base" feature selected:

    X/Y/Z        millimetres
    RX/RY/RZ     radians, ROTATION VECTOR (axis-angle), *not* roll/pitch/yaw

Only TWO conversions happen in this file before a waypoint goes to MoveIt, both
in pendant_to_pose_frame():

    1. mm -> m
    2. rotation vector -> quaternion -> RPY (MoveToPose.srv carries Euler only)

Everything else is ur_mover.py's job and must NOT be duplicated here:

    * `base` (UR) -> `base_link` (ROS): ur_mover resolves this through TF,
      driven by its own `pose_frame` parameter.
    * pendant TCP -> `tool0` flange: ur_mover applies the tool transform.

Doing either of those here as well double-converts: the target ends up mirrored
across the base and/or displaced ~600 mm along the tool axis. That is the bug
that nearly hit the casing on 2026-08-10 - it was "fixed" by adding the flip
plus the offset here, which then broke this backend while main.py (which does
neither) kept working. The flip/offset code is gone from the send path.

FRAME AGREEMENT
---------------
This node's `pose_frame` parameter MUST equal ur_mover's:

    ros2 param get /ur_mover pose_frame        -> should print "base"
    ros2 param get /data_acquisition_api pose_frame

If they disagree, poses are sent in one frame and interpreted in another.

TOOL_Z_OFFSET is now used ONLY to render the pendant-equivalent readout and the
"distance to target" sanity number. It never influences what is sent to the
planner. It should still match Installation -> TCP on the pendant so those
displays stay truthful. Override with -p tool_z_offset:=<metres>.

MOTION MODE
-----------
`motion_mode` selects the planner used for waypoint moves (see ur_mover.py's
PLANNERS table):

    PTP   Pilz point-to-point. Default. Resolves IK once, seeded from the
          current state, so the arm configuration is repeatable.
    LIN   Pilz straight-line Cartesian. Use when the path between waypoints
          must be a guaranteed straight line. Requires cartesian_limits to
          reach move_group (they are merged into robot_description_planning by
          ur12e_moveit_config/launch/ur_moveit_pilz.launch.py); without them
          LIN fails with error code 0 (UNDEFINED). LIN also rejects
          degenerate/zero-length segments, so a waypoint list with repeats
          will fail on the repeated one.
    OMPL  RRTConnect. Samples IK at random, so it can pick a different arm
          configuration on every run - avoid for small Cartesian steps.

Override with -p motion_mode:=LIN.
"""
import argparse
import json
import math
import os
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from threading import Lock
from typing import Deque, Dict, List, Optional, Tuple

from data_acquisition.calib_session import CalibError
from data_acquisition.grasp_targets import check_grasp_run
from data_acquisition.robot_profile import (
    DetectGrasp,
    GetInstrumentDetections,
    GripperInputSrv,
    GripperOutputSrv,
    MoveJoints,
    MoveToPose,
    PixelToBase,
    ROBOT_ENABLED,
    RobotDisabled,
    StartInstrumentDetection,
    StopInstrumentDetection,
    make_client,
    register_scene_interfaces,
)
from data_acquisition.scene_store import (
    current_labels,
    label_objects,
    longest_edge_angle,
    polygon_center,
    rescale_polygon,
    SceneStore,
)
from data_acquisition.task_planner import (
    is_motion,
    plan_task_legs,
    run_legs,
    TaskPlanError,
)
import rclpy
from fastapi import FastAPI, HTTPException
from fastapi.responses import JSONResponse, Response, StreamingResponse
from fastapi.staticfiles import StaticFiles
from geometry_msgs.msg import TwistStamped
from pydantic import BaseModel
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import Bool, String
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

### Must match recorder_node.py's STATUS_QOS so this late-joining subscriber still

### gets the RecorderNode's current state immediately instead of only future transitions.

STATUS_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)

### Transient-local for the same reason as STATUS_QOS: `ros2 bag record` is a freshly

### spawned subprocess when a recording starts, so its subscriber to /recording_stage

### can still be mid-discovery when a stage gets selected moments later. With ordinary

### volatile durability that publish is just lost, silently, no replay — transient

### local caches recent samples so a subscriber that matches slightly late still gets

### them.

### This cache must stay scoped to a single recording — stage_pub is destroyed and

### recreated on every recording start (see _recording_status_cb) specifically so

### this history can't leak stage presses from a *previous* recording into the next

### bag's freshly-spawned `ros2 bag record` subscriber.

STAGE_QOS = QoSProfile(
    depth=10,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)

### Camera feeds must be subscribed BEST_EFFORT. The realsense multicam node
### (modules/realsense/humble/src/main_multicam.py) publishes its images with the
### conventional sensor QoS, i.e. BEST_EFFORT — and a RELIABLE subscriber is
### *incompatible* with a BEST_EFFORT publisher, so those subscriptions simply never
### match and the preview stays black with no error anywhere. The reverse pairing is
### fine, so this also keeps working with cirlog_node, which publishes RELIABLE.
### Depth 1 because only the newest frame is ever wanted for a live preview.

CAMERA_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
)

### QoS for the throwaway subscriptions that measure per-topic publish rates while a
### recording runs (see _attach_rate_monitors). BEST_EFFORT/VOLATILE is the maximally
### *permissive* subscriber side: it matches BEST_EFFORT and RELIABLE publishers alike,
### and VOLATILE matches both VOLATILE and TRANSIENT_LOCAL ones. Anything stricter would
### silently fail to match some publisher and report a perfectly healthy topic as dead —
### the exact false alarm this feature exists to avoid. Dropped samples under load are
### fine here: a rate estimate does not need every message.

MONITOR_QOS = QoSProfile(
    depth=10,
    reliability=QoSReliabilityPolicy.BEST_EFFORT,
    durability=QoSDurabilityPolicy.VOLATILE,
)

### Sliding window the publish rate is averaged over. Long enough that the slowest topic
### in practice (the 0.5 Hz CirLog stream) still yields several samples per window; short
### enough that a topic dying mid-recording shows up within a few seconds rather than
### half a minute. The two oldest samples are kept even once they age out (see
### topic_rates), so a topic slower than this window still gets a real estimate instead
### of reading as dead.

RATE_WINDOW_S = 10.0

### Cap on retained timestamps per topic — 10 s of a 500 Hz topic would otherwise be 5000
### entries to prune on every poll. Past the cap the estimate is simply taken over the
### last N messages, which for a fast topic is a shorter but equally valid window.

RATE_SAMPLE_CAP = 600

### A topic is declared dead once it has been silent for this many times its own measured
### message period (and for at least a full window). Relative, so a 0.5 Hz stream isn't
### written off after a single missed frame while a 500 Hz one still isn't left looking
### healthy long after it stopped.

RATE_DEAD_PERIODS = 3.0

### A topic is flagged 'low' once its rate drops below this fraction of the best rate it
### sustained earlier in the same recording. Relative rather than absolute because the
### recorded set spans ~0.5 Hz camera streams and ~500 Hz force/joint topics — no single
### Hz threshold is meaningful across both. Half speed is well outside normal jitter but
### still catches a stream degrading before it fails outright.

RATE_LOW_FRACTION = 0.5

### The baseline only starts tracking once a topic has been monitored this long, so the
### partially-filled first window (which always reads low) can't be mistaken for the
### topic's healthy rate.

RATE_BASELINE_MIN_AGE_S = RATE_WINDOW_S

### How often, while recording, to retry attaching monitors to selected topics that had
### no publisher (or no resolvable type) yet — a camera node coming up after the operator
### hit Start must turn green on its own, not stay red until the next recording.

RATE_MONITOR_RETRY_S = 2.0

### Fixed absolute path rather than __file__-relative: `ros2 run` executes the

### *installed* copy under /ros_ws/install (ephemeral, rebuilt on every container

### start), not this source file — so a __file__-relative path would silently point

### into a throwaway directory. /ros_ws/src is the bind-mounted, host-persisted tree.

### DATA_ACQUIS_DATA_DIR overrides it for a deployment that mounts this package
### somewhere else; bag_library reads the same variable, so the two never diverge.
DATA_DIR = os.environ.get(
    'DATA_ACQUIS_DATA_DIR', '').strip() or '/ros_ws/src/data_acquisition/data'
TASKS_FILE = os.path.join(DATA_DIR, 'tasks.json')
# save_task's default for grasp_run: keep what the task already has.
KEEP_GRASP_RUN = object()

# The scene representation: detected objects plus the operator's containers (Ablageorte).
# Lives beside tasks.json in the same host-persisted directory, so a container drawn once
# survives a container restart - which matters, because the only way to re-create one is to
# stand at the camera and draw it again. See scene_store.py.

SCENE_FILE = os.path.join(DATA_DIR, 'scene.json')

# Camera catalogue code -> human-readable name, e.g. {"BT623R": "Nadelhalter"}. Ships empty and
# is meant to be edited (by hand or through PUT /api/scene/names); an unmapped code falls back
# to itself, which is exactly the behaviour before this file existed.

INSTRUMENT_NAMES_FILE = os.path.join(DATA_DIR, 'instrument_names.json')

# Default release height above the work plane for a new container, in metres. Only a starting
# value for the GUI dialog - each container stores its own.

DEFAULT_PLACE_HEIGHT_M = 0.05

# Heights for a voice-commanded task chain, in pendant millimetres in `pose_frame`. Both are
# ABSOLUTE, not offsets - unlike travel_standoff_mm, which move_to_pixel measures from whatever
# plane the reprojection landed on. A spoken command carries no height at all, so these are the
# whole answer for it, and stating them absolutely is what makes them checkable against the
# teach pendant.
#
# TASK_TRAVEL_Z_MM   the plane every move_to_pose crosses the cell at. High enough to clear the
#                    instruments on the tray and anything standing beside it.
# TASK_GRASP_Z_MM    the work surface, where close_gripper descends to. Must agree with the
#                    cirlog-camera container's plane_z (-0.033 m in docker-compose.yml): that is
#                    the plane the reprojection puts objects on, so grasping anywhere else means
#                    grasping above or through the table.
#
# Release height is NOT here - it is per-container, set by the operator in the GUI
# (SceneContainer.place_height), because how far above the surface you can safely let go depends
# on what is being dropped into.

TASK_TRAVEL_Z_MM = 130.0
TASK_GRASP_Z_MM = -33.0

# Primitives the interpreter may emit. Keep in sync with `commands` in the voice module's
# llm/config/registry.yaml - that file is what constrains the model, this is what refuses
# anything that gets past it.

TASK_COMMANDS = ('move_to_pose', 'close_gripper', 'open_gripper', 'detect_instruments')

# Why a move was refused while the software stop is active. It names the way out, because a bare
# "409" leaves an operator guessing what state the robot is in.

# How long after this process stops or releases the robot a contradicting /ur_mover/halted
# message is taken to be one already in flight, and ignored. Far longer than topic latency, far
# shorter than anyone takes to press Stopp and then Weiter on purpose.
STALE_HALT_MSG_S = 1.0

# How long /stop_motion may take to answer. It now switches controllers before it replies - that is
# what actually stops the arm - so the 2 s every other trigger gets is too tight.
STOP_MOTION_TIMEOUT_S = 8.0

HALTED_MESSAGE = ('Roboter gestoppt - "weiter" setzt fort, "abbrechen" verwirft die Aufgabe; '
                  'nur Greifer auf/zu ist erlaubt')

# Smallest container an operator can draw, in square pixels of the published image. Four points
# that are nearly collinear reproject to a footprint with no inside, which would make both the
# is-it-in-there test and the longest-edge alignment meaningless. 400 px is a 20x20 box - small
# enough to be a deliberate choice, large enough not to be a mis-click.

MIN_CONTAINER_AREA_PX = 400.0


def _polygon_area(polygon: Optional[List[Dict]]) -> float:
    """Shoelace area of a drawn polygon, in square pixels. Sign-free: corners may be clicked
    clockwise or anticlockwise and neither is wrong."""
    if not polygon or len(polygon) < 3:
        return 0.0
    total = 0.0
    for index, point in enumerate(polygon):
        nxt = polygon[(index + 1) % len(polygon)]
        total += float(point['u']) * float(nxt['v']) - float(nxt['u']) * float(point['v'])
    return abs(total) / 2.0

STATIC_DIR = Path(__file__).resolve().parent / 'static' / 'dist'

### name -> topic, keep in sync with recorder_node.py's default camera topic.

### These are only the DEFAULT: the topic names carry this cell's camera serial

### numbers, so they are true of no other machine. Any deployment overrides them with

### the `camera_topics` ROS parameter, or with DATA_ACQUIS_CAMERAS in docker-compose,

### both being 'name=/topic' lists (see _parse_camera_topics).

DEFAULT_CAMERA_TOPICS = {
    'cam_419122270994': '/flange_camera/cam_419122270994/color/image_raw/compressed',
    'cam_260322270301': '/flange_camera/cam_260322271196/color/image_raw/compressed',
    # 'cam_135222070433': '/top_camera/cam_135222070433/color/image_raw/compressed',
    # 'cam_147122071536': '/side_camera/cam_147122071536/color/image_raw/compressed',
    # 'cirlog': '/cirlog/image_raw/compressed',

}

### Mirrors recorder_node.py's 'default_topics' parameter default, used only to

### pre-check the same topics in the GUI on first load — the recording node remains

### the source of truth for what actually gets recorded when the selection is empty.

DEFAULT_RECORD_TOPICS = [
    # '/joint_states',
    # '/tcp_force',
    # '/spacenav/twist_stamped',
    # '/servo_node/delta_twist_cmds',
    # '/diffusion_policy/trajectory',
    # '/il_controller_move',
    # '/trajectory_source_flag',
    # '/camera/color/image_raw/compressed',
    # '/camera/color/camera_info',
]

### Control-plane topics of the GUI itself — never useful to expose as a manual

### checkbox. /recording_stage used to be deliberately excluded from this set so it

### showed up as a normal, selectable topic — but that meant stage markers only

### landed in the bag if the operator remembered to check it. RecorderNode now

### always appends /recording_stage to whatever's recorded (see

### start_recording_callback), so it's denylisted here too: selecting/deselecting

### it manually would no longer have any effect, which would just be confusing.

TOPIC_DENYLIST = {
    '/rosout', '/parameter_events', '/recording_topics_select', '/recording_status',
    '/recording_task_select', '/recording_stage',
}


def _parse_camera_topics(entries) -> Tuple[Dict[str, str], List[str]]:
    """'name=/topic' strings -> ({name: topic}, [entries that made no sense]).

    Insertion order is kept: it is the order the GUI lists the cameras in, and the first
    one is what a freshly loaded page shows.
    """
    parsed: Dict[str, str] = {}
    bad: List[str] = []
    for entry in entries or []:
        name, sep, topic = str(entry).partition('=')
        name, topic = name.strip(), topic.strip()
        if not sep or not name or not topic:
            bad.append(str(entry))
            continue
        parsed[name] = topic
    return parsed, bad


def _default_camera_topic_entries() -> List[str]:
    """Build the declared default of the `camera_topics` parameter.

    DATA_ACQUIS_CAMERAS wins over the table above so docker-compose can set the cameras
    the same way it sets every other knob here, while `--ros-args -p camera_topics:=...`
    still overrides both - a ROS parameter should be the last word.
    """
    raw = os.environ.get('DATA_ACQUIS_CAMERAS', '').strip()
    if raw:
        entries = [chunk.strip() for chunk in raw.split(',') if chunk.strip()]
        if entries:
            return entries
    return [f'{name}={topic}' for name, topic in DEFAULT_CAMERA_TOPICS.items()]


STALE_AFTER_S = 5.0

### Joint-space start pose (degrees), read off the arm's /joint_states on 2026-12-09 where the
### operator had placed it ("Zur Startposition fahren" on "Demo-Aufnahme (Real)"). Close to the
### "home" of setups/ur5_real_scene2.json, the simulation's start. Before (pendant, 2026-07-31):
### [-13.89, -43.44, -150.86, -73.32, 87.49, -6.67].

### Order is Base, Shoulder, Elbow, Wrist1, Wrist2, Wrist3. Deliberately joint-space

### rather than the pendant's Cartesian X/Y/Z/RX/RY/RZ readout: RX/RY/RZ there is a

### rotation vector (axis-angle), not roll/pitch/yaw Euler angles, so it can't be fed

### straight into a Euler-based API without a conversion step. Joint angles have no

### such ambiguity.

START_POSITION_JOINTS_DEG = [-167.50, -111.98, 106.43, -84.98, -88.68, -166.38]

### Wall-clock time given to moveit_services' /move_joints call to plan and execute

### the move (ur_mover.py handles all Servo pause/controller-swap arbitration and

### MoveGroup planning/execution internally — see modules/moveit_services/ur_mover.py).

### Deliberately generous — a large joint-space delta through OMPL planning + execution

### takes much longer than the near-instant start/stop recording triggers (15s timeout

### elsewhere in this file).

MOVE_TIMEOUT_S = 60.0

# Frame the FIXED_POSES-style pendant readings live in, and the frame
# /move_to_pose requests are expressed in. MUST equal ur_mover's `pose_frame`
# parameter (`ros2 param get /ur_mover pose_frame`). Override with
# -p pose_frame:=<frame>.
DEFAULT_POSE_FRAME = 'base'

# Planner used for waypoint moves. One of PTP / LIN / OMPL — see the MOTION MODE
# section of the module docstring. Override with -p motion_mode:=LIN.
DEFAULT_MOTION_MODE = 'PTP'
MOTION_MODES = {'PTP', 'LIN', 'OMPL'}

# Distance from tool0 (flange) to the TCP the pendant reports, along tool Z, in
# metres. Must match Installation -> TCP on the pendant; keep it in step with
# ur_mover's `tcp_xyz` (modules/moveit_services/config/ur_mover.yaml).
#
# DISPLAY / SANITY-CHECK ONLY. It is applied to the TF readout so the GUI can show
# a pendant-equivalent pose and a TCP-to-TCP distance. It is NOT applied to
# anything sent to the planner — ur_mover owns the flange<->TCP transform.
TOOL_Z_OFFSET = 0.2047

# Quaternion of the base -> base_link frame difference (180 deg about Z),
# confirmed by tf2_echo base base_link. As (x, y, z, w). Only used by the legacy
# pendant_to_tool0() helper below, which is no longer on the send path.
Q_BASE_TO_BASELINK = (0.0, 0.0, 1.0, 0.0)

### End-effector action attached to a waypoint: 'none' leaves the gripper alone,

### 'pick' closes it, 'place' opens it — applied *after* the arm reaches that

### waypoint's pose (see follow_trajectory). 'none' is the default so existing

### tasks.json files without this field keep behaving exactly as before.

GRIPPER_ACTIONS = {'pick', 'place', 'none'}

### Robotiq2FGripperRobotOutput register values (0-255), same convention as

### 'c'/'o' in Robotiq2FGripperSimpleControllerNodeSrv.py: r_pr=0 is fully open,

### r_pr=255 is fully closed. r_sp/r_fr match that script's 'a' (activate) speed

### and force defaults.

GRIPPER_OPEN_PR = 0
GRIPPER_CLOSED_PR = 255
GRIPPER_SPEED = 16
GRIPPER_FORCE = 2

### Wall-clock budget for a gripper command to be accepted *and* for the driver to

### report the fingers stopped moving (either fully open/closed or halted on an

### object) — real Hand-E travel is under 2s, generous here for the same reason

### as MOVE_TIMEOUT_S.

GRIPPER_TIMEOUT_S = 10.0

### MoveToPose.srv only carries Euler angles, so every orientation has to pass

### through an RPY bottleneck. Near pitch = +-90 deg that mapping is degenerate and

### the recovered orientation silently differs from the intended one. The conversion

### is round-tripped and rejected above this threshold (radians) rather than letting a

### wrong wrist pose reach the planner.

RPY_ROUNDTRIP_TOL_RAD = 0.01

# --- CirLog pixel targeting ---
#
# The reprojection service (cirlog_camera/pixel_to_base_node) is pure arithmetic on a
# cached CameraInfo plus one TF lookup, so it answers immediately or not at all. A short
# timeout here keeps a click from hanging the GUI when the node isn't running.
PIXEL_TO_BASE_TIMEOUT_S = 5.0

# Node that owns the work-plane height, so the GUI can show the configured value instead
# of carrying its own copy. Duplicating -0.033 in the frontend would mean two places to
# change and one of them silently lying about where the robot will descend to.
PIXEL_TO_BASE_NODE = '/pixel_to_base_node'

# The camera blocks server-side waiting for an inference cycle to finish, and the scene
# has to settle before it triggers at all, so this is a real wait rather than a formality.
INSTRUMENT_DETECT_TIMEOUT_S = 30.0

# Cap on how many detections get a grasp pass. Each one is a separate detect_grasp call
# against a fresh frame, so ten instruments is ten sequential network round trips - left
# unbounded, one crowded tray would hang the GUI for a minute.
MAX_GRASP_INSTRUMENTS = 8

# --- CirLog grasp detection ---
#
# grasp_transformer_ros waits for a frame *newer* than the request before it runs, and
# CirLog publishes at 0.5 Hz, so a call costs up to one frame period plus inference. This
# is generous on purpose: too short and the GUI reports a failure for a call that was
# merely waiting on the camera.
DETECT_GRASP_TIMEOUT_S = 20.0

# Angle between the tool's +X axis and the direction the gripper's jaws close along, in
# radians. This is a fact about how the Hand-E is bolted to the flange, not a tuning knob.
#
# MEASURED ON THIS ARM: pi/2. With 0.0 the jaws came down parallel to the scissors —
# along the object instead of across it — which is the signature of being exactly 90 deg
# out, so the jaws close along tool +Y here, not tool +X.
#
# The sign does not matter: a parallel gripper's jaws are symmetric, so +pi/2 and -pi/2
# describe the same physical alignment and nearest_equivalent_yaw() picks whichever is
# the shorter turn anyway.
#
# Override without editing this file:
#   ros2 run data_acquisition api_server --ros-args -p grasp_yaw_offset_rad:=0.0
GRASP_YAW_OFFSET_RAD = math.pi / 2

# How far along the grasp axis to place the probe pixel when converting an image-plane
# angle into a base-frame yaw. Large enough that reprojection noise doesn't swamp the
# direction, small enough to stay inside the image near an edge; shrunk automatically if
# it lands outside.
GRASP_PROBE_PX = 60.0

# Height of the travel plane for a pixel-targeted move, in mm ABOVE THE WORK PLANE — so
# with plane_z = -33 mm this puts the travel leg at +47 mm in base coordinates, not +80.
# The tool lifts to it before moving in X/Y, which makes "Move over" land at a repeatable
# height instead of whatever the operator happened to jog to.
#
# 80 rather than a tighter number because this is also the height a picked instrument is
# CARRIED at: /move_to_pose positions the TCP tip, and a long instrument gripped near its
# middle hangs well below that, so a small standoff can drag it across the tray. Nothing
# here reads the gripper state, so the clearance has to be unconditional.
#
# Override without touching this file: -p travel_standoff_mm:=<mm> on the api_server
# command in docker-compose.yml. Per-call, MoveToPixelIn.standoff_mm wins over both.
#
# Negative restores the older behaviour: travel at whatever height the tool is already at,
# and refuse the move if that is below the work plane.
TRAVEL_STANDOFF_MM = 80.0

# Z moves smaller than this are dropped rather than sent as their own leg. /move_to_pose
# on a zero-length segment is wasted planner time at best, and LIN mode rejects it
# outright (see DATA_ACQUIS_MOTION_MODE).
Z_EPSILON_MM = 0.5

# Orientation used for pixel-targeted moves, as a pendant rotation vector (rx, ry, rz).
# Empty means "keep the tool's current orientation", which is the safe default: the
# operator jogs the wrist to a sensible pose once, and clicking a pixel then only changes
# position. A hardcoded value here would be a guess about tool geometry that could command
# a large, unexpected wrist reconfiguration on the first click.
DEFAULT_APPROACH_ROTVEC: List[float] = []


def _now() -> float:
    return time.time()


### --------------------------------------------------------------------------

### pendant <-> ROS pose conversion (stdlib only, no numpy/scipy/tf_transformations)

### All quaternions are (x, y, z, w), matching geometry_msgs/Quaternion field order.

### --------------------------------------------------------------------------

def rotvec_to_quat(rx: float, ry: float, rz: float) -> Tuple[float, float, float, float]:
    """UR pendant RX/RY/RZ (rotation vector / axis-angle, radians) -> quaternion."""
    theta = math.sqrt(rx * rx + ry * ry + rz * rz)
    if theta < 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    s = math.sin(theta * 0.5) / theta
    return (rx * s, ry * s, rz * s, math.cos(theta * 0.5))


def quat_to_rotvec(q) -> Tuple[float, float, float]:
    """Quaternion -> UR-style rotation vector (radians)."""
    x, y, z, w = quat_normalize(q)
    if w < 0.0:  # shortest rotation
        x, y, z, w = -x, -y, -z, -w
    vnorm = math.sqrt(x * x + y * y + z * z)
    if vnorm < 1e-9:
        return (0.0, 0.0, 0.0)
    theta = 2.0 * math.atan2(vnorm, w)
    k = theta / vnorm
    return (x * k, y * k, z * k)


def quat_multiply(a, b):
    """Hamilton product a (x) b."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_normalize(q):
    x, y, z, w = q
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return (0.0, 0.0, 0.0, 1.0)
    return (x / n, y / n, z / n, w / n)


def quat_rotate(q, v):
    """Rotate vector v by quaternion q."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + (qy * tz - qz * ty),
        vy + qw * ty + (qz * tx - qx * tz),
        vz + qw * tz + (qx * ty - qy * tx),
    )


def quat_from_euler(roll: float, pitch: float, yaw: float):
    """Must stay bit-for-bit equivalent to ur_mover.quat_from_euler — that node is
    what actually consumes the RPY we send, so the round-trip check below is only
    meaningful if both use the same convention."""
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
        cr * cp * cy + sr * sp * sy,
    )


def quat_to_rpy(q) -> Tuple[float, float, float]:
    """Inverse of quat_from_euler. Matches tf2_echo's RPY output and main.py's
    matrix_to_rpy(), i.e. extrinsic XYZ: R = Rz(yaw) * Ry(pitch) * Rx(roll)."""
    x, y, z, w = quat_normalize(q)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return (roll, pitch, yaw)


def quat_angle_between(a, b) -> float:
    """Absolute rotation angle between two quaternions, radians."""
    ax, ay, az, aw = quat_normalize(a)
    bx, by, bz, bw = quat_normalize(b)
    dot = abs(ax * bx + ay * by + az * bz + aw * bw)
    return 2.0 * math.acos(max(-1.0, min(1.0, dot)))


def pendant_to_tool0(x_mm, y_mm, z_mm, rx, ry, rz, tool_z: float = TOOL_Z_OFFSET):
    """DEPRECATED, NOT ON THE SEND PATH. Kept only for offline debugging.

    Pendant Base-feature TCP pose -> (position_m, quaternion) of tool0 expressed in
    base_link, i.e. it applies the base->base_link flip AND the TCP->flange offset.
    ur_mover already does both, so calling this before /move_to_pose double-converts:
    the target gets mirrored across the base and pushed ~tool_z along the tool axis.
    Use pendant_to_pose_frame() instead."""
    q_base = rotvec_to_quat(rx, ry, rz)
    p = (-x_mm / 1000.0, -y_mm / 1000.0, z_mm / 1000.0)
    q = quat_normalize(quat_multiply(Q_BASE_TO_BASELINK, q_base))
    ox, oy, oz = quat_rotate(q, (0.0, 0.0, -tool_z))
    return (p[0] + ox, p[1] + oy, p[2] + oz), q


def pendant_to_pose_frame(x_mm, y_mm, z_mm, rx, ry, rz):
    """Pendant Base-feature TCP pose -> (position_m, quaternion), same frame.
    """
    q = rotvec_to_quat(rx, ry, rz)
    return (x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0), q


def tool0_to_pendant(position, q_tool0, tool_z: float = TOOL_Z_OFFSET):
    """tool0 pose *in the pendant's frame* -> the numbers the pendant shows.
    """
    q = quat_normalize(q_tool0)
    ox, oy, oz = quat_rotate(q, (0.0, 0.0, tool_z))
    rx, ry, rz = quat_to_rotvec(q)
    return {
        'x_mm': (position[0] + ox) * 1000.0,
        'y_mm': (position[1] + oy) * 1000.0,
        'z_mm': (position[2] + oz) * 1000.0,
        'rx_rad': rx,
        'ry_rad': ry,
        'rz_rad': rz,
    }


def align_rotvec_to_surface(rx: float, ry: float, rz: float) -> Tuple[float, float, float]:
    """Zero the RZ component of a pendant rotation vector, leaving RX/RY alone.
    """
    return rx, ry, 0.0


def rotvec_tool_down(yaw: float) -> Tuple[float, float, float]:
    """Pendant rotation vector for a tool pointing exactly straight down, yawed by `yaw`.

    This is the "pick the full target orientation" that align_rotvec_to_surface's
    docstring asks for, and it is exact where that one is only approximate.

    A rotation of pi about the horizontal axis (cos(phi), sin(phi), 0) is
        R = 2*n*n^T - I = [[cos2phi,  sin2phi, 0],
                           [sin2phi, -cos2phi, 0],
                           [0,        0,      -1]]
    so it sends the tool's +Z to (0, 0, -1) — dead vertical, for any phi — and its +X to
    (cos2phi, sin2phi, 0). The yaw of the tool's X axis is therefore 2*phi, and asking for
    yaw means setting phi = yaw/2. Length is exactly pi, so unlike zeroing RZ there is no
    residual tilt.

    `yaw` is measured in the same frame the pendant millimetres are in (pose_frame).
    """
    half = 0.5 * yaw
    return math.pi * math.cos(half), math.pi * math.sin(half), 0.0


def nearest_equivalent_yaw(yaw: float, reference: float) -> float:
    """Return yaw or yaw+pi, whichever is closer to `reference`.

    A parallel gripper's jaws are symmetric: closing along yaw and along yaw+pi is the
    same physical grip. Picking the nearer one keeps the wrist from taking a pointless
    half-turn — which on a UR is not just slow but a real way to hit a joint limit or
    wrap the tool cabling.
    """
    best, best_err = yaw, abs(math.atan2(math.sin(yaw - reference), math.cos(yaw - reference)))
    alt = yaw + math.pi
    alt_err = abs(math.atan2(math.sin(alt - reference), math.cos(alt - reference)))
    return alt if alt_err < best_err else best


def yaw_of_rotvec(rx: float, ry: float, rz: float) -> float:
    """Yaw of the tool's +X axis in the base frame, for a pendant rotation vector."""
    q = rotvec_to_quat(rx, ry, rz)
    x_axis = quat_rotate(q, (1.0, 0.0, 0.0))
    return math.atan2(x_axis[1], x_axis[0])


def normalize_waypoint(raw: Dict) -> Dict:
    """Canonical waypoint form is x_mm/y_mm/z_mm + rx_rad/ry_rad/rz_rad.

    The old keys were roll_rad/pitch_rad/yaw_rad, which was actively misleading —
    those values were never Euler angles, and the wrong name is exactly why they got
    fed into a Euler-based API unconverted. Legacy keys are still read so tasks.json
    files written before this fix keep working; they are rewritten to the new names
    the next time the task is saved."""
    def pick(*keys, default=0.0):
        for k in keys:
            v = raw.get(k)
            if v is not None:
                return float(v)
        return default

    wp = {
        'x_mm': pick('x_mm'),
        'y_mm': pick('y_mm'),
        'z_mm': pick('z_mm'),
        'rx_rad': pick('rx_rad', 'roll_rad'),
        'ry_rad': pick('ry_rad', 'pitch_rad'),
        'rz_rad': pick('rz_rad', 'yaw_rad'),
    }
    gripper = str(raw.get('gripper') or 'none').strip().lower()
    wp['gripper'] = gripper if gripper in GRIPPER_ACTIONS else 'none'
    if raw.get('label'):
        wp['label'] = raw['label']
    return wp


class ApiServerNode(Node):
    """ROS node backing the data-acquisition web GUI."""

    def __init__(self, camera_topics: Optional[Dict[str, str]] = None,
                 test_mode: bool = False):
        super().__init__('data_acquisition_api')
        self.test_mode = test_mode

        # Which streams the GUI offers. Declared before anything subscribes, because the
        # subscriptions below are built from it. `camera_topics` given by the caller is
        # only a seed for the parameter's default - the parameter is what is read back,
        # so `-p camera_topics:=[...]` always wins.
        default_entries = ([f'{name}={topic}' for name, topic in camera_topics.items()]
                           if camera_topics else _default_camera_topic_entries())
        self.declare_parameter('camera_topics', default_entries)
        resolved, bad_entries = _parse_camera_topics(
            self.get_parameter('camera_topics').value)
        for entry in bad_entries:
            self.get_logger().warn(
                f"Ignoring camera_topics entry {entry!r}: expected 'name=/topic'")
        if not resolved:
            self.get_logger().warn(
                'camera_topics resolved to nothing — the GUI will show no streams')
        self.camera_topics = resolved
        camera_topics = resolved

        os.makedirs(DATA_DIR, exist_ok=True)

        # The scene: last detection plus the operator's containers. Constructed before the
        # service clients because register_scene_interfaces() at the end of __init__ publishes
        # the persisted containers immediately, and that must not depend on anything the camera
        # has to be alive for.
        self.scene = SceneStore(SCENE_FILE, INSTRUMENT_NAMES_FILE)

        # tool_z_offset is overridable without an edit+rebuild since the TCP changes
        # with the end effector; it only affects displayed/derived numbers now.
        self.declare_parameter('tool_z_offset', TOOL_Z_OFFSET)
        # pose_frame is the frame the incoming waypoints are expressed in and the
        # frame /move_to_pose requests are sent in. It must match ur_mover's own
        # pose_frame parameter or poses are sent in one frame and read in another.
        self.declare_parameter('pose_frame', DEFAULT_POSE_FRAME)
        self.declare_parameter(
            'motion_mode',
            os.environ.get('DATA_ACQUIS_MOTION_MODE', '').strip() or DEFAULT_MOTION_MODE)
        # base_frame is a *different* thing: the ROS planning frame. Do not
        # conflate it with pose_frame.
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('ee_link', 'tool0')
        # Wrist orientation for pixel-targeted moves. See the constant for why this
        # defaults to "keep the current orientation". There is no standoff-height
        # parameter: a pixel-targeted move travels at whatever height the tool is already
        # at (see move_to_pixel).
        self.declare_parameter('approach_rotvec', DEFAULT_APPROACH_ROTVEC)
        # Mounting offset between the tool's +X axis and the direction the gripper jaws
        # actually close along. The detector reports where the jaws should close; the
        # wrist is commanded in tool-X. If the Hand-E is bolted on rotated 90 deg, set
        # this to 1.5708 — see GRASP_YAW_OFFSET_RAD for how to find the right value.
        self.declare_parameter('grasp_yaw_offset_rad', GRASP_YAW_OFFSET_RAD)
        self.declare_parameter('travel_standoff_mm', TRAVEL_STANDOFF_MM)
        # Absolute heights for voice-commanded chains; see the constants for why they are
        # absolute and why the grasp height must match the camera's plane_z.
        self.declare_parameter('task_travel_z_mm', TASK_TRAVEL_Z_MM)
        self.declare_parameter('task_grasp_z_mm', TASK_GRASP_Z_MM)
        self.tool_z_offset = float(self.get_parameter('tool_z_offset').value)
        self.pose_frame = str(self.get_parameter('pose_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.ee_link = str(self.get_parameter('ee_link').value)

        approach_rotvec = list(self.get_parameter('approach_rotvec').value or [])
        if approach_rotvec and len(approach_rotvec) != 3:
            self.get_logger().warn(
                f'approach_rotvec must have 3 elements, got {len(approach_rotvec)} - '
                f'ignoring it and keeping the current tool orientation instead')
            approach_rotvec = []
        self.approach_rotvec = [float(v) for v in approach_rotvec]
        self.grasp_yaw_offset = float(self.get_parameter('grasp_yaw_offset_rad').value)
        self.travel_standoff_mm = float(self.get_parameter('travel_standoff_mm').value)
        self.task_travel_z_mm = float(self.get_parameter('task_travel_z_mm').value)
        self.task_grasp_z_mm = float(self.get_parameter('task_grasp_z_mm').value)
        if self.task_travel_z_mm <= self.task_grasp_z_mm:
            raise ValueError(
                f'task_travel_z_mm ({self.task_travel_z_mm}) must be above task_grasp_z_mm '
                f'({self.task_grasp_z_mm}) - a travel plane at or below the work surface would '
                f'drag the tool across the table on every carry')

        motion_mode = str(self.get_parameter('motion_mode').value).strip().upper()
        if motion_mode not in MOTION_MODES:
            self.get_logger().warn(
                f"unknown motion_mode '{motion_mode}' - falling back to "
                f"{DEFAULT_MOTION_MODE}. Valid: {sorted(MOTION_MODES)}")
            motion_mode = DEFAULT_MOTION_MODE
        self.motion_mode = motion_mode

        self.recording = False
        self.recording_started_at: Optional[float] = None

        self.current_stage: Optional[str] = None
        self.stage_log: List[Dict] = []
        self.known_stage_labels: List[str] = []

        self.lock = Lock()
        self.last_messages: Dict[str, Optional[dict]] = {
            'spacenav': None, 'servo': None, 'joints': None,
        }
        self.camera_frames: Dict[str, bytes] = {}
        self.camera_frame_ts: Dict[str, float] = {}

        self.topics_select_pub = self.create_publisher(String, '/recording_topics_select', 10)
        self.task_select_pub = self.create_publisher(String, '/recording_task_select', 10)
        self.stage_pub = self.create_publisher(String, '/recording_stage', STAGE_QOS)
        self.selected_topics: List[str] = list(DEFAULT_RECORD_TOPICS)
        self.current_task_name: Optional[str] = None
        self.known_topics: Dict[str, List[str]] = {}
        # Task-specific Cartesian waypoints for "Follow Trajectory" — same
        # load/save lifecycle as selected_topics/known_stage_labels (see
        # apply_task/save_task).
        self.waypoints: List[Dict] = []

        # tf listener so the GUI can show the live tool0 pose *and* its
        # pendant-equivalent readout. This is what makes the zero-motion self-test
        # possible: convert the pendant numbers, compare against tf, and only then
        # send a move.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Per-topic publish-rate monitoring, live only while a recording runs (see
        # _attach_rate_monitors). All three dicts are keyed by topic name and guarded by
        # self.lock, because the arrival callbacks run on the executor thread while the
        # HTTP thread reads them for /api/status.
        self.rate_subs: Dict[str, object] = {}
        self.rate_samples: Dict[str, Deque[float]] = {}
        self.rate_baseline: Dict[str, float] = {}
        self.rate_monitor_started: Dict[str, float] = {}
        # Non-None only while monitors are up; set to the topic that could not be
        # resolved to a message type, so /api/status can say 'unknown' instead of
        # crying wolf with a red 'dead' outline.
        self.rate_unresolved: Dict[str, str] = {}
        self.create_timer(RATE_MONITOR_RETRY_S, self._rate_monitor_retry)

        self.create_subscription(
            String, '/recording_status', self._recording_status_cb, STATUS_QOS)

        self.create_subscription(TwistStamped, '/spacenav/twist_stamped', self._spacenav_cb, 10)
        self.create_subscription(TwistStamped, '/servo_node/delta_twist_cmds', self._servo_cb, 10)
        self.create_subscription(JointState, '/joint_states', self._joints_cb, 10)

        for name, topic in camera_topics.items():
            self.create_subscription(
                CompressedImage, topic,
                lambda msg, cam=name: self._camera_cb(cam, msg), CAMERA_QOS)

        self.start_rec_client = self.create_client(Trigger, 'start_recording')
        self.stop_rec_client = self.create_client(Trigger, 'stop_recording')

        # moveit_services' ur_mover.py owns all Servo pause/controller-swap
        # arbitration and MoveGroup planning/execution around a planned move (see
        # modules/moveit_services/ur_mover.py) — this backend just calls its
        # /move_joints and /move_to_pose services and no longer talks to
        # controller_manager or /servo_node directly.
        self.move_joints_client = make_client(self, MoveJoints, '/move_joints')
        self.move_to_pose_client = make_client(self, MoveToPose, '/move_to_pose')

        # cirlog_camera/pixel_to_base_node — turns a pixel in the CirLog image into a
        # point on the work plane. Runs in the cirlog-camera container, reachable over the
        # shared ROS_DOMAIN_ID.
        self.pixel_to_base_client = make_client(self, PixelToBase, '/cirlog/pixel_to_base')
        # Read-only peek at pixel_to_base_node's plane_z, so the GUI can seed its control
        # from the deployed value. Cached after the first success: it is launch config and
        # does not change while the node runs.
        self.plane_z_param_client = make_client(
            self, GetParameters, f'{PIXEL_TO_BASE_NODE}/get_parameters')
        self._plane_z_default: Optional[float] = None

        # cirlog_camera/instrument_detection_node — drives the camera's own instrument
        # detector. Separate from grasp detection on purpose: this says *where the
        # objects are*, grasp_transformer says *how to pick one up*.
        self.start_detection_client = make_client(
            self, StartInstrumentDetection, '/cirlog/start_instrument_detection')
        self.get_detections_client = make_client(
            self, GetInstrumentDetections, '/cirlog/get_instrument_detections')
        self.stop_detection_client = make_client(
            self, StopInstrumentDetection, '/cirlog/stop_instrument_detection')

        # grasp_transformer_ros — takes its own picture off the CirLog topic, so the GUI
        # sends only a search region, never an image. Runs in the grasp-transformer
        # container; see modules/grasp_transformer/ROS.md.
        self.detect_grasp_client = make_client(
            self, DetectGrasp, '/grasp_transformer/detect_grasp')

        # robotiq_hand_e_gripper_driver's RtuNodeSrv (see modules/robotiq_hand_e_gripper) —
        # runs in its own container/domain-mate, not launched by this node.
        self.gripper_command_client = make_client(
            self, GripperOutputSrv, 'Robotiq2FGripperRobotOutputSrv')
        self.gripper_status_client = make_client(
            self, GripperInputSrv, 'Robotiq2FGripperRobotInputSrv')
        self.moving = False

        # --- software stop (see stop_robot) ---
        self.halted = False
        self.paused: Optional[Dict] = None          # the step a voice chain is waiting at
        self._stop_epoch = 0                        # +1 per stop; how a leg knows it was cut short
        self._resume_decision: Optional[str] = None  # 'go' | 'cancel' for a waiting chain
        self._resume_cv = threading.Condition(self.lock)
        self._chain_active = False
        self._gripper_active = False
        # When this process last stopped / released the robot, for ignoring /ur_mover/halted
        # messages that were already in flight at the time (see _halted_cb).
        self._stopped_at = float('-inf')
        self._released_at = float('-inf')
        self.stop_motion_client = make_client(self, Trigger, '/stop_motion')
        self.resume_motion_client = make_client(self, Trigger, '/resume_motion')
        if ROBOT_ENABLED:
            self.create_subscription(Bool, '/ur_mover/halted', self._halted_cb, STATUS_QOS)

        # /scene/get_scene + latched /scene/state, so a motion node can read the scene over ROS
        # instead of going through this node's HTTP API. Read-only by design - see scene_ros.py.
        self.scene_ros = register_scene_interfaces(
            self, self.scene, self.refresh_scene, lambda: self.pose_frame)

        if test_mode:
            self.test_pub = self.create_publisher(TwistStamped, '/spacenav/twist_stamped', 10)
            self.create_timer(0.1, self._publish_test_data)
            self.create_timer(0.5, self._publish_test_frames)
            self.get_logger().info('Test mode: publishing fake spacenav/camera data')

        self.get_logger().info(
            f'Data acquisition backend initialized '
            f'(pose_frame={self.pose_frame}, ee_link={self.ee_link}, '
            f'motion_mode={self.motion_mode}, '
            f'tool_z_offset={self.tool_z_offset:.4f} m [display only])')
        self.get_logger().info(
            "Verify frame agreement: 'ros2 param get /ur_mover pose_frame' must "
            f"print '{self.pose_frame}'")

    # --- Subscriptions ---

    def _recording_status_cb(self, msg: String):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error(f'Invalid recording status payload: {msg.data}')
            return
        with self.lock:
            was_recording = self.recording
            self.recording = bool(payload.get('recording', False))
            self.recording_started_at = payload.get('started_at')
            started = self.recording and not was_recording
            stopped = was_recording and not self.recording
            if self.recording and not was_recording:
                # New recording started (by this client or any other) — clear
                # markers from whatever the previous recording was. The vocabulary
                # itself (known_stage_labels) is not touched here.
                self.current_stage = None
                self.stage_log = []
                # Recreate the publisher so its transient-local DDS history starts
                # empty. Otherwise the *previous* recording's stage presses would
                # still sit in STAGE_QOS's cache and get replayed, all at once, to
                # this new recording's `ros2 bag record` subscriber the moment it
                # matches — landing in the new bag as spurious stage markers within
                # microseconds of its start, indistinguishable from real presses.
                self.destroy_publisher(self.stage_pub)
                self.stage_pub = self.create_publisher(String, '/recording_stage', STAGE_QOS)

        # Outside the lock: both helpers take it themselves, and creating/destroying
        # subscriptions is not something to do while holding a lock the arrival
        # callbacks also want.
        if started:
            self._attach_rate_monitors()
        elif stopped:
            self._detach_rate_monitors()

    # --- Per-topic rate monitoring ---

    def _attach_rate_monitors(self):
        """Subscribe to every selected topic purely to count messages, so the GUI can
        show the operator whether each recorded topic is actually delivering data.

        Subscriptions are `raw=True`: the payload is never deserialised, only its arrival
        time is kept, which is what makes it affordable to sit on several compressed
        camera streams at once. This measures *data flowing on the topic*, which is a
        proxy for "rosbag is capturing it" and not a direct observation of the bag —
        a topic reading 0 Hz here is certainly not being recorded, while a healthy rate
        means rosbag's own subscriber sees the same publisher this one does.

        Safe to call repeatedly: topics already monitored are left untouched, which is
        what makes _rate_monitor_retry a plain re-invocation.
        """
        with self.lock:
            if not self.recording:
                return
            # Topics whose type could not be imported are skipped for good, not retried:
            # a missing message package will not appear mid-recording, and retrying would
            # re-log the same warning every RATE_MONITOR_RETRY_S seconds for the whole run.
            already = set(self.rate_subs) | set(self.rate_unresolved)
            wanted = [t for t in self.selected_topics if t not in already]
        if not wanted:
            return

        types_by_topic = dict(self.get_topic_names_and_types())
        now = _now()
        for topic in wanted:
            types = types_by_topic.get(topic) or []
            if not types:
                # No publisher yet — leave it unmonitored; it reads as 0 Hz / dead,
                # which is exactly right, and the retry timer picks it up if a node
                # comes up later.
                continue
            try:
                msg_type = get_message(types[0])
            except (ImportError, AttributeError, ValueError) as exc:
                # Type from a package this container doesn't have installed. Nothing to
                # subscribe with, so record why and report 'unknown' rather than 'dead'.
                with self.lock:
                    self.rate_unresolved[topic] = types[0]
                self.get_logger().warn(
                    f'Cannot monitor rate of {topic}: message type {types[0]} '
                    f'is not available here ({exc})')
                continue

            samples: Deque[float] = deque(maxlen=RATE_SAMPLE_CAP)
            try:
                sub = self.create_subscription(
                    msg_type, topic,
                    lambda _msg, buf=samples: buf.append(_now()),
                    MONITOR_QOS, raw=True)
            except Exception as exc:  # noqa: BLE001 - never let monitoring break recording
                self.get_logger().warn(f'Cannot monitor rate of {topic}: {exc}')
                continue
            with self.lock:
                self.rate_subs[topic] = sub
                self.rate_samples[topic] = samples
                self.rate_monitor_started[topic] = now
                self.rate_unresolved.pop(topic, None)

    def _detach_rate_monitors(self):
        """Tear every monitor down — called on recording stop so an idle GUI costs no
        DDS traffic at all."""
        with self.lock:
            subs = list(self.rate_subs.values())
            self.rate_subs.clear()
            self.rate_samples.clear()
            self.rate_baseline.clear()
            self.rate_monitor_started.clear()
            self.rate_unresolved.clear()
        for sub in subs:
            try:
                self.destroy_subscription(sub)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'Failed to destroy a rate monitor: {exc}')

    def _rate_monitor_retry(self):
        """Timer: pick up selected topics whose publisher (or type) only showed up after
        the recording started, and drop monitors for topics no longer selected."""
        with self.lock:
            if not self.recording:
                return
            stale = [t for t in self.rate_subs if t not in set(self.selected_topics)]
            subs = [self.rate_subs.pop(t) for t in stale]
            for topic in stale:
                self.rate_samples.pop(topic, None)
                self.rate_baseline.pop(topic, None)
                self.rate_monitor_started.pop(topic, None)
        for sub in subs:
            try:
                self.destroy_subscription(sub)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'Failed to destroy a rate monitor: {exc}')
        self._attach_rate_monitors()

    def topic_rates(self) -> Dict[str, dict]:
        """Current publish rate and health of each selected topic. Empty when not
        recording (no monitors are up then).

        The rate is the mean inter-arrival rate over the retained samples,
        (n - 1) / (t_last - t_first), not a count-over-window average. Counting has two
        failure modes this avoids: it silently saturates at RATE_SAMPLE_CAP/window (so a
        125 Hz topic would report 60 Hz), and its ±1-sample quantisation at low rates is
        large enough — ±20% on a 0.5 Hz stream — to inflate the baseline past the point
        where a genuine halving of the rate still registers as 'low'.

        Silence is folded in separately: once a topic has been quiet for longer than a
        couple of its own periods, the gap is added to the span so the displayed rate
        decays instead of freezing at whatever it was doing the moment it died.
        """
        now = _now()
        cutoff = now - RATE_WINDOW_S
        out: Dict[str, dict] = {}
        with self.lock:
            if not self.recording:
                return out
            topics = list(self.selected_topics)
            # Prune and count under the lock: /api/status is a sync FastAPI handler, so
            # two concurrent polls would otherwise both popleft from the same deque.
            # (The arrival callbacks only ever append, and append is atomic, so they
            # never need the lock themselves.)
            spans = {}
            for topic in topics:
                buf = self.rate_samples.get(topic)
                if buf is None:
                    continue
                # Never prune below two samples: a topic slower than the window would
                # otherwise be left with nothing to measure and read as dead.
                while len(buf) > 2 and buf[0] < cutoff:
                    buf.popleft()
                spans[topic] = (len(buf), buf[0], buf[-1]) if buf else (0, 0.0, 0.0)
            started = dict(self.rate_monitor_started)
            unresolved = dict(self.rate_unresolved)
            baselines = dict(self.rate_baseline)
            monitored = set(self.rate_subs)

        new_baselines: Dict[str, float] = {}
        for topic in topics:
            if topic in unresolved:
                out[topic] = {
                    'hz': None, 'baseline_hz': None, 'status': 'unknown', 'monitored': False,
                    'detail': f'message type {unresolved[topic]} unavailable here',
                }
                continue
            if topic not in monitored:
                out[topic] = {
                    'hz': 0.0, 'baseline_hz': None, 'status': 'dead',
                    'monitored': False, 'detail': 'no publisher on this topic',
                }
                continue

            age = now - started.get(topic, now)
            n, first, last = spans.get(topic, (0, 0.0, 0.0))
            gap = now - last if n else age
            if n >= 2 and last > first:
                period = (last - first) / (n - 1)
                # Fold the silence in only once it exceeds a couple of periods, so
                # ordinary jitter doesn't drag a healthy rate down every poll.
                elapsed = (last - first) + gap if gap > 2 * period else (last - first)
                hz = (n - 1) / elapsed
                dead = gap > max(RATE_WINDOW_S, RATE_DEAD_PERIODS * period)
            else:
                # Zero or one message ever seen on this topic.
                hz = 0.0
                dead = True

            baseline = baselines.get(topic)
            if (not dead and age >= RATE_BASELINE_MIN_AGE_S
                    and (baseline is None or hz > baseline)):
                baseline = hz
                new_baselines[topic] = hz

            if dead:
                hz = 0.0
                status = 'dead'
            elif baseline and hz < RATE_LOW_FRACTION * baseline:
                status = 'low'
            else:
                status = 'ok'
            out[topic] = {
                'hz': round(hz, 2),
                'baseline_hz': round(baseline, 2) if baseline else None,
                'status': status,
                'monitored': True,
                'detail': None,
            }

        if new_baselines:
            with self.lock:
                self.rate_baseline.update(new_baselines)
        return out

    def _spacenav_cb(self, msg: TwistStamped):
        with self.lock:
            self.last_messages['spacenav'] = {
                'linear': [msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z],
                'angular': [msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z],
                'timestamp': _now(),
            }

    def _servo_cb(self, msg: TwistStamped):
        with self.lock:
            self.last_messages['servo'] = {
                'linear': [msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z],
                'angular': [msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z],
                'timestamp': _now(),
            }

    def _joints_cb(self, msg: JointState):
        with self.lock:
            if msg.name:
                pos = msg.position[:6] if len(msg.position) >= 6 else msg.position
                vel = msg.velocity[:6] if len(msg.velocity) >= 6 else msg.velocity
                self.last_messages['joints'] = {
                    'names': list(msg.name[:6]),
                    'position': [float(p) for p in pos],
                    'velocity': [float(v) for v in vel],
                    'timestamp': _now(),
                }

    def _camera_cb(self, camera_name: str, msg: CompressedImage):
        with self.lock:
            self.camera_frames[camera_name] = bytes(msg.data)
            self.camera_frame_ts[camera_name] = _now()

    # --- Test-mode fakes ---

    def _publish_test_data(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        t = time.time()
        msg.twist.linear.x = 0.1 * (t % 2) - 0.1
        msg.twist.linear.y = 0.1 * (t % 3) - 0.1
        msg.twist.linear.z = 0.1 * (t % 5) - 0.1
        msg.twist.angular.z = 0.2 * (t % 4) - 0.1
        self.test_pub.publish(msg)
        with self.lock:
            self.last_messages['joints'] = {
                'names': ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'],
                'position': [0.1 * ((t + i) % 6) - 0.3 for i in range(6)],
                'velocity': [0.0 for _ in range(6)],
                'timestamp': _now(),
            }

    def _publish_test_frames(self):
        try:
            import numpy as np
            import cv2
        except ImportError:
            return
        for name in self.camera_topics:
            t = time.time()
            img = np.full((240, 320, 3), 40, dtype=np.uint8)
            cv2.putText(img, name, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
            cv2.putText(img, datetime.fromtimestamp(t).strftime('%H:%M:%S'),
                        (10, 220), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 217, 255), 2)
            ok, buf = cv2.imencode('.jpg', img)
            if ok:
                with self.lock:
                    self.camera_frames[name] = buf.tobytes()
                    self.camera_frame_ts[name] = _now()

    # --- Topic discovery / selection ---

    def get_available_topics(self) -> List[dict]:
        live = {
            name: types for name, types in self.get_topic_names_and_types()
            if name not in TOPIC_DENYLIST
        }
        self.known_topics.update(live)
        return sorted(
            (
                {
                    'name': name,
                    'types': types,
                    'default': name in DEFAULT_RECORD_TOPICS,
                    'live': name in live,
                }
                for name, types in self.known_topics.items()
            ),
            key=lambda t: t['name'],
        )

    def set_selected_topics(self, topics: List[str]):
        self.selected_topics = list(topics)
        self.topics_select_pub.publish(String(data=json.dumps(self.selected_topics)))

    def set_waypoints(self, waypoints: List[Dict]):
        self.waypoints = [normalize_waypoint(w) for w in waypoints]

    def _set_current_task(self, task_name: Optional[str]):
        self.current_task_name = task_name
        self.task_select_pub.publish(String(data=task_name or ''))

    # --- Stage markers ---

    def select_stage(self, stage: str) -> Dict:
        """Select the currently active stage — only valid while recording (only
        time anything is subscribed to capture it into the bag), and only for one
        of the predefined known_stage_labels. Deliberately not free text: a stage
        transition is a single choice among a task's fixed vocabulary (radio-button
        semantics), not an arbitrary label typed on the spot."""
        stage = stage.strip()
        if stage not in self.known_stage_labels:
            raise ValueError(f"Unknown stage '{stage}' — add it to the predefined stages first")

        entry = {'stage': stage, 'timestamp': _now()}
        self.current_stage = stage
        self.stage_log.append(entry)

        self.stage_pub.publish(String(data=stage))
        return entry

    def set_stage_labels(self, labels: List[str]):
        """Define the predefined stage vocabulary for a task. Callers must check
        recording state themselves before calling this (see post_stage_labels) —
        the vocabulary is meant to be fixed for the duration of a recording, only
        editable before it starts or after it stops."""
        seen = set()
        deduped = []
        for label in labels:
            label = label.strip()
            if label and label not in seen:
                seen.add(label)
                deduped.append(label)
        self.known_stage_labels = deduped

    # --- Pose introspection ---

    def current_tool0_pose(self, timeout: float = 2.0) -> Optional[Dict]:
        """Live pose_frame->ee_link from TF, plus its pendant-equivalent readout.

        Reads the pendant's own frame (pose_frame, normally `base`) directly, so the
        pendant comparison needs no manual 180 deg flip. Comparing
        'pendant_equivalent' against the teach pendant screen is the cheapest check
        that pose_frame and tool_z_offset are still right."""
        deadline = time.time() + timeout
        last_err = None
        while time.time() < deadline:
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.pose_frame, self.ee_link, rclpy.time.Time())
                t = tf.transform.translation
                r = tf.transform.rotation
                position = (t.x, t.y, t.z)
                quat = (r.x, r.y, r.z, r.w)
                roll, pitch, yaw = quat_to_rpy(quat)
                return {
                    'frame': f'{self.pose_frame} -> {self.ee_link}',
                    'pose_frame': self.pose_frame,
                    'position_m': {'x': position[0], 'y': position[1], 'z': position[2]},
                    'quaternion': {'x': quat[0], 'y': quat[1], 'z': quat[2], 'w': quat[3]},
                    'rpy_rad': {'roll': roll, 'pitch': pitch, 'yaw': yaw},
                    'pendant_equivalent': tool0_to_pendant(
                        position, quat, self.tool_z_offset),
                    'tool_z_offset_m': self.tool_z_offset,
                }
            except TransformException as e:
                last_err = e
                time.sleep(0.05)
        self.get_logger().warn(
            f'tf lookup {self.pose_frame}->{self.ee_link} failed: {last_err}')
        return None

    def convert_waypoint(self, waypoint: Dict) -> Dict:
        """Single place where a pendant waypoint becomes a MoveToPose request.

        Applies mm->m and rotvec->RPY only. The frame flip and the TCP offset are
        ur_mover's responsibility - doing them here as well double-converts.

        Returns the target plus how far the TCP has to travel, so the GUI can
        sanity-check the magnitude before anything moves. Raises ValueError if the
        orientation cannot survive the RPY round trip."""
        wp = normalize_waypoint(waypoint)
        (px, py, pz), q = pendant_to_pose_frame(
            wp['x_mm'], wp['y_mm'], wp['z_mm'],
            wp['rx_rad'], wp['ry_rad'], wp['rz_rad'],
        )
        roll, pitch, yaw = quat_to_rpy(q)

        err = quat_angle_between(q, quat_from_euler(roll, pitch, yaw))
        if err > RPY_ROUNDTRIP_TOL_RAD:
            raise ValueError(
                f'orientation cannot be expressed as RPY for this API '
                f'(round-trip error {math.degrees(err):.2f} deg, pitch '
                f'{math.degrees(pitch):.1f} deg - near gimbal lock). '
                f'Extend MoveToPose.srv with quaternion fields for this waypoint.')

        out = {
            'input': wp,
            'target': {
                'x': px, 'y': py, 'z': pz,
                'roll': roll, 'pitch': pitch, 'yaw': yaw,
                'quaternion': {'x': q[0], 'y': q[1], 'z': q[2], 'w': q[3]},
            },
            'frame': self.pose_frame,
            'rpy_roundtrip_error_rad': err,
        }

        current = self.current_tool0_pose(timeout=0.5)
        if current is not None:
            pe = current['pendant_equivalent']
            out['current'] = current
            out['distance_m'] = math.sqrt(
                (px - pe['x_mm'] / 1000.0) ** 2
                + (py - pe['y_mm'] / 1000.0) ** 2
                + (pz - pe['z_mm'] / 1000.0) ** 2)
        return out

    # --- Robot motion ---

    # --- Software stop -----------------------------------------------------------------
    #
    # "Stopp" / "weiter" / "abbrechen", from the voice client or the GUI. NOT a safety function:
    # it depends on the network, this process and ur_mover being alive, and it does not replace
    # the pendant e-stop or a protective stop.
    #
    # Halting: ur_mover cancels the in-flight MoveGroup goal and latches, refusing further goals
    # until resumed. Resuming: a voice chain waits at its pause gate and re-runs the interrupted
    # leg - targets are absolute poses, so re-sending continues from wherever the arm halted.
    # Every other kind of motion (click-to-move, Follow Trajectory, move to start) is cancelled
    # rather than paused.

    def _call_trigger(self, client, name: str, timeout: float = 2.0) -> Dict:
        if not client.service_is_ready():
            return {'success': False,
                    'message': f'/{name} is not available - is ur_mover running?'}
        result = _wait_for_future(self, client.call_async(Trigger.Request()), timeout=timeout)
        if result is None:
            return {'success': False, 'message': f'/{name} did not answer within {timeout:.0f} s'}
        return {'success': bool(result.success), 'message': result.message}

    def _halt_gripper(self) -> None:
        """Freeze the fingers mid-travel: r_gto=0, the Robotiq driver's own stop primitive."""
        if not self.gripper_command_client.service_is_ready():
            return
        request = GripperOutputSrv.Request()
        request.r_act = 1
        request.r_gto = 0
        self.gripper_command_client.call_async(request)

    def _halted_cb(self, msg: Bool) -> None:
        """Mirror ur_mover's latch, the source of truth for "is the arm halted".

        A True is adopted - it is how this process learns, after a restart, that the robot was
        stopped, or that someone called /stop_motion directly. A False only clears the stop when no
        chain is paused: a paused chain is released by continue/cancel alone, so the order in which
        ur_mover's False and a "cancel" arrive can never turn a cancel into a resume.

        Neither is adopted within STALE_HALT_MSG_S of this process's own opposite action. The topic
        and the service response are separate channels with no ordering between them, so the True
        from a stop can land after a quick "weiter" - and would put the robot back into STOP here
        while ur_mover itself is running.
        """
        now = time.monotonic()
        with self.lock:
            if msg.data and now - self._released_at < STALE_HALT_MSG_S:
                return
            if not msg.data and now - self._stopped_at < STALE_HALT_MSG_S:
                return
            if msg.data and not self.halted:
                self.halted = True
                self._stop_epoch += 1
                self._resume_decision = None
            elif not msg.data and self.halted and self.paused is None:
                self.halted = False

    def stop_robot(self) -> Dict:
        with self.lock:
            self.halted = True
            self._stop_epoch += 1
            self._resume_decision = None
            self._stopped_at = time.monotonic()
            gripper_active = self._gripper_active
            paused = self.paused
        # Outside the lock: ur_mover can take a moment, and nothing here may wait on self.moving.
        arm = self._call_trigger(self.stop_motion_client, 'stop_motion',
                                 timeout=STOP_MOTION_TIMEOUT_S)
        if gripper_active:
            # Only while the jaws are actually travelling. An idle closed gripper may be holding an
            # instrument, and whether r_gto=0 keeps its grip force is not something to find out on
            # a live one.
            self._halt_gripper()
        self.get_logger().warn(
            'STOP: arm ' + ('halted' if arm['success'] else f"NOT confirmed - {arm['message']}")
            + (', gripper halted' if gripper_active else ''))
        return {'halted': True, 'arm': arm, 'gripper_halted': gripper_active, 'paused': paused}

    def _release_stop(self, decision: str) -> Dict:
        # ur_mover FIRST, then wake the chain. The other order lets the chain re-send its leg while
        # ur_mover is still latched, which would reject it as an ordinary failure.
        arm = self._call_trigger(self.resume_motion_client, 'resume_motion')
        with self.lock:
            paused = self.paused
            self.halted = False
            self._released_at = time.monotonic()
            # Only left for a chain that is actually running: a stale 'cancel' would otherwise
            # abort the next chain at its very first step.
            self._resume_decision = decision if self._chain_active else None
            self._resume_cv.notify_all()
        self.get_logger().warn(
            f"{'CONTINUE' if decision == 'go' else 'CANCEL'}: stop cleared"
            + (f", paused chain at step {paused['step']}" if paused else ''))
        outcome_key = 'resumed' if decision == 'go' else 'cancelled'
        return {'halted': False, outcome_key: paused, 'arm': arm}

    def continue_robot(self) -> Dict:
        return self._release_stop('go')

    def cancel_robot(self) -> Dict:
        return self._release_stop('cancel')

    def _pause_gate(self, index: int, leg: Dict, total: int) -> str:
        """Decide, before each leg of a voice chain, whether it runs: 'go' or 'cancel'.

        Blocks while the robot is stopped. A cancel that arrived while the leg was still running
        is honoured BEFORE the not-halted shortcut - otherwise stop-then-cancel during one long
        move would come out of the gate as a resume.
        """
        with self.lock:
            if self._resume_decision == 'cancel':
                self._resume_decision = None
                return 'cancel'
            if not self.halted:
                self._resume_decision = None
                return 'go'
            self.paused = {'step': index + 1, 'total': total, 'label': leg.get('label', '')}
            while self.halted and self._resume_decision is None:
                self._resume_cv.wait(timeout=1.0)
            decision = self._resume_decision or 'go'
            self._resume_decision = None
            self.paused = None
            return decision

    def drive_to_start_position(self) -> Dict:
        """Send the robot to START_POSITION_JOINTS_DEG via moveit_services' /move_joints
        service (see modules/moveit_services/ur_mover.py). ur_mover.py plans the move
        through MoveGroup and handles all the Servo pause/controller-swap arbitration
        around it itself (pause Servo -> switch to passthrough_trajectory_controller
        -> plan+execute -> switch back to the jog controller -> unpause Servo), so
        this call is a single blocking service request — no controller_manager or
        Servo calls needed here anymore. Caller must check server-readiness first
        (see /api/robot/move_to_start) — this only guards against a second call
        overlapping with one already in flight."""
        with self.lock:
            if self.halted:
                raise RuntimeError(HALTED_MESSAGE)
            if self.moving:
                raise RuntimeError('Robot is already moving')
            self.moving = True
        try:
            request = MoveJoints.Request()
            (request.j1, request.j2, request.j3,
             request.j4, request.j5, request.j6) = (
                math.radians(deg) for deg in START_POSITION_JOINTS_DEG)
            request.relative = False
            request.mode = 'PTP'

            future = self.move_joints_client.call_async(request)
            result = _wait_for_future(self, future, timeout=MOVE_TIMEOUT_S)
            if result is None:
                raise TimeoutError('move_joints call timed out')

            message = result.message or ('OK' if result.success else 'move_joints failed')
            return {'success': result.success, 'message': message}
        finally:
            with self.lock:
                self.moving = False

    def _move_to_pose(self, waypoint: Dict) -> Dict:
        """One absolute move to a waypoint's pose, via ur_mover's /move_to_pose.
        Same controller/Servo arbitration as /move_joints (see
        drive_to_start_position) — handled entirely inside ur_mover.py.

        The waypoint is a pendant TCP reading and is sent as such: only mm->m and
        rotvec->RPY are applied here (see convert_waypoint). ur_mover converts
        base->base_link and TCP->tool0 on the far side.

        Planner comes from the motion_mode parameter, default PTP. PTP resolves IK
        once, seeded from the current robot state, so the arm configuration is
        repeatable. Set motion_mode:=LIN for a guaranteed straight-line path — note
        LIN rejects degenerate/zero-length segments, so a waypoint list containing
        repeats will fail on the repeat. Avoid OMPL for small Cartesian steps: it
        samples IK at random and can plan a full arm reconfiguration."""
        converted = self.convert_waypoint(waypoint)
        target = converted['target']

        request = MoveToPose.Request()
        request.x = target['x']
        request.y = target['y']
        request.z = target['z']
        request.roll = target['roll']
        request.pitch = target['pitch']
        request.yaw = target['yaw']
        request.relative = False
        request.mode = self.motion_mode

        self.get_logger().info(
            f'move_to_pose [{self.motion_mode}]: pendant '
            f"({converted['input']['x_mm']:.1f}, {converted['input']['y_mm']:.1f}, "
            f"{converted['input']['z_mm']:.1f}) mm / rotvec "
            f"({converted['input']['rx_rad']:.4f}, {converted['input']['ry_rad']:.4f}, "
            f"{converted['input']['rz_rad']:.4f}) -> TCP in {self.pose_frame} "
            f"({request.x:.4f}, {request.y:.4f}, {request.z:.4f}) m / rpy "
            f"({request.roll:.4f}, {request.pitch:.4f}, {request.yaw:.4f})"
            + (f", {converted['distance_m']:.3f} m from current TCP"
               if 'distance_m' in converted else ''))

        epoch = self._stop_epoch
        future = self.move_to_pose_client.call_async(request)
        result = _wait_for_future(self, future, timeout=MOVE_TIMEOUT_S)
        if result is None:
            raise TimeoutError('move_to_pose call timed out')

        message = result.message or ('OK' if result.success else 'move_to_pose failed')
        # A move that fails after a stop was issued DURING it was interrupted, not failed - the
        # pause gate re-runs it on "weiter". Judged by the epoch, not by reading self.halted
        # afterwards: a quick "weiter" could otherwise land first and make a stopped move look
        # like a planning failure.
        interrupted = not result.success and self._stop_epoch != epoch
        return {'success': result.success, 'message': message, 'interrupted': interrupted}

    def _set_gripper(self, action: str) -> Dict:
        """Fire a Robotiq position command for a waypoint's 'pick'/'place' action
        and wait for the driver to report the fingers stopped (either fully
        travelled or halted on an object) before returning — so the next
        waypoint's move doesn't start before the gripper has physically finished.
        A no-op for 'none'.

        A stop issued while the jaws are travelling freezes them (see stop_robot) and ends this
        call early with `interrupted: True`, so a paused chain re-runs the gripper step on resume.
        A stop that was already in force when the call started does not: that is "Greifer auf"
        while stopped, which is allowed."""
        if action not in ('pick', 'place'):
            return {'success': True, 'message': 'no gripper action'}

        if not self.gripper_command_client.service_is_ready():
            return {'success': False, 'message': 'gripper command service not available'}

        epoch = self._stop_epoch

        def stopped() -> bool:
            return self._stop_epoch != epoch

        def interrupted() -> Dict:
            return {'success': False, 'interrupted': True,
                    'message': f'gripper {action} halted by stop'}

        with self.lock:
            self._gripper_active = True
        try:
            status = self._poll_gripper_status(timeout=2.0, until=lambda s: True)
            if status is not None:
                if action == 'pick' and status.g_po >= 230:
                    return {'success': True, 'message': 'gripper already picked (closed)'}
                if action == 'place' and status.g_po <= 13:
                    return {'success': True, 'message': 'gripper already placed (open)'}

            request = GripperOutputSrv.Request()
            request.r_act = 1
            request.r_gto = 1
            request.r_sp = GRIPPER_SPEED
            request.r_fr = GRIPPER_FORCE
            request.r_pr = GRIPPER_CLOSED_PR if action == 'pick' else GRIPPER_OPEN_PR

            future = self.gripper_command_client.call_async(request)
            if _wait_for_future(self, future, timeout=GRIPPER_TIMEOUT_S) is None:
                return {'success': False, 'message': f'gripper {action} command timed out'}
            if stopped():
                # The stop landed while the command was on its way, before stop_robot could see
                # the jaws as active - freeze them now rather than let them finish.
                self._halt_gripper()
                return interrupted()

            if not self._poll_gripper_status(timeout=GRIPPER_TIMEOUT_S,
                                             until=lambda s: s.g_obj == 0, abort=stopped):
                if stopped():
                    return interrupted()
                return {'success': False, 'message': f'gripper did not start moving for {action}'}
            if not self._poll_gripper_status(timeout=GRIPPER_TIMEOUT_S,
                                             until=lambda s: s.g_obj != 0, abort=stopped):
                if stopped():
                    return interrupted()
                return {'success': False,
                        'message': f'gripper did not report stopped after {action}'}

            return {'success': True, 'message': f'gripper {action} complete'}
        finally:
            with self.lock:
                self._gripper_active = False

    def _poll_gripper_status(self, timeout: float, until, abort=None):
        """Poll Robotiq2FGripperRobotInputSrv until `until(status)` is true, and
        return that status. None on timeout, if the service isn't up, or as soon as
        `abort()` is true."""
        if not self.gripper_status_client.service_is_ready():
            return None
        deadline = time.time() + timeout
        while time.time() < deadline:
            if abort is not None and abort():
                return None
            future = self.gripper_status_client.call_async(GripperInputSrv.Request())
            status = _wait_for_future(self, future, timeout=max(0.0, deadline - time.time()))
            if status is not None and until(status):
                return status
            time.sleep(0.1)
        return None

    def follow_trajectory(self) -> Dict:
        """Drive the robot through the current task's waypoints in order, one
        absolute move per waypoint. Stops at the first waypoint that fails
        rather than continuing on to further, likely-unreachable ones blind.

        Every waypoint is converted and validated *before* the first one is
        executed. A bad orientation or an unconvertible waypoint halfway through the
        list fails the whole request up front, instead of stopping the arm in some
        arbitrary intermediate pose."""
        with self.lock:
            if self.halted:
                raise RuntimeError(HALTED_MESSAGE)
            if self.moving:
                raise RuntimeError('Robot is already moving')
            if not self.waypoints:
                raise RuntimeError('No waypoints defined for the current task')
            waypoints = list(self.waypoints)
            self.moving = True
        try:
            for i, waypoint in enumerate(waypoints):
                try:
                    self.convert_waypoint(waypoint)
                except ValueError as e:
                    raise RuntimeError(f'Waypoint {i + 1} is not usable: {e}')

            total = len(waypoints)
            for i, waypoint in enumerate(waypoints):
                if self.halted:
                    # A stop cancels Follow Trajectory; it does not pause it.
                    return {
                        'success': False,
                        'message': f'Stopped at waypoint {i + 1}/{total}: robot stopped',
                        'completed': i,
                        'stopped': True,
                    }
                result = self._move_to_pose(waypoint)
                if not result['success']:
                    return {
                        'success': False,
                        'message': f"Stopped at waypoint {i + 1}/{total}: {result['message']}",
                        'completed': i,
                    }
                gripper_action = waypoint.get('gripper', 'none')
                if gripper_action != 'none':
                    gripper_result = self._set_gripper(gripper_action)
                    if not gripper_result['success']:
                        return {
                            'success': False,
                            'message': (f"Stopped at waypoint {i + 1}/{total} "
                                        f"after '{gripper_action}': {gripper_result['message']}"),
                            'completed': i,
                        }
            return {
                'success': True,
                'message': f'Reached all {total} waypoint(s)',
                'completed': total,
            }
        finally:
            with self.lock:
                self.moving = False

    # --- CirLog pixel targeting ---

    def plane_z_default(self) -> Optional[float]:
        """The work-plane height pixel_to_base_node is configured with, or None.

        None is a normal answer, not an error - the node may not be up yet. The GUI then
        shows "node default" rather than inventing a number, which is the honest thing to
        display when we genuinely do not know what the robot would descend to.
        """
        if self._plane_z_default is not None:
            return self._plane_z_default
        if not self.plane_z_param_client.service_is_ready():
            return None

        request = GetParameters.Request()
        request.names = ['plane_z']
        future = self.plane_z_param_client.call_async(request)
        result = _wait_for_future(self, future, timeout=2.0)
        if result is None or not result.values:
            return None

        value = result.values[0]
        if value.type != ParameterType.PARAMETER_DOUBLE:
            self.get_logger().warn(
                f'{PIXEL_TO_BASE_NODE} plane_z has type {value.type}, expected double')
            return None
        self._plane_z_default = float(value.double_value)
        return self._plane_z_default

    def pixel_to_base(self, u: float, v: float,
                      plane_z: Optional[float] = None) -> Dict:
        """Reproject a CirLog pixel onto the work plane, in pose_frame.

        The service is asked for `self.pose_frame` (normally `base`, the pendant frame)
        rather than base_link. That is deliberate: base and base_link differ by 180 deg
        about Z, /move_to_pose expects pose_frame, and letting TF do that flip inside the
        reprojection node keeps this file free of any hand-rolled frame conversion — the
        same reason convert_waypoint() doesn't flip frames either.

        Returns the point in metres plus a pendant-style mm readout, so the GUI can show
        numbers an operator can compare against the teach pendant.
        """
        if not self.pixel_to_base_client.service_is_ready():
            raise RuntimeError(
                '/cirlog/pixel_to_base is not available - is the cirlog-camera container '
                'running pixel_to_base_node?')

        request = PixelToBase.Request()
        request.u = float(u)
        request.v = float(v)
        request.target_frame = self.pose_frame
        request.use_default_plane = plane_z is None
        request.plane_z = 0.0 if plane_z is None else float(plane_z)

        future = self.pixel_to_base_client.call_async(request)
        result = _wait_for_future(self, future, timeout=PIXEL_TO_BASE_TIMEOUT_S)
        if result is None:
            raise TimeoutError('pixel_to_base call timed out')
        if not result.success:
            raise RuntimeError(result.message or 'pixel_to_base failed')

        p = result.point.point
        return {
            'pixel': {'u': float(u), 'v': float(v)},
            'frame': result.point.header.frame_id or self.pose_frame,
            'position_m': {'x': p.x, 'y': p.y, 'z': p.z},
            'pendant_mm': {'x_mm': p.x * 1000.0, 'y_mm': p.y * 1000.0, 'z_mm': p.z * 1000.0},
            'message': result.message,
        }

    # --- Instrument detection (the camera's own detector) ---

    def start_instrument_detection(self, roi: Optional[Dict] = None,
                                   image_width: int = 0,
                                   image_height: int = 0) -> Dict:
        """Start the camera's live-detection pipeline over a region of the frame.

        `roi` is in published-image PIXELS, the same convention the grasp ROI and every
        click use, so the GUI has exactly one rectangle convention. The camera's own API
        wants the region normalised to 0..1, and this is the single place that conversion
        happens - which is why image_width/image_height must come with it. The frontend
        knows them as the stream's naturalWidth/naturalHeight.
        """
        if not self.start_detection_client.service_is_ready():
            raise RuntimeError(
                '/cirlog/start_instrument_detection is not available - is the '
                'cirlog-camera container running instrument_detection_node?')

        request = StartInstrumentDetection.Request()
        if roi:
            if not image_width or not image_height:
                raise ValueError(
                    'image_width and image_height are required with a pixel roi - '
                    'without them the region cannot be normalised for the camera')
            request.roi_x = max(0.0, float(roi['x']) / image_width)
            request.roi_y = max(0.0, float(roi['y']) / image_height)
            request.roi_width = min(1.0 - request.roi_x,
                                    float(roi['width']) / image_width)
            request.roi_height = min(1.0 - request.roi_y,
                                     float(roi['height']) / image_height)
            if request.roi_width <= 0.0 or request.roi_height <= 0.0:
                raise ValueError('roi is empty after clamping to the image')
        request.restart = True

        future = self.start_detection_client.call_async(request)
        result = _wait_for_future(self, future, timeout=INSTRUMENT_DETECT_TIMEOUT_S)
        if result is None:
            raise TimeoutError('start_instrument_detection call timed out')
        if not result.success:
            raise RuntimeError(result.message or 'start_instrument_detection failed')

        # Remember it. Until now the region existed only in the operator's browser, so nothing on
        # the robot could start a detection by itself and the first voice command after every
        # restart failed. Stored with the image size it was drawn against, because that is what
        # the normalisation above is relative to.
        self.scene.set_detection_region(
            roi, {'width': int(image_width), 'height': int(image_height)})
        return {'process_id': result.process_id, 'message': result.message}

    def stop_instrument_detection(self) -> Dict:
        if not self.stop_detection_client.service_is_ready():
            raise RuntimeError('/cirlog/stop_instrument_detection is not available')
        future = self.stop_detection_client.call_async(
            StopInstrumentDetection.Request())
        result = _wait_for_future(self, future, timeout=INSTRUMENT_DETECT_TIMEOUT_S)
        if result is None:
            raise TimeoutError('stop_instrument_detection call timed out')
        if not result.success:
            raise RuntimeError(result.message or 'stop_instrument_detection failed')
        return {'message': result.message}

    def detect_instruments(self, wait_for_next: bool = True,
                           store: bool = True) -> Dict:
        """One cycle of instrument detections, in published-image pixels.

        `store` writes the result into the scene, which is why every operator detection keeps the
        scene current without a separate "save" step. detect_instrument_grasps() passes False:
        it calls this first and then stores the richer, grasp-carrying version itself, and two
        writes for one operator action would leave the scene briefly showing objects with no
        grasps.
        """
        if not self.get_detections_client.service_is_ready():
            raise RuntimeError(
                '/cirlog/get_instrument_detections is not available - is the '
                'cirlog-camera container running instrument_detection_node?')

        request = GetInstrumentDetections.Request()
        request.wait_for_next = bool(wait_for_next)

        future = self.get_detections_client.call_async(request)
        result = _wait_for_future(self, future, timeout=INSTRUMENT_DETECT_TIMEOUT_S)
        if result is None:
            raise TimeoutError('get_instrument_detections call timed out')
        if not result.success:
            raise RuntimeError(result.message or 'get_instrument_detections failed')

        found = {
            'process_id': result.process_id,
            'message': result.message,
            'image_width': int(result.image_width),
            'image_height': int(result.image_height),
            'detections': [
                {
                    'id': d.id,
                    'stack_id': d.stack_id,
                    'class_name': d.class_name,
                    'confidence': float(d.confidence),
                    'state': d.state,
                    'description': d.description,
                    # Published-image pixels — feeds detect_grasp's roi untouched.
                    'bbox': {
                        'x': int(d.bbox.x_offset),
                        'y': int(d.bbox.y_offset),
                        'width': int(d.bbox.width),
                        'height': int(d.bbox.height),
                    },
                    'bbox_normalized': [float(v) for v in d.bbox_normalized],
                    'orientation': (None if math.isnan(d.orientation)
                                    else float(d.orientation)),
                }
                for d in result.detections
            ],
        }

        # The camera reports catalogue codes. Resolve them to what an operator calls the thing,
        # and to the unique label they would SAY for it, before this leaves the node — otherwise
        # the GUI draws "BT266R" on a box the voice command knows as "Schere A", and two of a kind
        # are indistinguishable on screen.
        for detection in found['detections']:
            detection['display_name'] = self.scene.display_name(detection.get('class_name', ''))
        label_objects(found['detections'])

        if store:
            # The stamp identifies this detection cycle. Returning it lets the GUI tell its own
            # detection apart from one a voice command ran, and so know when what it is showing
            # has been replaced underneath it.
            found['objects_stamp'] = self.store_scene_objects(found, {})['stamp']
            found['objects_revision'] = self.scene.objects().get('revision', 0)
        return found

    def detect_instrument_grasps(self, num_grasps: int = 0,
                                 q_threshold: Optional[float] = None,
                                 wait_for_next: bool = True,
                                 max_instruments: int = MAX_GRASP_INSTRUMENTS) -> Dict:
        """Detect instruments, then run grasp detection once per instrument.

        This is the point of the whole feature. Pointed at a whole tray, grasp_transformer
        locks onto whatever scores highest anywhere in frame — a cable, the bench edge, the
        robot's own wrist. Running it inside one instrument's box at a time means every
        grasp it returns belongs to a known object, and the operator picks the object
        rather than picking a rectangle and hoping.

        Grasps come back in full-frame pixels regardless of the ROI (see DetectGrasp.srv),
        so they can be drawn on the same picture as the boxes and fed straight to
        move_to_pixel with no offset arithmetic.

        One instrument failing its grasp pass does not fail the batch: it comes back with
        an empty grasp list and an `error`, because a tray where three of four objects are
        graspable is still useful.
        """
        # store=False: this method writes the scene itself once the grasp passes are done, so
        # the objects land with their grasps attached rather than appearing bare first.
        found = self.detect_instruments(wait_for_next=wait_for_next, store=False)
        detections = found['detections'][:max(0, int(max_instruments))]

        instruments = []
        grasps_by_index: Dict[int, List[Dict]] = {}
        for index, detection in enumerate(detections):
            entry = {'detection': detection, 'grasps': [], 'error': None}
            try:
                grasp_result = self.detect_grasp(
                    roi=detection['bbox'],
                    num_grasps=num_grasps,
                    q_threshold=q_threshold)
                entry['grasps'] = grasp_result['grasps']
                grasps_by_index[index] = grasp_result['grasps']
            except (RuntimeError, TimeoutError) as e:
                entry['error'] = str(e)
                self.get_logger().warn(
                    f"grasp detection failed for instrument {detection['id']}: {e}")
            instruments.append(entry)

        # Instruments beyond max_instruments got no grasp pass, but they were still detected and
        # are still on the bench - storing them (grasp-less) keeps the scene an honest picture of
        # the frame rather than a picture of what this call had time for.
        stored = self.store_scene_objects(found, grasps_by_index)

        return {
            'process_id': found['process_id'],
            'image_width': found['image_width'],
            'image_height': found['image_height'],
            'truncated': len(found['detections']) - len(detections),
            'instruments': instruments,
            'objects_stamp': stored['stamp'],
            'objects_revision': self.scene.objects().get('revision', 0),
        }

    def detect_grasp(self, roi: Optional[Dict] = None,
                     num_grasps: int = 0,
                     q_threshold: Optional[float] = None) -> Dict:
        """Ask grasp_transformer for grasp rectangles in the current CirLog frame.

        Read-only, nothing moves — this is the vision half of a pick. The node takes its
        own picture off /cirlog/image_raw/compressed, so no image travels over this API;
        `roi` just narrows where it looks. Results come back in full-frame CirLog pixels
        whatever the ROI was, which is exactly what pixel_to_base()/move_to_pixel() want,
        so a detected grasp centre can be fed straight into the existing targeting path.
        """
        if not self.detect_grasp_client.service_is_ready():
            raise RuntimeError(
                '/grasp_transformer/detect_grasp is not available - is the '
                'grasp-transformer container running?')

        request = DetectGrasp.Request()
        request.num_grasps = int(num_grasps or 0)
        request.q_threshold = -1.0 if q_threshold is None else float(q_threshold)
        request.return_annotated = False
        if roi:
            request.roi.x_offset = max(0, int(roi['x']))
            request.roi.y_offset = max(0, int(roi['y']))
            request.roi.width = max(0, int(roi['width']))
            request.roi.height = max(0, int(roi['height']))

        future = self.detect_grasp_client.call_async(request)
        result = _wait_for_future(self, future, timeout=DETECT_GRASP_TIMEOUT_S)
        if result is None:
            raise TimeoutError('detect_grasp call timed out')
        if not result.success:
            raise RuntimeError(result.message or 'detect_grasp failed')

        return {
            'frame': result.header.frame_id,
            'stamp': result.header.stamp.sec + result.header.stamp.nanosec * 1e-9,
            'roi': {
                'x': int(result.roi.x_offset),
                'y': int(result.roi.y_offset),
                'width': int(result.roi.width),
                'height': int(result.roi.height),
            },
            'grasps': [
                {
                    'u': float(g.center_x),
                    'v': float(g.center_y),
                    'angle': float(g.angle),
                    'width': float(g.width),
                    'height': float(g.height),
                    'quality': float(g.quality),
                    'corners': [{'u': float(c.x), 'v': float(c.y)} for c in g.corners],
                }
                for g in result.grasps
            ],
            'message': result.message,
        }

    # --- Scene representation (objects + containers) ---
    #
    # The reprojection half of scene_store.py. Everything below turns pixels into base-frame
    # metres via /cirlog/pixel_to_base and hands the result to the store, which owns the model
    # and the file. Nothing below decides what a scene *is* - that is scene_store.py's job.

    def _try_reproject(self, u: float, v: float,
                       plane_z: Optional[float] = None) -> Optional[Dict]:
        """pixel_to_base() that returns None instead of raising.

        Deliberately forgiving, unlike the endpoint behind /api/vision/pixel_to_base. There, a
        failed reprojection means the operator gets no answer and that is the whole outcome.
        Here one failure is one corner of one container, or one object out of eight, and failing
        the entire request over it would throw away everything that did work. Callers record what
        is missing (`warning`, has_position=false) rather than pretending it succeeded.
        """
        try:
            return self.pixel_to_base(u, v, plane_z)['position_m']
        except (RuntimeError, TimeoutError) as e:
            self.get_logger().warn(f'reprojection of pixel ({u:.0f}, {v:.0f}) failed: {e}')
            return None

    def _published_image_size(self) -> Dict:
        """Size of the CirLog frame this node is currently receiving, or zeros.

        Taken from the cached JPEG rather than /cirlog/camera_info because it is the *published*
        image that every stored pixel refers to, and reading it here needs no extra subscription:
        the frames are already arriving for the MJPEG stream endpoint. Zeros mean no frame has
        arrived yet, in which case callers skip the size check instead of guessing.
        """
        with self.lock:
            frame = self.camera_frames.get('cirlog')
        if not frame:
            return {'width': 0, 'height': 0}
        # Imported here rather than at module scope: this is the only path in the file that
        # needs OpenCV, and it runs a handful of times per session (a container edit), so a
        # top-level import would cost every start-up for nothing.
        try:
            import cv2
            import numpy as np
            image = cv2.imdecode(np.frombuffer(frame, np.uint8), cv2.IMREAD_COLOR)
        except Exception:  # noqa: BLE001 - a size hint is never worth failing a request over
            return {'width': 0, 'height': 0}
        if image is None:
            return {'width': 0, 'height': 0}
        return {'width': int(image.shape[1]), 'height': int(image.shape[0])}

    def _scene_object(self, detection: Dict, grasps: List[Dict]) -> Dict:
        """One stored object: the raw detection, its best grasp, and where it is in the robot's
        frame.

        The position comes from the GRASP centre when there is one, because that is the point the
        gripper closes around and therefore the only one a pick can use. Falling back to the bbox
        centre keeps an object locatable when the grasp pass found nothing, but it is marked as
        such: on a long instrument lying diagonally, the box centre can sit on bare bench between
        the handle and the tip.
        """
        best = grasps[0] if grasps else None
        if best:
            u, v, source = float(best['u']), float(best['v']), 'grasp'
        else:
            bbox = detection['bbox']
            u = float(bbox['x']) + float(bbox['width']) / 2.0
            v = float(bbox['y']) + float(bbox['height']) / 2.0
            source = 'bbox_center'

        position = self._try_reproject(u, v)
        return {
            'id': detection.get('id', ''),
            'stack_id': detection.get('stack_id', ''),
            'class_name': detection.get('class_name', ''),
            'display_name': detection.get('display_name')
            or self.scene.display_name(detection.get('class_name', '')),
            'confidence': detection.get('confidence', 0.0),
            'state': detection.get('state', ''),
            'description': detection.get('description', ''),
            'bbox': detection.get('bbox'),
            'bbox_normalized': detection.get('bbox_normalized', []),
            'orientation': detection.get('orientation'),
            'grasp': (None if not best else {
                'u': float(best['u']), 'v': float(best['v']),
                'angle': float(best['angle']),
                'width': float(best['width']), 'height': float(best['height']),
                'quality': float(best['quality']),
            }),
            'position_source': source if position else 'none',
            'position_m': position,
            'frame': self.pose_frame,
            'container_id': self.scene.container_at(position),
        }

    def store_scene_objects(self, found: Dict,
                            grasps_by_index: Dict[int, List[Dict]]) -> Dict:
        """Write a detection cycle into the scene and republish it.

        `grasps_by_index` is keyed by position in found['detections'], not by detection id: the
        camera's `id` changes every inference cycle, so it is no good as a join key even within
        one call, and `stack_id` can be empty when the tracker has not settled.
        """
        objects = [
            self._scene_object(detection, grasps_by_index.get(index) or [])
            for index, detection in enumerate(found.get('detections') or [])
        ]
        payload = {
            'stamp': _now(),
            'process_id': found.get('process_id', ''),
            'frame': self.pose_frame,
            'image_size': {
                'width': int(found.get('image_width') or 0),
                'height': int(found.get('image_height') or 0),
            },
            'objects': objects,
        }
        self.scene.set_objects(payload)
        self.scene_ros.publish()
        return payload

    def refresh_scene(self, wait_for_next: bool = True, num_grasps: int = 0,
                      q_threshold: Optional[float] = None) -> Dict:
        """Run a full detection + grasp + reprojection pass and store it.

        Slow by nature: one detection cycle plus one grasp pass per instrument plus a
        reprojection each, all against a camera publishing at 0.5 Hz. This is the same work the
        GUI's "Detect instruments" button does - it exists separately so a ROS caller
        (GetScene with refresh=true) can trigger it without a browser.

        Starts the camera's detector on the remembered region first, then detects - which is what
        the GUI button does, and for two reasons that this method used to get wrong by skipping it:

          * after a restart there is no process at all (the camera node keeps its process id in
            memory), so a detection failed outright with "no live-detection process running";
          * with a process that has gone idle, asking for the NEXT inference cycle blocks until the
            camera gives up and returns 408. Restarting makes a cycle imminent, which is the only
            reason the button appeared to work where this did not.

        Nothing is guessed: the region is the one the operator drew, persisted by
        start_instrument_detection(). Without one this raises, because an unbounded detector finds
        the bench and the robot's own arm rather than the tray.
        """
        region = self.scene.detection_region()
        if region is None:
            raise RuntimeError(
                'no detection region has been set - in the GUI switch the stream to Grasp detect '
                'and drag a box round the tray, which saves it; or press Detect instruments once. '
                'It is then remembered across restarts')
        size = region.get('image_size') or {}
        self.start_instrument_detection(
            roi=region.get('rect_px'),
            image_width=int(size.get('width') or 0),
            image_height=int(size.get('height') or 0))

        self.detect_instrument_grasps(
            num_grasps=num_grasps, q_threshold=q_threshold, wait_for_next=wait_for_next)
        return self.scene.snapshot()

    # --- Containers (Ablageorte) ---

    def _build_container(self, name: str, polygon: List[Dict], image_size: Dict,
                         place_height_m: float,
                         container_id: Optional[str] = None) -> Dict:
        """Reproject a drawn quadrilateral into a container entry.

        Five reprojections: the four corners, plus the centre PIXEL. The centre is reprojected
        rather than averaged from the corners because the camera looks at the bench at an angle -
        under perspective the centroid of the reprojected quadrilateral is not where the middle
        of the drawn shape lands, and it is the drawn middle the operator means when they say
        "put it in Ablageort A".

        The corners are four freely placed points rather than a rectangle, and that is not just
        so an Ablageort can be angled on screen. A rectangle ON THE BENCH appears as a TRAPEZOID
        through this camera, so an image-aligned box can only ever approximate the real thing.
        Free corners let the operator trace the physical shape, and the reprojected footprint is
        then a true rectangle in metres - which is what makes `place_yaw_rad` mean anything.
        """
        warnings: List[str] = []

        # The corners are only meaningful against the image size they were drawn at. If the
        # CirLog node's max_width has changed since, rescale rather than silently address a
        # different patch of bench - and say so, because rescaling assumes nothing but the scale
        # changed.
        live_size = self._published_image_size()
        stored_size = dict(image_size)
        if (live_size['width'] and stored_size.get('width')
                and live_size != stored_size):
            polygon = rescale_polygon(polygon, stored_size, live_size)
            warnings.append(
                f"drawn against a {stored_size['width']}x{stored_size['height']} image but the "
                f"camera now publishes {live_size['width']}x{live_size['height']}; the shape "
                f"was rescaled - re-draw it if it no longer sits where you meant")
            stored_size = live_size

        corners = []
        for corner in polygon:
            point = self._try_reproject(corner['u'], corner['v'])
            if point is None:
                warnings.append(
                    'at least one corner could not be reprojected - the footprint is empty, so '
                    'nothing can be tested for being inside this container and the gripper '
                    'cannot be aligned to it')
                corners = []
                break
            corners.append(point)

        center = self._try_reproject(**polygon_center(polygon))
        if center is None:
            warnings.append('the centre could not be reprojected - there is no place pose')

        place_height = float(place_height_m)
        place_pose = None if center is None else {
            'x': center['x'], 'y': center['y'], 'z': center['z'] + place_height,
        }

        return {
            'id': container_id or '',
            'name': name.strip(),
            'polygon_px': [{'u': float(pt['u']), 'v': float(pt['v'])} for pt in polygon],
            'image_size': stored_size,
            'frame': self.pose_frame,
            'footprint_m': corners,
            'center_m': center,
            'place_height_m': place_height,
            'place_pose_m': place_pose,
            # Direction of the longest edge, measured on the REPROJECTED footprint in metres -
            # never on the drawn pixels, because the longest edge on screen is not the longest
            # edge on the table when the camera is looking at it from an angle. None when the
            # footprint is empty, in which case a release keeps whatever wrist angle it grasped
            # at.
            'place_yaw_rad': longest_edge_angle(corners),
            'warning': ' '.join(warnings) if warnings else None,
        }

    def upsert_container(self, name: str, polygon: List[Dict],
                         image_width: int, image_height: int,
                         place_height_m: float = DEFAULT_PLACE_HEIGHT_M,
                         container_id: Optional[str] = None) -> Dict:
        if not (name or '').strip():
            raise ValueError('a container needs a name')
        if len(polygon or []) != 4:
            raise ValueError(
                f'a container is four corners, got {len(polygon or [])}')
        if _polygon_area(polygon) < MIN_CONTAINER_AREA_PX:
            # Four points that are nearly collinear, or all in the same spot, reproject to a
            # footprint with no inside - nothing could ever be tested as being in it, and its
            # longest edge would be noise.
            raise ValueError('the container shape is too small or its corners are collinear')
        if not 0.0 <= float(place_height_m) <= 0.5:
            raise ValueError('place_height_m must be within 0..0.5 m')
        if container_id and not self.scene.get_container(container_id):
            raise KeyError(container_id)

        entry = self._build_container(
            name, polygon, {'width': int(image_width), 'height': int(image_height)},
            place_height_m, container_id)
        stored = self.scene.upsert_container(entry)
        # Objects carry the container they lie in, so a new or moved container makes every stored
        # container_id stale. Re-derive them from the positions already on file rather than
        # re-running detection - the objects have not moved, only the boxes around them.
        self._reassign_object_containers()
        self.scene_ros.publish()
        return stored

    def delete_container(self, container_id: str) -> bool:
        removed = self.scene.delete_container(container_id)
        if removed:
            # Any instrument assigned here now goes anywhere again. Leaving the assignment
            # dangling would reject every placement of that instrument - including into the
            # Ablageort drawn to replace this one - for a reason invisible in the GUI.
            freed = self.scene.clear_placements_for(container_id)
            if freed:
                self.get_logger().info(
                    f"placement cleared to 'any' for {', '.join(sorted(freed))} - the Ablageort "
                    f'they were assigned to was deleted')
            self._reassign_object_containers()
            self.scene_ros.publish()
        return removed

    def reproject_containers(self) -> List[Dict]:
        """Re-run every container's reprojection against the current calibration.

        Needed after the camera is recalibrated or moved, and after a CirLog max_width change:
        the drawn rectangles are still right, but the base-frame footprints they were turned into
        are not. The rectangles are the source of truth here, which is why they are stored.
        """
        results = []
        for container in self.scene.containers():
            entry = self._build_container(
                container['name'], container['polygon_px'], container.get('image_size') or {},
                float(container.get('place_height_m') or DEFAULT_PLACE_HEIGHT_M),
                container['id'])
            results.append(self.scene.upsert_container(entry))
        self._reassign_object_containers()
        self.scene_ros.publish()
        return results

    def _reassign_object_containers(self) -> None:
        # Not a round trip through set_objects(): that is where a detection hands out fresh
        # letters, so editing an Ablageort would renumber every instrument on the bench.
        self.scene.reassign_object_containers()

    def grasp_axis_yaw(self, u: float, v: float, angle: float,
                       plane_z: Optional[float] = None) -> Dict:
        """Turn an image-plane grasp angle into a yaw in the robot's frame.

        Done by reprojecting two pixels — the grasp centre and a point offset along the
        grasp axis — through the same /cirlog/pixel_to_base the targeting already uses,
        then taking the direction between the two answers.

        WHY NOT JUST USE THE CAMERA'S ROTATION. Because nothing here has to know it. The
        image angle is only meaningful once you know how the camera is turned relative to
        the base, whether the image is mirrored, and how the plane sits. All of that is
        already baked into the calibrated reprojection, so measuring the direction *after*
        reprojection gets it right for free and cannot drift out of sync with the
        calibration the moves already use.

        The probe pixel is pulled in and flipped to the other side as needed, because
        pixel_to_base rejects pixels outside the image and a grasp near the edge of the
        frame would otherwise fail.
        """
        centre = self.pixel_to_base(u, v, plane_z)
        cx = centre['position_m']['x']
        cy = centre['position_m']['y']

        dx_px, dy_px = math.cos(angle), math.sin(angle)
        last_err: Optional[str] = None
        for probe in (GRASP_PROBE_PX, GRASP_PROBE_PX / 2, GRASP_PROBE_PX / 4, 10.0):
            for sign in (1.0, -1.0):
                try:
                    other = self.pixel_to_base(
                        u + sign * probe * dx_px, v + sign * probe * dy_px, plane_z)
                except RuntimeError as e:
                    last_err = str(e)
                    continue
                ox = other['position_m']['x']
                oy = other['position_m']['y']
                if math.hypot(ox - cx, oy - cy) < 1e-4:
                    # Degenerate: both pixels landed on the same world point.
                    last_err = 'probe pixel reprojected onto the grasp centre'
                    continue
                yaw = math.atan2(sign * (oy - cy), sign * (ox - cx))
                return {
                    'yaw_rad': yaw,
                    'probe_px': probe * sign,
                    'centre_m': {'x': cx, 'y': cy},
                }

        raise RuntimeError(
            'could not work out the grasp direction in the robot frame: '
            f'{last_err or "no usable probe pixel"}')

    def _approach_rotvec(self, current: Optional[Dict]) -> Tuple[float, float, float]:
        if self.approach_rotvec:
            return tuple(self.approach_rotvec)

        if current is None:
            raise RuntimeError(
                'cannot read the current tool orientation from TF, and no approach_rotvec '
                'is configured - refusing to guess a wrist pose')
        pe = current['pendant_equivalent']
        return pe['rx_rad'], pe['ry_rad'], pe['rz_rad']

    def move_to_pixel(self, u: float, v: float,
                      plane_z: Optional[float] = None,
                      gripper: str = 'none',
                      descend: bool = True,
                      grasp_angle: Optional[float] = None,
                      standoff_mm: Optional[float] = None,
                      tool_down: bool = False) -> Dict:
        """Drive the arm to the point a CirLog pixel maps to.

        Two legs, both through _move_to_pose(), so the planner mode, the RPY round-trip
        guard, the logging and ur_mover's Servo/controller arbitration all apply unchanged:

          0. 'lift' — straight up at the current X/Y to the travel plane, and only when
             the tool is below it. Climbing before translating rather than folding the two
             together keeps the tool from cutting a diagonal across the cell at whatever
             height it started at.
          1. 'travel' — move over the target in X/Y at the travel plane, which sits
             `travel_standoff_mm` above the work plane. Setting that parameter negative
             restores the older behaviour of holding the tool's current height and
             refusing the move if that is below the work plane. This is the whole move
             when descend is false.
          2. 'descend' — lower to the work plane. Only when descend is true.

        There is deliberately no retreat leg: the arm stays where it was sent, so an
        operator can see exactly where it ended up and decide what happens next.

        ORIENTATION. Four cases, in order of precedence:

          * `grasp_angle` given — the wrist is turned so the gripper's jaws close along
            that direction, and the tool is put exactly vertical (rotvec_tool_down). This
            is what makes a detected grasp actually pickable rather than merely reachable.
            Applied on BOTH legs and regardless of `descend`, so a travel-only move shows
            the operator the real orientation before anything goes down. A manual click
            that was dragged in the GUI arrives here too; the GUI drags the line the jaws
            lie along, and sends the closing direction a quarter turn from it.
          * `tool_down`, no grasp_angle — the tool is put exactly vertical but keeps the
            yaw it would otherwise have had. A plain manual click: no direction to turn
            to, but it must still come straight down onto the table. Both legs.
          * descending, no grasp_angle — the tool is squared to the surface by zeroing the
            rotation vector's RZ (see align_rotvec_to_surface for what that does and does
            not guarantee), on both legs, so the descent is purely vertical.
          * travel-only, no grasp_angle — the tool's current orientation is kept exactly.

        NOTE ON HEIGHTS: ur_mover runs with tcp_xyz [0, 0, 0.2047] (see
        modules/moveit_services/config/ur_mover.yaml), so /move_to_pose positions the TCP
        tip, not the flange. Commanding z = plane_z therefore puts the tool tip on the work
        surface, which is what the reprojection computed. If ur_mover is ever started
        without its --params-file it plans for the bare flange instead, and that same
        command drives the flange 204.7 mm *into* the table.
        """
        if gripper not in GRIPPER_ACTIONS:
            raise ValueError(
                f"unknown gripper action '{gripper}'. Valid: {sorted(GRIPPER_ACTIONS)}")

        target = self.pixel_to_base(u, v, plane_z)
        mm = target['pendant_mm']

        # Needed for the travel height, and for the wrist orientation unless one is
        # configured. Read once so both come from the same instant.
        current = self.current_tool0_pose(timeout=2.0)
        if current is None:
            raise RuntimeError(
                'cannot read the current TCP pose from TF - the travel leg holds the '
                'current height, so it cannot be planned without it')
        here_mm = current['pendant_equivalent']['z_mm']
        standoff = self.travel_standoff_mm if standoff_mm is None else float(standoff_mm)

        if standoff >= 0.0:
            travel_mm = mm['z_mm'] + standoff
        else:
            travel_mm = here_mm
            if travel_mm < mm['z_mm']:
                raise ValueError(
                    f'the TCP is at z={travel_mm:.1f} mm, below the target plane at '
                    f'z={mm["z_mm"]:.1f} mm. Moving in X/Y at the current height would '
                    f'drag the tool through the work surface - jog the arm up first.')

        cruise_mm = max(here_mm, travel_mm)
        final_mm = mm['z_mm'] if descend else travel_mm

        rx, ry, rz = self._approach_rotvec(current)
        alignment: Optional[Dict] = None
        if grasp_angle is not None:
            axis = self.grasp_axis_yaw(u, v, float(grasp_angle), plane_z)
            wanted = axis['yaw_rad'] - self.grasp_yaw_offset
            pe = current['pendant_equivalent']
            wanted = nearest_equivalent_yaw(
                wanted, yaw_of_rotvec(pe['rx_rad'], pe['ry_rad'], pe['rz_rad']))
            rx, ry, rz = rotvec_tool_down(wanted)
            alignment = {
                'image_angle_rad': float(grasp_angle),
                'axis_yaw_rad': axis['yaw_rad'],
                'commanded_tool_yaw_rad': wanted,
                'yaw_offset_rad': self.grasp_yaw_offset,
                'probe_px': axis['probe_px'],
            }
        elif tool_down:
            # Yaw of whatever orientation would otherwise be used — the configured
            # approach_rotvec or the current tool — with any tilt taken out.
            kept = yaw_of_rotvec(rx, ry, rz)
            rx, ry, rz = rotvec_tool_down(kept)
            alignment = {'commanded_tool_yaw_rad': kept, 'kept_current_yaw': True}
        elif descend:
            rx, ry, rz = align_rotvec_to_surface(rx, ry, rz)

        def waypoint(z_mm: float, label: str, x_mm=None, y_mm=None) -> Dict:
            return {
                'x_mm': mm['x_mm'] if x_mm is None else x_mm,
                'y_mm': mm['y_mm'] if y_mm is None else y_mm,
                'z_mm': z_mm,
                'rx_rad': rx, 'ry_rad': ry, 'rz_rad': rz,
                'gripper': 'none', 'label': label,
            }

        with self.lock:
            if self.halted:
                raise RuntimeError(HALTED_MESSAGE)
            if self.moving:
                raise RuntimeError('a move is already in progress')
            self.moving = True

        steps: List[Dict] = []
        try:
            target = {**target, 'alignment': alignment,
                      'travel_z_mm': travel_mm, 'cruise_z_mm': cruise_mm,
                      'standoff_mm': standoff}

            legs = []
            if cruise_mm > here_mm + Z_EPSILON_MM:
                # Straight up, holding the current X/Y.
                pe = current['pendant_equivalent']
                legs.append(waypoint(cruise_mm, 'lift', x_mm=pe['x_mm'], y_mm=pe['y_mm']))
            legs.append(waypoint(cruise_mm, 'travel'))
            if final_mm < cruise_mm - Z_EPSILON_MM:
                # Straight down onto the travel plane, or all the way to the work plane.
                legs.append(waypoint(final_mm, 'descend'))

            for leg in legs:
                if self.halted:
                    # A stop cancels a click-to-move; it does not pause it. Re-click to redo it.
                    steps.append({'step': leg['label'], 'success': False,
                                  'message': 'robot stopped'})
                    return {'success': False, 'stopped': True, 'target': target, 'steps': steps}
                result = self._move_to_pose(leg)
                steps.append({'step': leg['label'], **result})
                if not result['success']:
                    return {'success': False, 'target': target, 'steps': steps}

            if gripper != 'none':
                result = self._set_gripper(gripper)
                steps.append({'step': f'gripper {gripper}', **result})
                if result['success']:
                    # Same staleness as a spoken pick, through a different door: the instrument
                    # under this pixel is no longer on the bench. Matched by the box that
                    # contains the grasp point, since a click carries no name.
                    if gripper == 'pick':
                        self.scene.take_object_at(u, v)
                    else:
                        self.scene.release_held()
                    self.scene_ros.publish()
                if not result['success']:
                    return {'success': False, 'target': target, 'steps': steps}

            return {'success': True, 'target': target, 'steps': steps}
        finally:
            with self.lock:
                self.moving = False

    def current_camera_poses(self, timeout: float = 2.0) -> Optional[Dict]:
        frames = [
            ('cam01', self.ee_link, 'cam01_optical_frame'),
            ('cam45', self.ee_link, 'cam45_optical_frame'),
            ('cirlog', self.base_frame, 'cirlog_optical_frame'),
        ]

        deadline = time.time() + timeout
        poses: Dict[str, Dict] = {}
        last_err = None

        while time.time() < deadline and len(poses) < len(frames):
            for name, parent, child in frames:
                if name in poses:
                    continue
                try:
                    tf = self.tf_buffer.lookup_transform(parent, child, rclpy.time.Time())
                    t, r = tf.transform.translation, tf.transform.rotation
                    poses[name] = {
                        'frame': f'{parent} -> {child}',
                        'position_m': {'x': t.x, 'y': t.y, 'z': t.z},
                        'quaternion': {'x': r.x, 'y': r.y, 'z': r.z, 'w': r.w},
                    }
                except TransformException as e:
                    last_err = e
            if len(poses) < len(frames):
                time.sleep(0.05)

        if len(poses) < len(frames):
            missing = [n for n, _, _ in frames if n not in poses]
            self.get_logger().warn(f'tf lookup failed for {missing}: {last_err}')
            return None
        return poses

    # --- Voice-commanded task chains ---
    #
    # The command interpreter (modules/voice_demo, backed by the voice-command LLM service) turns
    # a spoken sentence into a list of primitives:
    #
    #     move_to_pose  Schere A                    go to the object
    #     close_gripper Schere A                    grasp it
    #     move_to_pose  Schere A -> Ablageort A     carry it there
    #     open_gripper  Schere A                    release it
    #
    # Those names are SPOKEN LABELS, not scene ids - see scene_store.current_labels(). Resolving
    # them happens here rather than in the caller because this is the process that touches the
    # arm: whatever a client believes it validated, nothing moves until the names have been
    # matched against the scene this node holds right now.

    def spoken_vocabulary(self) -> Dict:
        """Build the names a voice command may use, plus the scene stamp behind them.

        One builder, used by both the client that sends the vocabulary to the interpreter and the
        executor that resolves what comes back - so the two cannot disagree about which "Schere A"
        is meant. `objects_stamp` is the concurrency guard: a client passes it back to
        execute_task(), and a chain built against a scene that has since been re-detected is
        refused rather than run against different objects.
        """
        scene = self.scene.objects()
        # The labels STORED on the objects, never recomputed from what is left. After "Schere A"
        # is picked up the other one is still "Schere B" on the stream and in the operator's
        # head; recomputing here would offer the interpreter "Schere" instead.
        labelled = current_labels(scene.get('objects') or [])
        held = self.scene.held()
        # Assignments in SPOKEN terms. The table is keyed by catalogue code, which no client
        # knows or says; what a client has is the label on an object and the name of an
        # Ablageort, so the translation happens here, once, next to the vocabulary it belongs to.
        # An object whose code has no assignment is simply absent - it may go anywhere.
        by_id = {c['id']: c['name'] for c in self.scene.containers()}
        placements = {}
        for entry in labelled:
            assigned = self.scene.assigned_destination(entry.get('class_name') or '')
            if assigned and assigned in by_id:
                placements[entry['label']] = by_id[assigned]

        return {
            'objects': [o['label'] for o in labelled],
            'destinations': [c['name'] for c in self.scene.containers()],
            'placements': placements,
            'objects_stamp': float(scene.get('stamp') or 0.0),
            'frame': scene.get('frame') or self.pose_frame,
            # Not part of the vocabulary sent to the interpreter - a held instrument is not on
            # the bench and must not be offered as something to pick. Reported so a client can
            # say what the gripper has.
            'held': held.get('label') if held else None,
        }

    def _resolve_task_entities(self, actions: List[Dict]) -> Tuple[Dict, Dict]:
        """Map every spoken label in a chain onto a live scene entry.

        Exact matches only. The interpreter has already done the fuzzy work - it resolved what was
        heard against the vocabulary this node handed it, and reported anything it could not place
        as `rejected`. Matching fuzzily a second time here would undo that: a name the interpreter
        deliberately refused would get a second, less informed chance, and this is the last step
        before the arm moves.
        """
        stored = self.scene.objects().get('objects') or []
        by_label = {o['label']: o for o in current_labels(stored)}
        by_name = {c['name']: c for c in self.scene.containers()}

        objects: Dict[str, Dict] = {}
        destinations: Dict[str, Dict] = {}
        for action in actions:
            command = action.get('command') or ''
            if command not in TASK_COMMANDS:
                raise ValueError(
                    f"unknown command '{command}'. Valid: {', '.join(TASK_COMMANDS)}")

            # Only move_to_pose turns a name into a coordinate, so only it needs the name to
            # exist. On a gripper leg the name is descriptive - the jaws close where the arm
            # already is, and the positioning was the preceding move's job. Requiring it here
            # would make "lass die Schere los" impossible the moment the Schere was picked up,
            # since a pick takes it out of the scene.
            name = (action.get('object') or '').strip()
            if name and command == 'move_to_pose' and name not in objects:
                if name not in by_label:
                    raise LookupError(
                        f"'{name}' is not in the scene. Known objects: "
                        f"{', '.join(sorted(by_label)) or '(none detected)'}")
                objects[name] = by_label[name]

            dest = (action.get('destination') or '').strip()
            if dest and dest not in destinations:
                if dest not in by_name:
                    raise LookupError(
                        f"'{dest}' is not a known Ablageort. Known: "
                        f"{', '.join(sorted(by_name)) or '(none defined)'}")
                destinations[dest] = by_name[dest]

            # The sorting rule. Checked here because this is the last step before the arm moves:
            # the client checks it too, for a fast spoken refusal, but a client's word is not
            # what the robot acts on.
            if name and dest and name in objects:
                self._check_placement(objects[name], by_name[dest], by_name)
        return objects, destinations

    def _check_placement(self, obj: Dict, destination: Dict, by_name: Dict) -> None:
        """Refuse to put an instrument somewhere its kind does not belong.

        An unassigned code goes anywhere, which is the default and stays the default - the rule
        only ever restricts, and only for codes an operator has deliberately pinned to a place.
        """
        assigned = self.scene.assigned_destination(obj.get('class_name') or '')
        if not assigned or assigned == destination.get('id'):
            return
        wanted = next((c['name'] for c in by_name.values() if c['id'] == assigned), None)
        if wanted is None:
            # The assigned container is gone. Deleting one clears its assignments, so this means
            # the table was edited by hand - fail open rather than block on a rule that no
            # operator can see or fix from the GUI.
            return
        raise ValueError(
            f"{obj.get('label') or obj.get('display_name')} belongs in {wanted}, "
            f"not in {destination.get('name')}")

    def _task_legs(self, actions: List[Dict], objects: Dict, destinations: Dict) -> List[Dict]:
        """Plan the chain's legs, supplying the planner with the two things it cannot compute.

        The sequencing itself lives in task_planner.py, free of ROS, so it can be tested without a
        cell. What this method contributes is the robot's current pose and the wrist orientation
        for approaching a given object - both of which need TF and the camera.
        """
        current = self.current_tool0_pose(timeout=2.0)
        if current is None:
            raise RuntimeError(
                'cannot read the current TCP pose from TF - a task chain plans its first lift '
                "from the arm's present height, so it cannot be built without it")
        pendant = current['pendant_equivalent']
        approach = self._approach_rotvec(current)

        def grasp_rotvec(entry: Dict) -> tuple:
            """Wrist orientation for approaching one object.

            Identical to what move_to_pixel does for a clicked grasp: reproject a point along the
            grasp axis, take the direction between the two answers, subtract the gripper's
            mounting offset, and pick the equivalent yaw nearest the current one so the wrist
            takes the short way round. An object with no grasp only gets the tool squared to the
            surface - the descent is vertical, but the jaws are not lined up with it.
            """
            grasp = entry.get('grasp')
            if not grasp:
                return align_rotvec_to_surface(*approach)
            axis = self.grasp_axis_yaw(grasp['u'], grasp['v'], grasp['angle'])
            wanted = nearest_equivalent_yaw(
                axis['yaw_rad'] - self.grasp_yaw_offset,
                yaw_of_rotvec(pendant['rx_rad'], pendant['ry_rad'], pendant['rz_rad']))
            return rotvec_tool_down(wanted)

        def place_rotvec(container: Dict) -> Optional[Tuple[float, float, float]]:
            """Wrist orientation for laying an instrument down in one Ablageort.

            `place_yaw_rad` is the direction of the container's longest edge, on the work plane.
            The instrument has to end up ALONG that edge to fit a long box - and since the jaws
            close ACROSS whatever they hold, that means the jaws go PERPENDICULAR to it. Hence
            the quarter turn.

            From there it is the same arithmetic as a grasp: subtract the gripper's mounting
            offset to get a tool yaw, then take the equivalent nearest the current angle so the
            wrist turns the short way round rather than unwinding half a revolution with an
            instrument in its jaws.

            None when the container has no footprint, in which case the carry keeps the
            orientation it grasped at - a wrong angle is better than an arbitrary one.
            """
            edge = container.get('place_yaw_rad')
            if edge is None:
                return None
            wanted = float(edge) + math.pi / 2.0 - self.grasp_yaw_offset
            wanted = nearest_equivalent_yaw(
                wanted,
                yaw_of_rotvec(pendant['rx_rad'], pendant['ry_rad'], pendant['rz_rad']))
            return rotvec_tool_down(wanted)

        try:
            return plan_task_legs(
                actions, objects, destinations,
                start={'x_mm': pendant['x_mm'], 'y_mm': pendant['y_mm'], 'z_mm': pendant['z_mm']},
                travel_z_mm=self.task_travel_z_mm,
                grasp_z_mm=self.task_grasp_z_mm,
                grasp_rotvec=grasp_rotvec,
                carry_rotvec=approach,
                place_rotvec=place_rotvec)
        except TaskPlanError as e:
            raise RuntimeError(str(e))

    def _apply_gripper_to_scene(self, leg: Dict) -> None:
        """Keep the scene honest about an instrument the gripper has just taken or let go.

        A closed grasp is the moment an object stops being where it was detected: it is in the
        jaws, and its stored box and grasp describe pixels it has left. Leaving it in the scene
        is what made a picked instrument keep drawing on the stream, and worse, keep looking
        like a valid target - a second command naming it would have sent the arm back to bare
        bench.

        A release does NOT put it back. Where it landed was never observed; it was dropped from
        the release height and may have rolled or settled askew. The honest answer to "where is
        it now" is a fresh detection, which is exactly what "mach eine Erkennung" is for.
        """
        if leg.get('kind') != 'gripper':
            return
        changed = self.scene.apply_gripper(leg['gripper'], leg.get('object') or '')
        if changed is not None:
            self.get_logger().info(
                'scene: ' + (f"'{changed.get('label') or leg.get('object')}' is now held, "
                             f'removed from the bench' if leg['gripper'] == 'pick'
                             else f"released '{changed.get('label')}'"))
        self.scene_ros.publish()

    def _run_detection(self) -> Dict:
        """Execute a `detect_instruments` leg: re-scan the workspace and store the result.

        Exactly what the GUI's "Detect instruments" button does, so a spoken "mach eine
        Erkennung" and a click end in the same place - one scene, one stamp, and the operator's
        screen showing whichever ran last.
        """
        try:
            scene = self.refresh_scene()
        except (RuntimeError, TimeoutError, ValueError) as e:
            return {'success': False, 'message': str(e)}
        found = len((scene.get('objects') or {}).get('objects') or [])
        return {'success': True,
                'message': f'{found} instrument(s) detected',
                'objects_stamp': (scene.get('objects') or {}).get('stamp')}

    def execute_task(self, actions: List[Dict], dry_run: bool = True,
                     objects_stamp: Optional[float] = None) -> Dict:
        """Re-validate a chain against the live scene and, unless dry_run, run it.

        THIS MOVES THE ROBOT when dry_run is false and the plan contains motion. It takes
        self.moving for the WHOLE chain, not per leg: a pick-and-place interrupted halfway leaves
        an instrument in the jaws somewhere over the bench, so the GUI must not be able to start a
        move in the middle of one.

        dry_run is the default on purpose. The legs it returns are the exact waypoints that would
        be sent, in pendant millimetres, so a spoken command can be checked against the teach
        pendant before it is ever allowed to move anything. `moves_robot` in the returned plan
        says whether there is anything to be careful about - a detection-only chain has nothing.

        There is no retreat leg and no return-to-start, matching move_to_pixel: the arm stays
        where the chain left it, so an operator can see what happened.
        """
        if not actions:
            raise ValueError('the action chain is empty')

        objects, destinations = self._resolve_task_entities(actions)
        legs = self._task_legs(actions, objects, destinations)
        moves = is_motion(legs)
        live_stamp = float(self.scene.objects().get('stamp') or 0.0)

        # The vocabulary the caller spoke against was built from one detection cycle. If another
        # has run since, "Schere A" may now be a different instrument - refuse rather than move to
        # whatever currently holds that label.
        #
        # Skipped for a chain that moves nothing: a detection names no objects, and it is the very
        # thing an operator runs to fix a stale scene. Refusing it for staleness would leave them
        # with no way out but the GUI.
        if moves and objects_stamp is not None and abs(objects_stamp - live_stamp) > 1e-6:
            raise RuntimeError(
                f'the scene changed after this command was interpreted (stamp {objects_stamp} -> '
                f'{live_stamp}); say it again against the current scene')

        plan = {
            'dry_run': dry_run,
            'moves_robot': moves,
            'frame': self.pose_frame,
            'objects_stamp': live_stamp,
            'travel_z_mm': self.task_travel_z_mm,
            'grasp_z_mm': self.task_grasp_z_mm,
            'actions': actions,
            'legs': legs,
        }
        if dry_run:
            return {'success': True, **plan, 'steps': []}

        gripper_only = bool(legs) and all(leg.get('kind') == 'gripper' for leg in legs)
        with self.lock:
            halted = self.halted
        # While stopped only the jaws may move: "Greifer auf" to let go of something is exactly
        # what an operator may need with the arm frozen. Anything that moves the arm waits for
        # "weiter" or "abbrechen".
        if halted and moves and not gripper_only:
            raise RuntimeError(HALTED_MESSAGE)
        # Jaws while already stopped hold no lock (the paused chain has it) and get no pause gate
        # (they must not wait for the very resume they are running without).
        take_lock = moves and not (halted and gripper_only)

        if take_lock:
            with self.lock:
                if self.moving:
                    raise RuntimeError('a move is already in progress')
                self.moving = True
                self._chain_active = True
                self._resume_decision = None

        def gate(index, leg):
            return self._pause_gate(index, leg, len(legs))

        try:
            ok, steps = run_legs(
                legs,
                do_move=self._move_to_pose,
                do_gripper=self._set_gripper,
                do_detect=self._run_detection,
                # Fires per successful leg, so an instrument leaves the scene the moment the
                # jaws actually close on it rather than when the whole chain finishes - a chain
                # that fails on the carry has still picked the thing up.
                after_success=self._apply_gripper_to_scene,
                # Pauses on "Stopp", re-runs the interrupted leg on "weiter", ends on "abbrechen".
                before_leg=gate if take_lock else None)
            cancelled = any(step.get('cancelled') for step in steps)
            return {'success': ok, 'cancelled': cancelled, **plan, 'steps': steps}
        finally:
            if take_lock:
                with self.lock:
                    self.moving = False
                    self._chain_active = False
                    self._resume_decision = None
                    self.paused = None

    # --- Tasks ---

    def save_task(self, task_name: str, grasp_run=KEEP_GRASP_RUN):
        """Store the session's topics, stages and waypoints as `task_name`. grasp_run: the task's
        predefined grasp poses ({file, clearance_m, tcp}, see calib_api's /grasps/record), None to
        drop them, or left out to keep whatever the task had."""
        tasks = self.load_tasks()
        if grasp_run is KEEP_GRASP_RUN:
            grasp_run = (tasks.get(task_name) or {}).get('grasp_run')
        tasks[task_name] = {
            'created': datetime.now().isoformat(),
            'topics': list(self.selected_topics),
            'stage_labels': list(self.known_stage_labels),
            'waypoints': list(self.waypoints),
            'tool_z_offset_m': self.tool_z_offset,
            'pose_frame': self.pose_frame,
            'waypoint_format': 'pendant_base_mm_rotvec_v2',
        }
        if grasp_run:
            tasks[task_name]['grasp_run'] = grasp_run
        with open(TASKS_FILE, 'w') as f:
            json.dump(tasks, f, indent=2)
        self._set_current_task(task_name)

    def delete_task(self, task_name: str):
        """Remove a saved task; its recordings stay where they are. If it is the current one, the
        session goes back to what it is at startup: no task, so nothing can be recorded until
        another is loaded. Caller must check recording state first (see delete_task route)."""
        tasks = self.load_tasks()
        del tasks[task_name]
        with open(TASKS_FILE, 'w') as f:
            json.dump(tasks, f, indent=2)
        if self.current_task_name == task_name:
            self.set_selected_topics(DEFAULT_RECORD_TOPICS)
            self.set_stage_labels([])
            self.set_waypoints([])
            self._set_current_task(None)

    def load_tasks(self) -> Dict:
        if os.path.exists(TASKS_FILE):
            try:
                with open(TASKS_FILE, 'r') as f:
                    return json.load(f)
            except json.JSONDecodeError:
                return {}
        return {}

    def apply_task(self, task_name: str) -> Dict:
        """Re-apply a saved task's topic selection and stage vocabulary to the
        current session — including publishing the topic selection to RecorderNode,
        same as a manual checkbox change, so the next recording actually uses these
        topics. Caller must check recording state first (see load_task)."""
        tasks = self.load_tasks()
        if task_name not in tasks:
            raise KeyError(task_name)
        task = tasks[task_name]

        self.set_selected_topics(task.get('topics') or [])
        self.set_stage_labels(task.get('stage_labels') or task.get('phase_labels') or [])
        self.set_waypoints(task.get('waypoints') or [])
        self._set_current_task(task_name)

        warnings = []

        saved_offset = task.get('tool_z_offset_m')
        if saved_offset is not None and abs(float(saved_offset) - self.tool_z_offset) > 1e-4:
            warnings.append(
                f"Task was taught with tool_z_offset={float(saved_offset):.4f} m but "
                f"this node is configured for {self.tool_z_offset:.4f} m — the "
                f"pendant-equivalent readout and distance estimates will be off by "
                f"{abs(float(saved_offset) - self.tool_z_offset) * 1000:.1f} mm "
                f"(the poses sent to the planner are unaffected).")

        saved_frame = task.get('pose_frame')
        if saved_frame and saved_frame != self.pose_frame:
            warnings.append(
                f"Task waypoints were taught in frame '{saved_frame}' but this node "
                f"sends poses in '{self.pose_frame}' — do NOT run this trajectory "
                f"until the frames match.")

        offset_warning = ' '.join(warnings) if warnings else None
        if offset_warning:
            self.get_logger().warn(offset_warning)

        return {
            'topics': self.selected_topics,
            'stage_labels': self.known_stage_labels,
            'waypoints': self.waypoints,
            'task_name': self.current_task_name,
            'tool_z_offset_m': self.tool_z_offset,
            'pose_frame': self.pose_frame,
            'grasp_run': task.get('grasp_run'),
            'warning': offset_warning,
        }
    
# --- FastAPI app ---

node: Optional[ApiServerNode] = None
app = FastAPI(title='SteriBot Data Acquisition')


@app.exception_handler(RobotDisabled)
async def _robot_disabled(_request, exc: RobotDisabled):
    """A robot-only route reached with DATA_ACQUIS_ROBOT off.

    Reachable from a browser tab left open across a restart into the other profile, or
    from a script. 503 rather than 404: the route exists, this deployment just has
    nothing behind it.
    """
    return JSONResponse(status_code=503, content={'detail': str(exc)})


class WaypointIn(BaseModel):
    """FIX: rx/ry/rz are the pendant's RX/RY/RZ — a ROTATION VECTOR in radians, not
    Euler angles. The old roll_rad/pitch_rad/yaw_rad names are accepted for
    backwards compatibility with saved tasks and older frontends, but are
    deprecated; see normalize_waypoint()."""
    x_mm: float
    y_mm: float
    z_mm: float
    rx_rad: Optional[float] = None
    ry_rad: Optional[float] = None
    rz_rad: Optional[float] = None
    # deprecated aliases — misnamed, never actually Euler angles
    roll_rad: Optional[float] = None
    pitch_rad: Optional[float] = None
    yaw_rad: Optional[float] = None
    label: Optional[str] = None
    # end-effector action to perform once this waypoint's pose is reached:
    # 'pick' (close), 'place' (open), 'none' (default, no change) — see
    # normalize_waypoint() and ApiServerNode._set_gripper().
    gripper: Optional[str] = None


class PixelIn(BaseModel):
    """A pixel in the CirLog image AS PUBLISHED on /cirlog/image_raw/compressed.

    Keep in sync with the click handler in CameraStreamCard.jsx: the browser scales the
    MJPEG stream to fit its container with objectFit:contain, so the frontend must undo
    both the letterboxing and the display scale before posting here. /cirlog/camera_info
    reports the published width/height these coordinates are measured against."""
    u: float
    v: float
    # Work-plane height in the reprojection node's plane_frame, in metres. Omit to use the
    # node's configured plane_z, which is the normal case.
    plane_z: Optional[float] = None


class MoveToPixelIn(PixelIn):
    # 'pick' closes the gripper at the target, 'place' opens it, 'none' leaves it alone.
    # Keep in sync with GRIPPER_ACTIONS in this file.
    gripper: Optional[str] = None
    # True lowers the tool to the work plane after travelling over the target. False moves
    # in X/Y only, holding the current height — the safe way to check aim first.
    descend: bool = True
    # Image-plane grasp angle in radians, straight from GraspRect.angle. Supply it and the
    # wrist is turned so the jaws close along that direction and the tool goes exactly
    # vertical; omit it and orientation behaves as it always did. Applies to both legs, so
    # descend=false previews the real orientation.
    grasp_angle: Optional[float] = None
    # Without a grasp_angle: put the tool exactly vertical anyway, keeping its yaw. What a
    # manual click with no drag sends. Ignored when grasp_angle is given (that is vertical too).
    tool_down: bool = False
    # Travel-plane height in mm ABOVE the work plane. None uses the node's
    # travel_standoff_mm; negative means "hold the tool's current height" (the older
    # behaviour, where the operator sets the travel height by jogging).
    standoff_mm: Optional[float] = None


class GraspYawIn(PixelIn):
    # Image-plane grasp angle in radians (GraspRect.angle).
    grasp_angle: float


class RoiIn(BaseModel):
    """A search rectangle in CirLog pixels, same coordinates as PixelIn's u/v.

    Drawn by the operator in CameraStreamCard.jsx. Detection happens only inside it,
    which is what keeps the detector off background clutter, but results still come back
    in full-frame pixels."""
    x: int
    y: int
    width: int
    height: int


class DetectGraspIn(BaseModel):
    # Omit to search the whole frame (rarely what you want — the detector will happily
    # lock onto a cable or the robot arm).
    roi: Optional[RoiIn] = None
    # 0 uses the node's configured default.
    num_grasps: int = 0
    # None uses the node's configured default.
    q_threshold: Optional[float] = None


class StartInstrumentsIn(BaseModel):
    # Region in published-image pixels, same convention as the grasp ROI. Omit for the
    # whole frame — rarely what you want, the detector will find the bench too.
    roi: Optional[RoiIn] = None
    # Required alongside a pixel roi: the backend normalises it for the camera, and these
    # are what it normalises against. The GUI sends the stream's natural size.
    image_width: int = 0
    image_height: int = 0


class DetectInstrumentsIn(BaseModel):
    # True waits for the next inference cycle (fresher, ~a second slower); false takes the
    # last finished one.
    wait_for_next: bool = True


class InstrumentGraspsIn(DetectInstrumentsIn):
    # Per instrument. 0 uses the grasp node's default.
    num_grasps: int = 0
    q_threshold: Optional[float] = None


class TaskIn(BaseModel):
    name: str
    topics: Optional[List[str]] = None
    stage_labels: Optional[List[str]] = None
    waypoints: Optional[List[WaypointIn]] = None
    # Predefined grasp poses for "Start Recording" ({file, clearance_m, tcp}). Sent as null: the
    # task has none. Not sent at all: the task keeps what it had.
    grasp_run: Optional[Dict] = None


class TopicsIn(BaseModel):
    topics: List[str]


class WaypointsIn(BaseModel):
    waypoints: List[WaypointIn]


class StageIn(BaseModel):
    stage: str


class StageLabelsIn(BaseModel):
    labels: List[str]


class ToolOffsetIn(BaseModel):
    tool_z_offset_m: float


class PixelIn2D(BaseModel):
    """One point in published-CirLog pixels — the same u/v as PixelIn and DetectGrasp's roi."""
    u: float
    v: float


class ContainerIn(BaseModel):
    """A container ("Ablageort") as drawn in the GUI: four corners, in any orientation.

    Four free points rather than a dragged box. A rectangle ON THE BENCH appears as a TRAPEZOID
    through this camera, so an image-aligned box could only ever approximate the real patch of
    work surface; free corners trace it, and the reprojected footprint is then a true rectangle
    in metres — which is what makes aligning the gripper to its longest edge mean anything.

    Corners may be given clockwise or anticlockwise, but they must be a traversal of the shape:
    consecutive points are joined, so clicking two opposite corners in the middle of the sequence
    produces a bowtie whose "inside" is nonsense.

    image_width/image_height are the stream's naturalWidth/naturalHeight. They are required
    because the corners are only meaningful against the resolution they were drawn at: the CirLog
    node's max_width decides what a "published pixel" is, and a container drawn at one size
    addresses a different patch of bench at another.

    Omit `id` to create; pass an existing one to update it in place, which is how a rename or a
    corner drag keeps the id that SceneObject.container_id already points at."""
    name: str
    polygon: List[PixelIn2D]
    image_width: int
    image_height: int
    # Release height above the work plane, in metres. Not a clearance calculation — just how far
    # above the plane to let go.
    place_height_m: float = DEFAULT_PLACE_HEIGHT_M
    id: Optional[str] = None


class DetectionRegionIn(BaseModel):
    """The rectangle the camera's instrument detector searches, in published-CirLog pixels.

    Recorded WITHOUT starting a detection: drawing a box is the operator saying where the work
    area is, not asking for inference to run. Omit `roi` to mean the whole frame."""
    roi: Optional[RoiIn] = None
    image_width: int
    image_height: int


class SceneRefreshIn(BaseModel):
    # Same knobs as /api/vision/instruments/grasps, since that is the work a refresh does.
    wait_for_next: bool = True
    num_grasps: int = 0
    q_threshold: Optional[float] = None


class TaskActionIn(BaseModel):
    """One primitive from the command interpreter's `actions` list.

    `object` and `destination` are SPOKEN LABELS as handed out by GET /api/scene/vocabulary
    ("Schere A", "Ablageort B"), not scene ids — the interpreter works in the words a person
    says, and this is the same vocabulary it was given to validate against."""
    command: str
    object: str = ''
    destination: str = ''


class ExecuteTaskIn(BaseModel):
    actions: List[TaskActionIn]
    # Defaults to a dry run. A voice command reaches this endpoint without a human having looked
    # at it, so "move the arm" has to be the thing you ask for explicitly, not the thing you get
    # by forgetting a field.
    dry_run: bool = True
    # objects_stamp from the vocabulary call. Optional, but pass it: it refuses a chain that was
    # interpreted against a scene which has since been re-detected, where "Schere A" may now be a
    # different instrument.
    objects_stamp: Optional[float] = None


class InstrumentNamesIn(BaseModel):
    # Catalogue code -> human-readable name, e.g. {"BT623R": "Nadelhalter"}. Replaces the whole
    # table; codes left out fall back to displaying themselves.
    names: Dict[str, str]
    # Catalogue code -> Ablageort ID, e.g. {"BT623R": "box"}. Where that kind of instrument
    # belongs, for a sorting station: a spoken command to place one anywhere else is refused.
    #
    # The container ID, not its name, so renaming an Ablageort keeps the assignment. A code left
    # out may be placed anywhere ("any"), which is the default. Omit the field entirely to leave
    # the assignments untouched — sending {} clears them all.
    placements: Optional[Dict[str, str]] = None


@app.get('/api/status')
def get_status():
    n = node
    # Before taking n.lock — topic_rates() takes it itself.
    topic_rates = n.topic_rates()
    with n.lock:
        msgs = {k: (v.copy() if v else None) for k, v in n.last_messages.items()}
        cameras = list(n.camera_topics.keys())
        camera_ts = dict(n.camera_frame_ts)

    now = _now()
    # One read, not three: objects() deep-copies the whole snapshot, and this endpoint is polled
    # once a second.
    scene_objects = n.scene.objects()
    return {
        # Which optional GUI tabs this backend serves. Rides on the status poll so the tab bar
        # appears without a second request.
        # 'robot' is DATA_ACQUIS_ROBOT: with it off there is no arm, gripper, grasp
        # detection or reprojection behind this backend, and the GUI drops those
        # controls entirely rather than showing them permanently greyed out.
        'features': {
            'annotation': ANNOTATION_ENABLED,
            'demo': DEMO_ENABLED,
            'calib': CALIB_ENABLED,
            'registration': REGISTRATION_ENABLED,
            'robot': ROBOT_ENABLED,
        },
        'recording': n.recording,
        'recording_started_at': n.recording_started_at,
        'elapsed_seconds': (now - n.recording_started_at) if n.recording and n.recording_started_at else 0,
        'services_ready': {
            'start': n.start_rec_client.service_is_ready(),
            'stop': n.stop_rec_client.service_is_ready(),
            'move_to_start': n.move_joints_client.service_is_ready(),
            'follow_trajectory': n.move_to_pose_client.service_is_ready(),
            'gripper': n.gripper_command_client.service_is_ready(),
            # Drawing a container reprojects five pixels, so pixel_to_base being up is exactly
            # the condition for the containers UI to be usable. Reported separately from the
            # detector: containers can be drawn with no detector running at all.
            'reprojection': n.pixel_to_base_client.service_is_ready(),
            'instrument_detection': n.get_detections_client.service_is_ready(),
            'grasp_detection': n.detect_grasp_client.service_is_ready(),
        },
        'last_messages': msgs,
        'cameras': [
            {'name': name, 'stale': (now - camera_ts.get(name, 0)) > STALE_AFTER_S}
            for name in cameras
        ],
        'current_stage': n.current_stage,
        'current_task': n.current_task_name,
        'moving': n.moving,
        # The software stop. `paused` is set while a voice chain waits at its pause gate, so the
        # GUI can say which step "weiter" will re-run.
        'halted': n.halted,
        'paused': n.paused,
        'tool_z_offset_m': n.tool_z_offset,
        # {topic: {hz, baseline_hz, status, monitored, detail}} — populated only while
        # recording. Rides on /api/status rather than /api/topics because the GUI polls
        # this once a second and the topic list only every four, and a rate readout that
        # updates every four seconds is no use for spotting a stream dying.
        'recorded_topics': n.selected_topics if n.recording else [],
        'topic_rates': topic_rates,
        # Counts only, so the once-a-second status poll does not drag the whole scene along;
        # the GUI fetches /api/scene when it actually needs the contents.
        'scene': {
            'container_count': len(n.scene.containers()),
            'object_count': len(scene_objects.get('objects') or []),
            'objects_stamp': scene_objects.get('stamp') or 0.0,
            # What the GUI watches. The stamp only moves on a detection or a rename, so a pick,
            # which removes a box from the stream, has to be signalled separately.
            'objects_revision': scene_objects.get('revision') or 0,
            # What the gripper is holding, as far as the scene knows. The GUI shows it because
            # otherwise a detection box vanishing mid-session has no visible explanation.
            'held': n.scene.held(),
        },
    }


def _refuse_during_grasp_recording(what: str) -> None:
    """A grasp recording run (calib_api /grasps/record) starts and stops its own bags, one per
    object, and needs the task to stay put in between."""
    if CALIB_ENABLED and calib_api.recording_run_active():
        raise HTTPException(status_code=409, detail=(
            f'{what} geht nicht während einer Greifposen-Aufnahme - dort „Lauf beenden“ oder '
            'Stopp.'))


@app.post('/api/recording/start')
def start_recording():
    n = node
    _refuse_during_grasp_recording('Start Recording')
    if not n.current_task_name:
        raise HTTPException(status_code=409, detail='Select or create a task before starting a recording')
    if not n.start_rec_client.service_is_ready():
        raise HTTPException(status_code=503, detail='start_recording service not available')
    future = n.start_rec_client.call_async(Trigger.Request())
    result = _wait_for_future(n, future)
    if result is None:
        # The call may still land — n.recording is driven by the /recording_status
        # subscription, not by this response, so /api/status will self-correct.
        raise HTTPException(
            status_code=504,
            detail='start_recording call timed out; check status, it may have started anyway')
    return {'success': result.success, 'message': result.message}


@app.post('/api/recording/stop')
def stop_recording():
    n = node
    _refuse_during_grasp_recording('Stop Recording')
    if not n.stop_rec_client.service_is_ready():
        raise HTTPException(status_code=503, detail='stop_recording service not available')
    future = n.stop_rec_client.call_async(Trigger.Request())
    result = _wait_for_future(n, future)
    if result is None:
        # Same reasoning as start_recording: don't guess — the RecorderNode's own
        # finally-block always resets its state and broadcasts it within the same
        # window, so the GUI will pick up the real state shortly regardless.
        raise HTTPException(
            status_code=504,
            detail='stop_recording call timed out; check status, it may have stopped anyway')
    return {'success': result.success, 'message': result.message}


@app.post('/api/robot/move_to_start')
def move_to_start():
    n = node
    if not n.move_joints_client.service_is_ready():
        raise HTTPException(status_code=503, detail='moveit_services /move_joints service not available')
    try:
        result = n.drive_to_start_position()
    except RuntimeError as e:
        raise HTTPException(status_code=409, detail=str(e))
    except TimeoutError:
        # As with start/stop recording: the call may still land at the planner even
        # though we gave up waiting — don't guess at the outcome here.
        raise HTTPException(
            status_code=504,
            detail='move_to_start call timed out; check the robot before sending another command')
    if not result['success']:
        raise HTTPException(status_code=500, detail=result['message'] or 'Move to start position failed')
    return result


@app.post('/api/robot/follow_trajectory')
def follow_trajectory():
    n = node
    if not n.move_to_pose_client.service_is_ready():
        raise HTTPException(status_code=503, detail='moveit_services /move_to_pose service not available')
    try:
        result = n.follow_trajectory()
    except RuntimeError as e:
        raise HTTPException(status_code=409, detail=str(e))
    except TimeoutError:
        raise HTTPException(
            status_code=504,
            detail='follow_trajectory call timed out; check the robot before sending another command')
    if not result['success']:
        raise HTTPException(status_code=500, detail=result['message'] or 'Follow trajectory failed')
    return result


@app.post('/api/robot/stop')
def post_robot_stop():
    """SOFTWARE stop: halt every arm motion this backend drives. Not a safety function.

    Answers at once. `arm.success` false means ur_mover did not confirm the halt - the arm may
    still be moving - and the response says so rather than pretending. While stopped every arm
    motion is refused; open/close gripper is still allowed.
    """
    # A running policy is switched off first, so it cannot send the next trajectory into the
    # halt it is about to be hit by.
    policy = demo_api.stop_policy() if DEMO_ENABLED else None
    result = node.stop_robot()
    if policy is not None and isinstance(result, dict):
        result['policy'] = policy
    return result


@app.post('/api/robot/continue')
def post_robot_continue():
    """Clear the stop; a paused voice chain re-runs the step it was interrupted in.

    Interrupted click-to-move and Follow Trajectory are not resumed - they were cancelled.
    """
    return node.continue_robot()


@app.post('/api/robot/cancel')
def post_robot_cancel():
    """Clear the stop and discard a paused voice chain. The arm stays where it halted."""
    return node.cancel_robot()


@app.get('/api/robot/current_pose')
def get_current_pose():
    """FIX: live tool0 pose from tf, plus the equivalent pendant readout. If the
    'pendant_equivalent' block does not match what the teach pendant displays, then
    tool_z_offset or the frame convention is wrong — fix that before moving."""
    pose = node.current_tool0_pose()
    if pose is None:
        raise HTTPException(
            status_code=503,
            detail='tf transform base_link->tool0 not available (is the driver up?)')
    return pose


@app.post('/api/robot/preview_waypoint')
def preview_waypoint(body: WaypointIn):
    """FIX: dry run — convert a pendant waypoint and report the resulting tool0
    target plus its distance from the current pose. Nothing moves. Use this on the
    arm's *current* pendant reading first: distance_m should come out near zero."""
    try:
        return node.convert_waypoint(body.dict())
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.get('/api/vision/plane_z')
def get_plane_z():
    """The work-plane height the reprojection node is configured with, in metres.

    `plane_z: null` when the node has not been reached yet - a normal state, not an error,
    so this stays 200 and the caller shows "node default" rather than a made-up number.
    Every reprojection can override it per call; this is only the starting point."""
    return {'plane_z': node.plane_z_default()}


@app.post('/api/vision/pixel_to_base')
def post_pixel_to_base(body: PixelIn):
    """Dry run: reproject a CirLog pixel onto the work plane. Nothing moves.

    Same role as /api/robot/preview_waypoint — look at the answer before committing to
    it. Sanity check: click a spot the tool is currently touching and compare against
    /api/robot/current_pose's pendant_equivalent."""
    try:
        return node.pixel_to_base(body.u, body.v, body.plane_z)
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    except TimeoutError:
        raise HTTPException(status_code=504, detail='pixel_to_base call timed out')


@app.post('/api/vision/detect_grasp')
def post_detect_grasp(body: DetectGraspIn):
    """Detect grasp rectangles in the current CirLog frame. Nothing moves.

    The companion to /api/vision/pixel_to_base: that one answers "where is this pixel in
    the world", this one answers "which pixel should I be pointing at". Feed a returned
    grasp's u/v straight into /api/vision/pixel_to_base or /api/vision/move_to_pixel —
    the coordinates are full-frame CirLog pixels either way, so the ROI is invisible to
    everything downstream.

    Expect this to take a second or two: the detector waits for a frame newer than the
    request, and CirLog runs at 0.5 Hz."""
    try:
        return node.detect_grasp(
            roi=body.roi.dict() if body.roi else None,
            num_grasps=body.num_grasps,
            q_threshold=body.q_threshold)
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    except TimeoutError:
        raise HTTPException(status_code=504, detail='detect_grasp call timed out')


@app.post('/api/vision/instruments/start')
def post_start_instruments(body: StartInstrumentsIn):
    """Start the camera's instrument detector over a region. Nothing moves.

    The region is chosen once by the operator and then stays put; detections are polled
    separately. Starting again with a different region replaces the running process."""
    try:
        return node.start_instrument_detection(
            roi=body.roi.dict() if body.roi else None,
            image_width=body.image_width,
            image_height=body.image_height)
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    except TimeoutError:
        raise HTTPException(status_code=504, detail='start_instrument_detection timed out')


@app.post('/api/vision/instruments/stop')
def post_stop_instruments():
    """Stop the camera's instrument detector, freeing it for the next operator."""
    try:
        return node.stop_instrument_detection()
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    except TimeoutError:
        raise HTTPException(status_code=504, detail='stop_instrument_detection timed out')


@app.post('/api/vision/instruments/detect')
def post_detect_instruments(body: DetectInstrumentsIn):
    """One cycle of instrument detections. Nothing moves.

    Boxes come back in published-image pixels, the same coordinates a click produces, so
    they can be drawn on the stream and fed to detect_grasp without conversion."""
    try:
        return node.detect_instruments(wait_for_next=body.wait_for_next)
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    except TimeoutError:
        raise HTTPException(status_code=504, detail='get_instrument_detections timed out')


@app.post('/api/vision/instruments/grasps')
def post_instrument_grasps(body: InstrumentGraspsIn):
    """Detect instruments, then grasp rectangles inside each one. Nothing moves.

    The replacement for dragging a search box by hand: every returned grasp belongs to a
    named object instead of to whatever scored highest in the frame. Expect this to take a
    few seconds — it is one detection cycle plus one grasp pass per instrument, each
    waiting on a fresh 0.5 Hz frame."""
    try:
        return node.detect_instrument_grasps(
            num_grasps=body.num_grasps,
            q_threshold=body.q_threshold,
            wait_for_next=body.wait_for_next)
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    except TimeoutError:
        raise HTTPException(status_code=504, detail='instrument grasp detection timed out')


@app.post('/api/vision/grasp_yaw')
def post_grasp_yaw(body: GraspYawIn):
    """Dry run: what wrist yaw would this grasp angle command? Nothing moves.

    The orientation counterpart to /api/vision/pixel_to_base, and the tool for setting
    grasp_yaw_offset_rad: send a grasp whose direction you can see, compare the returned
    yaw against where the jaws actually end up, and put the difference in the parameter."""
    try:
        axis = node.grasp_axis_yaw(body.u, body.v, body.grasp_angle, body.plane_z)
        wanted = axis['yaw_rad'] - node.grasp_yaw_offset
        return {
            **axis,
            'yaw_offset_rad': node.grasp_yaw_offset,
            'commanded_tool_yaw_rad': wanted,
            'rotvec': dict(zip(('rx_rad', 'ry_rad', 'rz_rad'), rotvec_tool_down(wanted))),
        }
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    except TimeoutError:
        raise HTTPException(status_code=504, detail='pixel_to_base call timed out')


@app.post('/api/vision/move_to_pixel')
def post_move_to_pixel(body: MoveToPixelIn):
    """Reproject a CirLog pixel and drive the arm there.

    THIS MOVES THE ROBOT. Travels over the target in X/Y at the tool's current height,
    then lowers to the work plane if descend is true. A descending move also squares the
    tool to the surface (RZ = 0). Send descend=false first to verify the arm is over the
    intended spot before letting it go down. Nothing retreats afterwards — the arm stays
    where it was sent."""
    n = node
    try:
        result = n.move_to_pixel(
            body.u, body.v,
            plane_z=body.plane_z,
            gripper=(body.gripper or 'none'),
            descend=body.descend,
            grasp_angle=body.grasp_angle,
            standoff_mm=body.standoff_mm,
            tool_down=body.tool_down)
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    except RuntimeError as e:
        raise HTTPException(status_code=409, detail=str(e))
    except TimeoutError:
        raise HTTPException(
            status_code=504,
            detail='move_to_pixel call timed out; check the robot before sending another command')
    if not result['success']:
        failed = next((s for s in result['steps'] if not s.get('success')), None)
        raise HTTPException(
            status_code=500,
            detail=(f"move_to_pixel failed at '{failed['step']}': {failed.get('message')}"
                    if failed else 'move_to_pixel failed'))
    return result


# --- Scene: objects + containers -------------------------------------------------
#
# The read side is duplicated over ROS (/scene/get_scene, latched /scene/state) so a motion node
# never has to speak HTTP to the operator's web server. These endpoints exist for the GUI and for
# anything already talking to this API.


@app.get('/api/scene')
def get_scene():
    """The whole scene: the last detection's objects plus every container.

    Read-only and instant — it serves what is stored, it does not look at the camera. Use
    /api/scene/refresh when you need the objects to be current."""
    return node.scene.snapshot()


@app.post('/api/scene/refresh')
def post_scene_refresh(body: SceneRefreshIn):
    """Re-detect, re-grasp, re-reproject, store, and return the new scene. Nothing moves.

    The same work as /api/vision/instruments/grasps, but the answer is persisted rather than only
    returned. Expect seconds: one detection cycle, one grasp pass per instrument, and a
    reprojection each, against a camera publishing at 0.5 Hz."""
    try:
        return node.refresh_scene(
            wait_for_next=body.wait_for_next,
            num_grasps=body.num_grasps,
            q_threshold=body.q_threshold)
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))
    except TimeoutError:
        raise HTTPException(status_code=504, detail='scene refresh timed out')


@app.get('/api/scene/objects')
def get_scene_objects():
    """The last stored detection. `stamp` of 0 means none has ever run, which is not the same
    as an empty `objects` list with a real stamp — that one means the bench was clear."""
    return node.scene.objects()


@app.delete('/api/scene/objects')
def delete_scene_objects():
    """Discard the stored detection. Containers and the held object are untouched.

    The scene is shared - it is served over ROS as well as to this GUI - so this is a real
    state change, not a GUI-local reset: every reader stops seeing those objects."""
    node.scene.clear_objects()
    node.scene_ros.publish()
    return node.scene.objects()


@app.get('/api/scene/containers')
def get_scene_containers():
    return {'containers': node.scene.containers()}


@app.post('/api/scene/containers')
def post_scene_container(body: ContainerIn):
    """Create or update a container from four corners drawn on the CirLog stream.

    Reprojects the four corners and the centre onto the work plane, so the answer is a real
    base-frame footprint rather than a shape on a picture, and derives the direction of its
    longest edge — which is what a placing move turns the wrist to. Needs the camera, TF and
    pixel_to_base_node alive; a container whose reprojection partly failed is still stored, with
    `warning` saying what is missing."""
    try:
        return node.upsert_container(
            name=body.name,
            polygon=[pt.dict() for pt in body.polygon],
            image_width=body.image_width,
            image_height=body.image_height,
            place_height_m=body.place_height_m,
            container_id=body.id)
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    except KeyError:
        raise HTTPException(status_code=404, detail=f"no container '{body.id}'")
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))


@app.delete('/api/scene/containers/{container_id}')
def delete_scene_container(container_id: str):
    if not node.delete_container(container_id):
        raise HTTPException(status_code=404, detail=f"no container '{container_id}'")
    return {'deleted': container_id}


@app.post('/api/scene/containers/reproject')
def post_reproject_containers():
    """Re-derive every container's base-frame geometry from its stored rectangle.

    Run this after the camera is recalibrated or moved — the rectangles are still where the
    operator drew them, but the metres they were turned into are stale."""
    try:
        return {'containers': node.reproject_containers()}
    except RuntimeError as e:
        raise HTTPException(status_code=503, detail=str(e))


@app.get('/api/scene/vocabulary')
def get_scene_vocabulary():
    """The names a voice command may use right now, plus the scene stamp they came from.

    This is what a voice client sends to the command interpreter as its workspace context, so the
    model only ever validates against things that are actually on the bench. Objects are spoken
    labels — display_name, lettered "Schere A"/"Schere B" when a name repeats; destinations are
    the container names as the operator typed them."""
    return node.spoken_vocabulary()


@app.post('/api/scene/execute')
def post_scene_execute(body: ExecuteTaskIn):
    """Run a command interpreter's action chain against the live scene.

    THIS MOVES THE ROBOT when dry_run is false — and unlike /api/vision/move_to_pixel, which an
    operator triggers by clicking a point they are looking at, this can be reached by a spoken
    sentence. Hence the dry-run default and the stamp check.

    Every name is re-resolved here against the scene this process holds, whatever the caller
    believes it already validated: this is the last step before the arm moves. Unknown names are
    a 400 with the known ones listed, a stale scene is a 409."""
    try:
        return node.execute_task(
            actions=[a.dict() for a in body.actions],
            dry_run=body.dry_run,
            objects_stamp=body.objects_stamp)
    except LookupError as e:
        raise HTTPException(status_code=400, detail=str(e))
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    except RuntimeError as e:
        raise HTTPException(status_code=409, detail=str(e))
    except TimeoutError:
        raise HTTPException(
            status_code=504,
            detail='a task step timed out; check the robot before sending another command')


@app.get('/api/scene/detection_region')
def get_detection_region():
    """Return the region the camera's detector searches, or null if none has been set.

    Persisted, so it survives a restart of this node, of the camera node, and of the operator's
    browser — which is the whole point: until it was stored here it lived only in one browser's
    localStorage, and nothing on the robot could start a detection by itself.
    """
    return {'detection_region': node.scene.detection_region()}


@app.put('/api/scene/detection_region')
def put_detection_region(body: DetectionRegionIn):
    """Record where to look. Starts nothing and moves nothing.

    Separate from /api/vision/instruments/start on purpose: dragging a box says where the work
    area is, and should not also fire off a round of inference. The start endpoint records the
    region too, so either route teaches the robot the same thing.
    """
    if body.roi and not (body.image_width and body.image_height):
        raise HTTPException(
            status_code=400,
            detail='image_width and image_height are required with a pixel roi — without them '
                   'the region cannot be normalised for the camera')
    node.scene.set_detection_region(
        body.roi.dict() if body.roi else None,
        {'width': int(body.image_width), 'height': int(body.image_height)})
    return {'detection_region': node.scene.detection_region()}


@app.get('/api/scene/names')
def get_instrument_names():
    """The catalogue-code table: what to call each kind of instrument, and where it belongs.

    Both are optional per code and independent of each other. Empty is normal and fully
    supported: an unnamed code displays as itself, and an unassigned one may be placed anywhere.
    """
    return {'names': node.scene.names(), 'placements': node.scene.placements()}


@app.put('/api/scene/names')
def put_instrument_names(body: InstrumentNamesIn):
    """Replace the whole table, relabelling everything already in the scene.

    The change is immediate: stored objects get their display_name re-derived, /scene/state is
    republished so ROS consumers see the new names, and the objects stamp is bumped — which
    refuses any voice command that was interpreted against the old vocabulary.

    A blank name removes that code's mapping, so the code goes back to displaying as itself.
    An assignment naming an Ablageort that does not exist is dropped rather than stored."""
    saved = node.scene.set_names(body.names)
    # None means "not sent" - an older client that only knows about names must not silently wipe
    # every placement rule. {} is an explicit "clear them all".
    placements = (node.scene.placements() if body.placements is None
                  else node.scene.set_placements(body.placements))
    node.scene_ros.publish()
    return {'names': saved, 'placements': placements}


@app.get('/api/robot/tool_offset')
def get_tool_offset():
    return {'tool_z_offset_m': node.tool_z_offset}


@app.put('/api/robot/tool_offset')
def put_tool_offset(body: ToolOffsetIn):
    """Must match Installation -> TCP on the pendant. Changing this silently
    reinterprets every stored waypoint, so it is refused while the arm is moving."""
    with node.lock:
        if node.moving:
            raise HTTPException(status_code=409, detail='Cannot change the tool offset while moving')
        if not 0.0 <= body.tool_z_offset_m <= 1.5:
            raise HTTPException(status_code=400, detail='tool_z_offset_m must be within 0..1.5 m')
        node.tool_z_offset = float(body.tool_z_offset_m)
    node.get_logger().warn(f'tool_z_offset changed to {node.tool_z_offset:.4f} m')
    return {'tool_z_offset_m': node.tool_z_offset}


def _wait_for_future(n: ApiServerNode, future, timeout: float = 15.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if future.done():
            return future.result()
        time.sleep(0.02)
    return None


@app.get('/api/cameras')
def get_cameras():
    return {'cameras': list(node.camera_topics.keys())}


@app.get('/api/camera/{name}/stream')
def stream_camera(name: str):
    n = node
    if name not in n.camera_topics:
        raise HTTPException(status_code=404, detail=f"Unknown camera '{name}'")

    def frame_generator():
        idle = 0.0
        while True:
            with n.lock:
                frame = n.camera_frames.get(name)
            if frame is not None:
                idle = 0.0
                yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + frame + b'\r\n')
            else:
                idle += 0.1
                if idle > 15:
                    break
            time.sleep(0.1)

    return StreamingResponse(
        frame_generator(),
        media_type='multipart/x-mixed-replace; boundary=frame',
    )


@app.get('/api/camera/{name}/frame')
def camera_frame(name: str):
    """The camera's latest frame, one JPEG - for the small views of "Demo-Aufnahme (Real)", which
    fetch it again and again instead of each holding a stream: a browser keeps at most six
    connections to one host, and five streams would leave the page's polls one."""
    n = node
    if name not in n.camera_topics:
        raise HTTPException(status_code=404, detail=f"Unknown camera '{name}'")
    with n.lock:
        frame = n.camera_frames.get(name)
    if frame is None:
        raise HTTPException(status_code=503, detail=f"No frame from '{name}' yet")
    return Response(content=frame, media_type='image/jpeg', headers={'Cache-Control': 'no-store'})


@app.get('/api/topics')
def get_topics():
    return {
        'topics': node.get_available_topics(),
        'selected': node.selected_topics,
    }


@app.post('/api/topics/selected')
def post_selected_topics(body: TopicsIn):
    if node.recording:
        raise HTTPException(status_code=409, detail='Cannot change topic selection while recording')
    node.set_selected_topics(body.topics)
    return {'selected': node.selected_topics}


@app.get('/api/stage')
def get_stage():
    return {
        'current_stage': node.current_stage,
        'log': node.stage_log,
        'known_labels': node.known_stage_labels,
    }


@app.post('/api/stage')
def post_stage(body: StageIn):
    if not node.recording:
        raise HTTPException(status_code=409, detail='Start recording before selecting a stage')
    try:
        node.select_stage(body.stage)
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    return {
        'current_stage': node.current_stage,
        'log': node.stage_log,
        'known_labels': node.known_stage_labels,
    }


@app.post('/api/stage/labels')
def post_stage_labels(body: StageLabelsIn):
    """Define the predefined stage vocabulary — only allowed while not recording,
    since a task's stages are meant to stay fixed for the duration of a recording
    (only editable beforehand, or afterward for next time)."""
    if node.recording:
        raise HTTPException(status_code=409, detail='Cannot change stages while recording')
    node.set_stage_labels(body.labels)
    return {
        'current_stage': node.current_stage,
        'log': node.stage_log,
        'known_labels': node.known_stage_labels,
    }


@app.get('/api/tasks')
def get_tasks():
    return node.load_tasks()


@app.post('/api/tasks')
def post_task(body: TaskIn):
    if not body.name:
        raise HTTPException(status_code=400, detail='name is required')
    if node.recording:
        raise HTTPException(status_code=409, detail='Cannot save a task while recording')
    _refuse_during_grasp_recording('Task speichern')
    grasp_run = KEEP_GRASP_RUN
    if 'grasp_run' in body.model_fields_set:
        try:
            grasp_run = check_grasp_run(body.grasp_run) if body.grasp_run else None
        except CalibError as e:
            raise HTTPException(status_code=400, detail=str(e))
    if body.topics is not None:
        node.set_selected_topics(body.topics)
    if body.stage_labels is not None:
        node.set_stage_labels(body.stage_labels)
    if body.waypoints is not None:
        node.set_waypoints([w.dict() for w in body.waypoints])
    node.save_task(body.name, grasp_run)
    return node.load_tasks()


@app.get('/api/waypoints')
def get_waypoints():
    return {'waypoints': node.waypoints, 'tool_z_offset_m': node.tool_z_offset}


@app.put('/api/waypoints')
def put_waypoints(body: WaypointsIn):
    if node.recording:
        raise HTTPException(status_code=409, detail='Cannot change waypoints while recording')
    node.set_waypoints([w.dict() for w in body.waypoints])
    return {'waypoints': node.waypoints}


@app.post('/api/tasks/{name}/load')
def load_task(name: str):
    if node.recording:
        raise HTTPException(status_code=409, detail='Cannot load a task while recording')
    _refuse_during_grasp_recording('Task laden')
    try:
        return node.apply_task(name)
    except KeyError:
        raise HTTPException(status_code=404, detail=f"Task '{name}' not found")


# :path - a task name is free text and may hold a slash.
@app.delete('/api/tasks/{name:path}')
def delete_task(name: str):
    """Delete a saved task, not its recordings. Returns the remaining tasks, as post_task does."""
    if node.recording:
        raise HTTPException(status_code=409, detail='Cannot delete a task while recording')
    _refuse_during_grasp_recording('Task löschen')
    try:
        node.delete_task(name)
    except KeyError:
        raise HTTPException(status_code=404, detail=f"Task '{name}' not found")
    return node.load_tasks()


# Bag review/annotation (the GUI's second tab). Off unless docker-compose sets
# DATA_ACQUIS_ANNOTATION, and then only imported - a cell that just records never loads it.
# Included here, above the static mount: a route registered after the catch-all at '/' is shadowed.
ANNOTATION_ENABLED = os.environ.get('DATA_ACQUIS_ANNOTATION', '').strip().lower() in (
    '1', 'true', 'yes', 'on')

if ANNOTATION_ENABLED:
    from data_acquisition.annotation_api import router as annotation_router
    app.include_router(annotation_router)

# Demo view (the GUI's third tab): the two wrist cameras big, the TCP path being recorded, and an
# optional diffusion-policy switch (DATA_ACQUIS_POLICY). Same gating as the annotation tab.
DEMO_ENABLED = os.environ.get('DATA_ACQUIS_DEMO', '').strip().lower() in (
    '1', 'true', 'yes', 'on')

if DEMO_ENABLED:
    from data_acquisition import demo_api
    app.include_router(demo_api.router)

# Calibration capture (the GUI's fourth tab): Freedrive, record a joint trajectory, replay a range
# of it with a full-resolution photo per pose. Replaces graspit/robot_cali's Streamlit app.
CALIB_ENABLED = os.environ.get('DATA_ACQUIS_CALIB', '').strip().lower() in (
    '1', 'true', 'yes', 'on')

if CALIB_ENABLED:
    from data_acquisition import calib_api
    app.include_router(calib_api.router)

# Registration of a calibration capture by the external RegistrationPipeline (SAM-6D, then Isaac
# Sim), as a section of the calibration tab. Needs the docker socket; see registration_api.
REGISTRATION_ENABLED = CALIB_ENABLED and os.environ.get(
    'DATA_ACQUIS_REGISTRATION', '').strip().lower() in ('1', 'true', 'yes', 'on')

if REGISTRATION_ENABLED:
    from data_acquisition import registration_api
    app.include_router(registration_api.router)


class SpaStaticFiles(StaticFiles):
    """Serve the built GUI so a browser caches the bundles hard but never the page naming them.

    Vite gives every bundle a content hash (`index-B_ZN4LWv.js`), so `index.html` is the only
    unhashed file and the only thing that says which bundle is current. Served with NO
    Cache-Control at all - which is what a bare StaticFiles does - a browser falls back to
    heuristic caching (RFC 9111 4.2.2) and may reuse both the page and the bundle it names
    without ever revalidating.

    The result is one machine silently pinned to an old build while another shows the new one,
    with no error anywhere: the cached page asks for the cached bundle and both are served from
    disk. That is invisible from the server side and looks exactly like "the GUI stopped
    updating on that computer".

    So: revalidate the page every load, and let the hashed assets be cached forever, since a
    given hashed URL can never change contents.
    """

    async def get_response(self, path, scope):
        response = await super().get_response(path, scope)
        if response.status_code != 200:
            # Never tell a browser to hold on to a 404 - a missing bundle after a rebuild would
            # become permanent for that machine.
            return response
        if response.headers.get('content-type', '').startswith('text/html'):
            # no-cache means "you may keep it, but ask me before using it", so a rebuild is
            # picked up on the next load rather than whenever the heuristic happens to expire.
            response.headers['Cache-Control'] = 'no-cache'
        else:
            response.headers['Cache-Control'] = 'public, max-age=31536000, immutable'
        return response


if STATIC_DIR.exists():
    app.mount('/', SpaStaticFiles(directory=str(STATIC_DIR), html=True), name='static')


def main(args=None):
    global node

    parser = argparse.ArgumentParser(description='Data acquisition GUI backend')
    parser.add_argument('--test', action='store_true', help='Run in test mode with fake data')
    parser.add_argument('--port', type=int, default=5000)
    parsed_args, _ = parser.parse_known_args(args)

    # DATA_ACQUIS_TEST_MODE lets docker-compose toggle test mode without editing the
    # image's CMD — e.g. `environment: [DATA_ACQUIS_TEST_MODE=1]` on the service.
    env_test_mode = os.environ.get('DATA_ACQUIS_TEST_MODE', '').strip().lower() in ('1', 'true', 'yes', 'on')
    test_mode = parsed_args.test or env_test_mode

    rclpy.init()
    # No camera_topics here on purpose: the node resolves them itself, from its
    # `camera_topics` parameter, DATA_ACQUIS_CAMERAS, then DEFAULT_CAMERA_TOPICS.
    node = ApiServerNode(test_mode=test_mode)
    if DEMO_ENABLED:
        # Before spinning: it adds a timer and a subscription to this node.
        demo_api.attach(node)
    if CALIB_ENABLED:
        calib_api.attach(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    import uvicorn
    uvicorn.run(app, host='0.0.0.0', port=parsed_args.port,
        access_log=False,        # <- deaktiviert die "GET ... 200 OK"-Zeilen
    log_level="warning",     # <- optional: nur Warnungen/Fehler
    )


if __name__ == '__main__':
    main()
