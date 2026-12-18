"""Which half of this package a process runs as: a full robot cell, or streams only.

`DATA_ACQUIS_ROBOT` is the switch, and it defaults to ON, so the SteriBot cell behaves
exactly as before. Turned off, this backend is a camera-stream viewer and a topic
selector for `ros2 bag record` - which is all most machines need, and the reason this
package is its own repository.

Why one import shim instead of a try/except at each use site: the four interface
packages below were imported at module scope by api_server, so a machine that does not
have them could not even reach `main()`. They are not pip packages. They are generated
ROS message packages living in other repositories (`moveit_services`,
`robotiq_hand_e_gripper`, `grasp_transformer`) plus this cell's own
`steribot_interfaces`, and they exist only in a workspace that builds all of those too.
Gating them in one place is what makes the package portable; the same import at the top
of api_server would defeat every other guard.

With the profile off, each service client becomes a `_DisabledClient`. It answers
`service_is_ready()` with False - which is precisely what `/api/status` already reports
and what the GUI already greys out on, so nothing downstream needs to learn a new state
- and raises `RobotDisabled` if something calls it anyway, so an endpoint reached by a
stale browser tab answers 503 instead of blowing up on `None.Request()`.
"""

import os


def _flag(name: str, default: str) -> bool:
    return os.environ.get(name, default).strip().lower() in ('1', 'true', 'yes', 'on')


### The robot half of the backend: arm moves, gripper, grasp detection, CirLog pixel
### reprojection and instrument detection, and the ROS mirror of the scene. On by
### default - an existing deployment that sets nothing keeps every one of them.
ROBOT_ENABLED = _flag('DATA_ACQUIS_ROBOT', '1')


class RobotDisabled(RuntimeError):
    """A robot-only service was called while DATA_ACQUIS_ROBOT is off."""

    def __init__(self, service: str):
        super().__init__(
            f"'{service}' is a robot-only service, and this backend runs with "
            'DATA_ACQUIS_ROBOT=0 (camera streams and topic selection only).')
        self.service = service


class _DisabledClient:
    """Stand-in for an rclpy service client the robot profile never created.

    Deliberately not `None`: `service_is_ready()` is polled once a second by
    `/api/status`, and a client that simply reports "not ready" is a state the whole
    stack already understands - it is the same thing the operator sees when the gripper
    container is down.
    """

    def __init__(self, service: str):
        self._service = service

    @property
    def srv_name(self) -> str:
        return self._service

    def service_is_ready(self) -> bool:
        return False

    def wait_for_service(self, timeout_sec=None) -> bool:
        return False

    def call_async(self, *_args, **_kwargs):
        raise RobotDisabled(self._service)

    def call(self, *_args, **_kwargs):
        raise RobotDisabled(self._service)


class _DisabledSceneRos:
    """What `register_scene_interfaces` returns with the robot profile off.

    The scene *store* is pure Python and stays fully alive, so containers and detections
    are still readable over HTTP. Only the ROS mirror - `/scene/get_scene` and the
    latched `/scene/state`, which exist so another ROS node can read the scene - goes
    away, because its message types live in `steribot_interfaces`.
    """

    def publish(self) -> None:
        return None


if ROBOT_ENABLED:
    from grasp_transformer_msgs.srv import DetectGrasp
    from robotiq_hand_e_gripper_interfaces.srv import (
        Robotiq2FGripperRobotInput as GripperInputSrv,
        Robotiq2FGripperRobotOutput as GripperOutputSrv,
    )
    from steribot_interfaces.srv import (
        GetInstrumentDetections,
        PixelToBase,
        StartInstrumentDetection,
        StopInstrumentDetection,
    )
    from ur_move_interfaces.srv import MoveJoints, MoveToPose
else:
    # Bound so `from data_acquisition.robot_profile import MoveToPose` keeps working and
    # the names still resolve in annotations and docstrings. Nothing may call them: every
    # site that would is behind ROBOT_ENABLED or behind a _DisabledClient that raises
    # first.
    DetectGrasp = None
    GripperInputSrv = None
    GripperOutputSrv = None
    GetInstrumentDetections = None
    PixelToBase = None
    StartInstrumentDetection = None
    StopInstrumentDetection = None
    MoveJoints = None
    MoveToPose = None


def make_client(node, srv_type, service: str):
    """`node.create_client(...)`, or a disabled stand-in when the robot profile is off."""
    if not ROBOT_ENABLED:
        return _DisabledClient(service)
    return node.create_client(srv_type, service)


def register_scene_interfaces(node, scene, refresh, pose_frame):
    """Mirror the scene onto ROS, or return a no-op when the robot profile is off.

    Imported lazily rather than at module scope: `scene_ros` pulls in
    `steribot_interfaces`, which is exactly what must not be required here.
    """
    if not ROBOT_ENABLED:
        return _DisabledSceneRos()
    from data_acquisition.scene_ros import register_scene_interfaces as _register
    return _register(node, scene, refresh, pose_frame)
