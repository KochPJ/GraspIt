"""scene_ros: the ROS face of the scene store.

Split out of api_server.py because api_server.py is the GUI's backend and this is not GUI code -
it is how the REST of the system reads the scene without going through HTTP. A motion node
asking the operator's web server where the instruments are would be an odd dependency; asking
/scene/get_scene is not.

Split out of scene_store.py for the opposite reason: scene_store.py deliberately imports no
rclpy so it can be unit-tested without a ROS environment, and every rosidl import lives here
instead.

WRITE PATH
----------
There is none, on purpose. Containers are rectangles drawn on a camera image by a person, so the
GUI is the only sane editor and POST /api/scene/containers is the only writer. Objects are
written by whoever ran the detection. This module exposes reads and a refresh trigger.
"""
from typing import Callable, Dict, Optional

from geometry_msgs.msg import Point, Point32
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from steribot_interfaces.msg import SceneContainer, SceneObject, SceneState
from steribot_interfaces.srv import GetScene

# Latched, exactly like api_server's STATUS_QOS and for the same reason: the scene changes only
# when someone runs a detection or edits a container, which may have been minutes ago. With
# ordinary volatile durability a node that starts in between sees NOTHING until the next
# operator action - it cannot tell an empty bench from an unheard publisher. Transient-local
# hands every late joiner the current scene the moment it subscribes.
SCENE_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


def _point(msg_point, value: Optional[Dict]):
    if value:
        msg_point.x = float(value.get('x', 0.0))
        msg_point.y = float(value.get('y', 0.0))
        msg_point.z = float(value.get('z', 0.0))
    return msg_point


def _roi(msg_roi, rect: Optional[Dict]):
    if rect:
        msg_roi.x_offset = max(0, int(rect.get('x', 0)))
        msg_roi.y_offset = max(0, int(rect.get('y', 0)))
        msg_roi.width = max(0, int(rect.get('width', 0)))
        msg_roi.height = max(0, int(rect.get('height', 0)))
    return msg_roi


def to_object_msg(entry: Dict) -> SceneObject:
    msg = SceneObject()
    msg.id = str(entry.get('id') or '')
    msg.stack_id = str(entry.get('stack_id') or '')
    msg.class_name = str(entry.get('class_name') or '')
    msg.display_name = str(entry.get('display_name') or entry.get('class_name') or '')
    # Derived by the store over the whole object set, not recomputed here - the label a consumer
    # reads has to be the exact string the voice interpreter was given.
    msg.label = str(entry.get('label') or '')
    msg.confidence = float(entry.get('confidence') or 0.0)
    msg.state = str(entry.get('state') or '')
    msg.description = str(entry.get('description') or '')
    _roi(msg.bbox, entry.get('bbox'))
    normalized = list(entry.get('bbox_normalized') or [])
    # Fixed-size float32[4] in the .msg: a short list from a malformed stored entry would raise
    # on assignment, so pad rather than let one bad object take down the whole publish.
    msg.bbox_normalized = [float(v) for v in (normalized + [0.0] * 4)[:4]]
    orientation = entry.get('orientation')
    # NaN is the message's own "the camera reported no orientation", matching InstrumentDetection.
    msg.orientation = float('nan') if orientation is None else float(orientation)

    grasp = entry.get('grasp')
    msg.has_grasp = bool(grasp)
    if grasp:
        msg.grasp_u = float(grasp.get('u', 0.0))
        msg.grasp_v = float(grasp.get('v', 0.0))
        msg.grasp_angle = float(grasp.get('angle', 0.0))
        msg.grasp_width = float(grasp.get('width', 0.0))
        msg.grasp_height = float(grasp.get('height', 0.0))
        msg.grasp_quality = float(grasp.get('quality', 0.0))

    position = entry.get('position_m')
    msg.has_position = bool(position)
    _point(msg.position, position)
    msg.position_source = str(entry.get('position_source') or 'none')
    msg.container_id = str(entry.get('container_id') or '')
    return msg


def to_container_msg(entry: Dict) -> SceneContainer:
    msg = SceneContainer()
    msg.id = str(entry.get('id') or '')
    msg.name = str(entry.get('name') or '')
    msg.polygon = [Point32(x=float(pt['u']), y=float(pt['v']), z=0.0)
                   for pt in (entry.get('polygon_px') or [])]
    image_size = entry.get('image_size') or {}
    msg.image_width = max(0, int(image_size.get('width') or 0))
    msg.image_height = max(0, int(image_size.get('height') or 0))
    footprint = entry.get('footprint_m') or []
    msg.footprint = [_point(Point(), corner) for corner in footprint]
    _point(msg.center, entry.get('center_m'))
    msg.place_height = float(entry.get('place_height_m') or 0.0)
    _point(msg.place_pose, entry.get('place_pose_m'))
    yaw = entry.get('place_yaw_rad')
    # NaN for "no footprint to measure", matching InstrumentDetection.orientation's convention
    # for an angle the source could not supply.
    msg.place_yaw = float('nan') if yaw is None else float(yaw)
    msg.warning = str(entry.get('warning') or '')
    return msg


def to_scene_state(snapshot: Dict) -> SceneState:
    """Build the wire message from a SceneStore.snapshot().

    The stamp is the OBJECTS' stamp, not "now": a consumer needs to know how old the detection is
    in order to decide whether to trust a position, and stamping the publish would hide exactly
    that. Zero means no detection has ever run.
    """
    objects = snapshot.get('objects') or {}
    msg = SceneState()
    stamp = float(objects.get('stamp') or 0.0)
    msg.header.stamp.sec = int(stamp)
    msg.header.stamp.nanosec = int((stamp - int(stamp)) * 1e9)
    msg.header.frame_id = str(objects.get('frame') or '')
    image_size = objects.get('image_size') or {}
    msg.image_width = max(0, int(image_size.get('width') or 0))
    msg.image_height = max(0, int(image_size.get('height') or 0))
    msg.objects = [to_object_msg(o) for o in (objects.get('objects') or [])]
    msg.containers = [to_container_msg(c) for c in (snapshot.get('containers') or [])]
    msg.held_object = str((snapshot.get('held') or {}).get('label') or '')
    return msg


class SceneInterfaces:
    """Owns the /scene/state publisher and the /scene/get_scene service for a node.

    Held as an object rather than loose functions so that `publish()` has somewhere to live: the
    scene is republished after every mutation (a detection, a container edit), and callers should
    not have to remember which publisher that is.
    """

    def __init__(self, node, store, refresh_fn: Callable[..., Dict],
                 frame_fn: Callable[[], str]):
        self.node = node
        self.store = store
        self.refresh_fn = refresh_fn
        self.frame_fn = frame_fn
        self.publisher = node.create_publisher(SceneState, '/scene/state', SCENE_QOS)
        self.service = node.create_service(GetScene, '/scene/get_scene', self._get_scene_cb)
        # Publish once at startup so the latched topic carries the persisted containers before
        # any detection has run. Without this a consumer that comes up with the stack sees
        # nothing until an operator touches the GUI, even though the containers are on disk.
        self.publish()

    def publish(self) -> None:
        try:
            self.publisher.publish(to_scene_state(self.store.snapshot()))
        except Exception as e:  # noqa: BLE001 - a bad entry must not kill the caller's request
            self.node.get_logger().error(f'failed to publish /scene/state: {e}')

    def _get_scene_cb(self, request, response):
        # refresh=true drives the camera, so it can fail in all the ways a detection can. Failing
        # the service is right - a caller that asked for fresh data must not be handed stale data
        # that looks fresh.
        if request.refresh:
            try:
                self.refresh_fn(wait_for_next=request.wait_for_next)
            except (RuntimeError, TimeoutError, ValueError) as e:
                response.success = False
                response.message = f'scene refresh failed: {e}'
                return response
        snapshot = self.store.snapshot()
        response.success = True
        response.message = ''
        response.scene = to_scene_state(snapshot)
        # An object snapshot predating the current pose_frame (or one written before any
        # detection) has no frame of its own; say which frame the containers are in rather than
        # publishing an empty frame_id that a consumer would have to guess at.
        if not response.scene.header.frame_id:
            response.scene.header.frame_id = self.frame_fn()
        return response


def register_scene_interfaces(node, store, refresh_fn, frame_fn) -> SceneInterfaces:
    return SceneInterfaces(node, store, refresh_fn, frame_fn)
