#!/usr/bin/env python3
"""Routes for the demo tab (recording demonstrations on a big screen), under /api/demo.

A deliberately slim view: the two wrist cameras (already served by /api/camera/<name>/stream),
the TCP path being recorded with a stick-figure robot, and - when a diffusion policy is
configured - one switch to let it drive. Mounted only when DATA_ACQUIS_DEMO is on.

`attach(node)` has to be called with the ApiServerNode before it starts spinning. It adds a TF
sampling timer and the gripper-status subscription to that node, so the demo reuses the node's TF
buffer instead of opening another DDS participant.
"""
import math
import os
import time
from typing import Optional

from data_acquisition.bag_library import (
    GRIPPER_TYPE,
    TCP_CHILD_FRAME,
    TCP_PARENT_FRAME,
)
from data_acquisition.live_motion import (
    DEFAULT_DEMO_CAMERAS,
    LiveMotion,
    parse_cameras,
    SAMPLE_HZ,
    synthetic_sample,
)
from data_acquisition.policy_backend import policy_backend_from_env, PolicyError
from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

GRIPPER_TOPIC = '/Robotiq2FGripperRobotInputMsg'
# Link frames joined into the stick figure, base to flange. Their origins sit on the joint axes of
# a UR arm, which is what makes a polyline through them read as the robot.
SKELETON_FRAMES = ('base_link', 'shoulder_link', 'upper_arm_link', 'forearm_link',
                   'wrist_1_link', 'wrist_2_link', 'wrist_3_link', 'tool0')
# Two link frames closer than this are drawn as one joint.
MIN_SEGMENT_M = 0.005

router = APIRouter(prefix='/api/demo', tags=['demo'])
live = LiveMotion()
policy = policy_backend_from_env()
cameras = parse_cameras(os.environ.get('DATA_ACQUIS_DEMO_CAMERAS', '') or DEFAULT_DEMO_CAMERAS)
_node = None


class PolicyIn(BaseModel):
    executing: bool


class ModelIn(BaseModel):
    ckpt_path: str


def attach(node) -> None:
    """Start sampling TF (or a synthetic arm, in test mode) on `node` for the live view."""
    global _node
    _node = node
    period = 1.0 / SAMPLE_HZ
    if getattr(node, 'test_mode', False):
        node.create_timer(period, _sample_synthetic)
        return
    try:
        from rosidl_runtime_py.utilities import get_message
        # raw=True: gPO is read straight out of the serialized bytes, as in bag_library.
        node.create_subscription(
            get_message(GRIPPER_TYPE), GRIPPER_TOPIC, _on_gripper, 10, raw=True)
    except Exception as exc:  # noqa: BLE001 - the view works without a gripper, just uncoloured
        node.get_logger().warn(f'Demo view: no gripper status subscription ({exc})')
    node.create_timer(period, _sample_tf)


def _on_gripper(raw) -> None:
    live.on_gripper_message(bytes(raw), time.time())


def _sample_synthetic() -> None:
    now = time.time()
    tcp, skeleton, gripper = synthetic_sample(now)
    live.set_gripper(gripper, now)
    live.add_sample(now, tcp=tcp, skeleton=skeleton)


def _lookup(frame: str):
    import rclpy.time
    return _node.tf_buffer.lookup_transform(
        TCP_PARENT_FRAME, frame, rclpy.time.Time()).transform


def _sample_tf() -> None:
    from tf2_ros import TransformException
    now = time.time()
    tcp = None
    tcp_reason = ''
    try:
        # tool0_controller is ALREADY the TCP the pendant reports - do not add a tool offset on
        # top. Measured on a recorded bag (time-synchronised /tf): wrist_3 -> tool0_controller is
        # 204.3 mm, which is this robot's pendant TCP (api_server.TOOL_Z_OFFSET = 0.2047), not the
        # bare flange. Adding bag_library's tool offset here put the tip a further tool length past
        # the gripper and made the arm look broken on screen. bag_library keeps that offset for
        # recorded bags on purpose: there it has to match what policylearning trains on.
        pose = _lookup(TCP_CHILD_FRAME)
        tcp = (pose.translation.x, pose.translation.y, pose.translation.z)
    except TransformException:
        tcp_reason = (f'No {TCP_PARENT_FRAME} -> {TCP_CHILD_FRAME} transform - '
                      'is the UR driver running?')
    skeleton = None
    skeleton_reason = ''
    try:
        skeleton = _drop_coincident([(t.translation.x, t.translation.y, t.translation.z)
                                     for t in map(_lookup, SKELETON_FRAMES)])
        if tcp is not None:
            skeleton.append(tcp)
    except TransformException:
        skeleton_reason = 'Robot link frames are not in TF - is robot_state_publisher running?'
    live.add_sample(now, tcp=tcp, skeleton=skeleton,
                    tcp_reason=tcp_reason, skeleton_reason=skeleton_reason)


def _drop_coincident(points):
    """Drop link frames that sit on top of the previous one.

    A UR's shoulder_link and upper_arm_link share an origin (measured: 0.0 mm apart), so drawing
    both stacks two joint dots on one spot and adds a segment of zero length.
    """
    kept = []
    for point in points:
        if not kept or math.dist(kept[-1], point) > MIN_SEGMENT_M:
            kept.append(point)
    return kept


def _recording_since() -> Optional[float]:
    node = _node
    if node is None or not getattr(node, 'recording', False):
        return None
    started = getattr(node, 'recording_started_at', None)
    return float(started) if started else None


def stop_policy():
    """Switch policy execution off. Called by the GUI's Stopp before the arm is halted."""
    if not policy.available:
        return policy.status()
    try:
        return policy.set_executing(False)
    except PolicyError as exc:
        return dict(policy.status(), error=str(exc))


@router.get('/config')
def get_config():
    return {'cameras': cameras, 'policy': policy.status()}


@router.get('/live')
def get_live():
    snapshot = live.snapshot(time.time(), since=_recording_since())
    # Rides along with the 5 Hz live poll, so the button follows a policy stopped elsewhere
    # (by Stopp, or on the inference dashboard) without a request of its own.
    snapshot['policy'] = policy.status()
    return snapshot


@router.put('/policy')
def put_policy(body: PolicyIn):
    if not policy.available:
        raise HTTPException(status_code=409, detail=policy.status()['detail'])
    if body.executing and _node is not None and getattr(_node, 'halted', False):
        raise HTTPException(
            status_code=409, detail='The robot is stopped - press Weiter or Abbrechen first')
    try:
        return policy.set_executing(body.executing)
    except PolicyError as exc:
        raise HTTPException(status_code=503, detail=str(exc))


@router.get('/models')
def get_models():
    # Not polled at LIVE_POLL_MS like /live - fetched once when the tab opens, so an unavailable
    # backend just means an empty picker, not a broken page.
    return policy.list_models()


@router.put('/model')
def put_model(body: ModelIn):
    if not policy.available:
        raise HTTPException(status_code=409, detail=policy.status()['detail'])
    try:
        return policy.set_model(body.ckpt_path)
    except PolicyError as exc:
        raise HTTPException(status_code=503, detail=str(exc))
