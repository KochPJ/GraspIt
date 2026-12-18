#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy, QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy)
from std_srvs.srv import Trigger
from std_msgs.msg import String
import datetime
import os
import queue
import re
import json
import threading
from typing import Dict, List, Optional

from geometry_msgs.msg import TransformStamped
from rclpy.serialization import deserialize_message, serialize_message
from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions, TopicMetadata
from rosidl_runtime_py.utilities import get_message
from tf2_msgs.msg import TFMessage

# Transient-local so a GUI that (re)connects after a state change still gets the
# current recording status immediately, instead of showing a stale default until
# the next start/stop transition happens to fire.
STATUS_QOS = QoSProfile(
    depth=1,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)

# Published once, when its publisher starts, and latched - so it arrives when this node
# subscribes, long before a recording, and never during one. Its transforms are kept and written
# at the start of every bag, as one message. Not for every latched topic: /recording_stage is latched too, and
# a marker from before the recording does not belong in it.
TF_STATIC = '/tf_static'
TF_STATIC_QOS = QoSProfile(
    depth=100,
    history=QoSHistoryPolicy.KEEP_LAST,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


def _sanitize_task_dir(name: str) -> str:
    """Make a free-text task name safe to use as a directory name — task names are
    operator-typed text (also used as a tasks.json key), so this must strip path
    separators and traversal sequences before it touches the filesystem."""
    safe = re.sub(r'[^A-Za-z0-9_+-]', '_', name).strip('._')
    return safe or 'task'


class RecorderNode(Node):
    """Data acquisition node for recording ROS2 topics."""

    def __init__(self):
        super().__init__('data_acquisition_recorder')
        self.get_logger().info('Initializing data acquisition node')

        self.recording = False
        self.recording_start_time = None
        self.current_bag_path = None
        self.recording_topics: List[str] = []
        # Task name to nest the next recording's bag under (bag_output_dir/<task>/bag_...).
        # None means no task is selected, in which case bags go straight into
        # bag_output_dir as before.
        self.recording_task: Optional[str] = None

        # Parameters
        self.declare_parameter('bag_output_dir', '/tmp/ros2_bag_records')
        self.declare_parameter('default_topics', [
            # '/joint_states',
            # '/tcp_force',
            # '/spacenav/twist_stamped',
            # '/servo_node/delta_twist_cmds',
            # '/diffusion_policy/trajectory',
            # '/il_controller_move',
            # '/trajectory_source_flag',
            # '/camera/color/image_raw/compressed',
            # '/camera/color/camera_info',
        ])
        # Reader queue depth for the long-lived subscriptions. Deep enough that a
        # momentary hiccup in the writer thread costs latency rather than messages.
        self.declare_parameter('subscription_queue_depth', 200)
        # Handed to rosbag2's storage layer, which batches writes behind it. Matches
        # `ros2 bag record`'s own default so throughput is comparable.
        self.declare_parameter('max_cache_size_bytes', 100 * 1024 * 1024)
        # Bound on the in-process handoff queue between the subscription callbacks and
        # the writer thread. Overflow is counted and reported, never silently ignored.
        self.declare_parameter('write_queue_size', 20000)
        # How often to look for selected topics that have since gained a publisher.
        self.declare_parameter('subscription_refresh_s', 2.0)

        self.bag_output_dir = self.get_parameter('bag_output_dir').value
        self.default_topics = self.get_parameter('default_topics').value
        self.sub_queue_depth = int(self.get_parameter('subscription_queue_depth').value)
        self.max_cache_size = int(self.get_parameter('max_cache_size_bytes').value)
        self.write_queue_size = int(self.get_parameter('write_queue_size').value)
        refresh_s = float(self.get_parameter('subscription_refresh_s').value)

        # --- in-process recording state -------------------------------------------
        # Subscriptions are created here, once, and kept for the node's lifetime. That
        # is the entire point of recording in-process: `ros2 bag record` was spawned
        # fresh per recording, and its brand-new DDS participant had to discover and
        # match every publisher from scratch, which cost 1-2.5 s of staggered
        # subscriptions and a ~335 ms executor block each time one was created. This
        # node is long-lived and already matched, so a recording starts instantly and
        # complete.
        self.subs: Dict[str, object] = {}
        self.sub_types: Dict[str, str] = {}
        # The static transforms so far, the latest per child frame. Collected over all messages:
        # every static publisher latches its own, and sends again when it restarts.
        self.tf_static: Dict[str, TransformStamped] = {}
        self.writer: Optional[SequentialWriter] = None
        self.write_queue: Optional[queue.Queue] = None
        self.writer_thread: Optional[threading.Thread] = None
        self.dropped_messages = 0
        self.written_messages = 0
        # Guards the writer handle against the executor thread reading it mid-teardown.
        self.writer_lock = threading.Lock()
        
        os.makedirs(self.bag_output_dir, exist_ok=True)

        # Services
        self.srv_start = self.create_service(
            Trigger, 'start_recording', self.start_recording_callback)
        self.srv_stop = self.create_service(
            Trigger, 'stop_recording', self.stop_recording_callback)
        self.srv_set_topics = self.create_service(
            Trigger, 'set_default_topics', self.set_default_topics_callback)
        
        # Topic selection subscription (JSON string array), published by the GUI
        self.create_subscription(
            String, '/recording_topics_select', self.topics_select_callback, 10)

        # Task selection subscription (plain string, empty = no task), published
        # by the GUI whenever a task is loaded or saved.
        self.create_subscription(
            String, '/recording_task_select', self.task_select_callback, 10)

        # Broadcasts this node's actual recording state. Consumers (the GUI) must treat
        # this as the source of truth rather than inferring "is it recording" from
        # whether a start/stop service call happened to complete before some timeout.
        self.status_pub = self.create_publisher(String, '/recording_status', STATUS_QOS)
        self._publish_status()

        # Subscribe to whatever is already selected, and keep looking for topics whose
        # publishers appear later, so the set is always warm before Start is pressed.
        self._sync_subscriptions()
        self.create_timer(refresh_s, self._sync_subscriptions)

        self.get_logger().info('Data acquisition node initialized')

    def _publish_status(self):
        payload = {
            'recording': self.recording,
            'bag_path': self.current_bag_path,
            'started_at': self.recording_start_time.timestamp() if self.recording_start_time else None,
        }
        # On Ctrl-C / container stop, rclpy's own signal handler invalidates the context
        # before main() gets to stop the recording, so this publish would raise and bury
        # the far more important fact that the bag was closed cleanly. Status is a
        # best-effort broadcast; never let it take down the shutdown path.
        if not rclpy.ok():
            return
        try:
            self.status_pub.publish(String(data=json.dumps(payload)))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f'Could not publish recording status: {exc}')

    def _qos_for(self, topic: str) -> QoSProfile:
        """Reader QoS for `topic`, mirroring what its publisher offers.

        Reliability and durability must be copied rather than chosen: a RELIABLE reader
        does not match a BEST_EFFORT writer, so forcing one profile onto everything
        would silently record nothing for the camera streams (BEST_EFFORT) or drop
        messages on /tf and /joint_states (RELIABLE). Only the depth is ours to pick.
        """
        if topic == TF_STATIC:
            # Fixed by tf2. Not left to the lookup below: subscribed before the publisher is
            # there, it would be VOLATILE and miss the latched messages for good.
            return TF_STATIC_QOS
        qos = QoSProfile(depth=self.sub_queue_depth, history=QoSHistoryPolicy.KEEP_LAST)
        infos = self.get_publishers_info_by_topic(topic)
        if infos:
            offered = infos[0].qos_profile
            qos.reliability = offered.reliability
            qos.durability = offered.durability
        else:
            # Nothing publishing yet. BEST_EFFORT/VOLATILE is the permissive pairing --
            # it matches every writer -- so the subscription is never left unmatched;
            # _sync_subscriptions upgrades it once the publisher shows up.
            qos.reliability = QoSReliabilityPolicy.BEST_EFFORT
            qos.durability = QoSDurabilityPolicy.VOLATILE
        return qos

    def _sync_subscriptions(self):
        """Keep one long-lived raw subscription per selected topic.

        Deliberately never touched while recording: creating a subscription is the
        expensive, executor-blocking operation this whole design exists to keep out of
        the recorded window.
        """
        if self.recording:
            return
        wanted = set(self.recording_topics or self.default_topics or [])
        if wanted:
            wanted.add('/recording_stage')

        for topic in list(self.subs):
            if topic not in wanted:
                self.destroy_subscription(self.subs.pop(topic))
                self.sub_types.pop(topic, None)
                if topic == TF_STATIC:
                    self.tf_static.clear()      # latched: comes again on subscribing

        if not wanted - set(self.subs):
            return
        types_by_topic = dict(self.get_topic_names_and_types())
        for topic in sorted(wanted - set(self.subs)):
            types = types_by_topic.get(topic) or []
            if not types:
                continue          # no publisher yet; the refresh timer retries
            try:
                msg_type = get_message(types[0])
            except (ImportError, AttributeError, ValueError) as exc:
                self.get_logger().warn(f'Cannot subscribe to {topic} ({types[0]}): {exc}')
                continue
            try:
                # raw=True hands the callback the already-serialized CDR bytes, which is
                # exactly what the bag stores -- no deserialize/reserialize round trip.
                sub = self.create_subscription(
                    msg_type, topic,
                    lambda data, t=topic: self._on_message(t, data),
                    self._qos_for(topic), raw=True)
            except Exception as exc:  # noqa: BLE001 - a bad topic must not kill the node
                self.get_logger().warn(f'Failed to subscribe to {topic}: {exc}')
                continue
            self.subs[topic] = sub
            self.sub_types[topic] = types[0]
            self.get_logger().info(f'Subscribed for recording: {topic} ({types[0]})')

    def _on_message(self, topic: str, data: bytes):
        """Subscription callback. Hands off to the writer thread and returns at once --
        writing here would block the executor and reproduce the stall we removed."""
        if topic == TF_STATIC:
            for transform in deserialize_message(data, TFMessage).transforms:
                self.tf_static[transform.child_frame_id] = transform
        if not self.recording:
            return
        q = self.write_queue
        if q is None:
            return
        try:
            q.put_nowait((topic, bytes(data), self.get_clock().now().nanoseconds))
        except queue.Full:
            self.dropped_messages += 1

    def _writer_loop(self, q: queue.Queue):
        """Drains the handoff queue into the bag. Sole owner of self.writer while
        running: rosbag2_py's writer is not thread-safe, so open/create_topic happen
        before this starts and close() only after it has joined."""
        while True:
            item = q.get()
            if item is None:
                return
            topic, data, stamp = item
            try:
                self.writer.write(topic, data, stamp)
                self.written_messages += 1
            except Exception as exc:  # noqa: BLE001
                self.get_logger().error(f'Bag write failed on {topic}: {exc}')

    def topics_select_callback(self, msg: String):
        """Update the topic list used for the next recording (JSON array of topic names)."""
        if self.recording:
            self.get_logger().warn('Ignoring topic selection update while recording')
            return
        try:
            topics = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().error(f'Invalid topic selection payload: {msg.data}')
            return
        if not isinstance(topics, list):
            self.get_logger().error(f'Topic selection payload is not a list: {msg.data}')
            return
        self.recording_topics = topics
        self.get_logger().info(f'Topic selection updated: {topics}')
        # Subscribe right away rather than waiting for the refresh timer, so the set is
        # warm by the time the operator presses Start.
        self._sync_subscriptions()

    def task_select_callback(self, msg: String):
        """Update the task name used to nest the next recording's bag under a
        per-task subfolder of bag_output_dir. Empty string means no task."""
        if self.recording:
            self.get_logger().warn('Ignoring task selection update while recording')
            return
        self.recording_task = msg.data or None
        self.get_logger().info(f'Task selection updated: {self.recording_task}')

    def start_recording_callback(self, request: Trigger.Request,
                                 response: Trigger.Response) -> Trigger.Response:
        """Service callback to start recording."""
        if self.recording:
            response.success = False
            response.message = 'Already recording'
            return response

        topics_to_record = self.recording_topics if self.recording_topics else self.default_topics

        if not topics_to_record:
            response.success = False
            response.message = 'No topics specified for recording'
            return response

        # /recording_stage is stage-marker infrastructure, not a topic an operator
        # should have to remember to check in the topic list - always capture it so
        # stage markers land in the bag whenever a recording actually happens,
        # regardless of manual topic selection.
        topics_to_record = list(topics_to_record)
        if '/recording_stage' not in topics_to_record:
            topics_to_record.append('/recording_stage')

        # Last chance to pick up anything that only just gained a publisher. Cheap when
        # everything is already subscribed, which is the normal case.
        self._sync_subscriptions()

        ready = [t for t in topics_to_record if t in self.subs]
        missing = [t for t in topics_to_record if t not in self.subs]

        if not ready:
            response.success = False
            response.message = f'No subscribed topics to record (missing: {missing})'
            self.get_logger().error(response.message)
            return response

        timestamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
        if self.recording_task:
            bag_dir = os.path.join(self.bag_output_dir, _sanitize_task_dir(self.recording_task))
            os.makedirs(bag_dir, exist_ok=True)
        else:
            bag_dir = self.bag_output_dir
        bag_path = os.path.join(bag_dir, f'bag_{timestamp}')

        try:
            writer = SequentialWriter()
            writer.open(
                StorageOptions(uri=bag_path, storage_id='sqlite3',
                               max_cache_size=self.max_cache_size),
                ConverterOptions(input_serialization_format='cdr',
                                 output_serialization_format='cdr'))
            for topic in ready:
                writer.create_topic(TopicMetadata(
                    name=topic, type=self.sub_types[topic], serialization_format='cdr'))

            self.writer = writer
            self.write_queue = queue.Queue(maxsize=self.write_queue_size)
            self.dropped_messages = 0
            self.written_messages = 0
            if TF_STATIC in ready and self.tf_static:
                self.write_queue.put_nowait((
                    TF_STATIC,
                    serialize_message(TFMessage(transforms=list(self.tf_static.values()))),
                    self.get_clock().now().nanoseconds))
            self.writer_thread = threading.Thread(
                target=self._writer_loop, args=(self.write_queue,), daemon=True)
            self.writer_thread.start()

            # Set last: the callbacks start enqueueing the moment this flips, so
            # everything they need must already exist.
            self.recording = True
            self.recording_start_time = datetime.datetime.now()
            self.current_bag_path = bag_path
            self.recording_topics = topics_to_record

            if missing:
                self.get_logger().warn(
                    f'Recording {len(ready)} topic(s); no publisher for {missing}, '
                    f'so they will not be in this bag.')
                response.message = (f'Started recording to {bag_path} - WARNING: '
                                    f'not recording {missing}')
            else:
                response.message = (f'Started recording to {bag_path} '
                                    f'(all {len(ready)} topics)')
            response.success = True
            self.get_logger().info(f'Started recording: {bag_path} ({len(ready)} topics)')

        except Exception as e:
            self.recording = False
            self.writer = None
            self.write_queue = None
            response.success = False
            response.message = str(e)
            self.get_logger().error(f'Failed to start recording: {e}')

        self._publish_status()
        return response

    def stop_recording_callback(self, request: Trigger.Request,
                                response: Trigger.Response) -> Trigger.Response:
        """Service callback to stop recording."""
        if not self.recording:
            response.success = False
            response.message = 'Not recording'
            return response

        try:
            # Stop accepting new messages first, then let the writer thread finish what
            # is already queued, and only then close the bag. Closing first would lose
            # whatever was still in flight.
            self.recording = False
            if self.write_queue is not None:
                self.write_queue.put(None)
            if self.writer_thread is not None:
                self.writer_thread.join(timeout=30.0)
                if self.writer_thread.is_alive():
                    self.get_logger().error(
                        'Writer thread did not finish in 30s; closing the bag anyway - '
                        'the tail of this recording may be missing.')
            with self.writer_lock:
                if self.writer is not None:
                    self.writer.close()      # writes metadata.yaml
                    self.writer = None

            duration = (datetime.datetime.now() - self.recording_start_time).total_seconds()
            msg = (f'Stopped recording. Duration: {duration:.2f}s, '
                   f'{self.written_messages} messages')
            if self.dropped_messages:
                msg += f' - WARNING: dropped {self.dropped_messages} (write queue full)'
                self.get_logger().error(
                    f'{self.dropped_messages} messages were dropped: the writer could not '
                    f'keep up. Raise write_queue_size or reduce the recorded topic set.')
            response.success = True
            response.message = msg
            self.get_logger().info(msg)

        except Exception as e:
            response.success = False
            response.message = str(e)
            self.get_logger().error(f'Error stopping recording: {e}')

        finally:
            self.recording = False
            self.writer = None
            self.write_queue = None
            self.writer_thread = None
            self.recording_start_time = None
            self.current_bag_path = None
            # recording_topics is intentionally left as-is: it should stay sticky
            # across a stop/start cycle within the same session (matching whatever
            # the GUI still shows as selected), not silently fall back to
            # default_topics just because the operator didn't re-touch the topic
            # checkboxes before hitting Start again.
            self._publish_status()

        return response

    def set_default_topics_callback(self, request: Trigger.Request,
                                     response: Trigger.Response) -> Trigger.Response:
        """Service callback to set default topics."""
        self.default_topics = self.recording_topics.copy() if self.recording_topics else []
        response.success = True
        response.message = f'Default topics set to {len(self.default_topics)} topics'
        self.get_logger().info(f'Default topics updated: {self.default_topics}')
        return response


def main(args=None):
    rclpy.init(args=args)
    node = RecorderNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down')
        
        if node.recording:
            node.stop_recording_callback(Trigger.Request(), Trigger.Response())
            
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
