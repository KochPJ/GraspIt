#!/usr/bin/env python3
"""Live TCP path, robot stick figure and gripper state for the demo tab.

Pure Python, no rclpy: the ROS side (TF lookups, the gripper subscription) lives in
demo_api.attach and only hands samples in here, so the windowing and thinning below are testable
with plain pytest, like bag_library.
"""
from collections import deque
import math
import threading
from typing import Dict, List, Optional, Sequence, Tuple

from data_acquisition.bag_library import gripper_closed_01, TCP_OFFSET_M

SAMPLE_HZ = 20.0
# Long enough for any single demonstration; the whole of it is drawn while it is being recorded.
HISTORY_S = 15 * 60.0
# Between recordings the view still shows the arm moving, just not a path from an hour ago.
RECENT_S = 20.0
# The browser redraws the path several times a second; a few thousand SVG vertices is plenty.
MAX_TRAIL_POINTS = 1500
# Older than this and a pose or gripper value is not "live" any more - the UI says so instead of
# freezing on the last one it saw.
STALE_S = 1.0

DEFAULT_DEMO_CAMERAS = 'cam_260322270301=Base camera,cam_230422272745=Up camera'

Point = Tuple[float, float, float]


def parse_cameras(spec: str) -> List[Dict[str, str]]:
    """Parse `name=Label,name2=Label 2` into the demo's camera list, keeping the order."""
    cameras = []
    seen = set()
    for chunk in (spec or '').split(','):
        name, _, label = chunk.strip().partition('=')
        name = name.strip()
        if not name or name in seen:
            continue
        seen.add(name)
        cameras.append({'name': name, 'label': label.strip() or name})
    return cameras


class LiveMotion:
    """Thread-safe ring buffer of TCP samples plus the latest stick figure and gripper state.

    Written by a ROS timer at SAMPLE_HZ, read by HTTP handlers on uvicorn's threadpool.
    """

    def __init__(self, history_s: float = HISTORY_S, sample_hz: float = SAMPLE_HZ):
        """Keep up to `history_s` seconds of TCP samples."""
        self._lock = threading.Lock()
        self._trail = deque(maxlen=max(1, int(history_s * sample_hz)))
        self._tcp_stamp = 0.0
        self._tcp_reason = 'Waiting for the first TF sample'
        self._skeleton: Optional[List[Point]] = None
        self._skeleton_stamp = 0.0
        self._skeleton_reason = 'Waiting for the first TF sample'
        self._gripper: Optional[float] = None
        self._gripper_stamp = 0.0

    def on_gripper_message(self, raw: bytes, now: float) -> None:
        """Record the gripper's closed fraction from a serialized Robotiq status message."""
        value = gripper_closed_01(raw)
        if value is not None:
            self.set_gripper(value, now)

    def set_gripper(self, closed_01: float, now: float) -> None:
        """Record the gripper's closed fraction directly (0 open, 1 closed)."""
        with self._lock:
            self._gripper = min(1.0, max(0.0, float(closed_01)))
            self._gripper_stamp = now

    def add_sample(self, now: float, tcp: Optional[Sequence[float]] = None,
                   skeleton: Optional[Sequence[Sequence[float]]] = None,
                   tcp_reason: str = '', skeleton_reason: str = '') -> None:
        """Store one TF sample. Either part may be missing, with a reason the UI shows."""
        with self._lock:
            gripper = self._gripper if now - self._gripper_stamp <= STALE_S else None
            if tcp is not None:
                self._trail.append((now, float(tcp[0]), float(tcp[1]), float(tcp[2]), gripper))
                self._tcp_stamp = now
            else:
                self._tcp_reason = tcp_reason or 'No TCP pose'
            if skeleton is not None:
                self._skeleton = [(float(p[0]), float(p[1]), float(p[2])) for p in skeleton]
                self._skeleton_stamp = now
            else:
                self._skeleton_reason = skeleton_reason or 'No robot pose'

    def snapshot(self, now: float, since: Optional[float] = None) -> Dict:
        """Return what one poll of the demo view needs.

        With `since` - the running recording's start - the path is the whole demonstration so far,
        i.e. exactly what is being recorded. Without it, the last RECENT_S seconds.
        """
        with self._lock:
            samples = list(self._trail)
            tcp_stamp = self._tcp_stamp
            tcp_reason = self._tcp_reason
            skeleton = list(self._skeleton) if self._skeleton else None
            skeleton_stamp = self._skeleton_stamp
            skeleton_reason = self._skeleton_reason
            gripper = self._gripper if now - self._gripper_stamp <= STALE_S else None

        start = since if since is not None else now - RECENT_S
        window = [s for s in samples if s[0] >= start]
        stride = max(1, math.ceil(len(window) / MAX_TRAIL_POINTS))
        thinned = window[::stride]
        if window and thinned[-1] is not window[-1]:
            thinned.append(window[-1])      # the path always ends where the TCP is now

        tcp_live = bool(samples) and now - tcp_stamp <= STALE_S
        skeleton_live = skeleton is not None and now - skeleton_stamp <= STALE_S
        tcp = {
            'available': tcp_live,
            'position_m': [round(v, 4) for v in samples[-1][1:4]] if tcp_live else None,
            'trail_m': [[round(x, 4), round(y, 4), round(z, 4)] for _, x, y, z, _ in thinned],
            'trail_gripper': [None if g is None else round(g, 3) for *_, g in thinned],
            'trail_mode': 'recording' if since is not None else 'recent',
            'trail_seconds': round(now - start, 1),
        }
        if not tcp_live:
            tcp['reason'] = tcp_reason
        robot = {'available': skeleton_live, 'points_m': None}
        if skeleton_live:
            robot['points_m'] = [[round(v, 4) for v in p] for p in skeleton]
        else:
            robot['reason'] = skeleton_reason
        return {
            'tcp': tcp,
            'skeleton': robot,
            'gripper': {'available': gripper is not None, 'closed_01': gripper},
        }


def synthetic_sample(t: float) -> Tuple[Point, List[Point], float]:
    """Return (tcp, stick figure, gripper) for a plausible moving arm at time `t`.

    Used in test mode (DATA_ACQUIS_TEST_MODE) so the demo view can be built and rehearsed without a
    robot: the TCP traces a slow figure eight over the tray and closes the gripper on every other
    lap. Nothing about it is meant to be kinematically exact.
    """
    phase = 2.0 * math.pi * t / 12.0
    tcp = (0.45 + 0.12 * math.sin(phase),
           0.05 + 0.08 * math.sin(2.0 * phase),
           0.20 + 0.05 * math.cos(phase))
    flange = (tcp[0], tcp[1], tcp[2] + TCP_OFFSET_M[2])
    skeleton = [
        (0.0, 0.0, 0.0),
        (0.0, 0.0, 0.18),
        (0.45 * tcp[0], 0.45 * tcp[1] - 0.12, 0.62),
        (flange[0], flange[1], flange[2] + 0.1),
        flange,
        tcp,
    ]
    gripper = 1.0 if math.sin(phase / 2.0) > 0 else 0.0
    return tcp, skeleton, gripper
