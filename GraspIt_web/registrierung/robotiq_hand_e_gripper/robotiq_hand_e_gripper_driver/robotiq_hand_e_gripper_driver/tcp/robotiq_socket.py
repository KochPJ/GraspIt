"""Socket client for a Robotiq gripper attached to a UR arm.

The Robotiq URCap on the UR controller exposes the gripper's registers as plain-text
GET/SET commands on TCP port 63352. Based on the adabot_hand_e_gripper tcpip client,
with timeouts on every wait so a lost connection raises instead of hanging forever.

Positions are raw gripper units: 0 = fully open, 255 = fully closed.
"""

import socket
import threading
import time
from collections import OrderedDict
from enum import IntEnum
from typing import Tuple


class GripperStatus(IntEnum):
    RESET = 0
    ACTIVATING = 1
    ACTIVE = 3


class ObjectStatus(IntEnum):
    MOVING = 0
    STOPPED_OUTER_OBJECT = 1   # stopped on an object (see the Hand-E manual, gOBJ)
    STOPPED_INNER_OBJECT = 2   # stopped on an object
    AT_DEST = 3


class RobotiqSocketGripper:
    # Registers (see the Hand-E manual)
    ACT = 'ACT'  # activate
    GTO = 'GTO'  # go to requested position
    ATR = 'ATR'  # auto-release
    FOR = 'FOR'  # force 0-255
    SPE = 'SPE'  # speed 0-255
    POS = 'POS'  # position 0-255, 0 = open
    STA = 'STA'  # status, see GripperStatus
    PRE = 'PRE'  # echo of the last requested position
    OBJ = 'OBJ'  # object detection, see ObjectStatus
    FLT = 'FLT'  # fault code, 0 = ok

    def __init__(self):
        self._socket = None
        self._lock = threading.Lock()

    @property
    def connected(self) -> bool:
        return self._socket is not None

    def connect(self, host: str, port: int, timeout: float = 2.0) -> None:
        sock = socket.create_connection((host, port), timeout=timeout)
        sock.settimeout(timeout)
        self._socket = sock

    def disconnect(self) -> None:
        with self._lock:
            if self._socket is not None:
                try:
                    self._socket.close()
                finally:
                    self._socket = None

    # --- raw register access -------------------------------------------------

    def _request(self, cmd: str) -> bytes:
        with self._lock:
            if self._socket is None:
                raise ConnectionError('not connected to gripper')
            try:
                self._socket.sendall(cmd.encode('utf-8'))
                data = self._socket.recv(1024)
            except OSError:
                self._socket.close()
                self._socket = None
                raise
            if not data:
                self._socket.close()
                self._socket = None
                raise ConnectionError('gripper closed the connection')
            return data

    def _set_vars(self, values: 'OrderedDict[str, int]') -> bool:
        cmd = 'SET' + ''.join(f' {k} {int(v)}' for k, v in values.items()) + '\n'
        return self._request(cmd) == b'ack'

    def _set_var(self, name: str, value: int) -> bool:
        return self._set_vars(OrderedDict([(name, value)]))

    def _get_var(self, name: str) -> int:
        data = self._request(f'GET {name}\n').decode('utf-8').split()
        if len(data) != 2 or data[0] != name:
            raise ValueError(f'unexpected reply to GET {name}: {data}')
        return int(data[1])

    # --- state ---------------------------------------------------------------

    def status(self) -> GripperStatus:
        return GripperStatus(self._get_var(self.STA))

    def is_active(self) -> bool:
        return self.status() == GripperStatus.ACTIVE

    def position(self) -> int:
        return self._get_var(self.POS)

    def object_status(self) -> ObjectStatus:
        return ObjectStatus(self._get_var(self.OBJ))

    def fault(self) -> int:
        return self._get_var(self.FLT)

    def registers(self) -> dict:
        """All status registers, e.g. for the Robotiq2FGripperRobotInput layout."""
        return {name: self._get_var(name)
                for name in (self.ACT, self.GTO, self.STA, self.OBJ, self.FLT, self.PRE, self.POS)}

    def stop(self) -> None:
        """Freeze the fingers where they are (GTO=0)."""
        self._set_var(self.GTO, 0)

    # --- commands ------------------------------------------------------------

    def activate(self, timeout: float = 10.0) -> None:
        """Activate the gripper if it is not already active. Activation clears faults."""
        if self.is_active():
            return
        deadline = time.monotonic() + timeout
        # reset first: ACT and STA must both read 0 before re-activating
        while True:
            self._set_var(self.ACT, 0)
            self._set_var(self.ATR, 0)
            if self._get_var(self.ACT) == 0 and self._get_var(self.STA) == 0:
                break
            self._check_deadline(deadline, 'reset')
            time.sleep(0.05)
        time.sleep(0.5)
        self._set_var(self.ACT, 1)
        while not (self._get_var(self.ACT) == 1 and self._get_var(self.STA) == GripperStatus.ACTIVE):
            self._check_deadline(deadline, 'activation')
            time.sleep(0.05)

    def move(self, position: int, speed: int, force: int) -> int:
        """Start moving and return immediately. Returns the (clipped) requested position."""
        position, speed, force = (max(0, min(255, int(v))) for v in (position, speed, force))
        ok = self._set_vars(OrderedDict([(self.POS, position), (self.SPE, speed),
                                         (self.FOR, force), (self.GTO, 1)]))
        if not ok:
            raise RuntimeError('gripper did not acknowledge the move command')
        return position

    def move_and_wait(self, position: int, speed: int, force: int,
                      timeout: float = 5.0) -> Tuple[int, ObjectStatus]:
        """Move and block until the gripper stops. Returns (final position, how it stopped)."""
        target = self.move(position, speed, force)
        deadline = time.monotonic() + timeout
        while self._get_var(self.PRE) != target:
            self._check_deadline(deadline, 'move acknowledgement')
            time.sleep(0.005)
        while True:
            obj = self.object_status()
            if obj != ObjectStatus.MOVING:
                return self.position(), obj
            self._check_deadline(deadline, 'move')
            time.sleep(0.01)

    @staticmethod
    def _check_deadline(deadline: float, what: str) -> None:
        if time.monotonic() > deadline:
            raise TimeoutError(f'gripper {what} timed out')
