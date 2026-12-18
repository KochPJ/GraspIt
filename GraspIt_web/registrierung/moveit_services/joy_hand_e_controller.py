import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

import time
import threading
from sensor_msgs.msg import Joy
from robotiq_hand_e_gripper_interfaces.srv import (
    Robotiq2FGripperRobotInput,
    Robotiq2FGripperRobotOutput,
)

# ── Constants for gripper control ─────────────────────────────────────────────
# Set the topic at which the Controller publishes Joy messages.  The default topic for the SpaceMouse is /spacenav/joy.
CONTROLLER_TOPIC = '/spacenav/joy'
CONTROLLER_BUTTON_CLOSE = 0  # Button index for closing the gripper
CONTROLLER_BUTTON_OPEN = 1   # Button index for opening the gripper

# ── Gripper states ────────────────────────────────────────────────────────────
# OPEN/CLOSED are resting states, CLOSING/OPENING are transient.  A transient
# state can be overwritten by the opposite button, which cancels the running
# motion: the monitoring thread sees the state change and exits.
STATE_OPEN = 'OPEN'
STATE_CLOSING = 'CLOSING'
STATE_OPENING = 'OPENING'
STATE_CLOSED = 'CLOSED'

# ── Gripper force-stop tuning ─────────────────────────────────────────────────
# Hardware force limit sent with every close command (0 = min force, 255 = max).
# Lower values make the firmware's own stall detector (g_obj=2) fire sooner,
# which is the primary fix for tip-contact not being detected.
# Calibration: at 15 the gripper can still close freely but stalls quickly on contact.
# Calibration: at 2 the 3d printed fingers stop at a reasonable point
CLOSE_FORCE: int = 4
OPEN_FORCE: int = 4

# Absolute software current guard: stop if g_cu reaches this level.
# With CLOSE_FORCE=15, normal closing peaks at ~6-8; contact events reach ~12-15.
# If nuisance stops occur during empty closes, raise by 1-2 units at a time.
# Units: 0–255, each unit ≈ 10 mA for the 2F-85.
MAX_CURRENT_THRESHOLD: int = 20

# Closing speed (0 = slowest, 255 = fastest).
# Slower closing gives the contact detection more time to react before the
# fingers physically overshoot. Start at 64 (25 %) and raise if too slow.
# Calibration: at 16 the gripper can reliably detect contact.
CLOSE_SPEED: int = 16
OPEN_SPEED: int = 16

# How often (seconds) to poll gripper status during a close move.
# The driver reads hardware (Modbus RTU) every 10 ms; each serial round-trip
# takes ~1.7 ms at 115200 baud. Polling at 10 ms matches the driver's own
# update rate — faster gives no new data and causes serial contention.
POLL_INTERVAL_SEC: float = 0.001

# Position below which the gripper counts as fully open (g_po: 0 = open, 255 = closed).
OPEN_POSITION_THRESHOLD: int = 5
# ─────────────────────────────────────────────────────────────────────────────


class JoyServiceCaller(Node):

    def __init__(self):
        super().__init__('joy_service_caller')
        self.cb_group = ReentrantCallbackGroup()
        self.cli_gripper = self.create_client(
            Robotiq2FGripperRobotOutput,
            '/Robotiq2FGripperRobotOutputSrv',
            callback_group=self.cb_group,
        )
        while not self.cli_gripper.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Robotiq command service not available, waiting again...')

        self.cli_status = self.create_client(
            Robotiq2FGripperRobotInput,
            '/Robotiq2FGripperRobotInputSrv',
            callback_group=self.cb_group,
        )
        while not self.cli_status.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Robotiq status service not available, waiting again...')

        self.status_request = Robotiq2FGripperRobotInput.Request()
        self.create_subscription(Joy, CONTROLLER_TOPIC, self.joy_callback, 1, callback_group=self.cb_group)

        self.state = STATE_OPEN
        self.prev_buttons = []
        self.joy_lock = threading.Lock()
        self.state_lock = threading.Lock()

        self.get_logger().info(f'JoyServiceCaller initialized  state={self.state}')
        self.ensure_gripper_ready()

    def _set_state(self, new_state: str, only_if: str = None) -> bool:
        """Apply a state transition and log it.

        only_if prevents a monitoring thread from overwriting a state that a
        button press has already changed — that is how a cancelled motion is
        kept cancelled.  Returns True if the new state was applied.
        """
        with self.state_lock:
            if only_if is not None and self.state != only_if:
                return False
            if new_state != self.state:
                self.get_logger().info(f'State: {self.state} → {new_state}')
                self.state = new_state
            return True

    def joy_callback(self, msg: Joy):
        with self.joy_lock: # Prevents race conditions if multiple Joy messages arrive in quick succession while a service call is in progress
            if not self.prev_buttons:
                self.prev_buttons = [0] * len(msg.buttons)

            # True if the button is pressed now (== 1) AND was not pressed before (== 0)
            close_pressed = (msg.buttons[CONTROLLER_BUTTON_CLOSE] == 1 and 
                                self.prev_buttons[CONTROLLER_BUTTON_CLOSE] == 0)

            open_pressed = (msg.buttons[CONTROLLER_BUTTON_OPEN] == 1 and 
                            self.prev_buttons[CONTROLLER_BUTTON_OPEN] == 0)

            # close the gripper
            if close_pressed:
                if self.state == STATE_CLOSED:
                    self.get_logger().info('Gripper already CLOSED → ignoring')
                elif self.state == STATE_CLOSING:
                    self.get_logger().info('Gripper already CLOSING → ignoring')
                else:
                    if self.state == STATE_OPENING:
                        self.get_logger().info(
                            f'Button {CONTROLLER_BUTTON_CLOSE} pressed → cancelling OPENING, closing gripper')
                    else:
                        self.get_logger().info(f'Button {CONTROLLER_BUTTON_CLOSE} pressed → closing gripper')
                    self._set_state(STATE_CLOSING)
                    self.call_service(closing=True)

            # open the gripper
            elif open_pressed:
                if self.state == STATE_OPEN:
                    self.get_logger().info('Gripper already OPEN → ignoring')
                elif self.state == STATE_OPENING:
                    self.get_logger().info('Gripper already OPENING → ignoring')
                else:
                    if self.state == STATE_CLOSING:
                        self.get_logger().info(
                            f'Button {CONTROLLER_BUTTON_OPEN} pressed → cancelling CLOSING, opening gripper')
                    else:
                        self.get_logger().info(f'Button {CONTROLLER_BUTTON_OPEN} pressed → opening gripper')
                    self._set_state(STATE_OPENING)
                    self.call_service(closing=False)

            self.prev_buttons = list(msg.buttons)

    def ensure_gripper_ready(self):
        self.get_logger().info('Checking gripper activation status...')
        retries = 0
        while retries < 5:
            status_future = self.cli_status.call_async(self.status_request)
            rclpy.spin_until_future_complete(self, status_future)
            status = status_future.result()
            if status and status.g_act == 1 and status.g_sta == 3 and status.g_flt == 0:
                self.get_logger().info('Gripper already active and ready.')
                return

            self.get_logger().info(
                f'Gripper not ready (g_act={status.g_act}, g_sta={status.g_sta}, g_flt={status.g_flt}), activating...')
            self.activate_gripper()
            time.sleep(1.0)
            retries += 1

        self.get_logger().warn('Gripper did not become ready after activation attempts.')

    def activate_gripper(self):
        req = Robotiq2FGripperRobotOutput.Request()
        req.r_act = 1
        req.r_gto = 1
        req.r_atr = 0
        req.r_sp = 255
        req.r_fr = 150
        req.r_pr = 0

        future = self.cli_gripper.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        try:
            future.result()
            self.get_logger().info('Activation command sent.')
        except Exception as e:
            self.get_logger().error(f'Activation service call failed: {e}')

    def call_service(self, closing: bool):
        req = Robotiq2FGripperRobotOutput.Request()
        req.r_act = 1
        req.r_gto = 1
        req.r_atr = 0
        # Use CLOSE_SPEED when closing so contact detection has time to react;
        # open at full speed so it doesn't feel sluggish.
        req.r_sp = CLOSE_SPEED if closing else OPEN_SPEED
        # target_state=True  → r_pr=255 → physically CLOSES → use low CLOSE_FORCE
        # target_state=False → r_pr=0   → physically OPENS  → use full force so it opens fully
        req.r_fr = CLOSE_FORCE if closing else OPEN_FORCE # opening happens with little force
        req.r_pr = 255 if closing else 0

        future = self.cli_gripper.call_async(req)
        future.add_done_callback(lambda f: self.service_response_callback(f, closing))

    def service_response_callback(self, future, closing: bool):
        try:
            future.result()
        except Exception as e:
            self.get_logger().error(f'Service call failed: {e}')
            # Roll the state back so the button stays usable, unless the motion
            # has meanwhile been cancelled by the opposite button.
            if closing:
                self._set_state(STATE_OPEN, only_if=STATE_CLOSING)
            else:
                self._set_state(STATE_CLOSED, only_if=STATE_OPENING)
            return

        if closing:
            # closing=True sends r_pr=255 = physically CLOSING the gripper.
            # Start the force-monitoring thread; it clears in_progress when done.
            threading.Thread(target=self._monitor_close_force, daemon=True).start()
        else:
            # closing=False sends r_pr=0 = physically OPENING the gripper.
            self.get_logger().debug('Gripper OPENING → monitoring until fully open.')
            threading.Thread(target=self._monitor_open, daemon=True).start()

    # ── Helpers for the monitoring thread ────────────────────────────────────

    def _poll_status(self):
        """Request a status snapshot and block until the executor delivers it.

        Uses threading.Event + add_done_callback so the running
        MultiThreadedExecutor handles the response without a nested spin call.
        Returns the response object, or None on timeout.
        """
        done = threading.Event()
        result = [None]

        def cb(f):
            try:
                result[0] = f.result()
            except Exception:
                pass
            done.set()

        self.cli_status.call_async(self.status_request).add_done_callback(cb)
        done.wait(timeout=1.0)
        return result[0]

    # This method does not seem to be needed, as the gripper's own g_obj=2 status is sufficient to detect contact.
    # def _stop_gripper(self):
    #     """Overwrite the driver's pending command with r_gto=0 (motor stop).

    #     This is critical: the driver timer re-sends self.message every 50 ms.
    #     Calling this replaces that message with a stop command so the timer
    #     never re-issues the close command after contact is detected.
    #     """
    #     req = Robotiq2FGripperRobotOutput.Request()
    #     req.r_act = 1
    #     req.r_gto = 0   # STOP — motor coasts to halt immediately
    #     req.r_atr = 0
    #     req.r_pr  = 0
    #     req.r_sp  = 0
    #     req.r_fr  = 0

    #     done = threading.Event()

    #     def cb(f):
    #         try:
    #             f.result()
    #             self.get_logger().info('Stop command sent successfully.')
    #         except Exception as e:
    #             self.get_logger().error(f'Stop command failed: {e}')
    #         done.set()

    #     self.cli_gripper.call_async(req).add_done_callback(cb)
    #     done.wait(timeout=0.5)

    def _monitor_close_force(self):
        """Poll gripper status after a close command is sent and stop on contact.

        g_obj == 2 means "fingers stopped due to contact while closing" — this
        is always safe to act on immediately, no pre-condition needed.

        g_obj == 3 means "at requested position"; we only treat this as fully
        closed once the position has actually changed from where we started,
        to avoid exiting immediately while the gripper is still sitting at the
        open position waiting for the command to reach hardware.
        """
        self.get_logger().debug(
            f'CLOSING monitor started  CLOSE_FORCE={CLOSE_FORCE}  '
            f'MAX_CURRENT={MAX_CURRENT_THRESHOLD}'
        )
        try:
            # Sample position before motion starts so we can detect when the
            # gripper has actually moved.
            initial = self._poll_status()
            initial_pos = int(initial.g_po) if initial else None
            # If the initial poll failed, we can't track movement — treat
            # position as already moved so g_obj==3 can still exit cleanly.
            position_moved = (initial_pos is None)
            deadline = time.monotonic() + 5.0

            while rclpy.ok():
                # ── Cancellation check ───────────────────────────────────────
                # The open button has taken over; leave the state alone and exit.
                if self.state != STATE_CLOSING:
                    self.get_logger().info(
                        f'CLOSING cancelled → state is now {self.state}, leaving close monitor'
                    )
                    return

                time.sleep(POLL_INTERVAL_SEC)
                status = self._poll_status()

                if status is None:
                    self.get_logger().warn('Status poll timed out during CLOSING → returning to OPEN.')
                    self._set_state(STATE_OPEN, only_if=STATE_CLOSING)
                    break

                g_obj = status.g_obj
                g_cu  = status.g_cu
                g_po  = status.g_po

                self.get_logger().debug(
                    f'CLOSING monitor: g_obj={g_obj}  g_cu={g_cu}  g_po={g_po}'
                )

                # Track whether the gripper has moved from its starting position
                if initial_pos is not None and abs(g_po - initial_pos) > 2:
                    position_moved = True

                # ── Contact detected while closing ───────────────────────────
                # g_obj == 2 is unambiguous: gripper stopped because it hit
                # something while closing.  No pre-condition needed.
                if g_obj == 2:
                    self.get_logger().info(
                        f'Contact detected (g_obj=2)  pos={g_po}  current={g_cu}'
                    )
                    # self._stop_gripper()
                    self._set_state(STATE_CLOSED, only_if=STATE_CLOSING)   # blocks close button from re-triggering
                    break

                # ── Absolute current guard ───────────────────────────────────
                if g_cu >= MAX_CURRENT_THRESHOLD:
                    self.get_logger().info(
                        f'Absolute current limit  g_cu={g_cu} >= {MAX_CURRENT_THRESHOLD}'
                        f'  pos={g_po}  → stopping gripper.'
                    )
                    self._stop_gripper()
                    self._set_state(STATE_CLOSED, only_if=STATE_CLOSING)   # blocks close button from re-triggering
                    break

                # ── Reached target position ──────────────────────────────────
                # Only valid once the gripper has actually moved; otherwise this
                # is just the "sitting at open position" state before the command
                # has reached the hardware.
                if g_obj == 3 and position_moved:
                    self.get_logger().info(
                        f'Gripper fully CLOSED  pos={g_po}  current={g_cu}.'
                    )
                    self._set_state(STATE_CLOSED, only_if=STATE_CLOSING)
                    break

                if time.monotonic() > deadline:
                    self.get_logger().warn(
                        f'CLOSING monitor timed out after 5 s  '
                        f'g_obj={g_obj}  g_po={g_po}  g_cu={g_cu}. '
                        'Check serial connection or raise the deadline.'
                    )
                    # Keep state consistent: if the gripper is physically closed,
                    # mark it so the close button does not re-trigger.
                    if g_obj == 3 or g_po > 200:
                        self._set_state(STATE_CLOSED, only_if=STATE_CLOSING)
                    else:
                        self._set_state(STATE_OPEN, only_if=STATE_CLOSING)
                    break
        finally:
            # Safety net: never leave the machine stuck in CLOSING (e.g. after an
            # unexpected exception), or both buttons would look unresponsive.
            self._set_state(STATE_OPEN, only_if=STATE_CLOSING)

    def _monitor_open(self):
        """Poll gripper status after an open command until the gripper is open.

        Mirror of _monitor_close_force for the opening direction: it exits
        without touching the state as soon as the close button has taken over.
        """
        self.get_logger().debug('OPENING monitor started')
        try:
            deadline = time.monotonic() + 5.0

            while rclpy.ok():
                if self.state != STATE_OPENING:
                    self.get_logger().info(
                        f'OPENING cancelled → state is now {self.state}, leaving open monitor'
                    )
                    return

                time.sleep(POLL_INTERVAL_SEC)
                status = self._poll_status()

                if status is None:
                    self.get_logger().warn('Status poll timed out during OPENING → assuming OPEN.')
                    self._set_state(STATE_OPEN, only_if=STATE_OPENING)
                    break

                g_obj = status.g_obj
                g_cu  = status.g_cu
                g_po  = status.g_po

                self.get_logger().debug(
                    f'OPENING monitor: g_obj={g_obj}  g_cu={g_cu}  g_po={g_po}'
                )

                if g_obj == 3 and g_po <= OPEN_POSITION_THRESHOLD:
                    self.get_logger().info(f'Gripper fully OPEN  pos={g_po}  current={g_cu}.')
                    self._set_state(STATE_OPEN, only_if=STATE_OPENING)
                    break

                if g_obj == 1:
                    self.get_logger().warn(
                        f'Obstruction while OPENING (g_obj=1)  pos={g_po}  current={g_cu}.'
                    )
                    self._set_state(STATE_OPEN, only_if=STATE_OPENING)
                    break

                if time.monotonic() > deadline:
                    self.get_logger().warn(
                        f'OPENING monitor timed out after 5 s  '
                        f'g_obj={g_obj}  g_po={g_po}  g_cu={g_cu}. '
                        'Check serial connection or raise the deadline.'
                    )
                    self._set_state(STATE_OPEN, only_if=STATE_OPENING)
                    break
        finally:
            self._set_state(STATE_OPEN, only_if=STATE_OPENING)


def main():
    rclpy.init()

    node = JoyServiceCaller()

    # MultiThreadedExecutor allows reentrant callbacks + service calls
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)

    try:
        executor.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()