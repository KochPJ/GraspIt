"""task_planner: turn a command chain into waypoints.

WHY THIS IS ITS OWN FILE
------------------------
This is the step between "the operator said something" and "the arm moves", and almost none of it
can be checked by watching the robot: a missing lift leg looks like a successful move right up
until the tool drags an instrument across the tray, and a release that inherits the wrong
destination puts the object in the other Ablageort - correctly, smoothly, and in the wrong place.
So the sequencing lives here, free of rclpy, and test_task_planner.py exercises it without a cell.

What stays in api_server.py is only what genuinely needs the robot: reading the current TCP pose,
turning a grasp angle into a wrist yaw, and actually sending the waypoints.

THE CHAIN
---------
The interpreter emits four primitives for a pick-and-place (see the voice module's macro table):

    move_to_pose  Schere A                    approach the object
    close_gripper Schere A                    grasp it
    move_to_pose  Schere A -> Ablageort A     carry it there
    open_gripper  Schere A                    release it

Note what is NOT in there: any height, and any destination on the release. Both are this file's
job. Heights are fixed planes (travel, grasp) plus the per-container release height an operator set
in the GUI; the release destination is inherited from the preceding carry, because that is the only
place the chain states it.

FRAMES AND UNITS
----------------
Everything here is in pendant millimetres in the api_server's `pose_frame` (normally `base`).
Scene positions arrive in metres and are converted on the way in. Nothing here touches pixels: the
reprojection already happened when the scene was stored.
"""
from collections import Counter
import math
from typing import Callable, Dict, List, Optional, Tuple

# Below this, two heights are the same height. Emitting a "descend" of a tenth of a millimetre
# would be a real MoveGroup goal for no motion, and the Pilz LIN planner rejects degenerate
# segments outright (see the motion-mode notes in api_server.py).
Z_EPSILON_MM = 0.5

MOVE = 'move'
GRIPPER = 'gripper'
# Re-scan the workspace. Moves nothing, so it is the one leg kind that is safe to run without
# the caller having armed the robot.
DETECT = 'detect'


class TaskPlanError(Exception):
    """A chain that cannot be planned - a missing reprojection, or an entity with no position.

    Distinct from an unknown NAME, which is caught earlier when entities are resolved. This one
    means the name was found and the scene simply does not know where the thing is.
    """


def move_leg(label: str, x_mm: float, y_mm: float, z_mm: float,
             rotvec: tuple) -> Dict:
    rx, ry, rz = rotvec
    return {'kind': MOVE, 'label': label,
            'x_mm': float(x_mm), 'y_mm': float(y_mm), 'z_mm': float(z_mm),
            'rx_rad': rx, 'ry_rad': ry, 'rz_rad': rz,
            # The gripper is driven by its own explicit legs, never as a waypoint side effect, so
            # that a chain reads in the same order it executes.
            'gripper': 'none'}


def gripper_leg(label: str, action: str, obj: str = '') -> Dict:
    # `object` rides along so the executor can update the scene when the jaws actually close:
    # the instrument named here stops being on the bench the moment this leg succeeds.
    return {'kind': GRIPPER, 'label': label, 'gripper': action, 'object': obj}


def detect_leg() -> Dict:
    return {'kind': DETECT, 'label': 'detect instruments'}


def run_legs(legs: List[Dict], *, do_move, do_gripper, do_detect, after_success=None,
             before_leg=None):
    """Execute a plan's legs in order, stopping at the first failure. Returns (ok, steps).

    The one execution path for a chain, and it lives here rather than in api_server.py so it can
    be tested without a robot. It looks small enough not to need that - until you notice how much
    of it is load-bearing:

      * dispatch by leg kind, so a new kind cannot be silently skipped;
      * STOP at the first failure, because carrying on would mean, for instance, opening the jaws
        after a failed carry and dropping an instrument over whatever the arm is above;
      * `after_success` fires only on legs that actually succeeded, which is what keeps the scene
        honest about an instrument the gripper really has taken.

    `before_leg(index, leg) -> 'go' | 'cancel'` is the software stop. It is called before every
    leg and may block while the robot is stopped:

      * a leg result carrying `interrupted: True` was cut short by a stop, not failed - the gate is
        asked again for the SAME leg, and 'go' re-runs it. Targets are absolute poses, so
        re-sending continues from wherever the arm halted;
      * a leg that succeeded is never re-run, so `after_success` fires exactly once per leg;
      * 'cancel' ends the chain with that step marked cancelled, leaving the arm where it is.

    Without a gate an interrupted leg is an ordinary failure, which is what a caller that cancels
    rather than pauses wants.

    An earlier version of this loop was inlined in api_server.py, next to a near-identical loop in
    move_to_pixel(). The scene hook was added to the wrong one of the two, so picked instruments
    stayed in the scene and kept drawing on the stream. One shared, tested loop is the fix.
    """
    steps: List[Dict] = []
    index = 0
    while index < len(legs):
        leg = legs[index]
        if before_leg is not None and before_leg(index, leg) == 'cancel':
            steps.append({'step': leg.get('label', ''), 'success': False, 'cancelled': True,
                          'message': 'cancelled while stopped'})
            return False, steps
        kind = leg.get('kind')
        if kind == MOVE:
            result = do_move(leg)
        elif kind == GRIPPER:
            result = do_gripper(leg['gripper'])
        elif kind == DETECT:
            result = do_detect()
        else:
            result = {'success': False, 'message': f'unknown leg kind {kind!r}'}
        steps.append({'step': leg.get('label', ''), **result})
        if not result.get('success'):
            if result.get('interrupted') and before_leg is not None:
                continue            # back to the gate for this same leg
            return False, steps
        if after_success is not None:
            after_success(leg)
        index += 1
    return True, steps


def is_motion(legs: List[Dict]) -> bool:
    """Report whether this plan moves anything - the arm or the jaws.

    A chain of pure detection does not, which is what lets a client run it without arming the
    robot. Asking the plan rather than the actions means a new non-motion primitive is covered
    the moment it is given a leg kind, instead of needing a second list kept in sync.
    """
    return any(leg['kind'] in (MOVE, GRIPPER) for leg in legs)


def placement_slots(actions: List[Dict]) -> Dict[int, Tuple[int, int]]:
    """Give every placement in a chain its drop point: carry index -> (slot, of_count).

    A placement is a carry to a destination immediately followed by the release - the shape every
    place macro emits. Counted per destination, in chain order, so "alle Scheren in Container"
    gives the first Schere slot 0 of 2 and the second slot 1 of 2. A carry that keeps holding
    (pick_and_move) is not a placement and neither is a bare "fahr zu Box"; both go to the centre.

    Only this chain is counted. What earlier commands already put into the container is unknown
    here - the scene stops tracking an instrument once it is picked.
    """
    carries = []
    for index, action in enumerate(actions[:-1]):
        destination = (action.get('destination') or '').strip()
        if (action.get('command') == 'move_to_pose' and destination
                and (action.get('object') or '').strip()
                and actions[index + 1].get('command') == 'open_gripper'):
            carries.append((index, destination))
    totals = Counter(destination for _, destination in carries)
    seen: Counter = Counter()
    slots = {}
    for index, destination in carries:
        slots[index] = (seen[destination], totals[destination])
        seen[destination] += 1
    return slots


def slot_offset_m(container: Dict, slot: int, count: int) -> Tuple[float, float]:
    """XY offset from a container's centre for drop point `slot` of `count`, in metres.

    Instruments are laid ALONG the longest edge (see place_rotvec in plan_task_legs), so several of
    them lie side by side ACROSS it: the footprint's extent across the long edge is split into
    `count` equal bands, and each instrument is dropped in the middle of its own band. Measured on
    the reprojected footprint and relative to the stored centre, so a centre that is not the exact
    metric midpoint still puts every band inside the container.

    (0, 0) - the centre, as before - for a single placement, and for a container without a usable
    footprint or edge direction, where "across" means nothing.
    """
    footprint = container.get('footprint_m') or []
    yaw = container.get('place_yaw_rad')
    centre = container.get('center_m')
    if count <= 1 or yaw is None or len(footprint) < 3 or not centre:
        return 0.0, 0.0
    across_x, across_y = -math.sin(yaw), math.cos(yaw)
    cx, cy = float(centre['x']), float(centre['y'])
    spans = [(float(p['x']) - cx) * across_x + (float(p['y']) - cy) * across_y
             for p in footprint]
    low, high = min(spans), max(spans)
    offset = low + (high - low) / count * (slot + 0.5)
    return offset * across_x, offset * across_y


def plan_task_legs(
    actions: List[Dict],
    objects: Dict[str, Dict],
    destinations: Dict[str, Dict],
    start: Dict,
    travel_z_mm: float,
    grasp_z_mm: float,
    grasp_rotvec: Callable[[Dict], tuple],
    carry_rotvec: tuple,
    place_rotvec: Optional[Callable[[Dict], Optional[tuple]]] = None,
) -> List[Dict]:
    """Plan the legs for one resolved chain.

    `objects` / `destinations` map spoken label -> scene entry, already checked to exist.
    `start` is the arm's current pendant pose: {x_mm, y_mm, z_mm}.
    `grasp_rotvec(object_entry)` returns the wrist orientation for approaching that object - the
    caller supplies it because deriving it needs the camera. `carry_rotvec` is the orientation to
    hold while carrying, i.e. whatever the arm is already at. `place_rotvec(container)` returns
    the orientation to lay an instrument down in that container, or None to keep the current one.

    Returns a flat list of legs; each is either a move waypoint or a gripper action.
    """
    commands = [a.get('command') for a in actions]
    if 'detect_instruments' in commands and len(commands) > 1:
        # A detection REPLACES the scene, so every name later in the same chain was resolved
        # against a workspace that no longer exists once it runs — "Schere A" would silently
        # become whichever instrument is leftmost in the new cycle. Refusing the mixture is the
        # only honest option; the operator can say the two things as two sentences.
        raise TaskPlanError(
            'a detection cannot be combined with other commands in one chain: it replaces the '
            'scene, so anything named alongside it would refer to objects that no longer exist. '
            'Ask for the detection first, then give the command.')

    here_x, here_y = float(start['x_mm']), float(start['y_mm'])
    here_z = float(start['z_mm'])
    rotvec = carry_rotvec
    legs: List[Dict] = []
    # Set by a carry (`move_to_pose ... -> dest`) and consumed by the release that follows it.
    # None means "not carrying to anywhere", in which case an open_gripper is a release in place.
    held: Optional[Dict] = None
    slots = placement_slots(actions)

    for index, action in enumerate(actions):
        command = action['command']
        name = (action.get('object') or '').strip()
        dest_name = (action.get('destination') or '').strip()

        if command == 'move_to_pose':
            if dest_name:
                held = destinations[dest_name]
                point = held.get('center_m')
                if not point:
                    raise TaskPlanError(
                        f"'{dest_name}' has no reprojected centre - re-draw it in the GUI, or run "
                        f'POST /api/scene/containers/reproject')
                # Turn the wrist so the held instrument comes to lie ALONG the Ablageort's
                # longest edge - a long pair of scissors going into a long box has to be pointing
                # the same way as the box, or it does not fit. The jaws close ACROSS whatever
                # they hold, so lining the instrument up with the edge means putting the jaws
                # across it; that quarter-turn is the caller's to compute, in place_rotvec.
                #
                # Done on the CARRY leg, not just before the descent, so the turn happens up at
                # the travel plane where the instrument is clear of everything, and so the
                # operator can see the final orientation before anything goes down.
                turning_to = place_rotvec(held) if place_rotvec else None
                # Several instruments into one Ablageort in the same command lie side by side
                # instead of on top of each other. The release below descends at this X/Y, so
                # offsetting the carry is enough.
                slot, count = slots.get(index, (0, 1))
                offset_x, offset_y = slot_offset_m(held, slot, count)
                label = (f'travel to {dest_name}' if count <= 1
                         else f'travel to {dest_name} ({slot + 1}/{count})')
            else:
                held = None
                entry = objects[name]
                point = entry.get('position_m')
                if not point:
                    raise TaskPlanError(
                        f"'{name}' was detected but could not be placed on the work plane, so "
                        f'there is nothing to move to')
                # Approaching an object: line the jaws up with its detected grasp. Without this
                # the arm arrives above the instrument at whatever angle it was already holding
                # and closes across it instead of along it.
                turning_to = grasp_rotvec(entry)
                label = f'travel to {name}'
                offset_x = offset_y = 0.0

            x_mm = (float(point['x']) + offset_x) * 1000.0
            y_mm = (float(point['y']) + offset_y) * 1000.0
            if here_z < travel_z_mm - Z_EPSILON_MM:
                # Straight up at the current X/Y before translating. Folding the climb into the
                # travel would cut a diagonal across the cell at whatever height the arm started
                # at - the same reasoning as move_to_pixel's 'lift' leg.
                #
                # The lift keeps the CURRENT wrist angle: a planned move interpolates position
                # and orientation together, so turning here would rotate a held instrument while
                # it is still down among the others it was lifted from. The turn belongs on the
                # travel leg below, up at the travel plane where it is clear of everything.
                legs.append(move_leg('lift', here_x, here_y, travel_z_mm, rotvec))
                here_z = travel_z_mm
            if turning_to is not None:
                rotvec = turning_to
            legs.append(move_leg(label, x_mm, y_mm, travel_z_mm, rotvec))
            here_x, here_y, here_z = x_mm, y_mm, travel_z_mm

        elif command == 'close_gripper':
            # Descend only when closing ON something. A pick always names its object; a bare
            # "Greifer zu" names none, and lowering the arm to the table before closing would be a
            # surprise motion nobody asked for - the same rule a bare release already follows.
            if name and here_z > grasp_z_mm + Z_EPSILON_MM:
                legs.append(move_leg(f'descend onto {name}',
                                     here_x, here_y, grasp_z_mm, rotvec))
                here_z = grasp_z_mm
            legs.append(gripper_leg(f'close on {name}' if name else 'close',
                                    'pick', name))

        elif command == 'open_gripper':
            if held is None:
                # A bare release: no carry preceded it, so open where the arm already is. This is
                # what "lass das los" should do, and descending to some default plane first would
                # be a surprise motion the operator never asked for.
                legs.append(gripper_leg(f'open over {name}' if name else 'open',
                                        'place', name))
                continue
            # Release height is the operator's, per Ablageort, set in the GUI - not a global
            # constant, because how far above the surface it is safe to let go depends on what is
            # being dropped into.
            place = held.get('place_pose_m') or held.get('center_m')
            if not place:
                raise TaskPlanError(f"'{held.get('name')}' has no reprojected place pose")
            release_z = float(place['z']) * 1000.0
            if here_z > release_z + Z_EPSILON_MM:
                legs.append(move_leg(f"descend into {held['name']}",
                                     here_x, here_y, release_z, rotvec))
                here_z = release_z
            legs.append(gripper_leg(f"open into {held['name']}", 'place', name))

        elif command == 'detect_instruments':
            legs.append(detect_leg())

        else:
            # Unreachable: commands are checked when entities are resolved. Kept so that adding a
            # primitive to the registry without teaching this file about it fails loudly here
            # rather than silently dropping the step.
            raise TaskPlanError(f"no plan for command '{command}'")

    return legs
