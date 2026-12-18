"""Sequencing tests for voice-commanded task chains.

Runs without ROS, a robot or a camera: data_acquisition.task_planner is deliberately free of
rclpy, and everything the robot would supply (the current pose, the grasp orientation) is passed
in. That is the whole point of the split — the failures this file is looking for are invisible on
the shop floor:

  * a missing lift leg looks like a normal move right up until the tool drags an instrument
    across the tray;
  * a release that inherits no destination, or the wrong one, puts the object down neatly in the
    wrong Ablageort;
  * a descend emitted for a height the arm is already at is a zero-length segment, which the Pilz
    LIN planner rejects outright.

The canonical chain under test is the one the interpreter emits for
"nimm Schere und leg sie in Ablageort A", exactly as printed by the voice client.
"""
import math

from data_acquisition.task_planner import is_motion, plan_task_legs, run_legs, TaskPlanError
import pytest

TRAVEL_Z = 111.0
GRASP_Z = -33.0
CARRY_ROTVEC = (0.0, 3.14, 0.0)
GRASP_ROTVEC = (0.1, 3.0, 0.2)
# The wrist angle that lays an instrument along an Ablageort's longest edge. The quarter turn
# that derives it from the edge lives in api_server (it needs the gripper's mounting offset);
# here it is just "a different orientation", which is what the planner has to route correctly.
PLACE_ROTVEC = (0.5, 2.0, 0.9)


def obj(name='Schere A', x=0.40, y=-0.20, z=-0.033, grasp=True):
    entry = {'label': name, 'position_m': {'x': x, 'y': y, 'z': z}}
    if grasp:
        entry['grasp'] = {'u': 100.0, 'v': 200.0, 'angle': 0.3}
    return entry


def dest(name='Ablageort A', x=0.10, y=0.50, z=-0.033, place_z=0.017):
    return {'name': name, 'center_m': {'x': x, 'y': y, 'z': z},
            'place_pose_m': {'x': x, 'y': y, 'z': place_z}}


PICK_AND_PLACE = [
    {'command': 'move_to_pose', 'object': 'Schere A', 'destination': ''},
    {'command': 'close_gripper', 'object': 'Schere A', 'destination': ''},
    {'command': 'move_to_pose', 'object': 'Schere A', 'destination': 'Ablageort A'},
    {'command': 'open_gripper', 'object': 'Schere A', 'destination': ''},
]


def plan(actions, start_z=50.0, objects=None, destinations=None, **kw):
    return plan_task_legs(
        actions,
        objects if objects is not None else {'Schere A': obj()},
        destinations if destinations is not None else {'Ablageort A': dest()},
        start={'x_mm': 0.0, 'y_mm': 0.0, 'z_mm': start_z},
        travel_z_mm=kw.get('travel_z_mm', TRAVEL_Z),
        grasp_z_mm=kw.get('grasp_z_mm', GRASP_Z),
        grasp_rotvec=lambda e: GRASP_ROTVEC,
        carry_rotvec=CARRY_ROTVEC,
        place_rotvec=kw.get('place_rotvec', lambda c: PLACE_ROTVEC),
    )


def labels(legs):
    return [leg['label'] for leg in legs]


def heights(legs):
    return [leg['z_mm'] for leg in legs if leg['kind'] == 'move']


# --- the canonical chain ---

def test_pick_and_place_sequence():
    legs = plan(PICK_AND_PLACE)
    assert labels(legs) == [
        'lift',
        'travel to Schere A',
        'descend onto Schere A',
        'close on Schere A',
        'lift',
        'travel to Ablageort A',
        'descend into Ablageort A',
        'open into Ablageort A',
    ]


def test_pick_and_place_heights():
    legs = plan(PICK_AND_PLACE)
    # travel plane, object, work plane, travel plane, destination, release height
    assert heights(legs) == [TRAVEL_Z, TRAVEL_Z, GRASP_Z, TRAVEL_Z, TRAVEL_Z, 17.0]


def test_grasp_happens_at_the_work_plane():
    legs = plan(PICK_AND_PLACE)
    descend = next(leg for leg in legs if leg['label'] == 'descend onto Schere A')
    close = legs[legs.index(descend) + 1]
    assert descend['z_mm'] == GRASP_Z
    assert close == {'kind': 'gripper', 'label': 'close on Schere A', 'gripper': 'pick',
                     # the name rides along so the executor knows which object left the bench
                     'object': 'Schere A'}


def test_release_height_comes_from_the_container_not_a_constant():
    # The whole reason place_pose_m is stored per container: how far above the surface it is safe
    # to let go depends on what is being dropped into.
    legs = plan(PICK_AND_PLACE,
                destinations={'Ablageort A': dest(place_z=0.080)})
    assert heights(legs)[-1] == 80.0


def test_carry_targets_the_destination_not_the_object():
    legs = plan(PICK_AND_PLACE)
    carry = next(leg for leg in legs if leg['label'] == 'travel to Ablageort A')
    assert (carry['x_mm'], carry['y_mm']) == (100.0, 500.0)


def test_approach_targets_the_object():
    legs = plan(PICK_AND_PLACE)
    approach = next(leg for leg in legs if leg['label'] == 'travel to Schere A')
    assert (approach['x_mm'], approach['y_mm']) == (400.0, -200.0)


# --- the lift leg ---

def test_no_lift_when_already_at_the_travel_plane():
    # A zero-length segment is not merely wasteful: Pilz LIN rejects degenerate goals.
    legs = plan(PICK_AND_PLACE, start_z=TRAVEL_Z)
    assert labels(legs)[0] == 'travel to Schere A'


def test_no_lift_when_above_the_travel_plane():
    # Already clear of everything; dropping to the travel plane first would be a needless descent.
    legs = plan(PICK_AND_PLACE, start_z=300.0)
    assert labels(legs)[0] == 'travel to Schere A'


def test_lift_holds_the_current_xy():
    # Climbing before translating is the point — a lift that moved in X/Y would cut the diagonal
    # it exists to avoid.
    legs = plan(PICK_AND_PLACE, start_z=-30.0)
    lift = legs[0]
    assert lift['label'] == 'lift'
    assert (lift['x_mm'], lift['y_mm'], lift['z_mm']) == (0.0, 0.0, TRAVEL_Z)


def test_carry_lifts_out_of_the_grasp_before_translating():
    # After close_gripper the arm is at the work plane holding an instrument. Travelling from
    # there would drag it across the tray.
    legs = plan(PICK_AND_PLACE)
    carry_index = labels(legs).index('travel to Ablageort A')
    assert labels(legs)[carry_index - 1] == 'lift'
    assert legs[carry_index - 1]['z_mm'] == TRAVEL_Z


# --- orientation ---

def test_approach_uses_the_grasp_orientation():
    legs = plan(PICK_AND_PLACE)
    approach = next(leg for leg in legs if leg['label'] == 'travel to Schere A')
    assert (approach['rx_rad'], approach['ry_rad'], approach['rz_rad']) == GRASP_ROTVEC


def rotvec_of(leg):
    return (leg['rx_rad'], leg['ry_rad'], leg['rz_rad'])


def test_the_carry_turns_the_wrist_to_the_ablageort():
    # A long instrument has to lie ALONG a long box or it does not fit. The jaws close across
    # whatever they hold, so laying it along the edge means putting the wrist across the edge —
    # a different angle from the one it grasped at.
    legs = plan(PICK_AND_PLACE)
    carry = next(leg for leg in legs if leg['label'] == 'travel to Ablageort A')
    assert rotvec_of(carry) == PLACE_ROTVEC


def test_the_descent_into_the_ablageort_keeps_that_angle():
    # Turning during the descent would drag the instrument along the tray wall on the way in.
    legs = plan(PICK_AND_PLACE)
    descend = next(leg for leg in legs if leg['label'] == 'descend into Ablageort A')
    assert rotvec_of(descend) == PLACE_ROTVEC


def test_the_lift_out_of_the_tray_does_not_turn_the_wrist():
    # A planned move interpolates position and orientation together, so turning on the lift would
    # rotate a held instrument while it is still down among the ones it was lifted from. The turn
    # belongs on the travel leg, up at the travel plane.
    legs = plan(PICK_AND_PLACE)
    carry_index = labels(legs).index('travel to Ablageort A')
    lift = legs[carry_index - 1]
    assert lift['label'] == 'lift'
    assert rotvec_of(lift) == GRASP_ROTVEC


def test_the_first_lift_does_not_turn_towards_the_object_either():
    # Same rule approaching an object: climb first at whatever angle the wrist is at, turn while
    # travelling. The arm may be holding something from an earlier command.
    legs = plan(PICK_AND_PLACE, start_z=-30.0)
    assert legs[0]['label'] == 'lift'
    assert rotvec_of(legs[0]) == CARRY_ROTVEC
    assert rotvec_of(legs[1]) == GRASP_ROTVEC


def test_a_container_with_no_footprint_keeps_the_grasp_angle():
    # Nothing to align to. A wrong angle is better than an arbitrary one, and the instrument is
    # still delivered to the right place.
    legs = plan(PICK_AND_PLACE, place_rotvec=lambda c: None)
    carry = next(leg for leg in legs if leg['label'] == 'travel to Ablageort A')
    assert rotvec_of(carry) == GRASP_ROTVEC


def test_first_lift_before_any_object_uses_the_carry_orientation():
    # Nothing has been approached yet, so there is no grasp to align to; the lift must not invent
    # an orientation change while the arm is climbing.
    legs = plan([{'command': 'open_gripper', 'object': '', 'destination': ''}], start_z=-30.0)
    assert all(leg['kind'] == 'gripper' for leg in legs)


def test_moves_never_carry_a_gripper_side_effect():
    # The gripper is driven by its own legs so a chain reads in the order it executes.
    legs = plan(PICK_AND_PLACE)
    assert all(leg['gripper'] == 'none' for leg in legs if leg['kind'] == 'move')


# --- the other intents ---

def test_pick_only_leaves_the_arm_holding_at_the_work_plane():
    legs = plan([
        {'command': 'move_to_pose', 'object': 'Schere A', 'destination': ''},
        {'command': 'close_gripper', 'object': 'Schere A', 'destination': ''},
    ])
    assert labels(legs) == ['lift', 'travel to Schere A', 'descend onto Schere A',
                            'close on Schere A']


def test_pick_and_move_does_not_open_the_gripper():
    # 'bewegen'/'bringen' carry without releasing. An extra open here would drop the instrument.
    legs = plan([
        {'command': 'move_to_pose', 'object': 'Schere A', 'destination': ''},
        {'command': 'close_gripper', 'object': 'Schere A', 'destination': ''},
        {'command': 'move_to_pose', 'object': 'Schere A', 'destination': 'Ablageort A'},
    ])
    assert [leg['gripper'] for leg in legs if leg['kind'] == 'gripper'] == ['pick']
    assert heights(legs)[-1] == TRAVEL_Z       # ends holding, above the Ablageort


def test_bare_release_opens_in_place_without_descending():
    # "lass die Schere los" — no carry preceded it, so descending to some plane first would be a
    # surprise motion nobody asked for.
    legs = plan([{'command': 'open_gripper', 'object': 'Schere A', 'destination': ''}])
    assert legs == [{'kind': 'gripper', 'label': 'open over Schere A', 'gripper': 'place',
                     'object': 'Schere A'}]


def test_release_after_a_plain_move_still_uses_that_destination():
    # The 'move' intent is a single move_to_pose with a destination; a release after it must land
    # in that Ablageort, not in place.
    legs = plan([
        {'command': 'move_to_pose', 'object': 'Schere A', 'destination': 'Ablageort A'},
        {'command': 'open_gripper', 'object': 'Schere A', 'destination': ''},
    ])
    assert labels(legs)[-2:] == ['descend into Ablageort A', 'open into Ablageort A']


def test_approaching_an_object_clears_a_previously_held_destination():
    # Two commands in one sentence: place the first instrument, then pick up a second. The second
    # object's release must not inherit the first one's Ablageort.
    legs = plan(
        PICK_AND_PLACE + [
            {'command': 'move_to_pose', 'object': 'Klemme', 'destination': ''},
            {'command': 'open_gripper', 'object': 'Klemme', 'destination': ''},
        ],
        objects={'Schere A': obj(), 'Klemme': obj('Klemme', x=0.2, y=0.3)})
    assert labels(legs)[-1] == 'open over Klemme'
    assert 'descend into Ablageort A' not in labels(legs)[-3:]


def test_two_destinations_in_one_chain_each_release_where_it_was_carried():
    legs = plan(
        PICK_AND_PLACE + [
            {'command': 'move_to_pose', 'object': 'Klemme', 'destination': ''},
            {'command': 'close_gripper', 'object': 'Klemme', 'destination': ''},
            {'command': 'move_to_pose', 'object': 'Klemme', 'destination': 'Ablageort B'},
            {'command': 'open_gripper', 'object': 'Klemme', 'destination': ''},
        ],
        objects={'Schere A': obj(), 'Klemme': obj('Klemme', x=0.2, y=0.3)},
        destinations={'Ablageort A': dest(),
                      'Ablageort B': dest('Ablageort B', x=-0.3, place_z=0.1)})
    opens = [leg['label'] for leg in legs
             if leg['kind'] == 'gripper' and leg['gripper'] == 'place']
    assert opens == ['open into Ablageort A', 'open into Ablageort B']
    assert heights(legs)[-1] == 100.0


# --- refusals ---

def test_object_without_a_position_is_refused():
    # Detected but not reprojectable: the name is real, the location is not. Moving to a guess
    # would be worse than refusing.
    with pytest.raises(TaskPlanError, match='could not be placed'):
        plan(PICK_AND_PLACE, objects={'Schere A': obj(grasp=False) | {'position_m': None}})


def test_destination_without_a_centre_is_refused():
    with pytest.raises(TaskPlanError, match='no reprojected centre'):
        plan(PICK_AND_PLACE,
             destinations={'Ablageort A': {'name': 'Ablageort A', 'center_m': None}})


def test_destination_without_a_place_pose_falls_back_to_its_centre():
    # A container reprojected before place heights existed still has a centre; dropping at the
    # surface is a sane fallback and better than refusing the whole chain.
    legs = plan(PICK_AND_PLACE,
                destinations={'Ablageort A': {'name': 'Ablageort A',
                                              'center_m': {'x': 0.1, 'y': 0.5, 'z': -0.033}}})
    assert heights(legs)[-1] == -33.0


def test_unknown_command_raises():
    with pytest.raises(TaskPlanError, match='no plan for command'):
        plan([{'command': 'weld', 'object': 'Schere A', 'destination': ''}])


def test_object_with_no_grasp_still_plans():
    # The jaws will not be lined up with it, but the caller's grasp_rotvec decides that; the plan
    # itself must not fall over.
    legs = plan(PICK_AND_PLACE, objects={'Schere A': obj(grasp=False)})
    assert labels(legs)[1] == 'travel to Schere A'


# --- make_detection ---

DETECT = [{'command': 'detect_instruments', 'object': '', 'destination': ''}]


def test_detection_is_one_leg_and_no_motion():
    legs = plan(DETECT)
    assert legs == [{'kind': 'detect', 'label': 'detect instruments'}]
    assert is_motion(legs) is False


def test_detection_does_not_lift_first():
    # Nothing about a re-scan involves the arm; a lift would be a surprise motion on a command
    # the operator thinks is read-only.
    assert plan(DETECT, start_z=-30.0) == [{'kind': 'detect', 'label': 'detect instruments'}]


def test_a_pick_is_motion():
    assert is_motion(plan(PICK_AND_PLACE)) is True


def test_a_bare_release_is_motion():
    # It moves the jaws, not the arm — still motion, still needs arming.
    assert is_motion(plan([{'command': 'open_gripper', 'object': 'Schere A',
                            'destination': ''}])) is True


def test_detection_cannot_be_mixed_with_other_commands():
    # A detection replaces the scene, so 'Schere A' later in the same chain would silently
    # become whichever instrument is leftmost in the NEW cycle.
    with pytest.raises(TaskPlanError, match='cannot be combined'):
        plan(DETECT + PICK_AND_PLACE)


def test_detection_after_a_pick_is_refused_too():
    # Same hazard in the other order: the chain was planned against a scene the detection ends.
    with pytest.raises(TaskPlanError, match='cannot be combined'):
        plan(PICK_AND_PLACE + DETECT)


# --- executing a plan ---
# The loop that walks a plan's legs. It was inlined in api_server.py next to a near-identical
# loop in move_to_pixel(), and the scene hook got added to the wrong one — so a picked instrument
# stayed in the scene and kept drawing on the stream while the chain reported success. Shared and
# tested here so there is exactly one place that can be wrong.

def recorder(fail_on=None):
    """Handlers that record what they were asked to do, and can fail one named step."""
    calls = []

    def result(label):
        ok = label != fail_on
        return {'success': ok, 'message': '' if ok else 'boom'}

    def do_move(leg):
        calls.append(('move', leg['label']))
        return result(leg['label'])

    def do_gripper(action):
        calls.append(('gripper', action))
        return result(action)

    def do_detect():
        calls.append(('detect', None))
        return result('detect')

    return calls, do_move, do_gripper, do_detect


def run(legs, fail_on=None, after_success=None):
    calls, do_move, do_gripper, do_detect = recorder(fail_on)
    ok, steps = run_legs(legs, do_move=do_move, do_gripper=do_gripper, do_detect=do_detect,
                         after_success=after_success)
    return ok, steps, calls


def test_run_legs_dispatches_each_kind():
    ok, steps, calls = run(plan(PICK_AND_PLACE))
    assert ok
    assert calls == [
        ('move', 'lift'), ('move', 'travel to Schere A'), ('move', 'descend onto Schere A'),
        ('gripper', 'pick'),
        ('move', 'lift'), ('move', 'travel to Ablageort A'),
        ('move', 'descend into Ablageort A'), ('gripper', 'place'),
    ]
    assert [s['step'] for s in steps] == labels(plan(PICK_AND_PLACE))


def test_run_legs_dispatches_a_detection():
    ok, _steps, calls = run(plan(DETECT))
    assert ok and calls == [('detect', None)]


def test_run_legs_stops_at_the_first_failure():
    # Carrying on past a failed carry would open the jaws over whatever the arm is above.
    ok, steps, calls = run(plan(PICK_AND_PLACE), fail_on='travel to Ablageort A')
    assert not ok
    assert [s['step'] for s in steps][-1] == 'travel to Ablageort A'
    assert ('gripper', 'place') not in calls


def test_run_legs_reports_an_unknown_leg_kind_instead_of_skipping_it():
    ok, steps, _calls = run([{'kind': 'teleport', 'label': 'nope'}])
    assert not ok
    assert 'unknown leg kind' in steps[0]['message']


# --- the scene hook: what makes a picked instrument leave the scene ---

def test_after_success_fires_for_every_successful_leg():
    seen = []
    ok, _steps, _calls = run(plan(PICK_AND_PLACE), after_success=seen.append)
    assert ok
    assert [leg['label'] for leg in seen] == labels(plan(PICK_AND_PLACE))


def test_the_close_leg_carries_the_object_it_took():
    # This is what the scene needs to know which instrument left the bench. Without the name on
    # the leg there is nothing to remove.
    seen = []
    run(plan(PICK_AND_PLACE), after_success=seen.append)
    close = next(leg for leg in seen if leg.get('gripper') == 'pick')
    assert close['object'] == 'Schere A'


def test_after_success_does_not_fire_for_a_failed_leg():
    # An instrument the gripper failed to close on is still on the bench.
    seen = []
    run(plan(PICK_AND_PLACE), fail_on='pick', after_success=seen.append)
    assert not any(leg.get('gripper') == 'pick' for leg in seen)


def test_after_success_fires_on_the_pick_even_if_a_later_leg_fails():
    # The chain failed on the carry, but the instrument IS in the gripper — the scene must say so.
    seen = []
    run(plan(PICK_AND_PLACE), fail_on='travel to Ablageort A', after_success=seen.append)
    assert any(leg.get('gripper') == 'pick' for leg in seen)


# --- closing in place ---

def test_a_bare_close_closes_where_the_arm_is():
    # "Greifer zu" names nothing. Descending to the table first would be motion nobody asked for.
    legs = plan([{'command': 'close_gripper', 'object': '', 'destination': ''}], start_z=111.0)
    assert legs == [{'kind': 'gripper', 'label': 'close', 'gripper': 'pick', 'object': ''}]


def test_a_close_that_names_an_object_still_descends_onto_it():
    legs = plan([{'command': 'move_to_pose', 'object': 'Schere A', 'destination': ''},
                 {'command': 'close_gripper', 'object': 'Schere A', 'destination': ''}])
    assert 'descend onto Schere A' in labels(legs)


# --- pausing: the software stop's pause gate ---
# "Stopp" pauses a voice chain at its gate; "weiter" re-runs the interrupted leg; "abbrechen" ends
# it. Everything here is the pure loop, so none of it needs a robot.

def gated(legs, decisions, interrupt_once=None, fail_on=None, after_success=None):
    """Run `legs` behind a gate that hands out `decisions` in order ('go' once they run out)."""
    calls, gate_calls = [], []
    queue = list(decisions)
    done_interrupting = set()

    def result(label):
        if label == interrupt_once and label not in done_interrupting:
            done_interrupting.add(label)
            return {'success': False, 'interrupted': True, 'message': 'stopped'}
        ok = label != fail_on
        return {'success': ok, 'message': '' if ok else 'boom'}

    def do_move(leg):
        calls.append(('move', leg['label']))
        return result(leg['label'])

    def do_gripper(action):
        calls.append(('gripper', action))
        return result(action)

    def do_detect():
        calls.append(('detect', None))
        return result('detect')

    def before_leg(index, leg):
        gate_calls.append(index)
        return queue.pop(0) if queue else 'go'

    ok, steps = run_legs(legs, do_move=do_move, do_gripper=do_gripper, do_detect=do_detect,
                         after_success=after_success, before_leg=before_leg)
    return ok, steps, calls, gate_calls


CARRY = 'travel to Ablageort A'


def test_without_a_stop_every_leg_passes_the_gate_once():
    legs = plan(PICK_AND_PLACE)
    ok, _steps, _calls, gate_calls = gated(legs, [])
    assert ok
    assert gate_calls == list(range(len(legs)))


def test_cancel_at_the_gate_runs_nothing_further():
    legs = plan(PICK_AND_PLACE)
    ok, steps, calls, _gates = gated(legs, ['go', 'cancel'])
    assert not ok
    assert calls == [('move', 'lift')]
    assert steps[-1]['cancelled'] is True


def test_an_interrupted_leg_is_run_again_after_go():
    legs = plan(PICK_AND_PLACE)
    ok, _steps, calls, gate_calls = gated(legs, [], interrupt_once=CARRY)
    assert ok
    assert calls.count(('move', CARRY)) == 2
    carry_index = labels(legs).index(CARRY)
    assert gate_calls.count(carry_index) == 2       # asked again for the same leg


def test_a_succeeded_leg_is_never_re_run():
    legs = plan(PICK_AND_PLACE)
    _ok, _steps, calls, _gates = gated(legs, [], interrupt_once=CARRY)
    others = [c for c in calls if c != ('move', CARRY)]
    # Every leg runs exactly as often as the plan lists it - the carry once more, and only it.
    assert len(others) == len(legs) - 1


def test_after_success_fires_once_per_leg_despite_an_interruption():
    legs = plan(PICK_AND_PLACE)
    seen = []
    gated(legs, [], interrupt_once='pick', after_success=seen.append)
    assert len(seen) == len(legs)
    assert len([leg for leg in seen if leg.get('gripper') == 'pick']) == 1


def test_cancel_after_an_interruption_leaves_the_rest_unrun():
    legs = plan(PICK_AND_PLACE)
    carry_index = labels(legs).index(CARRY)
    ok, steps, calls, _gates = gated(legs, ['go'] * (carry_index + 1) + ['cancel'],
                                     interrupt_once=CARRY)
    assert not ok
    assert ('gripper', 'place') not in calls        # never opened over whatever it is above
    assert steps[-1]['cancelled'] is True


def test_without_a_gate_an_interruption_is_an_ordinary_failure():
    # Click-to-move and Follow Trajectory cancel rather than pause, and run with no gate.
    legs = plan(PICK_AND_PLACE)
    calls = []

    def do_move(leg):
        calls.append(leg['label'])
        if leg['label'] == CARRY:
            return {'success': False, 'interrupted': True, 'message': 'stopped'}
        return {'success': True}

    ok, steps = run_legs(legs, do_move=do_move, do_gripper=lambda a: {'success': True},
                         do_detect=lambda: {'success': True})
    assert not ok
    assert steps[-1]['step'] == CARRY
    assert calls.count(CARRY) == 1


def test_a_real_failure_behind_a_gate_still_ends_the_chain():
    legs = plan(PICK_AND_PLACE)
    ok, _steps, calls, _gates = gated(legs, [], fail_on=CARRY)
    assert not ok
    assert calls.count(('move', CARRY)) == 1


# --- several placements into one container: side by side ---
# "nimm alle Scheren und leg sie in Container" drops several instruments into one Ablageort. Each
# is laid along the long edge, so they go next to each other ACROSS it, one equal band each.

def box(name='Ablageort A', yaw=0.0, footprint=None):
    """Build a 200 x 100 mm container centred on (100, 500) mm, long edge along X by default."""
    entry = dest(name)
    entry['footprint_m'] = footprint or [
        {'x': 0.0, 'y': 0.45, 'z': -0.033}, {'x': 0.2, 'y': 0.45, 'z': -0.033},
        {'x': 0.2, 'y': 0.55, 'z': -0.033}, {'x': 0.0, 'y': 0.55, 'z': -0.033}]
    entry['place_yaw_rad'] = yaw
    return entry


def place(name, destination='Ablageort A'):
    return [
        {'command': 'move_to_pose', 'object': name, 'destination': ''},
        {'command': 'close_gripper', 'object': name, 'destination': ''},
        {'command': 'move_to_pose', 'object': name, 'destination': destination},
        {'command': 'open_gripper', 'object': name, 'destination': ''},
    ]


SCISSORS = {'Schere A': obj('Schere A'), 'Schere B': obj('Schere B', x=0.30),
            'Schere C': obj('Schere C', x=0.20)}


def drops(legs, destination='Ablageort A'):
    """X/Y of every carry into `destination`, in chain order."""
    return [(leg['x_mm'], leg['y_mm']) for leg in legs
            if leg['label'].startswith(f'travel to {destination}')]


def test_two_placements_into_one_container_lie_side_by_side_across_its_long_edge():
    legs = plan(place('Schere A') + place('Schere B'), objects=SCISSORS,
                destinations={'Ablageort A': box()})
    assert drops(legs) == [(pytest.approx(100.0), pytest.approx(475.0)),
                           (pytest.approx(100.0), pytest.approx(525.0))]
    assert 'travel to Ablageort A (1/2)' in labels(legs)


def test_three_placements_share_the_width_equally():
    legs = plan(place('Schere A') + place('Schere B') + place('Schere C'), objects=SCISSORS,
                destinations={'Ablageort A': box()})
    assert [y for _, y in drops(legs)] == [pytest.approx(500.0 - 100.0 / 3), pytest.approx(500.0),
                                           pytest.approx(500.0 + 100.0 / 3)]


def test_the_bands_turn_with_the_container():
    # Long edge along Y: side by side now means along X.
    turned = box(yaw=math.pi / 2, footprint=[
        {'x': 0.05, 'y': 0.40, 'z': -0.033}, {'x': 0.15, 'y': 0.40, 'z': -0.033},
        {'x': 0.15, 'y': 0.60, 'z': -0.033}, {'x': 0.05, 'y': 0.60, 'z': -0.033}])
    legs = plan(place('Schere A') + place('Schere B'), objects=SCISSORS,
                destinations={'Ablageort A': turned})
    xs = sorted(x for x, _ in drops(legs))
    assert xs == [pytest.approx(75.0), pytest.approx(125.0)]
    assert [y for _, y in drops(legs)] == [pytest.approx(500.0)] * 2


def test_the_release_happens_over_the_instruments_own_band():
    legs = plan(place('Schere A') + place('Schere B'), objects=SCISSORS,
                destinations={'Ablageort A': box()})
    for carry in (leg for leg in legs if leg['label'].startswith('travel to Ablageort A')):
        descend = legs[legs.index(carry) + 1]
        assert descend['label'] == 'descend into Ablageort A'
        assert (descend['x_mm'], descend['y_mm']) == (carry['x_mm'], carry['y_mm'])


def test_a_single_placement_still_goes_to_the_centre():
    legs = plan(PICK_AND_PLACE, destinations={'Ablageort A': box()})
    assert drops(legs) == [(100.0, 500.0)]
    assert 'travel to Ablageort A' in labels(legs)


def test_placements_are_counted_per_container():
    legs = plan(place('Schere A') + place('Schere B', 'Ablageort B') + place('Schere C'),
                objects=SCISSORS,
                destinations={'Ablageort A': box(), 'Ablageort B': box('Ablageort B')})
    assert len(drops(legs)) == 2
    assert drops(legs, 'Ablageort B') == [(100.0, 500.0)]


def test_a_container_without_a_footprint_keeps_everything_at_its_centre():
    legs = plan(place('Schere A') + place('Schere B'), objects=SCISSORS)
    assert drops(legs) == [(100.0, 500.0), (100.0, 500.0)]


def test_a_carry_that_keeps_holding_takes_no_band():
    carry_only = place('Schere A')[:3]          # pick_and_move: no release
    legs = plan(carry_only + place('Schere B'), objects=SCISSORS,
                destinations={'Ablageort A': box()})
    assert drops(legs) == [(100.0, 500.0), (100.0, 500.0)]
