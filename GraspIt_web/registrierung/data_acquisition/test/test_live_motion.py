"""Tests for the demo view's live TCP path and the policy switch backends.

Both modules are free of rclpy, so this runs with plain pytest. What matters here is what the
audience sees without anyone noticing it is wrong: a path that does not match what is being
recorded, a stale pose shown as live, or a policy switch that says "off" while something is on.
"""

from data_acquisition.bag_library import tcp_from_flange, TCP_OFFSET_M
from data_acquisition.live_motion import (
    LiveMotion,
    MAX_TRAIL_POINTS,
    parse_cameras,
    RECENT_S,
    STALE_S,
    synthetic_sample,
)
from data_acquisition.policy_backend import (
    MockPolicyBackend,
    policy_backend_from_env,
    PolicyError,
)
import pytest


def gripper_cdr(g_po):
    return bytes([0, 1, 0, 0, 1, 1, 3, 0, 0, 0, g_po, 0])


# --- live path -----------------------------------------------------------------------------

def test_path_is_the_recording_while_recording_and_recent_otherwise():
    live = LiveMotion()
    for i in range(0, 600):                      # 30 s at 20 Hz
        live.add_sample(1000.0 + i * 0.05, tcp=(i * 0.001, 0.0, 0.0))
    now = 1000.0 + 599 * 0.05

    recent = live.snapshot(now)['tcp']
    assert recent['trail_mode'] == 'recent'
    assert len(recent['trail_m']) == pytest.approx(RECENT_S * 20, abs=2)

    recording = live.snapshot(now, since=1005.0)['tcp']
    assert recording['trail_mode'] == 'recording'
    assert recording['trail_m'][0][0] == pytest.approx(0.1)        # sample at t = 1005.0
    assert recording['trail_m'][-1] == recording['position_m']     # ends where the TCP is


def test_long_paths_are_thinned_but_keep_the_current_point():
    live = LiveMotion()
    for i in range(10000):
        live.add_sample(i * 0.05, tcp=(float(i), 0.0, 0.0))
    tcp = live.snapshot(9999 * 0.05, since=0.0)['tcp']
    assert len(tcp['trail_m']) <= MAX_TRAIL_POINTS + 1
    assert tcp['trail_m'][0][0] == 0.0
    assert tcp['trail_m'][-1][0] == 9999.0


def test_stale_pose_is_not_shown_as_live():
    live = LiveMotion()
    live.add_sample(100.0, tcp=(0.1, 0.2, 0.3), skeleton=[(0, 0, 0), (0.1, 0.2, 0.3)])
    live.add_sample(100.5, tcp_reason='No base -> tool0_controller transform')
    snapshot = live.snapshot(100.0 + STALE_S + 0.1)
    assert snapshot['tcp']['available'] is False
    assert snapshot['tcp']['position_m'] is None
    assert snapshot['tcp']['reason'] == 'No base -> tool0_controller transform'
    assert snapshot['skeleton']['available'] is False


def test_path_is_coloured_by_the_gripper_state_at_each_sample():
    live = LiveMotion()
    live.on_gripper_message(gripper_cdr(0), 10.0)
    live.add_sample(10.0, tcp=(0, 0, 0))
    live.on_gripper_message(gripper_cdr(255), 10.05)
    live.add_sample(10.05, tcp=(0, 0, 0.01))
    live.add_sample(12.0, tcp=(0, 0, 0.02))            # gripper message now too old to trust
    tcp = live.snapshot(12.0)['tcp']
    assert tcp['trail_gripper'] == [0.0, 1.0, None]


def test_synthetic_arm_ends_at_its_tcp():
    tcp, skeleton, gripper = synthetic_sample(3.0)
    assert skeleton[-1] == tcp
    assert skeleton[-2][2] == pytest.approx(tcp[2] + TCP_OFFSET_M[2])
    assert gripper in (0.0, 1.0)


def test_tcp_offset_is_applied_in_the_flange_frame():
    # Tool pointing down: 180 degrees about X turns the offset along the flange's Z into -Z.
    x, y, z = tcp_from_flange((0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0))
    assert (x, y) == pytest.approx((0.4, 0.1))
    assert z == pytest.approx(0.5 - TCP_OFFSET_M[2])


def test_camera_list_keeps_order_and_labels():
    assert parse_cameras('b=Base camera, u=Up camera,,b=dup, x') == [
        {'name': 'b', 'label': 'Base camera'},
        {'name': 'u', 'label': 'Up camera'},
        {'name': 'x', 'label': 'x'},
    ]


# --- policy switch -------------------------------------------------------------------------

@pytest.mark.parametrize('value', ['', 'off', 'OFF', '0', 'false', 'none'])
def test_policy_is_off_unless_asked_for(value):
    backend = policy_backend_from_env({'DATA_ACQUIS_POLICY': value})
    assert backend.available is False
    assert backend.status()['executing'] is False
    with pytest.raises(PolicyError):
        backend.set_executing(True)


def test_unknown_policy_setting_is_off_and_says_why():
    status = policy_backend_from_env({'DATA_ACQUIS_POLICY': 'thor'}).status()
    assert status['available'] is False
    assert "Unknown DATA_ACQUIS_POLICY 'thor'" in status['detail']


def test_mock_policy_remembers_the_switch_and_names_the_model():
    backend = policy_backend_from_env(
        {'DATA_ACQUIS_POLICY': 'mock', 'DATA_ACQUIS_POLICY_MODEL': 'dp_sieb_v3'})
    assert isinstance(backend, MockPolicyBackend)
    assert backend.status()['model'] == 'dp_sieb_v3'
    assert backend.status()['executing'] is False

    on = backend.set_executing(True)
    assert on['executing'] is True and on['executing_since'] is not None
    since = on['executing_since']
    assert backend.set_executing(True)['executing_since'] == since   # idempotent, not a toggle

    off = backend.set_executing(False)
    assert off['executing'] is False and off['executing_since'] is None
