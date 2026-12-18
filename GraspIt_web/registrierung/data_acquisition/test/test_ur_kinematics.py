"""Tests for ur_kinematics: UR5e FK and the straight-line IK used for the pick and place transfer.

Plain pytest, no ROS. Q_TASSE is the arm's real joint state above Tasse_1 on 2026-11-27, holding
the cup, where MoveIt's KDL could not solve the move to the drop point (error -31); FLANGE_TASSE is
TF's base -> tool0 for that state.
"""
import math

from data_acquisition import ur_kinematics
from data_acquisition.calib_session import CalibError
from data_acquisition.grasp_targets import flange_from_tcp, rotvec_from_mat, tcp_from_flange
from data_acquisition.ur_kinematics import (
    fk, joint_move_tcp_z, line_ik, plan_joint_transfer, tcp_z)
import pytest

Q_TASSE = [-2.7746544520007532, -1.2393664878657837, 1.2598031202899378, -1.5801245174803675,
           -1.6245039145099085, 1.1382118463516235]
FLANGE_TASSE = [0.5411, 0.3452, 0.4557]
TCP_Z = 0.165
DROP_XY = (0.340, -0.221)


def flange_pose(q):
    r, p = fk(q)
    return p + rotvec_from_mat(r)


def drop_goal(q):
    """The flange pose that puts the TCP above DROP_XY at the same height and orientation."""
    tcp = tcp_from_flange(flange_pose(q), [0, 0, TCP_Z, 0, 0, 0])
    return flange_from_tcp([DROP_XY[0], DROP_XY[1]] + tcp[2:], [0, 0, TCP_Z, 0, 0, 0])


def test_fk_matches_tf_on_the_real_arm():
    r, p = fk(Q_TASSE)
    assert p == pytest.approx(FLANGE_TASSE, abs=3e-4)
    # Pointing down, a few degrees off - the cup grasp is slightly tilted.
    assert r[2][2] == pytest.approx(-0.998, abs=2e-3)
    # The TCP the robot reported there: z 0.2910.
    assert tcp_z(Q_TASSE, TCP_Z) == pytest.approx(0.2910, abs=3e-4)


def test_line_ik_reaches_the_drop_point_kdl_could_not():
    goal = drop_goal(Q_TASSE)
    q = line_ik(Q_TASSE, goal)
    r, p = fk(q)
    assert p == pytest.approx(goal[:3], abs=1e-6)
    assert rotvec_from_mat(r) == pytest.approx(goal[3:], abs=1e-5)
    # Same configuration: elbow on the same side, the base turned the short way (through -pi).
    assert q[2] > 0
    assert q[0] == pytest.approx(-4.03, abs=0.05)
    assert max(abs(b - a) for a, b in zip(Q_TASSE, q)) < math.radians(80)


def test_the_joint_move_stays_at_or_above_the_plane():
    q = line_ik(Q_TASSE, drop_goal(Q_TASSE))
    lowest, highest = joint_move_tcp_z(Q_TASSE, q, TCP_Z)
    start = tcp_z(Q_TASSE, TCP_Z)
    assert lowest >= start - 1e-3
    assert highest - start < 0.03
    assert plan_joint_transfer(Q_TASSE, drop_goal(Q_TASSE), TCP_Z) == pytest.approx(q)


def test_a_dip_beyond_the_limit_is_refused(monkeypatch):
    monkeypatch.setattr(ur_kinematics, 'MAX_DIP_M', -0.05)
    with pytest.raises(CalibError):
        plan_joint_transfer(Q_TASSE, drop_goal(Q_TASSE), TCP_Z)


def test_out_of_reach_is_refused():
    goal = flange_pose(Q_TASSE)
    goal[0], goal[1] = 1.2, 0.4
    with pytest.raises(CalibError):
        line_ik(Q_TASSE, goal)


def test_staying_put_returns_the_start():
    assert line_ik(Q_TASSE, flange_pose(Q_TASSE)) == pytest.approx(Q_TASSE, abs=1e-6)
