"""Unit tests of agimus_controller_ros.locked_joints."""

import numpy as np
import pinocchio as pin
import pytest
from agimus_controller_ros.locked_joints import LockedJoints, fit_feedback_gain_to_lfc
from linear_feedback_controller_msgs_py import lfc_py_types
from rclpy.time import Time

N_JOINTS = 7
LFC = [f"arm_{i}_joint" for i in range(1, N_JOINTS + 1)]
MPC = LFC[:-1]


def chain_model() -> pin.Model:
    """Arm of 7 revolute joints, after a joint which is neither an LFC nor an
    MPC joint (e.g. the torso)."""
    model = pin.Model()
    parent = model.addJoint(0, pin.JointModelPZ(), pin.SE3.Identity(), "torso_joint")
    model.appendBodyToJoint(parent, pin.Inertia.Random(), pin.SE3.Identity())
    # Frames as in a model parsed from a URDF (buildReducedModel needs them).
    model.addBodyFrame(
        "torso_link", parent, pin.SE3.Identity(), model.addJointFrame(parent)
    )
    axes = [pin.JointModelRY(), pin.JointModelRX(), pin.JointModelRZ()]
    for i, name in enumerate(LFC):
        placement = pin.SE3(np.eye(3), np.array([0.0, 0.0, 0.2]))
        parent = model.addJoint(parent, axes[i % 3], placement, name)
        inertia = pin.Inertia(1.0, np.array([0.05, 0.02, 0.1]), np.eye(3) * 0.01)
        model.appendBodyToJoint(parent, inertia, pin.SE3.Identity())
        frame = model.addJointFrame(parent)
        model.addBodyFrame(f"arm_{i + 1}_link", parent, pin.SE3.Identity(), frame)
    return model


def sensor(q, v, t_ns=0, names=LFC) -> lfc_py_types.Sensor:
    return lfc_py_types.Sensor(
        base_pose=np.zeros(7),
        base_twist=np.zeros(6),
        joint_state=lfc_py_types.JointState(
            name=list(names),
            position=np.asarray(q, dtype=float),
            velocity=np.asarray(v, dtype=float),
            effort=np.zeros(len(q)),
        ),
        contacts=[],
        stamp=Time(nanoseconds=t_ns),
    )


def make(model=None, **kwargs) -> LockedJoints:
    model = model or chain_model()
    q_ref = pin.neutral(model)
    q_ref[model.joints[model.getJointId(LFC[-1])].idx_q] = 0.2
    args = {
        "full_model": model,
        "q_ref": q_ref,
        "lfc_joint_names": LFC,
        "mpc_joint_names": MPC,
        "stiffness": [100.0],
        "damping": [5.0],
        "max_velocity": 0.5,
    }
    args.update(kwargs)
    return LockedJoints(**args)


def test_reduce_selects_mpc_joints():
    lj = make()
    q = np.arange(N_JOINTS) * 0.1
    reduced = lj.reduce(sensor(q, -q))
    assert reduced.joint_state.name == MPC
    np.testing.assert_allclose(reduced.joint_state.position, q[:-1])
    np.testing.assert_allclose(reduced.joint_state.velocity, -q[:-1])


@pytest.mark.parametrize("n_extra", [0, 3])
def test_expand_control_layout(n_extra):
    lj = make(feedback_gain_scale=0.5)
    nv = len(MPC)
    rng = np.random.default_rng(0)
    K = rng.normal(size=(nv, 2 * nv + n_extra))
    ff = rng.normal(size=(nv, 1))
    measured = sensor(np.zeros(N_JOINTS), np.zeros(N_JOINTS))
    K_full, ff_full = lj.expand_control(K, ff, measured)

    n = N_JOINTS
    assert K_full.shape == (n, 2 * n + n_extra)
    assert ff_full.shape == (n, 1)
    # MPC rows: same gains, zero on the locked joint columns.
    np.testing.assert_allclose(K_full[:nv, :nv], K[:, :nv])
    np.testing.assert_allclose(K_full[:nv, n : n + nv], K[:, nv : 2 * nv])
    np.testing.assert_allclose(K_full[:nv, 2 * n :], K[:, 2 * nv :])
    np.testing.assert_allclose(K_full[:nv, [nv, n + nv]], 0.0)
    np.testing.assert_allclose(ff_full[:nv], ff)
    # Locked row: PD on its own joint only, compensated for the LFC scale.
    expected = np.zeros(2 * n + n_extra)
    expected[nv] = 100.0 / 0.5
    expected[n + nv] = 5.0 / 0.5
    np.testing.assert_allclose(K_full[nv], expected)


def test_gravity_feedforward_of_locked_joint():
    model = chain_model()
    q = np.linspace(0.1, 0.7, N_JOINTS)
    measured = sensor(q, np.zeros(N_JOINTS))
    _, ff = make(model).expand_control(np.zeros((6, 12)), np.zeros(6), measured)
    q_full = pin.neutral(model)
    q_full[1:] = q
    g = pin.computeGeneralizedGravity(model, model.createData(), q_full)
    assert abs(g[-1]) > 1e-3
    np.testing.assert_allclose(ff[-1, 0], g[-1])
    _, ff = make(model, gravity_compensation=False).expand_control(
        np.zeros((6, 12)), np.zeros(6), measured
    )
    assert ff[-1, 0] == 0.0


def test_target_ramps_to_locked_position():
    lj = make()
    q = np.zeros(N_JOINTS)
    q[-1] = -0.3
    lj.update_target(sensor(q, np.zeros(N_JOINTS), t_ns=0))
    np.testing.assert_allclose(lj.target, [-0.3])
    # 0.5 rad/s for 0.4 s: -0.3 -> -0.1.
    lj.update_target(sensor(q, np.zeros(N_JOINTS), t_ns=400_000_000))
    np.testing.assert_allclose(lj.target, [-0.1])
    state = lj.expand_state(lj.reduce(sensor(q, q)), sensor(q, q))
    assert state.joint_state.name == LFC
    np.testing.assert_allclose(state.joint_state.position[-1], -0.1)
    np.testing.assert_allclose(state.joint_state.velocity[-1], 0.5)
    # Reaches q_ref (0.2) and stays.
    lj.update_target(sensor(q, np.zeros(N_JOINTS), t_ns=2_000_000_000))
    np.testing.assert_allclose(lj.target, [0.2])
    state = lj.expand_state(lj.reduce(sensor(q, q)), sensor(q, q))
    np.testing.assert_allclose(state.joint_state.velocity[-1], 0.0)


def test_invalid_configurations():
    with pytest.raises(ValueError, match="feedback_gain_scale"):
        make(feedback_gain_scale=-1.0)
    with pytest.raises(ValueError, match="not LFC moving joints"):
        make(mpc_joint_names=MPC + ["unknown_joint"])
    with pytest.raises(ValueError, match="stiffness"):
        make(stiffness=[1.0, 2.0])
    lj = make()
    with pytest.raises(ValueError, match="differ"):
        lj.reduce(sensor(np.zeros(N_JOINTS), np.zeros(N_JOINTS), names=LFC[::-1]))


def test_fit_feedback_gain_to_lfc():
    K = np.arange(7 * 17, dtype=float).reshape(7, 17)
    np.testing.assert_array_equal(fit_feedback_gain_to_lfc(K, 3), K)
    np.testing.assert_array_equal(fit_feedback_gain_to_lfc(K, 0), K[:, :14])
    np.testing.assert_array_equal(fit_feedback_gain_to_lfc(K, 1), K[:, :15])
    padded = fit_feedback_gain_to_lfc(K[:, :14], 3)
    assert padded.shape == (7, 17)
    np.testing.assert_array_equal(padded[:, :14], K[:, :14])
    np.testing.assert_array_equal(padded[:, 14:], 0.0)


def test_pd_in_feedforward_without_lfc_feedback():
    """feedback_gain_scale == 0: the LFC ignores the gain, the PD of the locked
    joint is in its feedforward."""
    model = chain_model()
    nv = len(MPC)
    q = np.linspace(0.1, 0.7, N_JOINTS)
    v = np.linspace(-0.3, 0.3, N_JOINTS)
    measured = sensor(q, v)
    lj = make(model, feedback_gain_scale=0.0, max_velocity=100.0)
    assert not lj.pd_in_feedback_gain
    lj.update_target(sensor(q, v, t_ns=0))
    lj.update_target(sensor(q, v, t_ns=1_000_000_000))  # target reaches 0.2
    K = np.ones((nv, 2 * nv + 3))
    K_full, ff = lj.expand_control(K, np.zeros(nv), measured)
    np.testing.assert_allclose(K_full[nv], 0.0)
    g = make(model).expand_control(K, np.zeros(nv), measured)[1][-1, 0]
    expected = g + 100.0 * (0.2 - q[-1]) + 5.0 * (0.0 - v[-1])
    np.testing.assert_allclose(ff[-1, 0], expected)
    np.testing.assert_allclose(ff[:nv, 0], 0.0)
