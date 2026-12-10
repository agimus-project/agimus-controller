"""Joints commanded by the LFC but not optimized by the MPC.

The MPC optimizes a subset of the LFC `moving_joint_names`. The other LFC
joints ("locked joints") are locked in the MPC model at their value of the
model reference configuration. To keep the real joints there, the control sent
to the LFC is expanded to all the LFC joints, with a stiff PD on each locked
joint and its gravity torque as feedforward.

The LFC computes `u = u_ff + s * K @ [q_des (-) q; v_des - v; df]`, with `s`
its `feedback_gain_scale`:
- `s > 0`: the PD is in the rows of the Riccati gain of the locked joints
  (applied by the LFC at its rate), divided by `s` so that the effective gains
  are the requested ones.
- `s == 0`: the LFC ignores the gain, the PD is added to the feedforward of
  the locked joints (applied at the MPC rate, on the measured state of the
  MPC cycle).
"""

from copy import copy

import numpy as np
import numpy.typing as npt
import pinocchio as pin
from linear_feedback_controller_msgs_py import lfc_py_types


class LockedJoints:
    def __init__(
        self,
        full_model: pin.Model,
        q_ref: npt.NDArray[np.float64],
        lfc_joint_names: list[str],
        mpc_joint_names: list[str],
        stiffness: list[float],
        damping: list[float],
        max_velocity: float,
        gravity_compensation: bool = True,
        feedback_gain_scale: float = 1.0,
    ) -> None:
        """
        Args:
            full_model: Model with all the joints of the robot.
            q_ref: Configuration of `full_model` at which the joints which are
                not optimized by the MPC are locked in the MPC model.
            lfc_joint_names: Joints of the LFC Sensor and Control, in their order.
            mpc_joint_names: Joints of the MPC state, in their order. Subset of
                `lfc_joint_names`.
            stiffness: PD stiffness [Nm/rad] of the locked joints, one value per
                locked joint (in the order of `lfc_joint_names`) or a single
                value for all of them.
            damping: PD damping [Nms/rad], same layout as `stiffness`.
            max_velocity: Max velocity [rad/s] at which the PD target moves
                from the measured position at start up to the locked position.
            gravity_compensation: Whether the feedforward of the locked joints
                is their gravity torque (otherwise zero).
            feedback_gain_scale: `feedback_gain_scale` of the LFC.
        """
        unknown = [n for n in mpc_joint_names if n not in lfc_joint_names]
        if unknown:
            raise ValueError(
                f"MPC joints {unknown} are not LFC moving joints {lfc_joint_names}."
            )
        if feedback_gain_scale < 0.0:
            raise ValueError(
                f"The LFC feedback_gain_scale is {feedback_gain_scale} < 0."
            )
        self.lfc_joint_names = list(lfc_joint_names)
        self.mpc_joint_names = list(mpc_joint_names)
        self.locked_joint_names = [
            n for n in lfc_joint_names if n not in mpc_joint_names
        ]
        self.mpc_idx = np.array(
            [self.lfc_joint_names.index(n) for n in self.mpc_joint_names], dtype=int
        )
        self.locked_idx = np.array(
            [self.lfc_joint_names.index(n) for n in self.locked_joint_names],
            dtype=int,
        )
        n_locked = len(self.locked_joint_names)

        def per_joint(values: list[float], name: str) -> npt.NDArray[np.float64]:
            values = np.asarray(values, dtype=np.float64)
            if values.size == 1:
                return np.full(n_locked, values.item())
            if values.size != n_locked:
                raise ValueError(
                    f"locked_joints.{name} has {values.size} values, expected 1 "
                    f"or {n_locked} (locked joints {self.locked_joint_names})."
                )
            return values

        # Effective PD gains.
        self.kp = per_joint(stiffness, "stiffness")
        self.kd = per_joint(damping, "damping")
        # Whether the PD is in the Riccati gain (else in the feedforward).
        self.pd_in_feedback_gain = feedback_gain_scale > 0.0
        self._feedback_gain_scale = feedback_gain_scale
        self.max_velocity = float(max_velocity)
        self.gravity_compensation = gravity_compensation

        for name in self.lfc_joint_names:
            if not full_model.existJointName(name):
                raise ValueError(f"LFC joint '{name}' is not in the robot model.")
            joint = full_model.joints[full_model.getJointId(name)]
            if joint.nq != 1 or joint.nv != 1:
                raise ValueError(
                    f"LFC joint '{name}' has nq={joint.nq}, nv={joint.nv}: only "
                    "1 dof joints are supported."
                )
        self.locked_positions = np.array(
            [
                q_ref[full_model.joints[full_model.getJointId(n)].idx_q]
                for n in self.locked_joint_names
            ]
        )

        # Model of the LFC joints only, for the gravity torque.
        lfc_ids = {full_model.getJointId(n) for n in self.lfc_joint_names}
        to_lock = [j for j in range(1, full_model.njoints) if j not in lfc_ids]
        self._lfc_model = pin.buildReducedModel(full_model, to_lock, q_ref)
        self._lfc_data = self._lfc_model.createData()
        # LFC order -> index in the configuration of _lfc_model.
        self._lfc_model_idx = np.array(
            [
                self._lfc_model.joints[self._lfc_model.getJointId(n)].idx_q
                for n in self.lfc_joint_names
            ],
            dtype=int,
        )

        # PD target of the locked joints, ramped to locked_positions.
        self._target: npt.NDArray[np.float64] | None = None
        self._target_velocity = np.zeros(n_locked)
        self._last_update_ns: int | None = None

    @property
    def target(self) -> npt.NDArray[np.float64] | None:
        """Current PD target of the locked joints."""
        return self._target

    def _check_names(self, sensor: lfc_py_types.Sensor) -> None:
        names = list(sensor.joint_state.name)
        if names and names != self.lfc_joint_names:
            raise ValueError(
                f"Sensor joints {names} differ from the LFC joints "
                f"{self.lfc_joint_names}."
            )

    def reduce(self, sensor: lfc_py_types.Sensor) -> lfc_py_types.Sensor:
        """Sensor of the LFC joints -> Sensor of the MPC joints."""
        self._check_names(sensor)
        js = sensor.joint_state
        reduced = copy(sensor)
        reduced.joint_state = lfc_py_types.JointState(
            name=list(self.mpc_joint_names),
            position=np.asarray(js.position)[self.mpc_idx],
            velocity=np.asarray(js.velocity)[self.mpc_idx],
            effort=(
                np.asarray(js.effort)[self.mpc_idx]
                if len(js.effort) == len(self.lfc_joint_names)
                else np.zeros(len(self.mpc_idx))
            ),
        )
        return reduced

    def update_target(self, measured: lfc_py_types.Sensor) -> None:
        """Moves the PD target of the locked joints towards their locked
        position, starting from the measured position the first time."""
        self._check_names(measured)
        now_ns = measured.stamp.nanoseconds
        if self._target is None:
            self._target = np.asarray(measured.joint_state.position)[
                self.locked_idx
            ].copy()
            dt = 0.0
        else:
            dt = max(0.0, (now_ns - self._last_update_ns) * 1e-9)
        self._last_update_ns = now_ns
        error = self.locked_positions - self._target
        step = np.clip(error, -self.max_velocity * dt, self.max_velocity * dt)
        self._target += step
        moving = np.abs(self.locked_positions - self._target) > 1e-9
        self._target_velocity = np.where(
            moving, np.sign(error) * self.max_velocity, 0.0
        )

    def expand_state(
        self, mpc_state: lfc_py_types.Sensor, measured: lfc_py_types.Sensor
    ) -> lfc_py_types.Sensor:
        """State of the MPC joints -> state of the LFC joints, the locked
        joints being at their PD target."""
        assert self._target is not None, "Call update_target() first."
        n = len(self.lfc_joint_names)
        position = np.zeros(n)
        velocity = np.zeros(n)
        position[self.mpc_idx] = mpc_state.joint_state.position
        velocity[self.mpc_idx] = mpc_state.joint_state.velocity
        position[self.locked_idx] = self._target
        velocity[self.locked_idx] = self._target_velocity
        effort = np.asarray(measured.joint_state.effort)
        expanded = copy(mpc_state)
        expanded.joint_state = lfc_py_types.JointState(
            name=list(self.lfc_joint_names),
            position=position,
            velocity=velocity,
            effort=effort.copy() if len(effort) == n else np.zeros(n),
        )
        return expanded

    def expand_control(
        self,
        feedback_gain: npt.NDArray[np.float64],
        feedforward: npt.NDArray[np.float64],
        measured: lfc_py_types.Sensor,
    ) -> tuple[npt.NDArray[np.float64], npt.NDArray[np.float64]]:
        """Riccati gain and feedforward of the MPC joints -> of the LFC joints.

        The columns of `feedback_gain` are `[dq (nv), dv (nv), extra]`, `extra`
        being e.g. the contact force directions of a force feedback OCP.
        """
        nv = len(self.mpc_idx)
        n = len(self.lfc_joint_names)
        feedback_gain = np.asarray(feedback_gain)
        if feedback_gain.shape[0] != nv or feedback_gain.shape[1] < 2 * nv:
            raise ValueError(
                f"Riccati gain of shape {feedback_gain.shape} does not match "
                f"the {nv} MPC joints."
            )
        n_extra = feedback_gain.shape[1] - 2 * nv
        K = np.zeros((n, 2 * n + n_extra))
        rows = self.mpc_idx[:, None]
        K[rows, self.mpc_idx] = feedback_gain[:, :nv]
        K[rows, n + self.mpc_idx] = feedback_gain[:, nv : 2 * nv]
        K[rows, 2 * n + np.arange(n_extra)] = feedback_gain[:, 2 * nv :]
        u_ff = np.zeros(n)
        u_ff[self.mpc_idx] = np.asarray(feedforward).reshape(-1)
        if self.pd_in_feedback_gain:
            K[self.locked_idx, self.locked_idx] = self.kp / self._feedback_gain_scale
            K[self.locked_idx, n + self.locked_idx] = (
                self.kd / self._feedback_gain_scale
            )
        elif len(self.locked_idx) > 0:
            assert self._target is not None, "Call update_target() first."
            q = np.asarray(measured.joint_state.position)[self.locked_idx]
            v = np.asarray(measured.joint_state.velocity)[self.locked_idx]
            u_ff[self.locked_idx] += self.kp * (self._target - q) + self.kd * (
                self._target_velocity - v
            )
        if self.gravity_compensation and len(self.locked_idx) > 0:
            q = pin.neutral(self._lfc_model)
            q[self._lfc_model_idx] = measured.joint_state.position
            g = pin.computeGeneralizedGravity(self._lfc_model, self._lfc_data, q)
            u_ff[self.locked_idx] += g[self._lfc_model_idx[self.locked_idx]]
        return K, u_ff.reshape(n, 1)


def fit_feedback_gain_to_lfc(
    feedback_gain: npt.NDArray[np.float64], n_force_directions: int
) -> npt.NDArray[np.float64]:
    """Riccati gain with the number of columns expected by the LFC.

    The LFC multiplies the gain by `[dq (nv); dv (nv); df (n)]`, `n` being its
    `contact_force_feedback.n_directions`, without checking the sizes. The
    gain of a force feedback OCP has one column per force direction after the
    `2 nv` state columns: extra force columns are dropped, missing ones are
    zeros (no force feedback in the LFC).
    """
    feedback_gain = np.asarray(feedback_gain)
    n_cols = 2 * feedback_gain.shape[0] + n_force_directions
    if feedback_gain.shape[1] > n_cols:
        return feedback_gain[:, :n_cols]
    if feedback_gain.shape[1] < n_cols:
        padding = np.zeros((feedback_gain.shape[0], n_cols - feedback_gain.shape[1]))
        return np.hstack([feedback_gain, padding])
    return feedback_gain
