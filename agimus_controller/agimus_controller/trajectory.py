import bisect
from copy import deepcopy
from dataclasses import dataclass
import numpy as np
import numpy.typing as npt
from pinocchio import Force, Motion, SE3
from agimus_controller.ocp_param_base import DTFactorsNSeq


@dataclass
class TrajectoryPoint:
    """Trajectory point aiming at being a reference for the MPC."""

    id: int | None = None
    time_ns: int | None = None
    robot_configuration: npt.NDArray[np.float64] | None = None
    robot_velocity: npt.NDArray[np.float64] | None = None
    robot_acceleration: npt.NDArray[np.float64] | None = None
    robot_effort: npt.NDArray[np.float64] | None = None
    forces: dict[Force] | None = None  # Dictionary of pinocchio.Force
    end_effector_poses: dict[SE3] | None = None  # Dictionary of pinocchio.SE3
    end_effector_velocities: dict[Motion] | None = (
        None  # Dictionary of pinocchio.Motion
    )

    @property
    def robot_state(self) -> npt.NDArray[np.float64]:
        return np.concatenate((self.robot_configuration, self.robot_velocity))

    def __eq__(self, other):
        if not isinstance(other, TrajectoryPoint):
            return False

        # Compare scalar values directly
        if self.time_ns != other.time_ns:
            return False

        # Compare numpy arrays (ignoring None values)
        if (
            self.robot_configuration is not None
            and other.robot_configuration is not None
        ):
            if not np.array_equal(self.robot_configuration, other.robot_configuration):
                return False
        elif (
            self.robot_configuration is not None
            or other.robot_configuration is not None
        ):
            return False

        if self.robot_velocity is not None and other.robot_velocity is not None:
            if not np.array_equal(self.robot_velocity, other.robot_velocity):
                return False
        elif self.robot_velocity is not None or other.robot_velocity is not None:
            return False

        if self.robot_acceleration is not None and other.robot_acceleration is not None:
            if not np.array_equal(self.robot_acceleration, other.robot_acceleration):
                return False
        elif (
            self.robot_acceleration is not None or other.robot_acceleration is not None
        ):
            return False

        if self.robot_effort is not None and other.robot_effort is not None:
            if not np.array_equal(self.robot_effort, other.robot_effort):
                return False
        elif self.robot_effort is not None or other.robot_effort is not None:
            return False

        # Compare dictionaries (forces and end_effector_poses)
        if self.forces != other.forces:
            return False

        if self.end_effector_poses != other.end_effector_poses:
            return False

        if self.end_effector_velocities != other.end_effector_velocities:
            return False

        return True


def _array_dicts_equal(a: dict | None, b: dict | None) -> bool:
    """Equality of two optional dictionaries of numpy arrays."""
    if a is None or b is None:
        return a is b
    if a.keys() != b.keys():
        return False
    return all(np.array_equal(a[k], b[k]) for k in a)


@dataclass
class TrajectoryPointWeights:
    """Trajectory point weights aiming at being set in the MPC costs."""

    w_robot_configuration: npt.NDArray[np.float64] | None = None
    w_robot_velocity: npt.NDArray[np.float64] | None = None
    w_robot_acceleration: npt.NDArray[np.float64] | None = None
    w_robot_effort: npt.NDArray[np.float64] | None = None
    w_forces: dict[npt.NDArray[np.float64]] | None = None
    w_end_effector_poses: dict[npt.NDArray[np.float64]] | None = None
    w_end_effector_velocities: dict[npt.NDArray[np.float64]] | None = None
    w_collision_avoidance: np.float64 | None = None
    # Cost gain for ResidualModelNullspacePosition (ocp_croco_generic.py) --
    # pulls a kinematically-redundant DOF toward the planned reference
    # posture, restricted to the task's null space. None = fall back to the
    # residual's own yaml-configured `weight` (see its update()).
    w_nullspace_pos: np.float64 | None = None

    @property
    def w_robot_state(self) -> npt.NDArray[np.float64]:
        return np.concatenate((self.w_robot_configuration, self.w_robot_velocity))

    def __eq__(self, other):
        if not isinstance(other, TrajectoryPointWeights):
            return False

        # Compare numpy arrays (weights)
        if (
            self.w_robot_configuration is not None
            and other.w_robot_configuration is not None
        ):
            if not np.array_equal(
                self.w_robot_configuration, other.w_robot_configuration
            ):
                return False
        elif (
            self.w_robot_configuration is not None
            or other.w_robot_configuration is not None
        ):
            return False

        if self.w_robot_velocity is not None and other.w_robot_velocity is not None:
            if not np.array_equal(self.w_robot_velocity, other.w_robot_velocity):
                return False
        elif self.w_robot_velocity is not None or other.w_robot_velocity is not None:
            return False

        if (
            self.w_robot_acceleration is not None
            and other.w_robot_acceleration is not None
        ):
            if not np.array_equal(
                self.w_robot_acceleration, other.w_robot_acceleration
            ):
                return False
        elif (
            self.w_robot_acceleration is not None
            or other.w_robot_acceleration is not None
        ):
            return False

        if self.w_robot_effort is not None and other.w_robot_effort is not None:
            if not np.array_equal(self.w_robot_effort, other.w_robot_effort):
                return False
        elif self.w_robot_effort is not None or other.w_robot_effort is not None:
            return False

        # Dictionaries of numpy arrays: `!=` on them compares the arrays
        # element-wise and raises "truth value of an array is ambiguous".
        if not _array_dicts_equal(self.w_forces, other.w_forces):
            return False

        if not _array_dicts_equal(
            self.w_end_effector_poses, other.w_end_effector_poses
        ):
            return False

        if not _array_dicts_equal(
            self.w_end_effector_velocities, other.w_end_effector_velocities
        ):
            return False

        if self.w_collision_avoidance != other.w_collision_avoidance:
            return False

        if self.w_nullspace_pos != other.w_nullspace_pos:
            return False

        return True


@dataclass
class WeightedTrajectoryPoint:
    """Trajectory point and it's corresponding weights."""

    point: TrajectoryPoint
    weights: TrajectoryPointWeights

    def __eq__(self, other):
        if not isinstance(other, WeightedTrajectoryPoint):
            return False

        # Compare the 'point' and 'weight' attributes
        if self.point != other.point:
            return False

        if self.weights != other.weights:
            return False

        return True


def rolling_terminal_factor(dt_factor_n_seq: DTFactorsNSeq) -> int:
    """Validate a horizon layout for rolling reference updates and return the
    factor of its last interval (the one ending on the terminal node).

    Rolling (see :class:`RollingTrajectoryBuffer`) shifts every running node
    by exactly one buffer slot per MPC iteration, which is only consistent if
    consecutive running nodes are one slot apart: every interval must have a
    factor of 1, except the last one, which may be larger. The horizon
    indexes are then ``[0, 1, ..., N-1, N-1+F]``.

    Raises:
        ValueError: if the layout cannot be rolled.
    """
    expanded = [
        factor
        for factor, n_steps in zip(dt_factor_n_seq.factors, dt_factor_n_seq.n_steps)
        for _ in range(n_steps)
    ]
    if len(expanded) == 0:
        raise ValueError("Rolling buffer: the horizon has no interval.")
    if any(factor != 1 for factor in expanded[:-1]):
        raise ValueError(
            "Rolling buffer: every interval of dt_factor_n_seq but the last one "
            f"must have a factor of 1, got factors={dt_factor_n_seq.factors} "
            f"n_steps={dt_factor_n_seq.n_steps}. Only the interval ending on the "
            "terminal node may have a larger factor, "
            "e.g. factors=[1, 5], n_steps=[N - 1, 1]."
        )
    if expanded[-1] < 1:
        raise ValueError(
            f"Rolling buffer: the terminal factor must be >= 1, got {expanded[-1]}."
        )
    return expanded[-1]


class TrajectoryBuffer(object):
    """List of variable size in which the HPP trajectory nodes will be."""

    # Whether the OCP may roll its running nodes instead of re-setting every
    # reference (see RollingTrajectoryBuffer).
    is_rolling = False

    def __init__(self, dt_factor_n_seq: DTFactorsNSeq):
        self._buffer = []
        self.dt_factor_n_seq = deepcopy(dt_factor_n_seq)
        self.horizon_indexes = self.compute_horizon_indexes()

    def append(self, item):
        self._buffer.append(item)

    def pop(self, index=-1):
        return self._buffer.pop(index)

    def clear_past(self):
        if self._buffer:
            self._buffer.pop(0)

    def clear(self):
        self._buffer.clear()

    def clear_before(self, t_ns: int) -> None:
        """Drop points whose successor is already at or before trajectory time
        ``t_ns`` (they can no longer be picked by :meth:`horizon_at`). Always
        keeps at least one point."""
        while len(self._buffer) > 1 and self._buffer[1].point.time_ns <= t_ns:
            self._buffer.pop(0)

    def horizon_at(self, t_ns: int, dt_ns: int):
        """Reference horizon sampled by *trajectory time* rather than by buffer
        index: for each offset ``i`` in ``horizon_indexes`` return the buffered
        point whose ``point.time_ns`` is nearest to ``t_ns + i * dt_ns``.

        This decouples the OCP from the rate at which the trajectory publisher
        fills the buffer — the reference always advances with wall time, so a
        publisher running slower (or faster) than the solver no longer makes
        the trajectory play back at the wrong speed. Assumes ``point.time_ns``
        is monotonically non-decreasing across the buffer.

        Returns ``(list[WeightedTrajectoryPoint], underrun: bool)`` where
        ``underrun`` is True if the requested time ran past the last buffered
        point (the last point is then held)."""
        times = [wp.point.time_ns for wp in self._buffer]
        out = []
        underrun = False
        for i in self.horizon_indexes:
            target = t_ns + i * dt_ns
            j = bisect.bisect_left(times, target)
            if j >= len(times):
                j = len(times) - 1
                underrun = True
            elif j > 0 and (target - times[j - 1]) <= (times[j] - target):
                j -= 1
            out.append(self._buffer[j])
        return out, underrun

    def compute_horizon_indexes(self):
        n_states = sum(sn for sn in self.dt_factor_n_seq.n_steps) + 1
        indexes = [0] * n_states
        i = 1
        for factor, sn in zip(
            self.dt_factor_n_seq.factors, self.dt_factor_n_seq.n_steps
        ):
            for _ in range(sn):
                indexes[i] = factor + indexes[i - 1]
                i += 1

        assert i == len(indexes)
        assert indexes[0] == 0, "First time step must be 0"
        assert all(t0 <= t1 for t0, t1 in zip(indexes[:-1], indexes[1:])), (
            "Time steps must be increasing"
        )
        return indexes

    @property
    def horizon(self):
        last = self._buffer[-1]
        return [
            self._buffer[i] if i < len(self._buffer) else last
            for i in self.horizon_indexes
        ]

    def __len__(self):
        return len(self._buffer)

    def __getitem__(self, index):
        return self._buffer[index]

    def __setitem__(self, index, value):
        self._buffer[index] = value


class RollingTrajectoryBuffer(TrajectoryBuffer):
    """Sliding FIFO buffer whose horizon the OCP updates by rolling.

    It stores points like :class:`TrajectoryBuffer` and is consumed by index:
    one slot is dropped per MPC iteration (``clear_past``), never by wall time.
    That one-slot-per-solve contract lets the OCP (built with
    ``expect_rolling_buffer=True``) skip re-setting most references each cycle:

    * the running nodes are rolled (``circularAppend``): the reference node
      ``k+1`` had in the previous cycle is exactly the one node ``k`` needs now,
      so it is kept as is;
    * only the new last running node (index ``N-1``) and the terminal node
      (index ``N-1+F``) get their reference from the buffer.

    That is 2 model updates per cycle instead of N+1 for the standard buffer.

    The terminal node can sit further ahead than the others: the last interval
    may have a larger factor ``F`` (e.g. ``factors=[1, 5], n_steps=[N-1, 1]``),
    every other interval must have a factor of 1. The OCP restores the dts of
    its last two running models after each roll, so the long interval stays
    at the end of the horizon.
    """

    is_rolling = True

    def __init__(self, dt_factor_n_seq: DTFactorsNSeq):
        self.terminal_factor = rolling_terminal_factor(dt_factor_n_seq)
        super().__init__(dt_factor_n_seq)


class ConstantTrajectoryBuffer(TrajectoryBuffer):
    """Reactive trajectory buffer for teleoperation.

    Instead of a sliding FIFO window, every call to .horizon returns N+1 copies
    of the latest received point.  This forces the MPC to treat the current
    hand pose as the target for the entire horizon, giving maximum reactivity.

    Interface is identical to TrajectoryBuffer so the controller needs no other
    changes beyond selecting this class.
    """

    def __init__(self, dt_factor_n_seq: DTFactorsNSeq):
        self._latest_point: WeightedTrajectoryPoint | None = None
        self.dt_factor_n_seq = deepcopy(dt_factor_n_seq)
        self.horizon_indexes = self.compute_horizon_indexes()
        self._n_horizon_states = len(self.horizon_indexes)

    def append(self, item: WeightedTrajectoryPoint) -> None:
        self._latest_point = item

    def pop(self, index=-1) -> WeightedTrajectoryPoint:
        return self._latest_point

    def clear_past(self) -> None:
        # No sliding window to advance — the single stored point is always current.
        pass

    @property
    def horizon(self) -> list:
        assert self._latest_point is not None, (
            "ConstantTrajectoryBuffer: no point received yet."
        )
        # Return the same object N+1 times.  The OCP reads but does not mutate
        # trajectory points, so sharing the reference is safe and allocation-free.
        return [self._latest_point] * self._n_horizon_states

    def __len__(self) -> int:
        if self._latest_point is None:
            return 0
        # Conceptually we can supply as many copies as needed, so return a value
        # that always satisfies buffer_has_enough_data(ratio) for any ratio <= 3:
        #   len * dt >= ratio * total_time  →  len >= ratio * horizon_indexes[-1]
        return 3 * (self.horizon_indexes[-1] + 1)

    def __getitem__(self, _):
        return self._latest_point

    def __setitem__(self, _, value):
        self._latest_point = value


def interpolate_weights(
    p1: TrajectoryPointWeights, p2: TrajectoryPointWeights, alpha: float
) -> TrajectoryPointWeights:
    """Linearly interpolates weights between two trajectory points.

    Args:
        p1 (TrajectoryPointWeights): Starting weights for the interpolation.
        p2 (TrajectoryPointWeights): End weights for the interpolation.
        alpha (float): Interpolation coefficient [0.0, 1.0].

    Returns:
        TrajectoryPointWeights: Interpolated point.
    """
    alpha = np.clip(alpha, 0.0, 1.0)

    def _w_interpolate(
        w1: np.float64 | npt.ArrayLike, w2: np.float64 | npt.ArrayLike
    ) -> np.float64 | npt.ArrayLike:
        return (1.0 - alpha) * w1 + alpha * w2

    def _interpolate_dict(ee_w_1: dict, ee_w_2: dict) -> npt.ArrayLike:
        res = {}
        for frame in set(ee_w_1.keys()) | set(ee_w_2.keys()):
            if frame not in ee_w_1:
                res[frame] = _w_interpolate(np.zeros_like(ee_w_2[frame]), ee_w_2[frame])
            elif frame not in ee_w_2:
                res[frame] = _w_interpolate(ee_w_1[frame], np.zeros_like(ee_w_1[frame]))
            else:
                res[frame] = _w_interpolate(ee_w_1[frame], ee_w_2[frame])
        return res

    def _interpolate_args(
        w_1: np.float64 | npt.ArrayLike | dict,
        w_2: np.float64 | npt.ArrayLike | dict,
        arg,
    ) -> npt.ArrayLike:
        if isinstance(w_1, dict):
            return _interpolate_dict(w_1, w_2)
        # None means "use the configured weight": hold the nearest point's.
        if w_1 is None or w_2 is None:
            return w_1 if alpha < 0.5 else w_2
        return _w_interpolate(w_1, w_2)

    return TrajectoryPointWeights(
        **{
            arg: _interpolate_args(getattr(p1, arg), getattr(p2, arg), arg)
            for arg in TrajectoryPointWeights.__match_args__
        }
    )
