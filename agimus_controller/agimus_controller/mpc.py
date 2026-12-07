import threading
import time
import warnings
import numpy as np
import numpy.typing as npt

from agimus_controller.mpc_data import OCPResults, MPCDebugData
from agimus_controller.ocp_base import OCPBase
from agimus_controller.trajectory import (
    TrajectoryBuffer,
    TrajectoryPoint,
    WeightedTrajectoryPoint,
)
from agimus_controller.warm_start_base import WarmStartBase


def clamp_torques(
    u: npt.ArrayLike, limits: npt.NDArray[np.float64] | None
) -> tuple[npt.NDArray[np.float64], bool]:
    """Clamps a joint torque vector to [-limits, limits].

    Non-finite entries (NaN, +-inf) are replaced by 0 for NaN and by the
    corresponding bound for +-inf, so a diverged solution can never leak out.

    Args:
        u: Joint torques (shape (nv,) or (nv, 1)).
        limits: Positive per-joint torque bounds (shape (nv,)), or None for no
            clamping (non-finite entries are still sanitized).

    Returns:
        The clamped torques (same shape as `u`, new array) and whether any
        entry was modified.
    """
    u = np.asarray(u, dtype=np.float64)
    if limits is None:
        out = np.nan_to_num(u, nan=0.0, posinf=0.0, neginf=0.0)
    else:
        lim = np.asarray(limits, dtype=np.float64).reshape(-1)
        if u.ndim == 2:
            lim = lim.reshape(-1, 1)
        out = np.clip(
            np.nan_to_num(u, nan=0.0, posinf=np.inf, neginf=-np.inf), -lim, lim
        )
    return out, bool(np.any(out != u) or not np.all(np.isfinite(u)))


def _copy_results(results: OCPResults) -> OCPResults:
    """Deep copy of the arrays of `results` (None stays None)."""
    if results is None:
        return None
    return OCPResults(
        states=[np.array(x, copy=True) for x in results.states],
        ricatti_gains=[np.array(k, copy=True) for k in results.ricatti_gains],
        feed_forward_terms=[np.array(u, copy=True) for u in results.feed_forward_terms],
    )


class MPC(object):
    def __init__(self) -> None:
        self._ocp = None
        self._warm_start = None
        self._mpc_debug_data: MPCDebugData = None
        self._buffer = None
        self._dt_ns = None
        # Playback clock: maps wall time to a position along the reference
        # trajectory. Anchored on the first run() call.
        self._playback_t0_wall_ns = None
        self._playback_t0_traj_ns = None
        self._underrun_logged = False
        # Whether the playback clock is currently frozen at the last buffered
        # point because the publisher fell behind (see run()).
        self._playback_frozen = False
        # Guards self._buffer: the reference subscriber may append to / clear
        # it from another thread while run() is solving. Held only around
        # buffer accesses, never during the OCP solve.
        self.buffer_lock = threading.RLock()
        # Incremented by reset_playback(): lets run() detect that the buffer
        # was replaced by a new trajectory while it was solving.
        self._buffer_generation = 0
        # Per-joint torque bounds applied to the controls of the warm start,
        # see set_torque_limits(). None = no clamping.
        self._torque_limits: npt.NDArray[np.float64] | None = None
        # Whether the warm start of the last run() call had to be clamped.
        self.warm_start_clamped = False
        # Warm start gating, see set_warm_start_gating(). Disabled by default.
        self._warm_start_gating = False
        self._warm_start_max_kkt = float("inf")
        # Whether the solution of the last run() call was rejected as warm
        # start, and the number of consecutive rejected solutions.
        self.warm_start_rejected = False
        self.warm_start_rejections = 0

    def setup(
        self,
        ocp: OCPBase,
        warm_start: WarmStartBase,
        buffer: TrajectoryBuffer,
    ) -> None:
        self._ocp = ocp
        self._warm_start = warm_start
        self._buffer = buffer
        self._mpc_debug_data = MPCDebugData(ocp=self._ocp.debug_data)
        self._dt_ns = int(round(self._ocp.dt * 1e9))

    def set_torque_limits(self, limits: npt.ArrayLike | None) -> None:
        """Sets the per-joint torque bounds [-limits, limits] applied to the
        control guess of the warm start before each solve.

        A diverged solution must not seed the next solve: the shifted previous
        solution would otherwise carry its exploding torques from one cycle to
        the next.

        Args:
            limits: Positive bounds, one per control (joint) of the OCP, or None
                to disable the clamping.
        """
        if limits is None:
            self._torque_limits = None
            return
        limits = np.asarray(limits, dtype=np.float64).reshape(-1)
        if np.any(limits <= 0.0) or np.any(np.isnan(limits)):
            raise ValueError(f"Torque limits must be positive, got {limits}.")
        self._torque_limits = limits

    def set_warm_start_gating(self, enabled: bool, max_kkt: float) -> None:
        """Rejects the solutions that failed as warm start of the next solve.

        A solution is rejected if it has non-finite states or controls, or if
        the KKT norm of the solve is above `max_kkt`. The warm start then keeps
        the last accepted solution, which is shifted once more at every solve
        (WarmStartShiftPreviousSolution shifts the stored solution in place),
        instead of seeding the next solve with the failed one: an unconverged
        solution warm starting the next solve can make the solver diverge.

        Args:
            enabled: Whether to gate the warm start.
            max_kkt: Largest KKT norm of an accepted solution.
        """
        if max_kkt <= 0.0 or np.isnan(max_kkt):
            raise ValueError(f"max_kkt must be positive, got {max_kkt}.")
        self._warm_start_gating = bool(enabled)
        self._warm_start_max_kkt = float(max_kkt)

    def _solution_accepted(self, results) -> bool:
        """Whether the solution of the last solve may warm start the next one,
        see set_warm_start_gating()."""
        if not self._warm_start_gating or results is None:
            return True
        for values in (results.states, results.feed_forward_terms):
            if not all(np.all(np.isfinite(v)) for v in values):
                return False
        kkt = getattr(self._ocp, "last_kkt", None)
        return kkt is None or (np.isfinite(kkt) and kkt <= self._warm_start_max_kkt)

    def clamp_controls(
        self, us: list[npt.NDArray[np.float64]]
    ) -> tuple[list[npt.NDArray[np.float64]], bool]:
        """Clamps every control of `us` to the torque limits
        (see set_torque_limits()).

        Returns:
            The clamped controls and whether any of them was modified.
        """
        clamped = [clamp_torques(u, self._torque_limits) for u in us]
        return [u for u, _ in clamped], any(c for _, c in clamped)

    def reset_playback(self) -> None:
        """Re-anchor the playback clock on the next run() call. Call this when a
        new reference trajectory replaces the current one."""
        self._playback_t0_wall_ns = None
        self._playback_t0_traj_ns = None
        self._underrun_logged = False
        self._playback_frozen = False
        self._buffer_generation += 1
        # A rolling OCP keeps the references of the previous horizon: they no
        # longer match the new buffer content.
        if self._ocp is not None and hasattr(self._ocp, "reset_rolling"):
            self._ocp.reset_rolling()

    def run(self, initial_state: TrajectoryPoint, current_time_ns: int) -> OCPResults:
        assert self._ocp is not None
        assert self._warm_start is not None
        timer1 = time.perf_counter_ns()

        # Advance the reference by *wall time*, not by one buffer slot per call:
        # extract the horizon at the current playback position so a publisher
        # that fills the buffer slower/faster than the solver rate no longer
        # dilates the trajectory. Falls back to the plain index buffer when no
        # wall clock is supplied (current_time_ns <= 0), or when the buffer is
        # rolling: the rolling OCP shifts its nodes by exactly one buffer slot
        # per call, so the reference must advance by one slot per call too.
        use_wall_clock = (
            current_time_ns is not None
            and current_time_ns > 0
            and not getattr(self._buffer, "is_rolling", False)
        )
        with self.buffer_lock:
            generation = self._buffer_generation
            if use_wall_clock:
                # Only need a single point: horizon_at holds it for the whole
                # horizon on underrun (e.g. once the trajectory has been fully
                # published and the robot is dwelling at the last waypoint).
                if len(self._buffer) < 1:
                    return None
                t_traj_ns = self._playback_time_ns(current_time_ns)
                reference_trajectory, underrun = self._buffer.horizon_at(
                    t_traj_ns, self._dt_ns
                )
                if underrun and not self._underrun_logged:
                    warnings.warn(
                        "MPC reference underrun: the horizon runs past the "
                        "last buffered reference point — the trajectory "
                        "publisher is not keeping up with the solver. Holding "
                        "the last reference point.",
                        RuntimeWarning,
                        stacklevel=2,
                    )
                    self._underrun_logged = True
            else:
                t_traj_ns = None
                if len(self._buffer) < self._n_points_for_horizon():
                    return None
                reference_trajectory = self._extract_horizon_from_buffer()

        self._ocp.set_reference_weighted_trajectory(reference_trajectory)
        timer2 = time.perf_counter_ns()

        # TODO avoid building this list by making warm start classes use a reference trajectory with weights.
        reference_trajectory_points = [el.point for el in reference_trajectory]
        x0, x_init, u_init = self._warm_start.generate(
            initial_state, reference_trajectory_points
        )
        assert len(x_init) == self._ocp.n_controls + 1
        assert len(u_init) == self._ocp.n_controls
        u_init, self.warm_start_clamped = self.clamp_controls(u_init)

        timer3 = time.perf_counter_ns()
        self._ocp.solve(x0, x_init, u_init)
        if self._solution_accepted(self._ocp.ocp_results):
            # Copy: the stored solution is shifted in place by the warm start
            # and must not share memory with the results of the next solves.
            self._warm_start.update_previous_solution(
                _copy_results(self._ocp.ocp_results)
            )
            self.warm_start_rejected = False
            self.warm_start_rejections = 0
        else:
            # Keep the last accepted solution: generate() shifts it once more.
            self.warm_start_rejected = True
            self.warm_start_rejections += 1
        with self.buffer_lock:
            # Skip if a new trajectory replaced the buffer during the solve:
            # t_traj_ns refers to the old one and would drop the new points.
            if generation == self._buffer_generation:
                if t_traj_ns is None:
                    self._buffer.clear_past()
                else:
                    self._buffer.clear_before(t_traj_ns)
        timer4 = time.perf_counter_ns()

        # Extract the solution.
        self._mpc_debug_data.ocp = self._ocp.debug_data
        self._mpc_debug_data.reference_id = reference_trajectory_points[0].id
        self._mpc_debug_data.duration_iteration_ns = timer4 - timer1
        self._mpc_debug_data.duration_horizon_update_ns = timer2 - timer1
        self._mpc_debug_data.duration_generate_warm_start_ns = timer3 - timer2
        self._mpc_debug_data.duration_ocp_solve_ns = timer4 - timer3

        return self._ocp.ocp_results

    def integrate(
        self, state: TrajectoryPoint, control: npt.NDArray
    ) -> TrajectoryPoint:
        """Integrate the control starting from state during duration dt.

        Returns:
            the same TrajectoryPoint object, where robot_configuration and robot_velocity have been modified.
        """
        x = self._ocp.integrate(state.robot_state, control)
        # One step of running model 0: its length is timesteps[0], which is dt
        # only when the first dt factor is 1.
        state.time_ns += int(round(self._ocp.problem.runningModels[0].dt * 1e9))
        state.robot_configuration = x[: len(state.robot_configuration)]
        state.robot_velocity = x[len(state.robot_configuration) :]
        return state

    @property
    def mpc_debug_data(self) -> MPCDebugData:
        return self._mpc_debug_data

    def append_trajectory_point(self, trajectory_point: WeightedTrajectoryPoint):
        self._buffer.append(trajectory_point)

    def append_trajectory_points(
        self, trajectory_points: list[WeightedTrajectoryPoint]
    ):
        for trajectory_point in trajectory_points:
            self._buffer.append(trajectory_point)

    def _playback_time_ns(self, current_time_ns: int) -> int:
        """Trajectory time of the reference at wall time `current_time_ns`.

        The playback clock advances with wall time, but never past the last
        buffered point: if the publisher falls behind, the clock freezes there
        (re-anchored on every call) and resumes from that point once new points
        arrive. Otherwise it would jump ahead to catch up with wall time and
        skip whatever the late points contain (e.g. a force release ramp).
        Must be called with buffer_lock held and a non-empty buffer.
        """
        if self._playback_t0_wall_ns is None:
            self._playback_t0_wall_ns = current_time_ns
            self._playback_t0_traj_ns = self._buffer[0].point.time_ns
        t_traj_ns = self._playback_t0_traj_ns + (
            current_time_ns - self._playback_t0_wall_ns
        )
        last_traj_ns = self._buffer[-1].point.time_ns
        if t_traj_ns > last_traj_ns:
            if not self._playback_frozen:
                warnings.warn(
                    "MPC playback frozen: the playback clock reached the last "
                    "buffered reference point. Resuming from it once new "
                    "points arrive (no catch-up jump).",
                    RuntimeWarning,
                    stacklevel=3,
                )
            self._playback_frozen = True
            t_traj_ns = last_traj_ns
            self._playback_t0_wall_ns = current_time_ns
            self._playback_t0_traj_ns = last_traj_ns
        else:
            self._playback_frozen = False
        return t_traj_ns

    @property
    def playback_frozen(self) -> bool:
        """Whether the last run() call held the reference at the last
        buffered point because the publisher fell behind."""
        return self._playback_frozen

    def _n_points_for_horizon(self) -> int:
        """Number of buffered points needed to extract a horizon by index:
        the terminal node reads index horizon_indexes[-1], which is beyond
        n_controls when some intervals have a factor larger than 1."""
        horizon_indexes = getattr(self._buffer, "horizon_indexes", None)
        if not horizon_indexes:
            return self._ocp.n_controls + 1
        return max(self._ocp.n_controls, horizon_indexes[-1]) + 1

    def _extract_horizon_from_buffer(self):
        return self._buffer.horizon
