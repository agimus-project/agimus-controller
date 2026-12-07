"""Switching the soft contact model off when an expected contact break happens.

The contact model of a node is normally switched on and off by the force
weight of its reference point (see ocp_croco_generic_force_feedback.
node_requests_contact): the planner enters and leaves the contact by ramping
that weight. Entering the contact is left that way.

Leaving it is different: the planner releases the force reference first, so
that the contact breaks, while the force weight is still up. The node keeps
the soft contact model until the force weight reaches zero, which can be long
after the tool physically left the surface. In the meantime the (bilateral)
contact model plans a growing pulling force as the tool moves away, and
switching it off then makes the solver diverge.

`ContactReleaseGate` detects the break from the measured force instead: once
the first node of the horizon expects the contact to break (force weight on,
force reference zero) and the measured force stays below `force_threshold`
for `hold_time`, the contact is latched released. While released, the nodes
that expect the break are given no force weight, which switches their contact
model off. The latch is cleared when the first node no longer expects the
break (force reference or force weight changed), e.g. at the next contact.
"""

from __future__ import annotations

import copy
import dataclasses

import numpy as np
import numpy.typing as npt

from agimus_controller.trajectory import WeightedTrajectoryPoint

# Same threshold as ocp_croco_generic_force_feedback.FORCE_WEIGHT_EPS.
FORCE_WEIGHT_EPS = 1e-9
# Force reference [N] considered zero.
FORCE_REFERENCE_EPS = 1e-6


def _force_weight(pt: WeightedTrajectoryPoint, frame_id: str) -> np.ndarray | None:
    w_forces = pt.weights.w_forces or {}
    w = w_forces.get(frame_id)
    return None if w is None else np.asarray(w, dtype=float)[:3]


def expects_contact_break(pt: WeightedTrajectoryPoint, frame_id: str) -> bool:
    """Whether `pt` is in contact by its force weight (as
    node_requests_contact) with a zero force reference: the planner is
    releasing the contact."""
    w = _force_weight(pt, frame_id)
    if w is None or np.sum(np.abs(w)) <= FORCE_WEIGHT_EPS:
        return False
    forces = pt.point.forces or {}
    f = forces.get(frame_id)
    f_des = np.zeros(3) if f is None else np.asarray(f.linear, dtype=float)
    return bool(np.linalg.norm(f_des) <= FORCE_REFERENCE_EPS)


def without_contact(
    pt: WeightedTrajectoryPoint, frame_id: str
) -> WeightedTrajectoryPoint:
    """Copy of `pt` with no force weight on `frame_id`, which switches the
    contact model of its node off. `pt` is not modified."""
    out = copy.copy(pt)
    out.weights = copy.copy(pt.weights)
    out.weights.w_forces = {
        **(pt.weights.w_forces or {}),
        frame_id: np.zeros_like(np.asarray(pt.weights.w_forces[frame_id], dtype=float)),
    }
    return out


@dataclasses.dataclass
class ContactReleaseGate:
    """Latches the break of a contact the planner expects to break, from the
    measured force. See the module docstring."""

    frame_id: str
    force_threshold: float = 1.0
    hold_time_ns: int = 50_000_000
    enabled: bool = True
    released: bool = dataclasses.field(default=False, init=False)
    _below_since_ns: int | None = dataclasses.field(default=None, init=False)

    def reset(self) -> None:
        self.released = False
        self._below_since_ns = None

    def update(
        self,
        first_point: WeightedTrajectoryPoint,
        measured_force: npt.ArrayLike | None,
        time_ns: int,
    ) -> bool:
        """Updates the latch for the cycle at `time_ns` and returns it.

        Args:
            first_point: Reference of the first node of the horizon.
            measured_force: Measured contact force (linear part, N), None if
                unknown (no recent measurement): never releases the contact.
            time_ns: Time of the measurement.
        """
        if not self.enabled or not expects_contact_break(first_point, self.frame_id):
            self.reset()
            return False
        if self.released:
            return True
        if measured_force is None:
            self._below_since_ns = None
            return False
        if (
            np.linalg.norm(np.asarray(measured_force, dtype=float))
            < self.force_threshold
        ):
            if self._below_since_ns is None:
                self._below_since_ns = time_ns
            if time_ns - self._below_since_ns >= self.hold_time_ns:
                self.released = True
        else:
            self._below_since_ns = None
        return self.released

    def apply(
        self, reference: list[WeightedTrajectoryPoint]
    ) -> list[WeightedTrajectoryPoint]:
        """While released, switches off the contact of the nodes expecting the
        break. Other nodes (e.g. a new contact later in the horizon) keep the
        contact their force weight requests."""
        if not self.released:
            return reference
        return [
            without_contact(pt, self.frame_id)
            if expects_contact_break(pt, self.frame_id)
            else pt
            for pt in reference
        ]
