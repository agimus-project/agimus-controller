from types import SimpleNamespace

import numpy as np
from linear_feedback_controller_msgs.msg import Sensor
from linear_feedback_controller_msgs_py.numpy_conversions import (
    sensor_msg_to_numpy,
    sensor_numpy_to_msg,
)

from agimus_controller_ros.agimus_controller import AgimusController
from agimus_controller_ros.ros_utils import sensor_ff_to_planar_state


def test_planar_state_round_trip():
    """OCP planar state -> LFC sensor message -> OCP planar state."""
    n_arm = 2
    node = SimpleNamespace(
        rmodel=SimpleNamespace(nq=4 + n_arm, nv=3 + n_arm),
        params=SimpleNamespace(planar_base=True),
    )
    yaw = 2.0  # beyond pi/2, where a wrong yaw extraction shows
    q = np.array([0.3, -0.2, np.cos(yaw), np.sin(yaw), 0.1, 0.2])
    v = np.array([0.5, -0.4, 0.7, 1.0, 2.0])

    sensor = sensor_msg_to_numpy(Sensor())
    AgimusController._write_ocp_state(node, sensor, np.concatenate([q, v]))
    np.testing.assert_allclose(sensor.joint_state.position, q[4:])
    np.testing.assert_allclose(sensor.joint_state.velocity, v[3:])

    q_back, v_back = sensor_ff_to_planar_state(
        sensor_numpy_to_msg(sensor), q[4:], v[3:]
    )
    np.testing.assert_allclose(q_back, q, atol=1e-12)
    np.testing.assert_allclose(v_back, v, atol=1e-12)
