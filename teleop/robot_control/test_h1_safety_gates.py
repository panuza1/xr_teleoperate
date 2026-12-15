"""Hardware-free checks for H1 authorization and arm command bounds."""
import ast
import threading
import time
import types
import unittest
from pathlib import Path

import numpy as np

from teleop.robot_control.test_arm_controller_shutdown import _load_robot_arm


class H1SafetyGateTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        source = Path(__file__).parents[1] / "teleop_hand_and_arm.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        function = next(node for node in tree.body if isinstance(node, ast.FunctionDef)
                        and node.name == "hardware_authorization_error")
        module = ast.Module(body=[function], type_ignores=[])
        cls.authorization_error = {}
        exec(compile(module, str(source), "exec"), cls.authorization_error)
        cls.arms = _load_robot_arm()

    def test_authorization_is_required_and_robot_specific(self):
        check = self.authorization_error["hardware_authorization_error"]
        self.assertIn("disabled", check("H1", False, False, None))
        self.assertIn("--confirm-hardware-mode H1", check("H1", False, True, "H1_2"))
        self.assertIsNone(check("H1", False, True, "H1"))
        self.assertIsNone(check("H1_2", True, False, None))
        self.assertIn("unconfirmed", check("H1_2", False, True, "H1_2", inspire_dfx=True))

    def test_h1_and_h1_2_reject_invalid_and_out_of_range_ik(self):
        for name, dof, outside in (("H1_ArmController", 8, 3.0), ("H1_2_ArmController", 14, 2.0)):
            controller = getattr(self.arms, name).__new__(getattr(self.arms, name))
            controller.ctrl_lock = threading.Lock()
            good = np.zeros(dof)
            controller.ctrl_dual_arm(good, good)
            with self.subTest(robot=name), self.assertRaises(ValueError):
                controller.ctrl_dual_arm(np.full(dof, np.nan), good)
            bad = good.copy()
            bad[0] = outside
            with self.subTest(robot=name), self.assertRaises(ValueError):
                controller.ctrl_dual_arm(bad, good)

    def test_velocity_step_is_bounded_per_joint(self):
        current = np.zeros(8)
        target = np.ones(8)
        limits = np.array([9, 9, 20, 20, 9, 9, 20, 20], dtype=float)
        result = self.arms._limit_velocity_step(current, target, limits, 0.004)
        np.testing.assert_allclose(result, limits * 0.004)
        with self.assertRaises(ValueError):
            self.arms._limit_velocity_step(current, np.full(8, np.inf), limits, 0.004)

    def test_stale_or_nonfinite_lowstate_stops_h1_publishers(self):
        for name, count in (("H1_ArmController", 20), ("H1_2_ArmController", 35)):
            controller_type = getattr(self.arms, name)
            controller = controller_type.__new__(controller_type)
            controller._init_lifecycle()
            controller.motion_mode = False
            controller.lowstate_buffer = self.arms.DataBuffer()
            controller.lowstate_buffer.SetData(types.SimpleNamespace(motor_state=[
                types.SimpleNamespace(q=0.0, dq=0.0) for _ in range(count)
            ]))
            with controller.lowstate_buffer.lock:
                controller.lowstate_buffer.updated_at = time.monotonic() - 1.0
            self.assertFalse(controller._fresh_valid_state())
            controller._ctrl_motor_state()
            self.assertTrue(controller._stop_event.is_set())


if __name__ == "__main__":
    unittest.main()
