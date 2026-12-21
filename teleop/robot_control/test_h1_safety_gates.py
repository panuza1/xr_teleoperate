"""Hardware-free checks for H1 authorization and arm command bounds."""
import ast
import threading
import time
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from teleop.robot_control.test_arm_controller_shutdown import _load_robot_arm
from teleop.robot_control.test_arm_only_message_equivalence import _LowCommand
from teleop.tools.check_h1_hardware import StateMonitor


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

    def h1_controller(self, state, *, seated):
        msg = _LowCommand()
        msg.head = [0, 0]
        publisher = Mock()

        def seed_feedback(target):
            worker = Mock()
            worker.start.side_effect = lambda: target.__self__.lowstate_buffer.SetData(state)
            worker.is_alive.return_value = False
            return worker

        with patch.object(self.arms, "ChannelSubscriber"), \
                patch.object(self.arms, "ChannelPublisher", publisher), \
                patch.object(self.arms, "unitree_go_msg_dds__LowCmd_", return_value=msg), \
                patch.object(self.arms, "CRC"), \
                patch.object(self.arms.threading, "Thread", side_effect=seed_feedback), \
                patch.object(self.arms.H1_ArmController, "_start_publishing"):
            arm = self.arms.H1_ArmController(seated=seated)
        self.addCleanup(arm.stop)
        return arm, publisher

    @staticmethod
    def h1_state():
        return types.SimpleNamespace(motor_state=[
            types.SimpleNamespace(q=i / 100, dq=0.0) for i in range(20)
        ])

    def test_reported_shoulder_readings_fail_startup_preflight_and_command_validation(self):
        state = self.h1_state()
        state.motor_state[18].q = -1.302941
        state.motor_state[14].q = 1.310390
        monitor = StateMonitor("H1")
        monitor.on_body(state)
        self.assertIsNone(monitor.body)
        with self.assertRaises(RuntimeError) as error:
            self.h1_controller(state, seated=True)
        self.assertEqual(str(error.exception), monitor.body_error)
        self.assertIn("kLeftShoulderYaw (DDS 18) measured -1.302941 rad below lower limit -1.30 rad",
                      monitor.body_error)
        self.assertIn("kRightShoulderYaw (DDS 14) measured 1.31039 rad above upper limit 1.30 rad",
                      monitor.body_error)

        state.motor_state[18].q, state.motor_state[14].q = -1.3, 1.3
        monitor = StateMonitor("H1")
        monitor.on_body(state)
        self.assertIsNone(monitor.body_error)
        arm, _ = self.h1_controller(state, seated=True)
        arm.ctrl_dual_arm(arm.q_target, np.zeros(8))
        for index, value in ((2, -1.302941), (6, 1.310390)):
            target = arm.q_target.copy()
            target[index] = value
            with self.assertRaises(ValueError):
                arm.ctrl_dual_arm(target, np.zeros(8))

    def test_seated_waits_for_activation_then_sends_only_arm_setpoints(self):
        state = self.h1_state()
        arm, publisher = self.h1_controller(state, seated=True)
        publisher.assert_not_called()
        self.assertIsNone(arm.publish_thread)
        with self.assertRaisesRegex(RuntimeError, "fresh Quest"):
            arm.activate_seated(time.monotonic() - 1)
        publisher.assert_not_called()

        state = self.h1_state()
        state.motor_state[18].q = -0.25
        arm.lowstate_buffer.SetData(state)
        deadline = time.monotonic() + 0.5
        with patch.object(self.arms, "ChannelPublisher", publisher), \
                patch.object(arm, "_start_publishing") as start:
            arm.activate_seated(deadline)
        publisher.assert_called_once_with("rt/lowcmd", self.arms.go_LowCmd)
        start.assert_called_once()
        self.assertEqual(arm.q_target[2], -0.25)
        current = arm.q_target.copy()
        arm.ctrl_dual_arm(current + 0.15, np.zeros(8), tracking_deadline=deadline)
        arm.crc.Crc.return_value = 1234
        arm.lowcmd_publisher.Write.side_effect = lambda _: arm._stop_event.set()
        arm._ctrl_motor_state()
        arm.lowcmd_publisher.Write.assert_called_once_with(arm.msg)
        self.assertEqual(arm.msg.crc, 1234)
        self.assertEqual((arm.msg.head, arm.msg.level_flag), ([0xFE, 0xEF], 0xFF))
        for i, joint in enumerate(self.arms.H1_JointArmIndex):
            cmd = arm.msg.motor_cmd[joint]
            self.assertEqual((cmd.mode, cmd.kp, cmd.kd, cmd.tau, cmd.dq), (0x01, 140, 3, 0, 0))
            self.assertAlmostEqual(cmd.q, current[i] + arm.ARM_VELOCITY_LIMITS[i] * arm.control_dt)
        for i in range(12):
            cmd = arm.msg.motor_cmd[i]
            self.assertEqual(cmd.mode, 0x01 if i in (10, 11) else 0x0A)
            self.assertEqual((cmd.q, cmd.dq, cmd.kp, cmd.kd, cmd.tau), (2.146e9, 16000, 0, 0, 0))

    def test_h1_publication_stops_on_tracking_expiry_or_measured_limit_violation(self):
        for reason in ("tracking", "joint limit"):
            with self.subTest(reason=reason):
                state = self.h1_state()
                arm, publisher = self.h1_controller(state, seated=True)
                with patch.object(self.arms, "ChannelPublisher", publisher), \
                        patch.object(arm, "_start_publishing"):
                    arm.activate_seated(time.monotonic() + 0.5)
                if reason == "tracking":
                    arm._tracking_deadline = time.monotonic() - 1
                else:
                    state.motor_state[18].q = -1.302941
                    arm.lowstate_buffer.SetData(state)
                arm._ctrl_motor_state()
                self.assertTrue(arm._stop_event.is_set())
                arm.lowcmd_publisher.Write.assert_not_called()

    def test_h1_subscriber_uses_a_bounded_read_and_closes_on_shutdown(self):
        subscriber = Mock()
        with patch.object(self.arms, "ChannelSubscriber", return_value=subscriber), \
             patch.object(self.arms, "unitree_go_msg_dds__LowCmd_") as command:
            command.return_value = _LowCommand()
            command.return_value.head = [0, 0]
            state = self.h1_state()
            reads = 0

            def read_with_timeout(timeout):
                nonlocal reads
                reads += 1
                if reads == 1:
                    return state
                time.sleep(timeout)
                return None

            subscriber.Read.side_effect = read_with_timeout
            arm = self.arms.H1_ArmController(seated=True)
        self.addCleanup(arm.stop)
        self.assertTrue(arm.stop())
        subscriber.Read.assert_called_with(timeout=0.1)
        self.assertFalse(arm.subscribe_thread.is_alive())
        self.assertTrue(arm.close())
        subscriber.Close.assert_called_once()

    def test_h1_startup_failure_closes_partial_subscriber(self):
        subscriber = Mock()
        subscriber.Init.side_effect = RuntimeError("subscriber init failed")
        with patch.object(self.arms, "ChannelSubscriber", return_value=subscriber), \
             patch.object(self.arms, "ChannelPublisher") as publisher, \
             self.assertRaisesRegex(RuntimeError, "subscriber init failed"):
            self.arms.H1_ArmController(seated=True)
        subscriber.Close.assert_called_once()
        publisher.assert_not_called()

    def test_h1_seated_activation_rechecks_tracking_after_publisher_init(self):
        arm, publisher = self.h1_controller(self.h1_state(), seated=True)
        with patch.object(self.arms, "ChannelPublisher", publisher), \
             patch.object(self.arms.time, "monotonic", side_effect=[10.0, 10.3, 10.3]):
            arm.lowstate_buffer.updated_at = 10.0
            with self.assertRaisesRegex(RuntimeError, "fresh Quest tracking"):
                arm.activate_seated(10.2)
        publisher.return_value.Write.assert_not_called()
        publisher.return_value.Close.assert_called_once()
        self.assertTrue(arm._stop_event.is_set())

    def test_h1_seated_ignores_reconnect_after_watchdog_deadline(self):
        arm, publisher = self.h1_controller(self.h1_state(), seated=True)
        with patch.object(self.arms, "ChannelPublisher", publisher), \
             patch.object(arm, "_start_publishing"):
            arm.activate_seated(time.monotonic() + 0.5)
        arm._tracking_deadline = time.monotonic() - 0.01
        with self.assertRaisesRegex(RuntimeError, "restart the session"):
            arm.ctrl_dual_arm(np.zeros(8), np.zeros(8), tracking_deadline=time.monotonic() + 0.5)
        self.assertTrue(arm._stop_event.is_set())
        with self.assertRaisesRegex(RuntimeError, "cannot be activated"):
            arm.activate_seated(time.monotonic() + 0.5)
        publisher.return_value.Write.assert_not_called()

    def test_h1_drops_command_if_tracking_expires_during_preparation_or_dds_write_fails(self):
        for fault in ("expired", "dds"):
            with self.subTest(fault=fault):
                arm, publisher = self.h1_controller(self.h1_state(), seated=True)
                with patch.object(self.arms, "ChannelPublisher", publisher), \
                     patch.object(arm, "_start_publishing"):
                    arm.activate_seated(time.monotonic() + 0.5)
                if fault == "expired":
                    now = time.monotonic()
                    arm._tracking_deadline = now + 0.1
                    # Expire between taking the feedback snapshot and submitting the command.
                    with patch.object(self.arms.time, "monotonic", side_effect=[now, now + 0.2]):
                        arm._ctrl_motor_state()
                    publisher.return_value.Write.assert_not_called()
                else:
                    publisher.return_value.Write.return_value = False
                    arm._ctrl_motor_state()
                    publisher.return_value.Write.assert_called_once()
                self.assertTrue(arm._stop_event.is_set())

    def test_nonseated_h1_still_creates_publisher_and_holds_nonarm_joints(self):
        state = self.h1_state()
        arm, publisher = self.h1_controller(state, seated=False)
        publisher.assert_called_once_with("rt/lowcmd", self.arms.go_LowCmd)
        arm.lowcmd_publisher.Write.side_effect = lambda _: arm._stop_event.set()
        arm._ctrl_motor_state()
        arm.lowcmd_publisher.Write.assert_called_once_with(arm.msg)
        for index in range(12):
            cmd = arm.msg.motor_cmd[index]
            self.assertEqual(cmd.q, state.motor_state[index].q)
            self.assertGreater(cmd.kp, 0)


if __name__ == "__main__":
    unittest.main()
