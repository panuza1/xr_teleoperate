"""Physical-mode control paths with fake DDS only."""
import ast
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from teleop.robot_control.test_arm_controller_shutdown import _InlineThread, _Publisher, _load_robot_arm
from teleop.tools.check_h1_hardware import CONFIG, StateMonitor


class HardwareGuards(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.arms = _load_robot_arm()
        path = Path(__file__).with_name("teleop_hand_and_arm.py")
        names = {"check_control_workers", "hardware_authorization_error"}
        nodes = [n for n in ast.parse(path.read_text()).body
                 if isinstance(n, ast.FunctionDef) and n.name in names]
        cls.entry = {}
        exec(compile(ast.Module(nodes, []), str(path), "exec"), cls.entry)

    def test_g1_first_command_holds_measured_pose(self):
        with patch.object(self.arms.threading, "Thread", _InlineThread):
            arm = self.arms.G1_29_ArmController(motion_mode=True)
        self.assertEqual(arm.msg.mode_machine, 7)
        for joint in self.arms.G1_29_JointArmIndex:
            self.assertAlmostEqual(_Publisher.instances[-1].first_command[joint], (joint - 17) * .01)

    def test_g1_no_feedback_no_write(self):
        with patch.object(self.arms.threading, "Thread", _InlineThread), \
                patch.object(_InlineThread, "seed_state", False), \
                patch.object(self.arms.G1_29_ArmController, "state_timeout", 0):
            with self.assertRaises(RuntimeError):
                self.arms.G1_29_ArmController()
            self.assertEqual(_Publisher.instances[-1].writes, 0)

    def test_expired_feedback_blocks_writes(self):
        for model in ("G1_23", "G1_29", "H1"):
            with self.subTest(model=model):
                cls = getattr(self.arms, model + "_ArmController")
                arm = cls.__new__(cls)
                arm._init_lifecycle()
                arm.simulation_mode = arm.motion_mode = False
                arm.lowstate_buffer = self.arms.DataBuffer()
                arm.lowstate_buffer.SetData(SimpleNamespace(motor_state=[
                    SimpleNamespace(q=0., dq=0.) for _ in range(CONFIG[model]["slots"])]))
                arm.lowstate_buffer.updated_at = time.monotonic() - 1
                arm.lowcmd_publisher = Mock()
                arm._ctrl_motor_state()
                arm.lowcmd_publisher.Write.assert_not_called()
                self.assertTrue(arm._stop_event.is_set())

    def test_invalid_feedback_stops_receiver(self):
        for model, count in (("H1", 19), ("G1_29", 35)):
            cls = getattr(self.arms, model + "_ArmController")
            arm = cls.__new__(cls)
            arm._init_lifecycle()
            arm.lowstate_subscriber = Mock()
            arm.lowstate_subscriber.Read.side_effect = [SimpleNamespace(
                mode_machine=7, motor_state=[SimpleNamespace(q=np.nan, dq=0.)] * count)]
            arm._subscribe_motor_state()
            self.assertTrue(arm._stop_event.is_set())

    def test_bad_g1_target(self):
        cls = self.arms.G1_29_ArmController
        arm = cls.__new__(cls)
        for v in (np.zeros(13), np.full(14, np.nan)):
            with self.assertRaises(ValueError):
                arm.ctrl_dual_arm(np.zeros(14), v)

    def test_worker_failure_aborts_session(self):
        check = self.entry["check_control_workers"]
        arm = Mock(_stop_event=threading.Event())
        dfx = Mock(_stop_event=threading.Event())
        check(arm, dfx)
        arm.publish_thread.is_alive.return_value = False
        with self.assertRaisesRegex(RuntimeError, "Arm"):
            check(arm, dfx)
        self.assertTrue(dfx._stop_event.is_set())
        with self.assertRaisesRegex(RuntimeError, "Inspire"):
            check(None, dfx)

    def test_g1_glove_requires_matching_confirmation(self):
        check = self.entry["hardware_authorization_error"]
        for model in ("G1_23", "G1_29"):
            self.assertIsNone(check(model, False, False, None))
            self.assertTrue(check(model, False, False, None, True, True))
            self.assertTrue(check(model, False, True, "H1", True, True))
            self.assertIsNone(check(model, False, True, model, True, True))

    def test_preflight_checks_right_arm_and_transient_hand_loss(self):
        for model in ("G1_23", "G1_29"):
            monitor = StateMonitor(model)
            arm_ids = tuple(int(j) for j in getattr(self.arms, model + "_JointArmIndex"))
            self.assertEqual(CONFIG[model]["arms"], arm_ids)
            msg = SimpleNamespace(mode_machine=7, motor_state=[
                SimpleNamespace(q=0., dq=0.) for _ in range(35)])
            monitor.on_body(msg)
            self.assertIsNone(monitor.body_error)
            msg.motor_state[arm_ids[-1]].q = np.nan
            monitor.on_body(msg)
            self.assertIsNotNone(monitor.body_error)
            for lost in (1, 0):
                monitor.on_hand(SimpleNamespace(states=[SimpleNamespace(q=.5, lost=lost)] * 12))
            self.assertEqual(monitor.max_lost, 1)

    def test_arm_stop_prevents_next_dfx_write(self):
        from teleop.robot_control.test_inspire_sim_worker import robot_hand_inspire
        cls = robot_hand_inspire.Inspire_Controller_DFX
        dfx = cls.__new__(cls)
        dfx.hand_msg = SimpleNamespace(cmds=[SimpleNamespace() for _ in range(12)])
        dfx.HandCmb_publisher = Mock()
        dfx.arm_stop_event = threading.Event()
        dfx._stop_event = threading.Event()
        dfx.ctrl_dual_hand(np.ones(6), np.ones(6))
        dfx.arm_stop_event.set()
        dfx.ctrl_dual_hand(np.zeros(6), np.zeros(6))
        self.assertEqual(dfx.HandCmb_publisher.Write.call_count, 1)
        self.assertTrue(dfx._stop_event.is_set())

    def test_g1_23_invalid_poses_hold_measured_joints(self):
        path = Path(__file__).parent / "robot_control" / "robot_arm_ik.py"
        cls = next(n for n in ast.parse(path.read_text()).body
                   if isinstance(n, ast.ClassDef) and n.name == "G1_23_ArmIK")
        solve = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == "solve_ik")
        env = dict(np=np, G1_23_ARM_POSITION_LIMITS=self.arms.G1_23_ARM_POSITION_LIMITS)
        exec(compile(ast.Module([solve], []), str(path), "exec"), env)
        measured = np.ones(10) * .1
        q, tau = env["solve_ik"](SimpleNamespace(), None, None, measured)
        np.testing.assert_array_equal(q, measured)
        np.testing.assert_array_equal(tau, np.zeros(10))
        with self.assertRaises(ValueError):
            env["solve_ik"](SimpleNamespace(), None, None, np.full(10, np.nan))
