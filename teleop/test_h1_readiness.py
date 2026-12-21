"""Hardware-free regression checks for arm recording across robot variants."""
import ast
import argparse
import threading
import time
import unittest
from multiprocessing import Array, Lock, Value
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

from teleop.utils import vrtrix_glove
from teleop.utils.controller_locomotion import (
    CONTROLLER_INPUT_TIMEOUT, controller_locomotion_enabled, controller_tracking_fresh,
)
from teleop.utils.xr_tracking_fallback import resolve_arm_ik_target, xr_arm_poses_valid


class H1ReadinessTest(unittest.TestCase):
    def test_control_entrypoint_imports_numpy_used_by_the_control_loop(self):
        tree = ast.parse(Path(__file__).with_name("teleop_hand_and_arm.py").read_text())
        self.assertTrue(any(
            isinstance(node, ast.Import)
            and any(alias.name == "numpy" and alias.asname == "np" for alias in node.names)
            for node in tree.body
        ))

    def test_h1_variants_select_controller_poses_and_their_ik(self):
        source = Path(__file__).with_name("teleop_hand_and_arm.py").read_text()
        for robot, ik in (("H1", "H1_ArmIK"), ("H1_2", "H1_2_ArmIK")):
            with self.subTest(robot=robot):
                self.assertIn(f'args.arm == "{robot}"', source)
                self.assertIn(f"arm_ik = {ik}(reach_gain=args.arm_reach_gain)", source)
        self.assertIn("left_wrist_pose=tele_data.left_wrist_pose", source)
        self.assertIn("right_wrist_pose=tele_data.right_wrist_pose", source)

    def test_recording_arm_slices(self):
        tree = ast.parse(Path(__file__).with_name("teleop_hand_and_arm.py").read_text())
        names = {"arm_dof", "left_arm_state", "right_arm_state",
                 "left_arm_action", "right_arm_action"}
        assignments = sorted(
            (node for node in ast.walk(tree) if isinstance(node, ast.Assign)
             and any(isinstance(target, ast.Name) and target.id in names
                     for target in node.targets)),
            key=lambda node: node.lineno,
        )
        self.assertEqual(len(assignments), 5)
        code = compile(ast.Module(body=assignments, type_ignores=[]), "<recording>", "exec")
        for dof in (4, 5, 7):
            with self.subTest(dof=dof):
                state = list(range(2 * dof))
                action = list(range(100, 100 + 2 * dof))
                scope = {"current_lr_arm_q": state, "sol_q": action}
                exec(code, scope)
                self.assertEqual(scope["left_arm_state"], state[:dof])
                self.assertEqual(scope["right_arm_state"], state[dof:])
                self.assertEqual(scope["left_arm_action"], action[:dof])
                self.assertEqual(scope["right_arm_action"], action[dof:])

    def test_ipc_closes_its_own_context_and_sockets_after_partial_bind(self):
        from teleop.utils import ipc
        context, rep, pub = Mock(), Mock(), Mock()
        context.socket.side_effect = [rep, pub]
        pub.bind.side_effect = RuntimeError("address in use")
        with patch.object(ipc.zmq, "Context", return_value=context) as factory, \
             self.assertRaisesRegex(RuntimeError, "address in use"):
            ipc.IPC_Server(on_press=Mock(), get_state=Mock())
        factory.assert_called_once_with()
        rep.close.assert_called_once()
        pub.close.assert_called_once()
        context.term.assert_called_once()

    def test_seated_launcher_activation_and_shutdown(self):
        path = Path(__file__).with_name("teleop_hand_and_arm.py")
        tree = ast.parse(path.read_text())
        # Run the actual CLI and control loop with hardware, XR, and IPC boundaries mocked.
        nodes = [node for node in tree.body if isinstance(node, (ast.FunctionDef, ast.If))]
        code = compile(ast.Module(body=nodes, type_ignores=[]), str(path), "exec")
        for scenario in ("quit_before_r", "wrong_mode", "mode_rpc_failed", "missing_mode",
                         "tracking_lost", "quit_after_r", "hand_init_failed"):
            with self.subTest(scenario=scenario):
                arm = Mock(publish_thread=None, _stop_event=threading.Event())
                hand = Mock(_stop_event=threading.Event())
                mode_switcher = Mock()
                mode = "motion" if scenario == "wrong_mode" else ""
                mode_switcher.msc.CheckMode.return_value = {
                    "mode_rpc_failed": (1, None),
                    "missing_mode": (0, {}),
                }.get(scenario, (0, {"name": mode}))
                ik = Mock()
                ik.solve_ik.return_value = np.zeros(8), np.zeros(8)
                arm.get_current_dual_arm_q.return_value = np.zeros(8)
                arm.get_current_dual_arm_dq.return_value = np.zeros(8)
                ipc = Mock()
                tv = Mock()
                authorization = None

                def new_hand(*_args, **kwargs):
                    nonlocal authorization
                    authorization = kwargs["glove_authorized_in"]
                    self.assertIs(kwargs["arm_stop_event"], arm._stop_event)
                    if scenario == "hand_init_failed":
                        raise RuntimeError("Inspire not publishing")
                    return hand

                def activate(_deadline):
                    self.assertFalse(authorization.value)
                    arm.publish_thread = Mock()

                def sleep(_seconds):
                    if not scope["START"]:
                        self.assertFalse(authorization.value)
                        arm.activate_seated.assert_not_called()
                        scope["on_control_key"]("q" if scenario == "quit_before_r" else "r")
                    elif scenario == "quit_after_r":
                        scope["on_control_key"]("q")
                        self.assertTrue(arm._stop_event.is_set() and hand._stop_event.is_set())

                arm.activate_seated.side_effect = activate
                now = time.monotonic()
                fresh = SimpleNamespace(left_wrist_pose=np.eye(4), right_wrist_pose=np.eye(4),
                                        left_controller_data_updated_at=now,
                                        right_controller_data_updated_at=now, motion_data_ready=True)
                stale = SimpleNamespace(**vars(fresh))
                stale.left_controller_data_updated_at = 0.0
                tv.get_tele_data.side_effect = [fresh, fresh, stale]
                scope = dict(__name__="__main__", argparse=argparse, np=np,
                             time=SimpleNamespace(time=time.time, monotonic=time.monotonic, sleep=sleep),
                             Array=Array, Lock=Lock, Value=Value, logger_mp=Mock(),
                             START=False, STOP=False, READY=False, EXIT_REASON=None,
                             RECORD_TOGGLE=False, RECORD_RUNNING=False,
                             ChannelFactoryInitialize=Mock(), ChannelPublisher=Mock(),
                             IPC_Server=Mock(return_value=ipc), TeleVuerWrapper=Mock(return_value=tv),
                             MotionSwitcher=Mock(return_value=mode_switcher), LocoClientWrapper=Mock(),
                             H1_ArmController=Mock(return_value=arm), H1_ArmIK=Mock(return_value=ik),
                             controller_locomotion_enabled=controller_locomotion_enabled,
                             controller_tracking_fresh=controller_tracking_fresh,
                             xr_arm_poses_valid=xr_arm_poses_valid, resolve_arm_ik_target=resolve_arm_ik_target,
                             CONTROLLER_INPUT_TIMEOUT=CONTROLLER_INPUT_TIMEOUT)
                argv = [str(path), "--arm", "H1", "--h1-seated", "--input-mode", "controller",
                        "--display-mode", "pass-through", "--ee", "inspire_dfx", "--glove-port", "5005",
                        "--enable-real-glove", "--locomotion-input", "none", "--ipc",
                        "--authorize-hardware-movement", "--confirm-hardware-mode", "H1"]
                glove_socket = Mock()
                with patch("sys.argv", argv), \
                        patch.dict("sys.modules", {"teleop.robot_control.robot_hand_inspire":
                                                   SimpleNamespace(Inspire_Controller_DFX=new_hand)}), \
                        patch.object(vrtrix_glove, "open_glove_socket", return_value=glove_socket), \
                        patch.object(vrtrix_glove, "receive_latest_glove_samples",
                                     side_effect=lambda _, samples, timestamps: (samples, timestamps)), \
                        self.assertRaises(SystemExit) as status:
                    exec(code, scope)
                self.assertEqual(status.exception.code, 0 if scenario.startswith("quit") else 1)
                scope["LocoClientWrapper"].assert_not_called()
                scope["ChannelPublisher"].assert_not_called()
                mode_switcher.Enter_Debug_Mode.assert_not_called()
                mode_switcher.Exit_Debug_Mode.assert_not_called()
                mode_switcher.msc.ReleaseMode.assert_not_called()
                mode_switcher.msc.SelectMode.assert_not_called()
                glove_socket.close.assert_called_once()
                tv.close.assert_called_once()
                ipc.stop.assert_called_once()
                arm.hold_current_position.assert_not_called()
                arm.ctrl_dual_arm_go_home.assert_not_called()
                arm.stop.assert_called_once()
                if scenario == "hand_init_failed":
                    hand.stop.assert_not_called()
                else:
                    hand.stop.assert_called_once()
                    self.assertTrue(hand._stop_event.is_set())
                self.assertTrue(arm._stop_event.is_set())
                if scenario in ("tracking_lost", "quit_after_r"):
                    arm.activate_seated.assert_called_once()
                    arm.ctrl_dual_arm.assert_called_once()
                    ik.solve_ik.assert_called_once()
                else:
                    arm.activate_seated.assert_not_called()
                    arm.ctrl_dual_arm.assert_not_called()


if __name__ == "__main__":
    unittest.main()
