import ast
import sys
import types
import unittest
from multiprocessing import Array
from pathlib import Path
from unittest.mock import patch

import numpy as np

from teleop.robot_control.test_arm_only_message_equivalence import _module_stubs

_stubs = _module_stubs()
_stubs["unitree_sdk2py.idl.unitree_go.msg.dds_"].MotorCmds_ = object
_stubs["unitree_sdk2py.idl.unitree_go.msg.dds_"].MotorStates_ = object
_stubs["unitree_sdk2py.idl.default"].unitree_go_msg_dds__MotorCmd_ = object
_hand_retargeting = types.ModuleType("teleop.robot_control.hand_retargeting")
_hand_retargeting.HandRetargeting = lambda *_args: object()
_hand_retargeting.HandType = types.SimpleNamespace(INSPIRE_HAND=1, INSPIRE_HAND_Unit_Test=2)
_stubs[_hand_retargeting.__name__] = _hand_retargeting
_source = Path(__file__).with_name("robot_hand_inspire.py")
robot_hand_inspire = types.ModuleType("robot_hand_inspire_test")
robot_hand_inspire.__file__ = str(_source)
with patch.dict(sys.modules, _stubs):
    exec(compile(_source.read_text(encoding="utf-8"), str(_source), "exec"), robot_hand_inspire.__dict__)


class _Endpoint:
    def __init__(self, *_args):
        pass

    def Init(self, *_args):
        pass


class _Worker:
    instances = []

    def __init__(self, **_kwargs):
        self.daemon = False
        self.started = False
        self.alive = False
        self.join_calls = 0
        self.kwargs = _kwargs
        type(self).instances.append(self)

    def start(self):
        self.started = True
        self.alive = True

    def is_alive(self):
        return self.alive

    def join(self, _timeout=None):
        self.join_calls += 1
        self.alive = False


class _Thread(_Worker):
    instances = []


class _Process(_Worker):
    instances = []


class InspireSimulationWorkerTest(unittest.TestCase):
    def setUp(self):
        _Thread.instances.clear()
        _Process.instances.clear()

    def make_controller(self, simulation_mode):
        with (
            patch.object(robot_hand_inspire, "ChannelPublisher", _Endpoint),
            patch.object(robot_hand_inspire, "ChannelSubscriber", _Endpoint),
            patch.object(robot_hand_inspire, "HandRetargeting", return_value=object()),
            patch.object(robot_hand_inspire, "Process", _Process),
            patch.object(robot_hand_inspire.threading, "Thread", _Thread),
            patch.object(robot_hand_inspire.Inspire_Controller_DFX,
                         "_wait_for_hand_state"),
        ):
            return robot_hand_inspire.Inspire_Controller_DFX(
                object(), object(), simulation_mode=simulation_mode
            )

    def test_simulation_uses_thread_for_dds_writer(self):
        self.make_controller(True)
        self.assertTrue(_Thread.instances[0].started)
        self.assertFalse(_Process.instances)

    def test_real_robot_keeps_dds_writer_in_creating_process_thread(self):
        self.make_controller(False)
        self.assertTrue(_Thread.instances[0].started)
        self.assertFalse(_Process.instances)

    def test_worker_stop_is_bounded_and_idempotent(self):
        controller = self.make_controller(False)
        worker = _Thread.instances[0]
        self.assertTrue(controller.stop())
        self.assertFalse(worker.is_alive())
        self.assertEqual(worker.join_calls, 1)
        self.assertTrue(controller.stop())
        self.assertEqual(worker.join_calls, 1)

    def test_inspire_topics_and_right_first_wire_order_are_unchanged(self):
        self.assertEqual(robot_hand_inspire.kTopicInspireDFXCommand, "rt/inspire/cmd")
        self.assertEqual(robot_hand_inspire.kTopicInspireDFXState, "rt/inspire/state")
        self.assertEqual(
            [joint.value for joint in robot_hand_inspire.Inspire_Right_Hand_JointIndex],
            list(range(6)),
        )
        self.assertEqual(
            [joint.value for joint in robot_hand_inspire.Inspire_Left_Hand_JointIndex],
            list(range(6, 12)),
        )

    def test_inspire_feedback_validation_and_left_right_mapping(self):
        controller = robot_hand_inspire.Inspire_Controller_DFX.__new__(
            robot_hand_inspire.Inspire_Controller_DFX
        )
        controller.left_hand_state_array = Array("d", 6, lock=True)
        controller.right_hand_state_array = Array("d", 6, lock=True)
        controller._state_lock = robot_hand_inspire.threading.Lock()
        controller._state_ready = robot_hand_inspire.threading.Event()
        controller._state_updated_at = 0.0
        controller._state_lost = None
        states = [types.SimpleNamespace(q=index / 12, lost=0) for index in range(12)]
        controller._on_hand_state(types.SimpleNamespace(states=states))
        self.assertEqual(list(controller.right_hand_state_array[:]), [i / 12 for i in range(6)])
        self.assertEqual(list(controller.left_hand_state_array[:]), [i / 12 for i in range(6, 12)])
        self.assertTrue(controller._state_ready.is_set())

        invalid = [types.SimpleNamespace(q=0.5, lost=0) for _ in range(12)]
        invalid[0].q = float("nan")
        previous = controller._state_updated_at
        controller._on_hand_state(types.SimpleNamespace(states=invalid))
        self.assertEqual(controller._state_updated_at, previous)

    def test_dex3_trigger_grasp_mapping_is_unchanged(self):
        path = Path(__file__).with_name("robot_hand_unitree.py")
        tree = ast.parse(path.read_text(encoding="utf-8"))
        controller = next(
            node
            for node in tree.body
            if isinstance(node, ast.ClassDef)
            and node.name == "Dex3_Controller_Button_Controller"
        )
        method = next(
            node
            for node in controller.body
            if isinstance(node, ast.FunctionDef)
            and node.name == "_trigger_to_dex3_q"
        )
        namespace = {"np": np}
        exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), namespace)
        trigger_to_q = namespace["_trigger_to_dex3_q"]
        expected = np.array([0.35, 0.75, 0.75, 0.90, 0.90, 0.90, 0.90])
        np.testing.assert_allclose(trigger_to_q(None, 0.0), np.zeros(7))
        np.testing.assert_allclose(trigger_to_q(None, 1.0), expected)
        np.testing.assert_allclose(trigger_to_q(None, 2.0), expected)


if __name__ == "__main__":
    unittest.main()
