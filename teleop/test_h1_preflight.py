"""Hardware-free DDS preflight validation tests."""
import types
import unittest
from unittest.mock import patch

from teleop.tools.check_h1_hardware import CONFIG, StateMonitor, run_preflight


class H1PreflightTest(unittest.TestCase):
    def test_robot_motor_layouts_and_arm_indices(self):
        self.assertEqual(CONFIG["H1"]["slots"], 20)
        self.assertEqual(CONFIG["H1"]["arms"], (16, 17, 18, 19, 12, 13, 14, 15))
        self.assertEqual(CONFIG["H1_2"]["slots"], 35)
        self.assertEqual(CONFIG["H1_2"]["active"], 27)
        self.assertEqual(CONFIG["H1_2"]["arms"], tuple(range(13, 27)))

    def test_rejects_counts_nonfinite_positions_and_velocities(self):
        for robot, count in (("H1", 19), ("H1_2", 34)):
            monitor = StateMonitor(robot)
            monitor.on_body(types.SimpleNamespace(motor_state=[types.SimpleNamespace(q=0, dq=0) for _ in range(count)]))
            self.assertIsNotNone(monitor.body_error)
        monitor = StateMonitor("H1")
        motors = [types.SimpleNamespace(q=0.0, dq=0.0) for _ in range(20)]
        motors[12].dq = float("nan")
        monitor.on_body(types.SimpleNamespace(motor_state=motors))
        self.assertIn("non-finite", monitor.body_error)

    def test_rejects_bad_hand_count_range_and_tracks_lost_counter(self):
        monitor = StateMonitor("H1")
        monitor.on_hand(types.SimpleNamespace(states=[types.SimpleNamespace(q=0, lost=0)] * 11))
        self.assertIn("count", monitor.hand_error)
        monitor = StateMonitor("H1")
        states = [types.SimpleNamespace(q=0.5, lost=0) for _ in range(12)]
        states[0].lost = 2
        monitor.on_hand(types.SimpleNamespace(states=states))
        self.assertEqual(monitor.max_lost, 2)

    def test_timeout_is_bounded_and_creates_subscribers_only(self):
        calls = []
        class Subscriber:
            def __init__(self, topic, _kind):
                calls.append(("sub", topic))
            def Init(self, *_args):
                pass
        def package(name):
            module = types.ModuleType(name)
            module.__path__ = []
            return module
        modules = {name: package(name) for name in (
            "unitree_sdk2py", "unitree_sdk2py.core", "unitree_sdk2py.idl",
            "unitree_sdk2py.idl.unitree_go", "unitree_sdk2py.idl.unitree_go.msg",
            "unitree_sdk2py.idl.unitree_go.msg.dds_", "unitree_sdk2py.idl.unitree_hg",
            "unitree_sdk2py.idl.unitree_hg.msg", "unitree_sdk2py.idl.unitree_hg.msg.dds_",
        )}
        stub = types.ModuleType("unitree_sdk2py.core.channel")
        stub.ChannelFactoryInitialize = lambda *a, **k: calls.append(("init", a, k))
        stub.ChannelSubscriber = Subscriber
        modules["unitree_sdk2py.core.channel"] = stub
        modules["unitree_sdk2py.idl.unitree_go.msg.dds_"].LowState_ = type("GoState", (), {})
        modules["unitree_sdk2py.idl.unitree_go.msg.dds_"].MotorStates_ = type("MotorStates", (), {})
        modules["unitree_sdk2py.idl.unitree_hg.msg.dds_"].LowState_ = type("HgState", (), {})
        with patch.dict("sys.modules", modules), \
             patch("teleop.tools.check_h1_hardware.time.sleep", return_value=None):
            passed, details = run_preflight("H1", timeout=0.001, sample_seconds=0.001)
        self.assertFalse(passed)
        self.assertEqual([x[1] for x in calls if x[0] == "sub"], ["rt/lowstate", "rt/inspire/state"])
        self.assertTrue(any("no rt/lowstate" in line for line in details))


if __name__ == "__main__":
    unittest.main()
