"""Hardware-free reach, close and lift checks with synthetic demonstrations."""
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
from PIL import Image

from teleop.tools.arm_limits import LIMITS
from teleop.tools.check_h1_hardware import StateMonitor
from teleop.tools.manipulation import episode, train, load_policy, target, run_policy, preview


def demo(path, robot, shade):
    path.mkdir()
    frames = []
    n = len(LIMITS[robot]) // 2
    for i in range(30):
        t = i / 30
        state = dict(left_arm={"qpos": [0.]*n}, right_arm={"qpos": [0.]*n},
                     left_ee={"qpos": [.5]*6}, right_ee={"qpos": [.5]*6})
        action = json.loads(json.dumps(state))
        if i < 10:
            action["right_arm"]["qpos"][0] = .04
        elif i < 20:
            action["right_ee"]["qpos"][3] = .41
        else:
            action["right_arm"]["qpos"][3] = -.04
        image = f"{i}.jpg"
        Image.new("RGB", (24, 16), (shade, 100, 100)).save(path / image)
        frames.append(dict(idx=i, observation_timestamp=t, action_timestamp=t+.001,
                           frame_timestamp=t+.002, tracking_valid=True, states=state,
                           actions=action, colors={"color_0": image}))
    info = dict(robot=robot, source="real-vrtrix-inspire", right_ring_disabled=False)
    (path / "data.json").write_text(json.dumps(dict(info=info, failed_frames=0, data=frames)))


class BottlePick(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def fit(self, robot):
        paths = [self.root / (robot+str(i)) for i in range(2)]
        for i, path in enumerate(paths):
            demo(path, robot, 100+i*5)
        output = self.root / (robot+".npz")
        metrics = train(robot, paths, output)
        for name in ("arm_rad", "hand"):
            self.assertLess(metrics[name], metrics["hold_"+name])
        with self.assertRaises(ValueError):
            load_policy(output, robot, True)
        self.assertEqual(len(list(preview(paths[-1], robot, output))), 30)
        return load_policy(output, robot)

    def test_reach_close_lift(self):
        for robot in LIMITS:
            with self.subTest(robot=robot):
                m = self.fit(robot)
                n = len(LIMITS[robot])
                q = np.r_[np.zeros(n), np.full(12, .5)]
                rgb = Image.new("RGB", (24, 16), (100, 100, 100))
                reach, close, lift = [target(m, robot, q, rgb, p)-q for p in (.15, .5, .85)]
                self.assertGreater(reach[n//2], .01)
                self.assertLess(close[-3], -.01)
                self.assertLess(lift[n//2+3], -.01)
                self.assertLessEqual(np.max(np.abs([reach, close, lift])), .020001)
                with self.assertRaises(ValueError):
                    target(m, robot, q, Image.new("RGB", (12, 8), "white"), .5)
                q[0] = np.nan
                with self.assertRaises(ValueError):
                    target(m, robot, q, rgb, .5)

    def test_corrupt_recordings(self):
        demo(self.root/"demo", "H1", 100)
        path = self.root/"demo"/"data.json"
        raw = path.read_text()
        for key, value in (("idx", 8), ("tracking_valid", False), ("observation_timestamp", -1),
                           ("colors", {}), ("action_timestamp", 99)):
            record = json.loads(raw)
            record["data"][1][key] = value
            path.write_text(json.dumps(record))
            with self.assertRaises((ValueError, KeyError)):
                episode(path.parent, "H1")

    def test_preflight_yaw(self):
        monitor = StateMonitor("H1")
        motors = [SimpleNamespace(q=0., dq=0.) for _ in range(20)]
        motors[18].q = -1.31
        monitor.on_body(SimpleNamespace(motor_state=motors))
        self.assertIn("left shoulder yaw", monitor.body_error)

    def test_loop_stops_without_extra_writes(self):
        m = self.fit("H1")
        for failure in ("lost", "stale", "stopped", "valid"):
            arm, hands, cam = Mock(), Mock(), Mock()
            arm._stop_event = hands._stop_event = threading.Event()
            arm.get_current_dual_arm_q.return_value = np.zeros(8)
            arm._fresh_valid_state.return_value = failure != "stale"
            hands._state_lock = threading.Lock()
            hands._state_updated_at = time.monotonic()
            hands._state_lost = [int(failure == "lost")]*12
            hands.left_hand_state_array = hands.right_hand_state_array = [.5]*6
            cam.get_head_frame.side_effect = [
                SimpleNamespace(bgr=np.full((16, 24, 3), i, np.uint8)) for i in (99, 100)]
            def stop():
                return failure == "stopped" or hands.ctrl_dual_hand.called
            args = m, "H1", cam, False, arm, hands, stop, 1, False
            if failure in ("lost", "stale"):
                with self.assertRaises(RuntimeError):
                    run_policy(*args)
            else:
                run_policy(*args)
            self.assertEqual(arm.ctrl_dual_arm.call_count, int(failure == "valid"))
            self.assertEqual(hands.ctrl_dual_hand.call_count, int(failure == "valid"))
