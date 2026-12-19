"""Exercise short saved episodes with the H1 and H1-2 recorded dimensions."""
import json
import tempfile
import time
import unittest
from pathlib import Path
from teleop.utils.episode_writer import EpisodeWriter

class H1RecordingTest(unittest.TestCase):
    def test_saved_episode_dimensions_for_h1_and_h1_2(self):
        for robot, dof in (("H1", 4), ("H1_2", 7)):
            with self.subTest(robot=robot), tempfile.TemporaryDirectory() as directory:
                writer = EpisodeWriter(directory, frequency=30, rerun_log=False)
                try:
                    self.assertTrue(writer.create_episode())
                    states = {key: {"qpos": [0.1]*size, "qvel": [], "torque": []}
                              for key, size in (("left_arm", dof), ("right_arm", dof),
                                                ("left_ee", 6), ("right_ee", 6))}
                    actions = {key: dict(value) for key, value in states.items()}
                    for _ in range(3):
                        writer.add_item(colors={}, states=states, actions=actions, tracking_valid=True)
                    writer.save_episode()
                    deadline = time.monotonic() + 5
                    while not writer.is_available and time.monotonic() < deadline:
                        time.sleep(.01)
                    self.assertTrue(writer.is_available, "episode writer did not finish saving")
                    data = json.loads(Path(writer.json_path).read_text())
                    self.assertEqual(len(data["data"]), 3)
                    self.assertEqual(data["failed_frames"], 0)
                    for frame in data["data"]:
                        self.assertTrue(frame["tracking_valid"])
                        self.assertEqual(len(frame["states"]["left_arm"]["qpos"]), dof)
                        self.assertEqual(len(frame["states"]["right_arm"]["qpos"]), dof)
                        self.assertEqual(len(frame["actions"]["left_arm"]["qpos"]), dof)
                        self.assertEqual(len(frame["actions"]["right_arm"]["qpos"]), dof)
                        self.assertEqual(len(frame["actions"]["left_ee"]["qpos"]), 6)
                        self.assertEqual(len(frame["actions"]["right_ee"]["qpos"]), 6)
                finally:
                    writer.close()

if __name__ == "__main__": unittest.main()
