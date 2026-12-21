"""Exercise short saved episodes with the H1 and H1-2 recorded dimensions."""
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch
from teleop.utils.episode_writer import EpisodeWriter

class H1RecordingTest(unittest.TestCase):
    def test_sim_state_dds_read_is_bounded_and_cleanup_is_idempotent(self):
        from teleop.utils import sim_state_topic
        subscriber, memory = Mock(), Mock()
        subscriber.Read.side_effect = lambda timeout: time.sleep(timeout)
        with patch.object(sim_state_topic, "ChannelSubscriber", return_value=subscriber), \
             patch.object(sim_state_topic, "SharedMemoryManager", return_value=memory):
            sim_state = sim_state_topic.start_sim_state_subscribe()
            self.addCleanup(sim_state.stop_subscribe)
            sim_state.stop_subscribe()
        self.assertFalse(sim_state.subscribe_thread.is_alive())
        subscriber.Read.assert_called_with(timeout=0.1)
        memory.write_data.assert_not_called()
        sim_state.stop_subscribe()
        subscriber.Close.assert_called_once()
        memory.cleanup.assert_called_once()

    def test_sim_state_partial_init_releases_dds_and_shared_memory(self):
        from teleop.utils import sim_state_topic
        subscriber, memory = Mock(), Mock()
        subscriber.Init.side_effect = RuntimeError("DDS init failed")
        with patch.object(sim_state_topic, "ChannelSubscriber", return_value=subscriber), \
             patch.object(sim_state_topic, "SharedMemoryManager", return_value=memory):
            sim_state = sim_state_topic.start_sim_state_subscribe()
        self.assertFalse(sim_state.is_running())
        subscriber.Close.assert_called_once()
        memory.cleanup.assert_called_once()

    def test_saved_episode_dimensions_for_h1_and_h1_2(self):
        for robot, dof in (("H1", 4), ("H1_2", 7)):
            with self.subTest(robot=robot), tempfile.TemporaryDirectory() as directory:
                writer = EpisodeWriter(directory, frequency=30, rerun_log=False)
                try:
                    self.assertTrue(writer.create_episode())
                    states = {"left_arm": list(range(dof)), "right_arm": list(range(dof)),
                              "left_ee": list(range(6)), "right_ee": list(range(6))}
                    actions = {"left_arm": {"qpos": list(range(dof)), "qvel": [], "torque": []},
                               "right_arm": {"qpos": list(range(dof)), "qvel": [], "torque": []},
                               "left_ee": {"qpos": list(range(6)), "qvel": [], "torque": []},
                               "right_ee": {"qpos": list(range(6)), "qvel": [], "torque": []}}
                    for _ in range(3):
                        writer.add_item(colors={}, states=states, actions=actions)
                    writer.save_episode()
                    deadline = time.monotonic() + 5
                    while not writer.is_available and time.monotonic() < deadline:
                        time.sleep(.01)
                    self.assertTrue(writer.is_available, "episode writer did not finish saving")
                    data = json.loads(Path(writer.json_path).read_text())
                    self.assertEqual(len(data["data"]), 3)
                    for frame in data["data"]:
                        self.assertEqual(len(frame["states"]["left_arm"]), dof)
                        self.assertEqual(len(frame["states"]["right_arm"]), dof)
                        self.assertEqual(len(frame["actions"]["left_arm"]["qpos"]), dof)
                        self.assertEqual(len(frame["actions"]["right_arm"]["qpos"]), dof)
                        self.assertEqual(len(frame["actions"]["left_ee"]["qpos"]), 6)
                        self.assertEqual(len(frame["actions"]["right_ee"]["qpos"]), 6)
                finally:
                    writer.close()

if __name__ == "__main__": unittest.main()
