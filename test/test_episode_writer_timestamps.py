import json
import sys
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest


ROOT = Path(__file__).parents[1]
sys.path.insert(0, str(ROOT))

from teleop.teleop_hand_and_arm import record_color_frames
from teleop.utils.episode_writer import EpisodeWriter


def test_episode_writer_records_monotonic_timestamps(tmp_path):
    writer = EpisodeWriter(str(tmp_path / "task"), frequency=30, rerun_log=False)
    assert writer.create_episode()
    writer.add_item({}, states={}, actions={})
    writer.add_item({}, states={}, actions={})
    writer.close()

    episode = json.loads((tmp_path / "task" / "episode_0000" / "data.json").read_text())
    assert episode["info"]["timestamps"]["clock"] == "monotonic"
    assert episode["info"]["timestamps"]["episode_timestamp"].endswith("+00:00")
    frames = episode["data"]
    for frame in frames:
        assert all(name in frame for name in ("timestamp", "frame_timestamp", "observation_timestamp", "action_timestamp"))
    assert [frame["timestamp"] for frame in frames] == sorted(frame["timestamp"] for frame in frames)


def test_g1_stereo_and_wrist_frames_keep_camera_indices_when_head_is_missing(tmp_path):
    writer = EpisodeWriter(str(tmp_path / "task"), image_size=[16, 12], rerun_log=False)
    assert writer.create_episode()
    head = SimpleNamespace(bgr=np.zeros((12, 32, 3), dtype=np.uint8))
    wrist = SimpleNamespace(bgr=np.zeros((12, 16, 3), dtype=np.uint8))
    payload = {name: {"qpos": [0.25] * count}
               for name, count in (("left_arm", 5), ("right_arm", 5), ("left_ee", 6), ("right_ee", 6))}
    writer.add_item(record_color_frames(True, SimpleNamespace(bgr=None), None, wrist),
                    states=payload, actions=payload)
    writer.add_item(record_color_frames(True, head, wrist, wrist), states=payload, actions=payload)
    writer.close()

    path = Path(writer.json_path)
    episode = json.loads(path.read_text())
    first, second = episode["data"]
    assert set(first["colors"]) == {"color_3"}
    assert set(second["colors"]) == {"color_0", "color_1", "color_2", "color_3"}
    for frame in (first, second):
        assert frame["states"] == payload and frame["actions"] == payload
        for color in frame["colors"].values():
            assert cv2.imread(str(path.parent / color)).shape == (12, 16, 3)


def test_save_failure_is_reported_and_writer_thread_exits(tmp_path):
    writer = EpisodeWriter(str(tmp_path / "task"), rerun_log=False)
    assert writer.create_episode()
    # A filesystem error while writing the JSON trailer previously left close waiting forever.
    Path(writer.json_path).unlink()
    Path(writer.json_path).mkdir()
    with pytest.raises(RuntimeError, match="Could not save"):
        writer.close()
    assert not writer.worker_thread.is_alive()
