import json
import ast
import socket
import time
import unittest
from pathlib import Path
from multiprocessing import Array
from unittest.mock import Mock, patch

from teleop.utils.vrtrix_glove import (
    MAX_GLOVE_PACKETS_PER_POLL,
    glove_sample_fresh,
    glove_command_allowed,
    parse_glove_packet,
    update_active_hand_targets,
    vrtrix_bends_to_inspire_dfx,
    open_glove_socket,
    receive_latest_glove_sample,
    receive_latest_glove_samples,
    controlled_glove_bends,
    update_inspire_hand_target,
    update_glove_inputs,
)


class VrtrixGloveTest(unittest.TestCase):
    def packet(self, **values):
        data = {"hand": "left", "timestamp": 1.0, "thumb": 0.0,
                "index": 0.25, "middle": 0.5, "ring": 0.75, "pinky": 1.0}
        data.update(values)
        return json.dumps(data).encode()

    def test_mapping_inverts_open_closed_and_orders_dfx_motors(self):
        sample = parse_glove_packet(self.packet())
        self.assertIsNotNone(sample)
        hand, bends = sample
        self.assertEqual(hand, "left")
        self.assertEqual(vrtrix_bends_to_inspire_dfx(bends), [0.0, 0.25, 0.5, 0.75, 1.0, 1.0])
        opened = {name: 0.0 for name in ("thumb", "index", "middle", "ring", "pinky")}
        closed = {name: 1.0 for name in opened}
        self.assertEqual(vrtrix_bends_to_inspire_dfx(opened), [1.0] * 6)
        self.assertEqual(vrtrix_bends_to_inspire_dfx(closed), [0.0, 0.0, 0.0, 0.0, 0.0, 1.0])

    def test_rejects_invalid_packets(self):
        for packet in (b"not json", self.packet(hand="both"), self.packet(index=1.01),
                       self.packet(pinky=float("nan")), self.packet(timestamp=True),
                       self.packet(timestamp=10 ** 400), self.packet(index=10 ** 400)):
            self.assertIsNone(parse_glove_packet(packet))

    def test_right_ring_can_be_omitted_without_rejecting_the_frame(self):
        right = {"hand": "right", "timestamp": 2.0, "disabled_fingers": ["ring"],
                 "thumb": 0.1, "index": 0.2, "middle": 0.3, "pinky": 0.4}
        self.assertEqual(parse_glove_packet(json.dumps(right).encode()),
                         ("right", {name: right[name] for name in ("thumb", "index", "middle", "pinky")}))
        self.assertIsNone(parse_glove_packet(json.dumps({k: v for k, v in right.items()
                                                         if k != "disabled_fingers"}).encode()))

    def test_nine_functional_fingers_map_simultaneously_and_right_ring_stays_open(self):
        left_bends = {name: 0.1 * (index + 1) for index, name in enumerate(
            ("thumb", "index", "middle", "ring", "pinky"))}
        right_bends = {name: 0.15 * (index + 1) for index, name in enumerate(
            ("thumb", "index", "middle", "pinky"))}
        left = update_inspire_hand_target([1.0] * 6, left_bends)
        right = update_inspire_hand_target([0.0] * 5 + [1.0], right_bends, {"ring"})
        self.assertEqual(left, [0.5, 0.6, 0.7, 0.8, 0.9, 1.0])
        self.assertEqual(right, [0.4, 1.0, 0.55, 0.7, 0.85, 1.0])
        # Ring remains open even if a legacy sender still includes a sensor value.
        right_with_faulty_ring = dict(right_bends, ring=1.0)
        self.assertEqual(update_inspire_hand_target([0.0] * 6, right_with_faulty_ring, {"ring"})[1], 1.0)

    def test_disable_right_ring_removes_measurement_before_control_storage(self):
        full = {name: 0.5 for name in ("thumb", "index", "middle", "ring", "pinky")}
        self.assertEqual(set(controlled_glove_bends("right", full, True)),
                         {"thumb", "index", "middle", "pinky"})
        self.assertEqual(controlled_glove_bends("left", full, True), full)
        self.assertEqual(controlled_glove_bends("right", full), full)

    def test_duplicate_bind_is_rejected_and_port_can_be_reused(self):
        receiver = open_glove_socket(0)
        port = receiver.getsockname()[1]
        with receiver, self.assertRaises(OSError):
            open_glove_socket(port)
        with open_glove_socket(port) as restarted:
            self.assertEqual(restarted.getsockname()[1], port)

    def test_bind_and_nonblocking_setup_failures_close_the_new_socket(self):
        for operation in ("bind", "setblocking"):
            with self.subTest(operation=operation):
                sock = Mock()
                getattr(sock, operation).side_effect = OSError("UDP setup failed")
                with patch("teleop.utils.vrtrix_glove.socket.socket", return_value=sock), \
                     self.assertRaisesRegex(OSError, "UDP setup failed"):
                    open_glove_socket(5005)
                sock.close.assert_called_once()

    def test_only_supported_finger_samples_refresh_command_input(self):
        hand_arrays = (Array("d", 5), Array("d", 5))
        fingers = Array("b", 10)
        timestamps = Array("d", 2)
        source = Mock()
        source.recvfrom.side_effect = [
            (self.packet(), None),
            (b'{"hand":"right","timestamp":1,"disabled_fingers":["ring"],'
             b'"thumb":0.1,"index":0.2,"middle":0.3,"pinky":0.4}', None),
            BlockingIOError,
        ]
        samples, clocks = update_glove_inputs(source, {}, {}, hand_arrays, fingers, timestamps, True)
        self.assertEqual(timestamps[:], [clocks["left"], clocks["right"]])
        self.assertEqual(fingers[:], [1] * 8 + [0, 1])
        self.assertEqual(hand_arrays[1][:], [0.1, 0.2, 0.3, 0.0, 0.4])
        source.recvfrom.side_effect = [
            (b'{"hand":"right","timestamp":2,"disabled_fingers":["ring","index"],'
             b'"thumb":0.9,"middle":0.4,"pinky":0.5}', None),
            BlockingIOError,
        ]
        _, latest = update_glove_inputs(source, samples, clocks, hand_arrays, fingers, timestamps, True)
        self.assertGreater(latest["right"], clocks["right"])
        self.assertEqual(timestamps[1], clocks["right"])
        self.assertEqual(hand_arrays[1][:], [0.1, 0.2, 0.3, 0.0, 0.4])

    def test_udp_receiver_keeps_independent_hand_samples_and_freshness(self):
        receiver = open_glove_socket(0)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            left = self.packet()
            right = json.dumps({"hand": "right", "timestamp": 2.0, "disabled_fingers": ["ring"],
                                "thumb": 0.1, "index": 0.2, "middle": 0.3, "pinky": 0.4}).encode()
            sender.sendto(left, receiver.getsockname())
            sender.sendto(right, receiver.getsockname())
            deadline = time.monotonic() + 1.0
            samples = clocks = {}
            while len(samples) < 2 and time.monotonic() < deadline:
                samples, clocks = receive_latest_glove_samples(receiver, samples, clocks)
                time.sleep(0.005)
            self.assertEqual(set(samples), {"left", "right"})
            self.assertTrue(glove_sample_fresh(clocks["left"]))
            self.assertTrue(glove_sample_fresh(clocks["right"]))
            old_left_clock = clocks["left"]
            sender.sendto(right, receiver.getsockname())
            time.sleep(0.005)
            samples, clocks = receive_latest_glove_samples(receiver, samples, clocks)
            self.assertEqual(clocks["left"], old_left_clock)
            self.assertGreater(clocks["right"], old_left_clock)
            self.assertEqual(samples["left"]["ring"], 0.75)
            self.assertNotIn("ring", samples["right"])
        finally:
            sender.close()
            receiver.close()

    def test_stale_boundary_is_half_second(self):
        self.assertTrue(glove_sample_fresh(10.0, now=10.499))
        self.assertFalse(glove_sample_fresh(10.0, now=10.5))
        self.assertFalse(glove_sample_fresh(None, now=10.0))
        self.assertFalse(glove_sample_fresh(0.0, now=0.1))

    def test_continuous_udp_input_cannot_starve_the_control_loop(self):
        source = Mock()
        source.recvfrom.return_value = self.packet(), None
        samples, stamps = receive_latest_glove_samples(source)
        self.assertEqual(source.recvfrom.call_count, MAX_GLOVE_PACKETS_PER_POLL)
        self.assertIn("left", samples)
        self.assertTrue(glove_sample_fresh(stamps["left"]))

    def test_startup_and_stale_gate(self):
        self.assertFalse(glove_command_allowed(False, 1, 9.9, now=10.0))
        self.assertFalse(glove_command_allowed(True, 0, 9.9, now=10.0))
        self.assertTrue(glove_command_allowed(True, 1, 9.9, now=10.0))
        self.assertFalse(glove_command_allowed(True, 1, 9.5, now=10.0))

    def test_single_hand_selection_matches_wire_order(self):
        source = Path(__file__).parents[1] / "robot_control" / "robot_hand_inspire.py"
        tree = ast.parse(source.read_text(encoding="utf-8"))
        enums = {node.name: node for node in tree.body if isinstance(node, ast.ClassDef)
                 and node.name in ("Inspire_Left_Hand_JointIndex", "Inspire_Right_Hand_JointIndex")}
        values = {name: [ast.literal_eval(item.value) for item in node.body
                         if isinstance(item, ast.Assign)] for name, node in enums.items()}
        self.assertEqual(values["Inspire_Left_Hand_JointIndex"], [6, 7, 8, 9, 10, 11])
        self.assertEqual(values["Inspire_Right_Hand_JointIndex"], [0, 1, 2, 3, 4, 5])
        bends = {name: 0.2 for name in ("thumb", "index", "middle", "ring", "pinky")}
        left, right = update_active_hand_targets([0.2] * 6, [0.8] * 6, 1, bends)
        self.assertEqual(right, [0.8] * 6)
        self.assertEqual(left, [0.8] * 5 + [1.0])

    def test_udp_receiver_drives_only_the_selected_inspire_hand(self):
        receiver = open_glove_socket(0)
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sender.sendto(self.packet().replace(b'"left"', b'"right"'), receiver.getsockname())
            deadline = time.monotonic() + 1.0
            sample = updated_at = None
            while sample is None and time.monotonic() < deadline:
                sample, updated_at = receive_latest_glove_sample(receiver, updated_at, sample)
                time.sleep(0.005)
            self.assertIsNotNone(sample)
            hand, bends = sample
            self.assertEqual(hand, "right")
            self.assertTrue(glove_sample_fresh(updated_at))
            left, right = update_active_hand_targets([0.1] * 6, [0.9] * 6, 2, bends)
            self.assertEqual(left, [0.1] * 6)
            self.assertEqual(right, vrtrix_bends_to_inspire_dfx(bends))
        finally:
            sender.close()
            receiver.close()


if __name__ == "__main__":
    unittest.main()
