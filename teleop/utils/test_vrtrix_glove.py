import json
import ast
import unittest
from pathlib import Path

from teleop.utils.vrtrix_glove import (
    glove_sample_fresh,
    glove_command_allowed,
    parse_glove_packet,
    update_active_hand_targets,
    vrtrix_bends_to_inspire_dfx,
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
                       self.packet(pinky=float("nan")), self.packet(timestamp=True)):
            self.assertIsNone(parse_glove_packet(packet))

    def test_stale_boundary_is_half_second(self):
        self.assertTrue(glove_sample_fresh(10.0, now=10.499))
        self.assertFalse(glove_sample_fresh(10.0, now=10.5))
        self.assertFalse(glove_sample_fresh(None, now=10.0))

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


if __name__ == "__main__":
    unittest.main()
