"""Hardware-free regression checks for arm recording across robot variants."""
import ast
import unittest
from pathlib import Path


class H1ReadinessTest(unittest.TestCase):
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


if __name__ == "__main__":
    unittest.main()
