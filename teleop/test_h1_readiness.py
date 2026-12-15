"""Hardware-free regression checks for arm recording across robot variants."""
import ast
import unittest
from pathlib import Path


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


if __name__ == "__main__":
    unittest.main()
