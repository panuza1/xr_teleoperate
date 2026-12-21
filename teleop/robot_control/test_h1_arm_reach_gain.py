"""Numerical regression for shoulder-relative H1/H1-2 arm reach gain."""
import os
import unittest
from unittest.mock import patch
from pathlib import Path

import numpy as np
import pinocchio as pin

from teleop.robot_control.robot_arm_ik import H1_ArmIK, H1_2_ArmIK


ROOT = Path(__file__).parents[2]


class H1ArmReachGainTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.previous_cwd = Path.cwd()
        os.chdir(ROOT / "teleop")
        cls.solvers = (H1_ArmIK(), H1_2_ArmIK())

    @classmethod
    def tearDownClass(cls):
        os.chdir(cls.previous_cwd)

    @staticmethod
    def wrist_targets():
        left, right = np.eye(4), np.eye(4)
        left[:3, 3] = [0.25, 0.25, 0.10]
        right[:3, 3] = [0.25, -0.25, 0.10]
        return left, right

    def test_gain_one_preserves_existing_world_position_mapping(self):
        left, right = self.wrist_targets()
        for solver in self.solvers:
            solver.reach_gain = 1.0
            mapped_left, mapped_right = solver.scale_arms(left, right)
            np.testing.assert_allclose(mapped_left[:3, 3], left[:3, 3] * 1.25)
            np.testing.assert_allclose(mapped_right[:3, 3], right[:3, 3] * 1.25)
            np.testing.assert_array_equal(mapped_left[:3, :3], left[:3, :3])
            np.testing.assert_array_equal(mapped_right[:3, :3], right[:3, :3])
            np.testing.assert_array_equal(left[:3, 3], [0.25, 0.25, 0.10])

    def test_fk_reach_increases_at_supported_gains_without_violating_limits(self):
        for solver in self.solvers:
            reaches = []
            for gain in (1.0, 1.1, 1.2, 1.3):
                solver.reach_gain = gain
                left, right = self.wrist_targets()
                q, _ = solver.solve_ik(
                    left, right,
                    np.zeros(solver.reduced_robot.model.nq),
                    np.zeros(solver.reduced_robot.model.nv),
                )
                self.assertTrue(solver.opti.stats()["success"], (type(solver).__name__, gain))
                self.assertTrue(np.isfinite(q).all())
                self.assertTrue(np.all(q >= solver.reduced_robot.model.lowerPositionLimit))
                self.assertTrue(np.all(q <= solver.reduced_robot.model.upperPositionLimit))
                data = solver.reduced_robot.model.createData()
                pin.framesForwardKinematics(solver.reduced_robot.model, data, q)
                reaches.append(np.linalg.norm(
                    data.oMf[solver.L_hand_id].translation - solver.left_shoulder_origin
                ))
            self.assertTrue(all(a < b for a, b in zip(reaches, reaches[1:])),
                            (type(solver).__name__, reaches))

    def test_h1_ik_keeps_commanded_limits_and_drops_failed_iterations(self):
        ik = H1_ArmIK()
        model = ik.reduced_robot.model
        from teleop.robot_control.h1_joint_limits import H1_ARM_POSITION_LIMITS
        np.testing.assert_array_equal(np.column_stack((model.lowerPositionLimit, model.upperPositionLimit)),
                                      H1_ARM_POSITION_LIMITS)
        left, right = self.wrist_targets()
        measured = np.zeros(8)
        with patch.object(ik.opti, "solve", side_effect=RuntimeError("failed iteration")):
            q, tau = ik.solve_ik(left, right, measured)
        np.testing.assert_array_equal(q, measured)
        np.testing.assert_array_equal(tau, measured)
        self.assertFalse(ik.smooth_filter._data_queue)
        with patch.object(ik.opti, "solve"), \
             patch.object(ik.opti, "value", return_value=model.upperPositionLimit + 1e-8):
            q, tau = ik.solve_ik(left, right, measured)
        np.testing.assert_array_equal(q, model.upperPositionLimit)
        self.assertTrue(np.isfinite(tau).all())

    def test_invalid_gains_are_rejected_for_both_variants(self):
        for solver_type in (H1_ArmIK, H1_2_ArmIK):
            for gain in (0.0, -1.0, np.inf, np.nan):
                with self.subTest(solver=solver_type.__name__, gain=gain):
                    with self.assertRaises(ValueError):
                        solver_type(reach_gain=gain)


if __name__ == "__main__":
    unittest.main()
