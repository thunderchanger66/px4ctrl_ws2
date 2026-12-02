#!/usr/bin/env python3
"""Check the opt-in launch capability contract without starting flight nodes."""
from pathlib import Path
import runpy
import unittest

ROOT = Path(__file__).resolve().parents[1]
launch = runpy.run_path(str(ROOT / 'src/controller/launch/bringup.launch.py'))
checked_envelope = launch['checked_envelope']
load = launch['read_params']
CONTROLLER = ROOT / 'src/controller/config/px4ctrl_gra_mid360.yaml'
PLANNER = ROOT / 'src/controller/config/ego_mid360.yaml'
ADAPTER = {'max_reference_acceleration_mps2': 1.8, 'max_reference_jerk_mps3': 5.0}


class Capability(unittest.TestCase):
    def setUp(self):
        self.controller = load(CONTROLLER, 'px4ctrl')
        self.planner = load(PLANNER, 'drone_0_ego_planner_node')

    def test_uses_controller_calibration(self):
        self.assertAlmostEqual(checked_envelope(self.controller, self.planner, ADAPTER)
                               ['feasibility/hover_thrust'], 0.864)

    def test_rejects_conflicts(self):
        for key, value in [('manager/max_vel', 3.0), ('manager/max_acc', 2.0),
                           ('manager/max_jerk', 6.0), ('feasibility/tilt_plan_deg', 40),
                           ('feasibility/thrust_reserve_mps2', 2.0), ('manager/max_vel', float('nan'))]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                checked_envelope(self.controller, {**self.planner, key: value}, ADAPTER)

if __name__ == '__main__':
    unittest.main()
