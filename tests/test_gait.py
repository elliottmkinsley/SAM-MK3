"""Check the leg geometry and one complete gait without opening a serial port."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "GUI"))
from gait_engine import TrotGaitEngine
from leg_model import LegModel
from servo_horns import read_dxf_geometry_2d


class GaitTest(unittest.TestCase):
    def test_reference_geometry(self):
        model = LegModel.load_default()
        self.assertEqual(model.dxf_path.name, "Leg_Kinematics.dxf")
        lines, *_ = read_dxf_geometry_2d(model.dxf_path)
        self.assertEqual(len(lines), 10)
        np.testing.assert_allclose(model.neutral_flp(), [-30.06885, -144.98098], atol=1e-4)

    def test_diagonal_pairs(self):
        engine = TrotGaitEngine(LegModel.load_default())
        frames = []
        for sample in range(8):
            frame, commands = engine.sample(sample * engine.params.cycle_s / 8)
            self.assertEqual(len(frame), 8)
            self.assertTrue(all(0 <= value <= 180 for value in frame))
            np.testing.assert_allclose(commands["FL"], commands["BR"])
            np.testing.assert_allclose(commands["FR"], commands["BL"])
            frames.append(frame)
        self.assertEqual(len(set(map(tuple, frames))), 8)
        self.assertEqual(frames[0][0:2], frames[4][4:6])
        self.assertEqual(frames[0][2:4], frames[4][6:8])


if __name__ == "__main__":
    unittest.main()
