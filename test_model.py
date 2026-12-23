import unittest
from unittest.mock import patch

import numpy as np
from sumo_model import MiniSumoEnv


class MotionTests(unittest.TestCase):
    def setUp(self):
        with patch.object(MiniSumoEnv, "cargar_configuracion"):
            self.env = MiniSumoEnv()
        self.env.reset()
        self.env.robot_pos = np.array([0.0, 0.0])
        self.env.robot_theta = 0
        self.env.rival_pos = np.array([-0.2, 0.0])
        self.env.rival_es_bot = False

    def test_forward(self):
        self.env.step([1, 1])
        self.assertGreater(self.env.robot_pos[0], 0)
        self.assertAlmostEqual(self.env.robot_pos[1], 0)

    def test_turn_in_place(self):
        self.env.step([-1, 1])
        self.assertGreater(self.env.robot_theta, 0)
        np.testing.assert_allclose(self.env.robot_pos, [0, 0])

    def test_zero_power(self):
        self.env.porcentaje_vel = 0
        self.env.step([1, 1])
        np.testing.assert_allclose(self.env.robot_pos, [0, 0])

    def test_ring_edge(self):
        self.env.robot_pos[0] = self.env.radio_dohyo_total
        self.assertFalse(self.env.step([0, 0])[2])
        _, reward, done, _, info = self.env.step([1, 1])
        self.assertTrue(done and info["out_robot"])
        self.assertLess(reward, 0)

    def test_opponent_out(self):
        self.env.rival_pos[0] = 0.40
        _, reward, done, _, info = self.env.step([0, 0])
        self.assertTrue(done and info["out_rival"])
        self.assertGreater(reward, 0)

    def test_reset(self):
        self.env.step([1, 1])
        self.env.reset()
        self.assertEqual(self.env.omega_izq, 0)
        self.assertEqual(self.env.traza_posiciones, [])
        self.assertLess(np.linalg.norm(self.env.robot_pos), self.env.radio_dohyo_total)


if __name__ == "__main__":
    unittest.main()
