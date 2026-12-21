"""Synthetic projections test math only. No motion or hardware interface."""
import math
import unittest

import numpy as np
from optical_check import FOCAL, OFFSET, project

# For a level G1 pointed along base +Y, optical image-down points up in base.
LEVEL = np.array([[0.,1.,0.],[0.,0.,1.],[1.,0.,0.]])


class Projection(unittest.TestCase):
    def test_center(self):
        row = project(-LEVEL@OFFSET,LEVEL,np.array([0.,.54,0.]))
        np.testing.assert_allclose(row['predicted_px'],[0.,0.],atol=1e-10)
        self.assertAlmostEqual(row['tag_above_ray_mm'],0.)

    def test_height_with_image_inverted(self):
        row = project(-LEVEL@OFFSET,LEVEL,np.array([0.,.5,.005]))
        self.assertAlmostEqual(row['height_v_px'],.01*FOCAL)
        self.assertAlmostEqual(row['pitch_v_px'],0.)
        self.assertAlmostEqual(row['tag_above_ray_mm'],5.)

    def test_downward_pitch(self):
        a = math.radians(-4)
        c,s = math.cos(a),math.sin(a)
        r = np.array([[1.,0.,0.],[0.,c,-s],[0.,s,c]])@LEVEL
        row = project(-r@OFFSET,r,np.array([0.,.54,0.]))
        self.assertAlmostEqual(row['pitch_v_px'],-FOCAL*math.tan(a))
        self.assertAlmostEqual(row['tag_above_ray_mm'],-540*math.tan(a))
        self.assertAlmostEqual(row['height_v_px'],0.)

    def test_rolled_lateral(self):
        r = LEVEL@np.array([[0.,-1.,0.],[1.,0.,0.],[0.,0.,1.]])
        row = project(-r@OFFSET,r,np.array([.02,.5,0.]))
        self.assertAlmostEqual(row['lateral_v_px'],.04*FOCAL)
        self.assertAlmostEqual(row['predicted_px'][1],row['lateral_v_px'])

    def test_behind_and_near(self):
        for depth in (-.2,.04):
            with self.assertRaises(ValueError):
                project(-LEVEL@OFFSET,LEVEL,np.array([0.,depth,0.]))


if __name__=='__main__':
    unittest.main()
