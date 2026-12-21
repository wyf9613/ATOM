"""Regression checks for the three pinned design inputs, not simulator trials."""
import unittest
from level_clearance import evaluate


class LevelReview(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.review=evaluate()
        cls.rows=cls.review['cases']

    def test_camera_reference(self):
        self.assertAlmostEqual(self.review['camera_face'],162.05)
        self.assertAlmostEqual(self.review['collision_face'],162.55)
        self.assertAlmostEqual(self.review['tip'],220,places=4)
        self.assertAlmostEqual(self.review['jaw_midpoint_x'],-1.8403,places=4)

    def test_separate_rack_identities(self):
        for k,ids,depth in [('gazebo4',[0,1,2,3],99.5),
                            ('small',[0,1,2,3,4],39),('large',[5,6,7,8,9],39)]:
            self.assertEqual(self.rows[k]['rack']['ids'],ids)
            self.assertEqual(self.rows[k]['rack']['depth'],depth)

    def test_view_bounds(self):
        for k,bound,feed in [('gazebo4',155.88,291.55),('small',138.56,231.05),('large',138.56,231.05)]:
            view=self.rows[k]['ideal_camera']
            self.assertAlmostEqual(view['centered_target_and_neighbor_min'],bound,places=2)
            self.assertAlmostEqual(view['remaining_from_lens_240'],feed)
        self.assertGreater(self.rows['small']['ideal_camera']['centered_full_array_min'],240)

    def test_rearward_alone(self):
        row=self.rows['gazebo4']
        self.assertAlmostEqual(row['retreat']['0']['face_to_tag'],-51.55)
        self.assertAlmostEqual(row['retreat']['60']['box_to_tag'],7.95)
        self.assertAlmostEqual(row['rail_clearance']['base'],-15,places=4)
        self.assertAlmostEqual(row['rail_clearance']['camera_bracket'],-25,places=4)

    def test_small_center(self):
        row=self.rows['small']
        self.assertAlmostEqual(row['retreat']['0']['box_to_tag'],8.45)
        self.assertAlmostEqual(row['finger_to_guide_projection'],3.95,places=4)
        self.assertIsNone(row['guide_point_x_height_depth'])
        self.assertAlmostEqual((row['rack']['opening']-row['rack']['diameter'])/2,.3)

    def test_large_guide(self):
        row=self.rows['large']
        x,h,d=row['guide_point_x_height_depth']
        self.assertTrue(12.8<abs(x)<30 and 71.5<h<74.5 and 3<d<75)
        self.assertAlmostEqual(row['finger_to_guide_projection'],-11.05,places=4)
        self.assertAlmostEqual(row['camera_drop_sensitivity']['15']['finger_to_guide'],3.95,places=4)

    def test_outer_positions(self):
        for name in ('small','large'):
            hits=self.rows[name]['end_points_x_height_from_outer_edge']
            self.assertEqual({x for x,h,d in hits},{-38.5,38.5})
            self.assertTrue(all(40<h<self.rows[name]['rack']['guide_top']+8 and 0<d<21.8
                                for x,h,d in hits))
        self.assertGreater(self.rows['small']['centered_edge_trial']['outside_to_end'],3)


if __name__=='__main__':
    unittest.main()
