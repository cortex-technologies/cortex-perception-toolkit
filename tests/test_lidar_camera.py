import unittest
import numpy as np
from cortex_perception.lidar_camera import PLANE_SIZE_LIMIT, camera_board_pose, oversized_plane, pattern_size, solve_reviews
from cortex_perception.camera_calibration import Board

class LidarCameraTests(unittest.TestCase):
    def test_invalid_observations_cannot_calibrate(self):
        with self.assertRaises(ValueError): solve_reviews([])
    def test_plane_solver_recovers_known_translation(self):
        normals=np.eye(3); translation=np.array([.3,-.2,.5])
        rows=[]
        for n in normals:
            c=n*2
            rows.append({'decision':'keep','camera_normal':n.tolist(),'camera_center':(c+translation).tolist(),'plane':{'normal':n.tolist(),'center':c.tolist()}})
        result=solve_reviews(rows)
        np.testing.assert_allclose(result['rotation'],np.eye(3),atol=1e-10)
        np.testing.assert_allclose(result['translation_m'],translation,atol=1e-10)
    def test_pose_rejects_missing_board(self):
        with self.assertRaisesRegex(ValueError, 'not detected'):
            camera_board_pose(np.zeros((100,100,3),dtype=np.uint8),Board('checkerboard',9,6,.04,.015),np.eye(3),np.zeros(5))

class PlaneSizeTests(unittest.TestCase):
    def test_defaults_for_both_targets_and_dict_input(self):
        for board in (Board('checkerboard',9,6,.04,.015),Board('charuco',10,7,.04,.015)):
            np.testing.assert_allclose(pattern_size(board),(.4,.28));np.testing.assert_allclose(pattern_size(board.to_dict()),(.4,.28))
    def test_checkerboard_counts_inner_corners_and_charuco_counts_squares(self):
        np.testing.assert_allclose(pattern_size(Board('checkerboard',7,4,.05,.02)),(.4,.25))
        np.testing.assert_allclose(pattern_size(Board('charuco',7,4,.05,.02)),(.35,.2))
    def test_limit_allows_an_a2_sheet_and_rejects_a_plane_beyond_it(self):
        board=Board('checkerboard',9,6,.04,.015)
        for extent in ((.594,.42),(.42,.594),(.49,.38),(.4,.28)):self.assertFalse(oversized_plane(extent,board))
        for extent in ((1.60,.74),(.71,.28),(.6,.55),(1.6,.28)):self.assertTrue(oversized_plane(extent,board))
        self.assertEqual(PLANE_SIZE_LIMIT,1.75)
    def test_extent_accepts_lists_arrays_and_returns_a_plain_bool(self):
        board=Board('checkerboard',9,6,.04,.015).to_dict()
        self.assertFalse(oversized_plane([.594,.42],board));self.assertTrue(oversized_plane(np.array([1.6,.74]),board));self.assertIsInstance(oversized_plane(np.array([1.6,.74]),board),bool)
