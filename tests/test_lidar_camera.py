import unittest
import numpy as np
from cortex_perception.lidar_camera import camera_board_pose, solve_reviews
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
