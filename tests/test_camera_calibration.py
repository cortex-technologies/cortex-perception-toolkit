import tempfile
import unittest
from pathlib import Path
from cortex_perception.camera_calibration import Board, analyze, save_dataset, load_dataset
import numpy as np

class CameraCalibrationTests(unittest.TestCase):
    def test_board_validation(self):
        with self.assertRaises(ValueError): Board('charuco', 10, 7, .04, .05)
        with self.assertRaises(ValueError): Board('checkerboard', 1, 6, .04, .015)

    def test_empty_image_and_decisions_roundtrip(self):
        board = Board('checkerboard', 9, 6, .04, .015)
        frame = analyze(np.zeros((100, 100, 3), dtype=np.uint8), board)
        self.assertFalse(frame['detected'])
        frame.update(filename='image.jpg', decision='reject', timestamp_ns=123)
        with tempfile.TemporaryDirectory() as directory:
            manifest = {'board': board.to_dict(), 'frames': [frame]}
            save_dataset(Path(directory), manifest)
            self.assertEqual(load_dataset(Path(directory)), manifest)

    def test_calibration_exports_ros_yaml_from_varied_views(self):
        import cv2
        import yaml
        from cortex_perception.camera_calibration import calibrate
        board=Board('checkerboard',9,6,.04,.015)
        obj=np.zeros((54,3),np.float32);obj[:,:2]=np.mgrid[0:9,0:6].T.reshape(-1,2)*.04
        K=np.array([[800.,0,640],[0,810,360],[0,0,1.]])
        frames=[]
        for i in range(15):
            r=np.array([.04*(i%5-2),.05*(i//5-1),.02*i]);t=np.array([-.15+.02*(i%4),-.1+.02*(i%3),1.+.04*(i%5)])
            pts,_=cv2.projectPoints(obj,r,t,K,np.zeros(5))
            frames.append({'filename':f'{i}.jpg','decision':'keep','detected':True,'corners':pts.reshape(-1,2).tolist(),'ids':[]})
        with tempfile.TemporaryDirectory() as directory:
            save_dataset(directory,{'board':board.to_dict(),'image_size':[1280,720],'frames':frames})
            result=calibrate(directory)
            ros=yaml.safe_load((Path(directory)/'camera_intrinsics.yaml').read_text())
            self.assertEqual(result['train_count'],12)
            self.assertEqual(result['holdout_count'],3)
            self.assertLess(result['train_rms_px'],.01)
            self.assertAlmostEqual(ros['camera_matrix']['data'][0],800,delta=2)
