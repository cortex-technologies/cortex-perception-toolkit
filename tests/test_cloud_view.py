import unittest
import numpy as np
from cortex_perception.cloud_view import CloudView, display_colors, ramp_colors
from PyQt5 import QtCore, QtWidgets

if QtWidgets.QApplication.instance() is None:
    QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class CloudColorTests(unittest.TestCase):
    def test_brightness_rises_with_value(self):
        colors=ramp_colors(np.linspace(0,1,50));luma=colors[:,:3]@[.2126,.7152,.0722]
        self.assertTrue((np.diff(luma)>0).all());self.assertTrue((colors[:,3]==1).all())
    def test_modes(self):
        xyz=np.array([[0,0,0],[0,0,5]],np.float32);grey=np.ones((2,4),np.float32);grey[:,:3]=[[1],[.15]]
        np.testing.assert_array_equal(display_colors(xyz,grey,'Gray'),grey)
        self.assertGreater(display_colors(xyz,grey,'Intensity')[0,1],display_colors(xyz,grey,'Intensity')[1,1])
        self.assertLess(display_colors(xyz,grey,'Height')[0,1],display_colors(xyz,grey,'Height')[1,1])
        self.assertEqual(display_colors(np.empty((0,3)),np.empty((0,4)),'Height').shape,(0,4))
    def test_cleared_cloud_keeps_per_point_colors(self):
        view=CloudView();view.set_cloud(np.zeros((2,3),np.float32),np.ones((2,4),np.float32));view.clear_cloud()
        self.assertEqual(np.shape(view.scatter.pos),(0,3));self.assertEqual(np.shape(view.scatter.color),(0,4))
