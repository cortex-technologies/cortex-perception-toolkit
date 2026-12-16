import unittest
from PyQt5 import QtCore, QtWidgets
from cortex_perception.app import Window

if QtWidgets.QApplication.instance() is None:
    QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class WelcomeTests(unittest.TestCase):
    def test_welcome_is_default_and_bag_viewer_opens(self):
        window=Window();self.addCleanup(window.close)
        self.assertIs(window.workspace_stack.currentWidget(),window.welcome_page)
        self.assertTrue(window.bag_viewer_launch.isEnabled())
        window.bag_viewer_launch.click()
        self.assertIs(window.workspace_stack.currentWidget(),window.bag_page)
        window.home_action.trigger()
        self.assertIs(window.workspace_stack.currentWidget(),window.welcome_page)
    def test_future_workspaces_are_honestly_labeled(self):
        window=Window();self.addCleanup(window.close)
        self.assertTrue(window.camera_calibration_launch.isEnabled())
        window.camera_calibration_launch.click()
        self.assertIs(window.workspace_stack.currentWidget(), window.camera_page)
        self.assertTrue(window.lidar_calibration_launch.isEnabled())
        window.lidar_calibration_launch.click()
        self.assertIs(window.workspace_stack.currentWidget(), window.lidar_camera_page)
