import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from PyQt5 import QtCore, QtWidgets
from cortex_perception.app import Window
from cortex_perception.project import create_project_scaffold, load_project, save_project
from cortex_perception.timeline import BagInfo

if QtWidgets.QApplication.instance() is None:
    QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

TOPICS={'/camera':'sensor_msgs/msg/CompressedImage','/lidar':'sensor_msgs/msg/PointCloud2'}

class CloseProjectTests(unittest.TestCase):
    def setUp(self):
        folder=tempfile.TemporaryDirectory();self.addCleanup(folder.cleanup);self.folder=Path(folder.name)
        self.settings=QtCore.QSettings(str(self.folder/'settings.ini'),QtCore.QSettings.IniFormat)
        self.path=create_project_scaffold(self.folder/'Survey.cortex.json')
        project=load_project(self.path);project.bags=[str(self.folder/'run.mcap')];save_project(self.path,project)
        inspect=patch('cortex_perception.app.inspect_bag',lambda path:BagInfo(path,0,10_000_000_000,TOPICS));inspect.start();self.addCleanup(inspect.stop)
        self.window=Window(settings=self.settings);self.addCleanup(self.window.close)
        self.window.schedule=lambda:None

    def test_action_sits_in_the_file_menu_and_needs_an_open_project(self):
        menu=next(a.menu() for a in self.window.menuBar().actions() if a.text()=='File')
        action=next(a for a in menu.actions() if a.text()=='Close project')
        self.assertFalse(action.isEnabled());self.window.open_project_path(self.path);self.assertTrue(action.isEnabled())
        action.trigger();self.assertIsNone(self.window.project);self.assertFalse(action.isEnabled())

    def test_closing_saves_the_position_and_clears_every_panel(self):
        w=self.window;w.show();w.open_project_path(self.path);w.show_lidar_camera_calibration();w.show_camera_calibration();w.show_bag_viewer()
        w.lidar_camera_page.status.setText('Old project message');w.cursor=4_000_000_000;w.show_cursor();w.toggle_play();w.close_project();app.processEvents()
        self.assertEqual(load_project(self.path).cursor_ns,4_000_000_000);self.assertEqual(load_project(self.path).bags,[str(self.folder/'run.mcap')])
        self.assertIsNone(w.project);self.assertIsNone(w.project_path);self.assertIsNone(w.timeline);self.assertFalse(w.timer.isActive())
        self.assertIs(w.workspace_stack.currentWidget(),w.welcome_page);self.assertEqual(w.windowTitle(),'Cortex Perception')
        self.assertTrue(w.welcome_new.isVisible());self.assertTrue(w.welcome_open.isVisible());self.assertFalse(w.sidebar.isVisible());self.assertFalse(w.project_toggle.isVisible())
        self.assertEqual(w.bag_tree.topLevelItem(0).text(0),'No project open');self.assertEqual(w.slider.value(),0);self.assertEqual(w.time_label.text(),'00:00.000')
        for combo in (w.image_topic,w.cloud_topic,w.camera_page.topic,w.lidar_camera_page.camera,w.lidar_camera_page.cloud):self.assertEqual(combo.currentText(),'')
        self.assertEqual(w.lidar_camera_page.slider.value(),0);self.assertEqual(w.lidar_camera_page.time.text(),'00:00.000');self.assertIn('Add recordings',w.lidar_camera_page.status.toolTip() or w.lidar_camera_page.status.text())
        self.assertEqual(w.recent_paths(),[str(self.path.resolve())])

    def test_panels_open_without_a_project_and_the_project_can_be_reopened(self):
        w=self.window;w.open_project_path(self.path);w.cursor=4_000_000_000;w.close_project()
        w.show_bag_viewer();w.show_camera_calibration();w.show_lidar_camera_calibration();w.show_welcome()
        w.recent_buttons[0].click();self.assertEqual(w.project.name,'Survey');self.assertEqual(w.cursor,4_000_000_000);self.assertTrue(w.close_project_action.isEnabled())

    def test_running_work_blocks_closing(self):
        w=self.window;w.open_project_path(self.path)
        for page in (w.camera_page,w.lidar_camera_page):
            page.worker=SimpleNamespace(isRunning=lambda:True)
            with patch.object(QtWidgets.QMessageBox,'information') as message:w.close_project()
            page.worker=None;message.assert_called_once();self.assertIsNotNone(w.project)

    def test_failed_save_asks_before_closing(self):
        w=self.window;w.open_project_path(self.path)
        with patch('cortex_perception.app.save_project',side_effect=OSError('drive gone')):
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.No):w.close_project()
            self.assertIsNotNone(w.project)
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.Yes):w.close_project()
        self.assertIsNone(w.project)
