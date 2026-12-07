import unittest
from pathlib import Path
from PyQt5 import QtWidgets
from cortex_perception.app import Window
from cortex_perception.project import Project
from cortex_perception.timeline import BagInfo, Timeline

app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class NavigationTests(unittest.TestCase):
    def test_project_tree_lists_recordings_and_topics(self):
        window=Window()
        self.addCleanup(window.close)
        window.project=Project('Survey',['/data/run.mcap'])
        window.project_path=Path('/tmp/survey.cortex.json')
        window.timeline=Timeline([BagInfo('/data/run.mcap',100,200,{'/camera':'sensor_msgs/msg/CompressedImage','/lidar':'sensor_msgs/msg/PointCloud2'})])
        window.refresh_topics()
        tree=window.project_tree
        self.assertEqual(tree.topLevelItem(0).text(0),'Survey')
        root=tree.topLevelItem(0)
        self.assertIn('run.mcap',root.child(0).child(0).text(0))
        self.assertEqual(root.child(1).childCount(),2)
        file_menu=next(a.menu() for a in window.menuBar().actions() if a.text()=='File')
        self.assertIn('New Project…',[a.text() for a in file_menu.actions()])
        window.project=None;window.close()
