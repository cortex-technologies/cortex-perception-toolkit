import unittest
from pathlib import Path
from PyQt5 import QtCore, QtWidgets
from cortex_perception.app import Window
from cortex_perception.project import Project
from cortex_perception.timeline import BagInfo, Timeline

if QtWidgets.QApplication.instance() is None:
    QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class NavigationTests(unittest.TestCase):
    def test_bag_dialogs_start_in_current_project_directory(self):
        import tempfile
        from unittest.mock import patch
        with tempfile.TemporaryDirectory() as d:
            window=Window();self.addCleanup(window.close)
            window.project=Project('Survey');window.project_path=Path(d)/'survey.cortex.json'
            with patch.object(QtWidgets.QFileDialog,'getExistingDirectory',return_value='') as folder_dialog:
                window.add_directory()
                self.assertEqual(folder_dialog.call_args.args[2:3],(d,))
            with patch.object(QtWidgets.QFileDialog,'getOpenFileNames',return_value=([],'')) as file_dialog:
                window.add_files()
                self.assertEqual(file_dialog.call_args.args[2],d)

    def test_project_tree_lists_recordings_and_topics(self):
        window=Window()
        self.addCleanup(window.close)
        window.project=Project('Survey',['/data/run.mcap'])
        window.project_path=Path('/tmp/survey.cortex.json')
        window.timeline=Timeline([BagInfo('/data/run.mcap',100,200,{'/camera':'sensor_msgs/msg/CompressedImage','/lidar':'sensor_msgs/msg/PointCloud2'})])
        window.refresh_topics()
        tree=window.bag_tree
        self.assertEqual(tree.topLevelItem(0).text(0),'Survey')
        root=tree.topLevelItem(0)
        self.assertIn('run.mcap',root.child(0).child(0).text(0))
        self.assertEqual(root.child(1).childCount(),2)
        file_menu=next(a.menu() for a in window.menuBar().actions() if a.text()=='File')
        self.assertIn('New project…',[a.text() for a in file_menu.actions()])
        window.project=None;window.close()

    def test_many_recordings_scroll_reorder_remove_and_hide(self):
        import tempfile
        from cortex_perception.timeline import SequenceTimeline
        from cortex_perception.project import load_project
        with tempfile.TemporaryDirectory() as d:
            window=Window();self.addCleanup(window.close)
            paths=[str(Path(d)/f'chunk_{i:03}.mcap') for i in range(120)]
            for path in paths:Path(path).touch()
            window.project=Project('Large',paths.copy());window.project_path=Path(d)/'project.cortex.json'
            window.bag_infos={p:BagInfo(p,1000+i*100,1090+i*100,{}) for i,p in enumerate(paths)}
            window.timeline=SequenceTimeline([window.bag_infos[p] for p in paths]);window.cursor=window.timeline.position_of(paths[50],6050);window.schedule=lambda:None
            window.refresh_topics();window.show_bag_viewer();window.sidebar_action.setEnabled(True);window.sidebar_action.setChecked(True);window.resize(1000,700);window.show();app.processEvents()
            self.assertGreater(window.bag_tree.verticalScrollBar().maximum(),0)
            self.assertTrue(window.bag_tree.hasAutoScroll())
            window.select_bag_in_tree(paths[100]);self.assertEqual(window.selected_bag(),paths[100]);self.assertGreater(window.bag_tree.verticalScrollBar().value(),0)
            before=window.timeline.resolve(window.cursor)
            window.move_selected(-1);self.assertEqual(window.project.bags[99],paths[100]);self.assertEqual(window.timeline.resolve(window.cursor),before)
            window.reorder_drop(paths[100],paths[5],False);self.assertEqual(window.project.bags[5],paths[100]);self.assertEqual(load_project(window.project_path).bags[5],paths[100])
            window.select_bag_in_tree(paths[100]);window.remove_selected();self.assertTrue(Path(paths[100]).exists());self.assertNotIn(paths[100],load_project(window.project_path).bags)
            self.assertTrue(window.sidebar.isVisible());window.sidebar_action.setChecked(False);app.processEvents();self.assertFalse(window.sidebar.isVisible());window.sidebar_action.setChecked(True);app.processEvents();self.assertTrue(window.sidebar.isVisible())
            window.sidebar_splitter.setSizes([360,640]);app.processEvents();self.assertGreater(window.sidebar.width(),200)
            window.close()

    def test_drag_drop_reorders_recordings(self):
        import tempfile
        from PyQt5 import QtCore, QtGui
        from cortex_perception.timeline import SequenceTimeline
        with tempfile.TemporaryDirectory() as d:
            window=Window();self.addCleanup(window.close)
            paths=[str(Path(d)/f'{i}.mcap') for i in range(3)]
            window.project=Project('Drag',paths.copy());window.project_path=Path(d)/'drag.cortex.json'
            window.bag_infos={p:BagInfo(p,100*i,100*i+90,{}) for i,p in enumerate(paths)}
            window.timeline=SequenceTimeline([window.bag_infos[p] for p in paths]);window.cursor=0;window.schedule=lambda:None
            window.refresh_topics();window.show_bag_viewer();window.show();app.processEvents()
            parent=window.bag_tree.topLevelItem(0).child(0);source=parent.child(2);target=parent.child(0)
            window.bag_tree.setCurrentItem(source);rect=window.bag_tree.visualItemRect(target);point=QtCore.QPointF(rect.center().x(),rect.top()+1)
            event=QtGui.QDropEvent(point,QtCore.Qt.MoveAction,QtCore.QMimeData(),QtCore.Qt.LeftButton,QtCore.Qt.NoModifier)
            window.bag_tree.dropEvent(event)
            self.assertEqual(window.project.bags,[paths[2],paths[0],paths[1]])
            window.close()

    def test_sidebar_uses_native_splitter_without_float_controls(self):
        window=Window();self.addCleanup(window.close);window.sidebar_action.setEnabled(True);window.sidebar_action.setChecked(True);window.resize(1200,800);window.show();app.processEvents()
        self.assertIsInstance(window.sidebar_splitter,QtWidgets.QSplitter)
        self.assertTrue(window.sidebar_splitter.handle(1).isVisible())
        self.assertGreaterEqual(window.sidebar_splitter.handleWidth(),8)
        from PyQt5 import QtGui
        handle=window.sidebar_splitter.handle(1);before=window.sidebar.width();p=handle.rect().center();g=handle.mapToGlobal(p)
        for kind,local,global_pos,button,buttons in [(QtCore.QEvent.MouseButtonPress,p,g,QtCore.Qt.LeftButton,QtCore.Qt.LeftButton),(QtCore.QEvent.MouseMove,p+QtCore.QPoint(70,0),g+QtCore.QPoint(70,0),QtCore.Qt.NoButton,QtCore.Qt.LeftButton),(QtCore.QEvent.MouseButtonRelease,p+QtCore.QPoint(70,0),g+QtCore.QPoint(70,0),QtCore.Qt.LeftButton,QtCore.Qt.NoButton)]:
            QtWidgets.QApplication.sendEvent(handle,QtGui.QMouseEvent(kind,QtCore.QPointF(local),QtCore.QPointF(global_pos),button,buttons,QtCore.Qt.NoModifier));app.processEvents()
        self.assertEqual(handle.cursor().shape(),QtCore.Qt.SplitHCursor)
        self.assertGreater(window.sidebar.width(),before)
        view_menu=next(a.menu() for a in window.menuBar().actions() if a.text()=='View')
        self.assertEqual([a.text() for a in view_menu.actions()],['Project files','Project home'])
        self.assertFalse(hasattr(window,'project_dock'))
        window.sidebar_action.setChecked(False);app.processEvents();self.assertFalse(window.sidebar.isVisible())
        window.sidebar_action.setChecked(True);app.processEvents();self.assertTrue(window.sidebar.isVisible())
