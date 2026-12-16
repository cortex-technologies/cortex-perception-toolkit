import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from PyQt5 import QtCore,QtWidgets
from cortex_perception.app import Window

if QtWidgets.QApplication.instance() is None:QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class ProjectExplorerTests(unittest.TestCase):
    def test_scaffold_has_file_explorer_and_viewer_has_bag_sequence(self):
        with tempfile.TemporaryDirectory() as d:
            settings=QtCore.QSettings(str(Path(d)/'settings.ini'),QtCore.QSettings.IniFormat)
            w=Window(settings=settings);self.addCleanup(w.close);w.show();app.processEvents()
            self.assertFalse(w.sidebar.isVisible())
            with patch.object(QtWidgets.QFileDialog,'getSaveFileName',return_value=(str(Path(d)/'Survey.cortex.json'),'')):w.new_project()
            self.assertEqual(w.project_path,Path(d)/'Survey'/'Survey.cortex.json')
            self.assertTrue(w.sidebar.isVisible());self.assertIsInstance(w.project_tree,QtWidgets.QTreeView)
            self.assertTrue(w.file_model.isReadOnly());self.assertEqual(Path(w.file_model.rootPath()),w.project_path.parent)
            self.assertTrue(w.bag_page.isAncestorOf(w.bag_tree));self.assertFalse(w.sidebar.isAncestorOf(w.bag_tree))
            for folder in ('bags','camera_calibration','images','pointclouds'):self.assertTrue((w.project_path.parent/folder).is_dir())
            w.close()

    def test_legacy_project_opens_in_place_without_scaffolding(self):
        from cortex_perception.project import Project,save_project
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d);legacy=folder/'legacy.cortex.json';save_project(legacy,Project('Legacy'))
            settings=QtCore.QSettings(str(folder/'settings.ini'),QtCore.QSettings.IniFormat)
            w=Window(str(legacy),settings);self.addCleanup(w.close)
            self.assertEqual(w.project_path,legacy);self.assertEqual(Path(w.file_model.rootPath()),folder)
            self.assertFalse((folder/'bags').exists());self.assertFalse((folder/'legacy').exists());w.close()

    def test_sidebars_are_on_correct_sides_and_arrows_toggle(self):
        from cortex_perception.project import create_project_scaffold
        with tempfile.TemporaryDirectory() as d:
            path=create_project_scaffold(Path(d)/'Project.cortex.json');settings=QtCore.QSettings(str(Path(d)/'settings.ini'),QtCore.QSettings.IniFormat)
            w=Window(str(path),settings);self.addCleanup(w.close);w.show();w.show_bag_viewer();app.processEvents()
            self.assertEqual(w.sidebar_splitter.count(),2);self.assertEqual(w.bag_splitter.count(),2)
            self.assertIs(w.bag_splitter.widget(1),w.bag_nav)
            self.assertTrue(w.bag_nav.isVisible());w.bag_toggle.click();app.processEvents();self.assertFalse(w.bag_nav.isVisible());self.assertTrue(w.bag_toggle.isVisible());w.bag_toggle.click();app.processEvents();self.assertTrue(w.bag_nav.isVisible())
            w.sidebar_action.setChecked(True);app.processEvents();self.assertTrue(w.sidebar.isVisible());w.project_toggle.click();app.processEvents();self.assertFalse(w.sidebar.isVisible());self.assertTrue(w.project_toggle.isVisible());w.project_toggle.click();app.processEvents();self.assertTrue(w.sidebar.isVisible());w.close()

    def test_delete_file_and_directory_use_trash_and_can_be_cancelled(self):
        from cortex_perception.project import create_project_scaffold
        with tempfile.TemporaryDirectory() as d:
            project=create_project_scaffold(Path(d)/'Survey.cortex.json')
            w=Window(str(project),QtCore.QSettings(str(Path(d)/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            target=project.parent/'images'/'example.jpg';target.write_text('data')
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.No), patch.object(QtCore.QFile,'moveToTrash') as trash:
                w.delete_project_path(target);trash.assert_not_called();self.assertTrue(target.exists())
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.Yes), patch.object(QtCore.QFile,'moveToTrash',return_value=(True,'trash')) as trash:
                w.delete_project_path(target);trash.assert_called_once_with(str(target))
                w.delete_project_path(project.parent/'images');self.assertEqual(trash.call_count,2)

    def test_refuses_paths_outside_project_and_symlinked_directories(self):
        from cortex_perception.project import create_project_scaffold
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);project=create_project_scaffold(base/'Survey.cortex.json');outside=base/'outside';outside.mkdir();file=outside/'data';file.touch();(project.parent/'shortcut').symlink_to(outside,target_is_directory=True)
            w=Window(str(project),QtCore.QSettings(str(base/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            with patch.object(QtWidgets.QMessageBox,'warning'),patch.object(QtCore.QFile,'moveToTrash') as trash:
                w.delete_project_path(file);w.delete_project_path(project.parent/'shortcut'/'data');trash.assert_not_called()

    def test_deleting_bag_content_unlinks_bag_from_project(self):
        from cortex_perception.project import create_project_scaffold
        from cortex_perception.timeline import BagInfo,SequenceTimeline
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);project=create_project_scaffold(root/'Survey.cortex.json');bag=project.parent/'bags'/'recording';bag.mkdir();chunk=bag/'data.mcap';chunk.touch()
            w=Window(str(project),QtCore.QSettings(str(root/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            info=BagInfo(str(bag),0,1,{ });w.project.bags=[str(bag)];w.bag_infos={str(bag):info};w.timeline=SequenceTimeline([info])
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.Yes),patch.object(QtCore.QFile,'moveToTrash',return_value=(True,'trash')):
                w.delete_project_path(chunk)
            self.assertEqual(w.project.bags,[]);self.assertIsNone(w.timeline)

    def test_deleting_project_file_closes_project(self):
        from cortex_perception.project import create_project_scaffold
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);project=create_project_scaffold(root/'Survey.cortex.json');w=Window(str(project),QtCore.QSettings(str(root/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.Yes),patch.object(QtCore.QFile,'moveToTrash',return_value=(True,'trash')):w.delete_project_path(project)
            self.assertIsNone(w.project);self.assertIsNone(w.project_path);self.assertIs(w.workspace_stack.currentWidget(),w.welcome_page)

    def test_open_in_file_explorer_uses_folder_or_parent(self):
        from cortex_perception.project import create_project_scaffold
        from PyQt5 import QtGui
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);project=create_project_scaffold(root/'Survey.cortex.json');folder=project.parent/'images';file=folder/'photo.png';file.touch()
            w=Window(str(project),QtCore.QSettings(str(root/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            with patch.object(QtGui.QDesktopServices,'openUrl',return_value=True) as opener:
                w.open_project_item_in_file_explorer(folder);w.open_project_item_in_file_explorer(file)
                self.assertEqual([call.args[0].toLocalFile() for call in opener.call_args_list],[str(folder),str(folder)])

    def test_open_in_file_explorer_reports_failure(self):
        from cortex_perception.project import create_project_scaffold
        from PyQt5 import QtGui
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);project=create_project_scaffold(root/'Survey.cortex.json');w=Window(str(project),QtCore.QSettings(str(root/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            with patch.object(QtGui.QDesktopServices,'openUrl',return_value=False),patch.object(QtWidgets.QMessageBox,'warning') as warning:
                w.open_project_item_in_file_explorer(project);warning.assert_called_once()
