import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from PyQt5 import QtCore, QtWidgets
from cortex_perception.app import Window
from cortex_perception.project import Project, save_project

if QtWidgets.QApplication.instance() is None:
    QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class RecentProjectsTests(unittest.TestCase):
    def test_create_open_and_restore_recent_projects(self):
        with tempfile.TemporaryDirectory() as d:
            settings=QtCore.QSettings(str(Path(d)/'settings.ini'),QtCore.QSettings.IniFormat)
            first_selection=Path(d)/'first.cortex.json';first=Path(d)/'first'/'first.cortex.json';second=Path(d)/'second.cortex.json'
            w=Window(settings=settings);self.addCleanup(w.close)
            with patch.object(QtWidgets.QFileDialog,'getSaveFileName',return_value=(str(first_selection),'')):w.new_project()
            save_project(second,Project('Second'));w.open_project_path(second);w.open_project_path(first)
            self.assertEqual(w.recent_paths(),[str(first),str(second)])
            w.close();w2=Window(settings=settings);self.addCleanup(w2.close);w2.refresh_recent_menu()
            actions=w2.recent_menu.actions();self.assertIn('first.cortex.json',actions[0].text());self.assertIn('second.cortex.json',actions[1].text())
            actions[1].trigger();self.assertEqual(w2.project.name,'Second')
            self.assertEqual(w2.recent_paths(),[str(second),str(first)])
            w2.clear_recent();self.assertEqual(w2.recent_paths(),[]);self.assertTrue(first.exists() and second.exists());w2.close()
    def test_recent_list_shows_a_missing_project_disabled(self):
        with tempfile.TemporaryDirectory() as d:
            settings=QtCore.QSettings(str(Path(d)/'settings.ini'),QtCore.QSettings.IniFormat)
            existing=Path(d)/'one.cortex.json';save_project(existing,Project('One'));missing=str(Path(d)/'gone.cortex.json')
            settings.setValue('recent_projects',[str(existing),missing]);w=Window(settings=settings);self.addCleanup(w.close);w.refresh_recent_menu()
            self.assertEqual(len(w.recent_buttons),2);self.assertTrue(w.recent_buttons[0].isEnabled());self.assertFalse(w.recent_buttons[1].isEnabled())
            labels=' '.join(label.text() for label in w.recent_buttons[1].findChildren(QtWidgets.QLabel));self.assertIn('(missing)',labels)
            w.recent_buttons[0].click();self.assertEqual(w.project.name,'One');w.close()
    def test_missing_recent_is_indicated_and_not_deleted(self):
        with tempfile.TemporaryDirectory() as d:
            settings=QtCore.QSettings(str(Path(d)/'settings.ini'),QtCore.QSettings.IniFormat);missing=str(Path(d)/'missing.cortex.json')
            settings.setValue('recent_projects',[missing]);w=Window(settings=settings);self.addCleanup(w.close);w.refresh_recent_menu()
            self.assertFalse(w.recent_menu.actions()[0].isEnabled());self.assertIn('missing',w.recent_menu.actions()[0].text().lower());self.assertEqual(w.recent_paths(),[missing]);w.close()
