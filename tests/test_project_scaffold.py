import tempfile
import unittest
from pathlib import Path
from cortex_perception.project import create_project_scaffold,load_project

class ScaffoldTests(unittest.TestCase):
    def test_new_project_has_own_directory_and_folders(self):
        with tempfile.TemporaryDirectory() as d:
            path=create_project_scaffold(Path(d)/'Survey.cortex.json')
            self.assertEqual(path,Path(d)/'Survey'/'Survey.cortex.json')
            self.assertEqual(load_project(path).name,'Survey')
            for name in ('bags','camera_calibration','lidar_camera_calibration','images','pointclouds'):
                self.assertTrue((path.parent/name).is_dir(),name)
    def test_does_not_overwrite_existing_project_directory(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d)/'Survey';folder.mkdir();marker=folder/'existing';marker.write_text('keep')
            with self.assertRaises(FileExistsError):create_project_scaffold(Path(d)/'Survey.cortex.json')
            self.assertEqual(marker.read_text(),'keep')
