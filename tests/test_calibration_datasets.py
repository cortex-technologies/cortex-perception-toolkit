import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from PyQt5 import QtCore,QtWidgets
from cortex_perception.app import Window
from cortex_perception.project import create_project_scaffold
from cortex_perception.timeline import BagInfo,SequenceTimeline
from cortex_perception.lidar_camera_dataset import sample_pairs, load_pairs

if QtWidgets.QApplication.instance() is None:QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class DatasetTests(unittest.TestCase):
    def test_sampler_saves_unique_matched_pair_references(self):
        bag=BagInfo('/data/a.mcap',100,1000000100,{'/camera':'sensor_msgs/msg/Image','/cloud':'sensor_msgs/msg/PointCloud2'})
        def reader(timeline,cursor,camera,cloud,**kw):
            if cursor==0:return None,None
            a=SimpleNamespace(source=bag.path,record_ns=100+cursor,header_ns=1000+cursor)
            b=SimpleNamespace(source=bag.path,record_ns=110+cursor,header_ns=1010+cursor)
            return a,b
        with tempfile.TemporaryDirectory() as d, patch('cortex_perception.lidar_camera_dataset.read_window',side_effect=reader):
            target=Path(d)/'dataset';manifest=sample_pairs(SequenceTimeline([bag]),'/camera','/cloud',.5,50_000_000,target)
            self.assertEqual(len(manifest['pairs']),2)
            self.assertEqual(load_pairs(target),manifest)
            self.assertFalse((target/'images').exists())
    def test_resampling_confirmation_preserves_existing(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json');w=Window(str(p),QtCore.QSettings(str(root/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            info=BagInfo('/data/a.mcap',0,1000000000,{'/camera':'sensor_msgs/msg/Image','/cloud':'sensor_msgs/msg/PointCloud2'});w.timeline=SequenceTimeline([info]);w.project.image_topic='/camera';w.project.cloud_topic='/cloud'
            (p.parent/'camera_calibration'/'existing').mkdir();(p.parent/'lidar_camera_calibration').mkdir(exist_ok=True);(p.parent/'lidar_camera_calibration'/'existing').mkdir()
            w.camera_page.refresh();w.lidar_camera_page.refresh()
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.No) as question,patch.object(w.camera_page,'run_work') as work:
                w.camera_page.start_sampling();question.assert_called_once();work.assert_not_called()
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.No) as question,patch.object(w.lidar_camera_page,'start_dataset_worker') as work:
                w.lidar_camera_page.start_sampling();question.assert_called_once();work.assert_not_called()
            self.assertTrue((p.parent/'camera_calibration'/'existing').is_dir());self.assertTrue((p.parent/'lidar_camera_calibration'/'existing').is_dir())

    def test_open_dataset_navigates_sampled_pairs_and_isolates_reviews(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json');w=Window(str(p),QtCore.QSettings(str(root/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            bag=BagInfo('/data/a.mcap',0,2000000000,{'/camera':'sensor_msgs/msg/Image','/cloud':'sensor_msgs/msg/PointCloud2'});w.timeline=SequenceTimeline([bag]);w.project.image_topic='/camera';w.project.cloud_topic='/cloud';panel=w.lidar_camera_page;panel.refresh()
            pairs=[{'sample_source':bag.path,'sample_record_ns':t,'image_source':bag.path,'image_record_ns':t,'cloud_source':bag.path,'cloud_record_ns':t} for t in (100,1000000000)]
            manifest={'version':1,'camera_topic':'/camera','cloud_topic':'/cloud','max_skew_ns':50000000,'pairs':pairs}
            dataset=root/'dataset'
            with patch.object(panel,'load_pair') as load:
                panel.set_dataset(dataset,manifest);self.assertEqual(panel.dataset_index,0);self.assertEqual(panel.review_file(),dataset/'reviews.json');load.assert_called_once()
                panel.step(500000000);self.assertEqual(panel.dataset_index,1);self.assertEqual(panel.cursor,1000000000)
                panel.manual_mode();self.assertIsNone(panel.dataset);self.assertEqual(panel.review_file(),p.parent/'lidar_camera_calibration'/'reviews.json')

    def test_lidar_sampling_refreshes_project_topics_without_a_file_dialog(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json');w=Window(str(p),QtCore.QSettings(str(root/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            recording=p.parent/'bags'/'recording.mcap';recording.touch()
            info=BagInfo(str(recording),0,1000000000,{'/camera':'sensor_msgs/msg/Image','/cloud':'sensor_msgs/msg/PointCloud2'});w.timeline=SequenceTimeline([info]);w.project.bags=[str(recording)];w.project.image_topic='/camera';w.project.cloud_topic='/cloud'
            panel=w.lidar_camera_page;panel.camera.clear();panel.cloud.clear()
            with patch.object(panel,'start_dataset_worker') as work,patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QFileDialog,'getOpenFileNames') as files,patch.object(QtWidgets.QFileDialog,'getExistingDirectory') as directory:
                panel.sample_button.click();work.assert_called_once();warning.assert_not_called();files.assert_not_called();directory.assert_not_called()
            self.assertEqual(panel.camera.currentText(),'/camera');self.assertEqual(panel.cloud.currentText(),'/cloud')

    def test_lidar_sampling_refuses_empty_project_without_file_dialog(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json');w=Window(str(p),QtCore.QSettings(str(root/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(w.close)
            with patch.object(w.lidar_camera_page,'start_dataset_worker') as work,patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QFileDialog,'getOpenFileNames') as files,patch.object(QtWidgets.QFileDialog,'getExistingDirectory') as directory:
                w.lidar_camera_page.sample_button.click();work.assert_not_called();warning.assert_called_once();files.assert_not_called();directory.assert_not_called();self.assertIn('no bags',warning.call_args.args[2].lower())
