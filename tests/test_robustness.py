import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from PyQt5 import QtCore,QtGui,QtWidgets
from cortex_perception.app import Window
from cortex_perception.lidar_camera_panel import EDGE_COLOR, MOUSE_HINT,SELECT_HINT
from cortex_perception.widgets import IMAGE_HINT
from cortex_perception.project import Project,create_project_scaffold,load_project,save_project
from cortex_perception.timeline import BagInfo,SequenceTimeline

if QtWidgets.QApplication.instance() is None:QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

IMAGE='sensor_msgs/msg/Image';CLOUD='sensor_msgs/msg/PointCloud2'

def settings(folder):return QtCore.QSettings(str(Path(folder)/'settings.ini'),QtCore.QSettings.IniFormat)

class MissingRecordingTests(unittest.TestCase):
    def test_project_with_missing_bag_opens_with_rest_and_keeps_path_on_save(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json')
            good=str((p.parent/'bags'/'good.mcap').resolve());missing=str((root/'gone'/'missing.mcap').resolve());Path(good).touch();save_project(p,Project('Survey',[good,missing]))
            info=BagInfo(good,0,1_000_000_000,{'/camera':IMAGE,'/cloud':CLOUD})
            def fake(path):
                if str(Path(path).resolve())==good:return info
                raise FileNotFoundError(path)
            w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            with patch('cortex_perception.app.inspect_bag',side_effect=fake),patch.object(QtWidgets.QMessageBox,'warning') as warning:
                w.open_project_path(str(p))
            self.assertEqual(warning.call_count,1);self.assertIn(missing,w.project.bags);self.assertEqual([b.path for b in w.timeline.bags],[good]);self.assertEqual(w.missing_bags,[missing])
            self.assertEqual(w.windowTitle(),'Survey - Cortex Perception')
            recordings=w.bag_tree.topLevelItem(0).child(0);texts=[recordings.child(i).text(0) for i in range(recordings.childCount())]
            self.assertTrue(any('good.mcap' in text for text in texts));self.assertTrue(any('missing.mcap (missing)' in text for text in texts));self.assertTrue(texts[0].startswith('1  '))
            missing_item=next(recordings.child(i) for i in range(recordings.childCount()) if 'missing' in recordings.child(i).text(0))
            w.tree_activated(missing_item,0)
            w.save();saved=load_project(p);self.assertIn(missing,saved.bags);self.assertIn(good,saved.bags)
    def test_all_missing_opens_without_timeline_and_resets_position(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json');missing=str((root/'gone'/'gone.mcap').resolve());save_project(p,Project('Survey',[missing]))
            w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            w.cursor=123;w.slider.setValue(500_000);w.time_label.setText('stale')
            with patch('cortex_perception.app.inspect_bag',side_effect=FileNotFoundError),patch.object(QtWidgets.QMessageBox,'warning') as warning:
                w.open_project_path(str(p))
            self.assertIsNone(w.timeline);self.assertEqual(w.cursor,0);self.assertEqual(w.slider.value(),0);self.assertEqual(w.time_label.text(),'00:00.000');self.assertEqual(w.missing_bags,[missing]);self.assertEqual(warning.call_count,1)
            self.assertEqual(w.project.bags,[missing])
    def test_removing_and_reordering_a_missing_bag(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);good=str((root/'good.mcap').resolve());missing=str((root/'missing.mcap').resolve())
            w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            info=BagInfo(good,0,1_000_000_000,{'/camera':IMAGE})
            w.project=Project('P',[good,missing]);w.project_path=root/'p.cortex.json';w.bag_infos={good:info};w.timeline=SequenceTimeline([info]);w.missing_bags=[missing];w.cursor=0;w.refresh_topics()
            w.select_bag_in_tree(missing);w.move_selected(-1)
            self.assertEqual(w.project.bags,[missing,good]);self.assertEqual([b.path for b in w.timeline.bags],[good])
            w.select_bag_in_tree(missing);w.remove_selected()
            self.assertEqual(w.project.bags,[good]);self.assertEqual(w.missing_bags,[]);self.assertEqual([b.path for b in w.timeline.bags],[good])
    def test_removing_and_reordering_without_a_timeline(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);a=str((root/'a.mcap').resolve());b=str((root/'b.mcap').resolve())
            w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            w.project=Project('P',[a,b]);w.project_path=root/'p.cortex.json';w.bag_infos={};w.timeline=None;w.missing_bags=[a,b];w.refresh_topics()
            w.select_bag_in_tree(a);w.move_selected(1);self.assertEqual(w.project.bags,[b,a]);self.assertIsNone(w.timeline)
            w.select_bag_in_tree(b);w.remove_selected();self.assertEqual(w.project.bags,[a]);self.assertIsNone(w.timeline)
    def test_add_paths_keeps_good_recordings_when_one_fails(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json');w=Window(str(p),settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            good=str((root/'good.mcap').resolve());bad=str((root/'gone'/'bad.mcap').resolve());Path(good).touch()
            info=BagInfo(good,0,1_000_000_000,{'/camera':IMAGE})
            def fake(path):
                if str(Path(path).resolve())==good:return info
                raise FileNotFoundError(path)
            with patch('cortex_perception.app.inspect_bag',side_effect=fake),patch.object(QtWidgets.QMessageBox,'warning') as warning:
                w.add_paths([good,bad])
            self.assertIn(good,w.project.bags);self.assertNotIn(bad,w.project.bags);self.assertEqual([x.path for x in w.timeline.bags],[good]);self.assertEqual(warning.call_count,1)
            before=list(w.project.bags)
            with patch('cortex_perception.app.inspect_bag',side_effect=FileNotFoundError),patch.object(QtWidgets.QMessageBox,'warning') as warning:
                w.add_paths([str((root/'gone2.mcap').resolve())])
            self.assertEqual(w.project.bags,before);self.assertEqual(warning.call_count,1)

    def test_unmounted_drive_keeps_saved_choices_and_recording_can_return(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json');bag=str((root/'run.mcap').resolve());save_project(p,Project('Survey',[bag],'/camera','/cloud',500))
            w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            with patch('cortex_perception.app.inspect_bag',side_effect=FileNotFoundError),patch.object(QtWidgets.QMessageBox,'warning'):w.open_project_path(str(p))
            w.save();saved=load_project(p);self.assertEqual((saved.bags,saved.image_topic,saved.cloud_topic,saved.cursor_ns),([bag],'/camera','/cloud',500))
            with patch('cortex_perception.app.inspect_bag',return_value=BagInfo(bag,0,1000,{'/camera':IMAGE,'/cloud':CLOUD})):w.add_paths([bag])
            self.assertEqual(w.project.bags,[bag]);self.assertEqual(w.missing_bags,[]);self.assertEqual(w.cursor,500);self.assertEqual(w.image_topic.currentText(),'/camera')

class BatchTwoTests(unittest.TestCase):
    def test_recoloring_does_not_read_the_recording_again(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            w.project=Project('P');w.project_path=root/'p.cortex.json'
            w.cloud_data=(np.array([[0,0,0],[0,0,1]],np.float32),np.ones((2,4),np.float32))
            w.cloud_color.setCurrentText('Intensity');intensity=w.view.scatter.color.copy();before=w.generation
            w.cloud_color.setCurrentText('Height');height=w.view.scatter.color.copy()
            self.assertEqual(w.generation,before);self.assertFalse(np.array_equal(intensity,height))
    def test_keep_shortcut_is_ignored_when_the_target_was_not_found(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w=Window(settings=settings(root));self.addCleanup(w.close);panel=w.camera_page
            frame={'filename':'x.jpg','decision':'reject','detected':False,'corners':[],'corner_count':0,'sharpness':0,'coverage':0}
            panel.directory=root;panel.manifest={'frames':[frame]};panel.list.addItem(panel.frame_item(0,frame))
            with patch.object(panel,'select'),patch('cortex_perception.camera_panel.save_dataset') as save:
                panel.list.setCurrentRow(0)
                shortcut=next(s for s in panel.findChildren(QtWidgets.QShortcut) if s.key().toString()=='K')
                shortcut.activated.emit()
            self.assertEqual(frame['decision'],'reject');save.assert_not_called()
    def test_keep_and_fit_need_a_plane_pose_and_selection(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close);panel=w.lidar_camera_page
            panel.pair=None;panel.pose=None;panel.fit=None;panel.update_keep()
            self.assertFalse(panel.keep_button.isEnabled());self.assertIn('Load a pair',panel.keep_button.toolTip())
            panel.pair=(1,2,3,4,5);panel.update_keep();self.assertFalse(panel.keep_button.isEnabled());self.assertIn('Fit the board plane',panel.keep_button.toolTip())
            panel.pose={};panel.fit=None;panel.update_keep();self.assertIn('Fit the board plane first',panel.keep_button.toolTip())
            panel.pose=None;panel.fit={};panel.update_keep();self.assertIn('Estimate the camera board pose',panel.keep_button.toolTip())
            panel.pose={};panel.fit={};panel.update_keep();self.assertTrue(panel.keep_button.isEnabled());self.assertEqual(panel.keep_button.toolTip(),'Keep (K)')
            panel.selection=None;panel.update_fit();self.assertFalse(panel.fit_button.isEnabled())
            panel.selection=np.array([True,False]);panel.update_fit();self.assertTrue(panel.fit_button.isEnabled())
    def test_reject_and_reset_are_disabled_when_the_pair_is_already_in_that_state(self):
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close);panel=w.lidar_camera_page;enabled=lambda:(panel.reject_button.isEnabled(),panel.reset_button.isEnabled())
            panel.pair=None;panel.update_keep();self.assertEqual(enabled(),(False,False))
            panel.pair=(1,2,3,4,5);panel.key='k'
            for state,expected in (('reject',(False,True)),('keep',(True,True)),('unreviewed',(True,False))):
                panel.reviews={'k':{'decision':state}};panel.update_keep();self.assertEqual(enabled(),expected)
            panel.reviews={};panel.update_keep();self.assertEqual(enabled(),(True,False))
    def test_track_states_follow_decisions_in_both_panels(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            frames=[{'filename':f'{i}.jpg','decision':decision,'detected':True,'corners':[],'corner_count':4,'sharpness':1,'coverage':0} for i,decision in enumerate(('keep','reject','unreviewed'))]
            camera=w.camera_page
            with patch.object(camera,'select'):camera.set_dataset(root/'camera_calibration'/'cam',{'frames':frames})
            self.assertEqual([segment.state for segment in camera.slider.segments],['keep','reject','unreviewed'])
            with patch.object(camera,'select'),patch('cortex_perception.camera_panel.save_dataset'):
                camera.list.setCurrentRow(1);camera.mark('keep')
            self.assertEqual([segment.state for segment in camera.slider.segments],['keep','keep','unreviewed'])
            bag=BagInfo('/data/a.mcap',0,1_000_000_000,{'/camera':IMAGE,'/cloud':CLOUD});w.timeline=SequenceTimeline([bag]);w.project=Project('P')
            lidar=w.lidar_camera_page
            pairs=[{'sample_source':bag.path,'sample_record_ns':1000,'image_source':bag.path,'image_record_ns':1000,'cloud_source':bag.path,'cloud_record_ns':2000},{'sample_source':bag.path,'sample_record_ns':3000,'image_source':bag.path,'image_record_ns':3000,'cloud_source':bag.path,'cloud_record_ns':4000}]
            lidar.dataset={'version':1,'camera_topic':'/camera','cloud_topic':'/cloud','max_skew_ns':50_000_000,'pairs':pairs};lidar.dataset_index=0
            lidar.reviews={'a':{'source':bag.path,'image_record_ns':1000,'lidar_record_ns':2000,'decision':'keep'}}
            lidar.refresh_track();self.assertEqual([segment.state for segment in lidar.slider.segments],['keep','unreviewed'])
            lidar.dataset=None;lidar.window.timeline=SequenceTimeline([bag]);lidar.refresh_track()
            self.assertEqual(len(lidar.slider.segments),1);self.assertIn('a.mcap',lidar.slider.segments[0].label)

class SavedResultTests(unittest.TestCase):
    def test_result_belongs_to_the_open_dataset_and_flags_changed_decisions(self):
        import hashlib,json
        from cortex_perception.camera_panel import HOLDOUT_NOTE
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w=Window(settings=settings(root));self.addCleanup(w.close);panel=w.camera_page
            frame=lambda:{'filename':'0.jpg','decision':'keep','detected':True,'corner_count':0,'corners':[],'sharpness':1.,'coverage':.1}
            a=root/'a';b=root/'b';a.mkdir();b.mkdir()
            fingerprint=hashlib.sha256(json.dumps([('0.jpg','keep')]).encode()).hexdigest()
            (a/'calibration.json').write_text(json.dumps({'train_count':8,'holdout_count':2,'train_rms_px':.1234,'holdout_mean_rms_px':.2,'decision_fingerprint':fingerprint}))
            panel.set_dataset(a,{'frames':[frame()]});self.assertIn('0.123 px over 8',panel.result.text());self.assertNotIn('changed',panel.result.text())
            panel.mark('reject');self.assertIn('changed',panel.result.text())
            panel.set_dataset(b,{'frames':[frame()]});self.assertEqual(panel.result.text(),HOLDOUT_NOTE)

class PanelBugTests(unittest.TestCase):
    def test_dataset_refresh_restores_topics_and_cursor(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            bag=BagInfo('/data/a.mcap',0,2_000_000_000,{'/camera_a':IMAGE,'/camera_b':IMAGE,'/cloud':CLOUD})
            w.project=Project('P');w.project_path=root/'p.cortex.json';w.project.image_topic='/camera_a';w.project.cloud_topic='/cloud';w.timeline=SequenceTimeline([bag]);w.cursor=0
            panel=w.lidar_camera_page;panel.refresh()
            pairs=[{'sample_source':bag.path,'sample_record_ns':1_000_000_000,'image_source':bag.path,'image_record_ns':1_000_000_000,'cloud_source':bag.path,'cloud_record_ns':1_000_000_000}]
            manifest={'version':1,'camera_topic':'/camera_b','cloud_topic':'/cloud','max_skew_ns':50_000_000,'pairs':pairs}
            with patch.object(panel,'load_pair'):panel.set_dataset(root/'dataset',manifest)
            panel.camera.setCurrentText('/camera_a');panel.cursor=0
            panel.refresh()
            self.assertEqual(panel.camera.currentText(),'/camera_b');self.assertEqual(panel.cloud.currentText(),'/cloud');self.assertEqual(panel.cursor,1_000_000_000)
            other=BagInfo('/data/other.mcap',0,1_000_000_000,{'/cloud':CLOUD});w.timeline=SequenceTimeline([other])
            panel.refresh()
            self.assertIsNone(panel.dataset);self.assertIn('no longer',panel.status.text())
    def test_deleting_a_folder_clears_panels_inside_it(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);p=create_project_scaffold(root/'Survey.cortex.json');w=Window(str(p),settings(root));self.addCleanup(w.close)
            folder=p.parent/'datasets';folder.mkdir();w.camera_page.directory=folder/'cam';w.lidar_camera_page.dataset_dir=folder
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.Yes),patch.object(QtCore.QFile,'moveToTrash',return_value=(True,'trash')):
                w.delete_project_path(folder)
            self.assertIsNone(w.camera_page.directory);self.assertIsNone(w.lidar_camera_page.dataset_dir)
    def test_unreadable_frame_replaces_both_image_views(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w=Window(settings=settings(root));self.addCleanup(w.close);panel=w.camera_page
            directory=root/'cam';directory.mkdir();panel.directory=directory;panel.manifest={'frames':[{'filename':'gone.jpg'}]}
            image=QtGui.QImage(4,4,QtGui.QImage.Format_RGB888);image.fill(QtGui.QColor('green'))
            panel.labels[0].set_image(image);panel.labels[1].set_image(image)
            panel.select(0)
            for label in panel.labels:self.assertIsNone(label.image);self.assertEqual(label.text(),'Image unavailable')
    def test_rgb_projection_requires_solved_result_and_intrinsics(self):
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close);panel=w.lidar_camera_page
            panel.intrinsics=None;panel.result=None;panel.update_rgb();self.assertFalse(panel.rgb.isEnabled());self.assertTrue(panel.rgb.toolTip())
            panel.intrinsics=('K','D',(640,480));panel.update_rgb();self.assertFalse(panel.rgb.isEnabled())
            panel.result={'rotation':None};panel.update_rgb();self.assertTrue(panel.rgb.isEnabled());self.assertEqual(panel.rgb.toolTip(),'')
            panel.result=None;panel.update_rgb();self.assertFalse(panel.rgb.isEnabled())

class BatchThreeTests(unittest.TestCase):
    def exercise_resets(self,inspector,boards=None):
        board_widgets=() if boards is None else (boards.kind,boards.cols,boards.rows,boards.square,boards.marker,boards.dictionary)
        tested=0
        for reset in inspector.resets:
            widget=reset.widget
            if not widget.isEnabled() and any(widget is item for item in board_widgets):boards.kind.setCurrentText('charuco')
            if not widget.isEnabled():continue
            default=reset.default_value()
            if default is None:continue
            if reset.is_combo:
                alternative=next((widget.itemText(i) for i in range(widget.count()) if widget.itemText(i)!=default),None)
                if alternative is None:continue
                widget.setCurrentText(alternative)
            else:
                candidate=default+widget.singleStep()
                if candidate>widget.maximum():candidate=default-widget.singleStep()
                widget.setValue(candidate)
            self.assertFalse(reset.isHidden(),f'{type(widget).__name__} reset did not appear')
            reset.click()
            if reset.is_combo:self.assertEqual(widget.currentText(),default)
            else:self.assertAlmostEqual(widget.value(),default)
            self.assertTrue(reset.isHidden(),f'{type(widget).__name__} reset stayed visible')
            tested+=1
        return tested
    def test_every_inspector_setting_has_a_working_reset(self):
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close);w.schedule=lambda:None
            w.project=Project('P');w.project.image_topic='/camera';w.project.cloud_topic='/cloud'
            camera,lidar=w.camera_page,w.lidar_camera_page
            camera.topic.addItems(['/other','/camera'])
            lidar.camera.addItems(['/other','/camera']);lidar.cloud.addItems(['/other','/cloud'])
            for inspector,boards in ((camera.inspector,camera.boards),(lidar.inspector,lidar.boards)):
                self.assertEqual(self.exercise_resets(inspector,boards),len(inspector.resets))
    def test_viewer_settings_have_a_working_reset(self):
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close);w.schedule=lambda:None;w.project=Project('P')
            w.image_topic.addItems(['/other','/image_raw/compressed']);w.cloud_topic.addItems(['/other','/hesai/pandar'])
            self.assertEqual(self.exercise_resets(w),len(w.resets))
    def test_mouse_hint_stays_visible_during_selection(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close);w.show();w.show_lidar_camera_calibration();app.processEvents()
            panel=w.lidar_camera_page
            self.assertTrue(panel.hint.isVisible());self.assertIn('Shift',panel.hint.text());self.assertIn('left-drag selects',panel.hint.text())
            panel.xyz=np.zeros((2,3),np.float32);panel.colors=np.ones((2,4),np.float32)
            panel.selection=np.array([True,False]);panel.draw_cloud()
            self.assertTrue(panel.hint.isVisible());self.assertEqual(panel.hint.text(),f'<b>Open a dataset or load a pair to begin.</b><br>{MOUSE_HINT}')
            panel.clear_selection()
            self.assertTrue(panel.hint.isVisible());self.assertEqual(panel.hint.text(),f'<b>Open a dataset or load a pair to begin.</b><br>{MOUSE_HINT}')
    def test_clear_intrinsics_resets_state_and_keeps_reviews(self):
        import numpy as np
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None
            panel=w.lidar_camera_page;w.project=Project('P');w.project_path=root/'p.cortex.json'
            folder=root/'lidar_camera_calibration';folder.mkdir();review=folder/'reviews.json';saved=b'{"version":1,"pairs":{"a":{"decision":"keep"}}}\n';review.write_bytes(saved)
            im=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000)
            panel.pair=(im,pc,np.zeros((20,20,3),np.uint8),'/camera','/cloud');panel.key='a';panel.reviews={'a':{'decision':'keep'}};panel.review_path=review
            panel.xyz=np.zeros((2,3),np.float32);panel.colors=np.ones((2,4),np.float32);panel.fit={'inliers':np.zeros(2,bool),'rms_m':.001,'extent_m':(.1,.1)};panel.pose={};panel.review_changed=True;panel.update_keep();self.assertTrue(panel.keep_button.isEnabled())
            panel.intrinsics=('K','D',(20,20));panel.intrinsics_path=str(root/'cam.yaml');panel.intrinsics_hash='h';panel.rgb.setChecked(True);panel.result={'rotation':None};panel.intrinsic_label.setText('cam.yaml');panel.intrinsic_label.setToolTip(str(root/'cam.yaml'));panel.sync_intrinsics();self.assertFalse(panel.intrinsic_reset.isHidden())
            panel.worker=SimpleNamespace(isRunning=lambda:True);panel.sync_intrinsics();self.assertTrue(panel.intrinsic_reset.isHidden());panel.worker=None;panel.sync_intrinsics();self.assertFalse(panel.intrinsic_reset.isHidden())
            panel.clear_intrinsics()
            for name in ('intrinsics','intrinsics_path','intrinsics_hash','pose','result'):self.assertIsNone(getattr(panel,name))
            self.assertFalse(panel.rgb.isChecked());self.assertFalse(panel.rgb.isEnabled());self.assertEqual(panel.intrinsic_label.text(),'No intrinsics selected');self.assertEqual(panel.intrinsic_label.toolTip(),'')
            self.assertTrue(panel.intrinsic_reset.isHidden());self.assertFalse(panel.keep_button.isEnabled());self.assertEqual(review.read_bytes(),saved)
            panel.intrinsics=('K','D',(20,20));panel.intrinsic_label.setText('cam.yaml');panel.reset()
            self.assertIsNone(panel.intrinsics);self.assertEqual(panel.intrinsic_label.text(),'No intrinsics selected');self.assertEqual(review.read_bytes(),saved)
    def test_topic_tooltips_follow_the_selected_name(self):
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close)
            for combo in (w.image_topic,w.cloud_topic,w.camera_page.topic,w.lidar_camera_page.camera,w.lidar_camera_page.cloud):
                combo.addItems(['/a','/a_really_long_topic_name'])
                combo.setCurrentText('/a_really_long_topic_name');self.assertEqual(combo.toolTip(),'/a_really_long_topic_name')
                combo.setCurrentText('/a');self.assertEqual(combo.toolTip(),'/a')
                combo.clear();self.assertEqual(combo.toolTip(),'')

class BatchFourTests(unittest.TestCase):
    def decision_panel(self,root,extent=(.8,.5)):
        import numpy as np
        from types import SimpleNamespace
        w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None;panel=w.lidar_camera_page
        panel.review_path=root/'lidar_camera_calibration'/'reviews.json';panel.review_path.parent.mkdir(parents=True,exist_ok=True)
        panel.reviews={};panel.key='k';panel.pair=(SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000),SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000),None,'/camera','/cloud')
        panel.xyz=np.zeros((2,3),np.float32);panel.selection=None;panel.fit={'normal':np.array([0,0,1.]),'center':np.array([0,0,1.]),'rms_m':.001,'extent_m':np.array(extent),'inliers':np.ones(2,bool)};panel.pose={'camera_normal':[0,0,1.],'camera_center':[0,0,1.],'reprojection_rms_px':.1}
        panel.analyze_camera=lambda:None
        return panel
    def test_plane_caption_warns_when_larger_than_the_board(self):
        import numpy as np
        from cortex_perception import theme
        with tempfile.TemporaryDirectory() as d:
            panel=self.decision_panel(Path(d),extent=(.8,.5));panel.colors=np.ones((2,4),np.float32)
            panel.update_metrics()
            self.assertTrue(panel.metrics.text().startswith('Larger than the board · Plane'));self.assertEqual(panel.metrics.color,theme.WARNING)
            self.assertEqual(panel.metrics.toolTip(),'The pattern is 0.40 × 0.28 m. Select only the board and fit again.')
            panel.square.setValue(.06)
            self.assertFalse(panel.metrics.text().startswith('Larger'));self.assertIsNone(panel.metrics.color);self.assertEqual(panel.metrics.toolTip(),'')
            panel.square.setValue(.04);panel.draw_cloud()
            self.assertTrue(panel.metrics.text().startswith('Larger'))
            panel.fit=None;panel.selection=None;panel.update_metrics()
            self.assertEqual(panel.metrics.text(),SELECT_HINT);self.assertIsNone(panel.metrics.color);self.assertEqual(panel.metrics.toolTip(),'')
    def test_keep_warns_and_no_leaves_the_review_untouched(self):
        with tempfile.TemporaryDirectory() as d:
            panel=self.decision_panel(Path(d));saved=b'{"version":1,"pairs":{}}\n';panel.review_path.write_bytes(saved);pair=panel.pair
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.No) as question:panel.decision('keep')
            self.assertEqual(panel.review_path.read_bytes(),saved);self.assertEqual(panel.reviews,{});self.assertIs(panel.pair,pair)
            self.assertEqual(question.call_count,1);args=question.call_args.args;self.assertEqual(args[1],'Plane larger than the board');self.assertIn('0.80 × 0.50 m',args[2]);self.assertIn('0.40 × 0.28 m',args[2]);self.assertIn('wall',args[2]);self.assertIn('Keep it anyway?',args[2]);self.assertEqual(args[4],QtWidgets.QMessageBox.No)
    def test_keep_yes_saves_the_pair(self):
        import json
        with tempfile.TemporaryDirectory() as d:
            panel=self.decision_panel(Path(d))
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.Yes):panel.decision('keep')
            self.assertEqual(panel.reviews['k']['decision'],'keep');self.assertIn('k',json.loads(panel.review_path.read_text())['pairs'])
    def test_keep_does_not_ask_for_a_normal_plane_and_reject_never_asks(self):
        with tempfile.TemporaryDirectory() as d:
            panel=self.decision_panel(Path(d),extent=(.4,.28))
            with patch.object(QtWidgets.QMessageBox,'question') as question:panel.decision('keep')
            question.assert_not_called();self.assertEqual(panel.reviews['k']['decision'],'keep')
            panel=self.decision_panel(Path(d))
            with patch.object(QtWidgets.QMessageBox,'question') as question:panel.decision('reject')
            question.assert_not_called();self.assertEqual(panel.reviews['k']['decision'],'reject')
    def solve_panel(self,root):
        import hashlib,numpy as np
        from cortex_perception.camera_calibration import Board
        w=Window(settings=settings(root));self.addCleanup(w.close);panel=w.lidar_camera_page
        folder=root/'lidar_camera_calibration';folder.mkdir();panel.review_path=folder/'reviews.json'
        intrinsics=root/'cam.yaml';intrinsics.write_text('intrinsics');digest=hashlib.sha256(intrinsics.read_bytes()).hexdigest();panel.intrinsics_path=str(intrinsics);panel.intrinsics_hash=digest
        board=Board('checkerboard',9,6,.04,.015);translation=np.array([.3,-.2,.5]);panel.reviews={}
        for i,n in enumerate(np.eye(3)):
            c=n*2
            panel.reviews[f'k{i}']={'id':f'k{i}','decision':'keep','source':'a.mcap','image_record_ns':i+1,'lidar_record_ns':i+2,'camera_topic':'/camera','cloud_topic':'/cloud','intrinsics_sha256':digest,'board':board.to_dict(),'plane':{'normal':n.tolist(),'center':c.tolist(),'extent_m':[1.6,.74]},'camera_normal':n.tolist(),'camera_center':(c+translation).tolist()}
        panel.dataset={'pairs':[{'image_source':'a.mcap','image_record_ns':i+1,'cloud_record_ns':i+2} for i in range(3)]}
        return panel,folder
    def test_solve_warns_about_earlier_oversized_planes_and_no_writes_nothing(self):
        with tempfile.TemporaryDirectory() as d:
            panel,folder=self.solve_panel(Path(d));panel.result={'previous':True};file=folder/'experimental_extrinsics.json'
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.No) as question,patch.object(QtWidgets.QMessageBox,'information') as information:
                panel.solve()
            self.assertFalse(file.exists());self.assertEqual(panel.result,{'previous':True});information.assert_not_called()
            text=question.call_args.args[2];self.assertIn('3 of 3 kept pairs have a plane larger than the board.',text);self.assertIn('Pairs 1, 2, 3',text);self.assertIn('Solve anyway?',text);self.assertEqual(question.call_args.args[4],QtWidgets.QMessageBox.No)
    def test_solve_yes_solves_and_writes_the_result(self):
        with tempfile.TemporaryDirectory() as d:
            panel,folder=self.solve_panel(Path(d))
            with patch.object(QtWidgets.QMessageBox,'question',return_value=QtWidgets.QMessageBox.Yes),patch.object(QtWidgets.QMessageBox,'information'):
                panel.solve()
            self.assertTrue((folder/'experimental_extrinsics.json').exists());self.assertEqual(panel.result['pair_count'],3)

class BatchFiveTests(unittest.TestCase):
    def panel(self,root,image_size=(60,40),intrinsics_size=(60,40)):
        import numpy as np
        from types import SimpleNamespace
        w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None;w.project=Project('P');w.project_path=root/'p.cortex.json';panel=w.lidar_camera_page
        K=np.array([[80.,0,30],[0,80,20],[0,0,1.]],np.float32);D=np.array([-.1,.01,0,0,0.],np.float32)
        image=np.zeros((image_size[1],image_size[0],3),np.uint8)
        panel.pair=(SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000),SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000),image,'/camera','/cloud');panel.key='k';panel.reviews={};panel.xyz=np.zeros((2,3),np.float32);panel.colors=np.ones((2,4),np.float32)
        panel.intrinsics=(K,D,intrinsics_size);panel.sync_intrinsics()
        return panel,K,D
    def test_rectify_checkbox_defaults_and_enables_with_intrinsics(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close);panel=w.lidar_camera_page
            self.assertTrue(panel.rectify.isChecked());self.assertFalse(panel.rectify.isEnabled());self.assertEqual(panel.rectify.toolTip(),'Load camera intrinsics to straighten the image.')
            panel.intrinsics=(np.eye(3),np.zeros(5),(60,40));panel.sync_intrinsics()
            self.assertTrue(panel.rectify.isEnabled());self.assertEqual(panel.rectify.toolTip(),'Remove lens distortion from the image. The board is still detected on the original pixels.')
            panel.rectify.setChecked(False);panel.clear_intrinsics();self.assertFalse(panel.rectify.isChecked());self.assertFalse(panel.rectify.isEnabled())
            panel.intrinsics=(np.eye(3),np.zeros(5),(60,40));panel.rectify.setChecked(True);panel.sync_intrinsics();panel.reset()
            self.assertTrue(panel.rectify.isChecked());self.assertFalse(panel.rectify.isEnabled())
    def test_caption_shows_rectified_and_returns_to_camera(self):
        with tempfile.TemporaryDirectory() as d:
            panel,_,_=self.panel(Path(d));panel.analyze_camera();self.assertEqual(panel.caption.text(),'Camera · rectified'+IMAGE_HINT)
            panel.rectify.setChecked(False);self.assertEqual(panel.caption.text(),'Camera'+IMAGE_HINT)
            panel.rectify.setChecked(True);self.assertEqual(panel.caption.text(),'Camera · rectified'+IMAGE_HINT)
            panel.manual_mode();self.assertEqual(panel.caption.text(),'Camera'+IMAGE_HINT);panel.reset();self.assertEqual(panel.caption.text(),'Camera'+IMAGE_HINT)
    def test_set_dataset_clears_the_caption(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);panel,_,_=self.panel(root);panel.analyze_camera();self.assertEqual(panel.caption.text(),'Camera · rectified'+IMAGE_HINT)
            bag=BagInfo('/data/a.mcap',0,1_000_000_000,{'/camera':IMAGE,'/cloud':CLOUD});panel.window.timeline=SequenceTimeline([bag]);panel.camera.addItems(['/camera']);panel.cloud.addItems(['/cloud'])
            pairs=[{'sample_source':'/data/a.mcap','sample_record_ns':0,'image_source':'/data/a.mcap','image_record_ns':1,'cloud_source':'/data/a.mcap','cloud_record_ns':2}]
            with patch.object(panel,'open_dataset_pair'):panel.set_dataset(root/'ds',{'version':1,'camera_topic':'/camera','cloud_topic':'/cloud','max_skew_ns':50_000_000,'pairs':pairs})
            self.assertEqual(panel.caption.text(),'Camera'+IMAGE_HINT)
    def test_pose_is_identical_with_the_box_on_and_off(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,K,D=self.panel(Path(d));pose={'corners':[[10.,10.],[20.,20.]],'corner_count':2,'reprojection_rms_px':.1,'camera_normal':[0,0,1.],'rvec':[0.,0,0.],'tvec':[0.,0,1.]}
            with patch('cortex_perception.lidar_camera_panel.camera_board_pose',return_value=pose) as find:
                panel.rectify.blockSignals(True);panel.rectify.setChecked(False);panel.rectify.blockSignals(False);panel.analyze_camera();off=panel.pose
                panel.rectify.blockSignals(True);panel.rectify.setChecked(True);panel.rectify.blockSignals(False);panel.analyze_camera();on=panel.pose
            self.assertEqual(on,off)
            for call in find.call_args_list:
                self.assertIs(call.args[0],panel.pair[2]);np.testing.assert_array_equal(call.args[2],K);np.testing.assert_array_equal(call.args[3],D)
    def test_toggle_keeps_selection_fit_and_result(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,_,_=self.panel(Path(d));selection=np.array([True,False]);fit={'inliers':np.array([True,False]),'rms_m':.001,'extent_m':np.array([.4,.28])};result={'rotation':np.eye(3),'translation_m':np.zeros(3)}
            panel.selection=selection;panel.fit=fit;panel.result=result
            with patch('cortex_perception.lidar_camera_panel.camera_board_pose',side_effect=ValueError('not detected')):
                panel.rectify.setChecked(False);panel.rectify.setChecked(True)
            self.assertIs(panel.selection,selection);self.assertIs(panel.fit,fit);self.assertIs(panel.result,result)
    def test_size_mismatch_shows_the_raw_image(self):
        with tempfile.TemporaryDirectory() as d:
            panel,_,_=self.panel(Path(d),intrinsics_size=(80,40))
            with patch('cortex_perception.lidar_camera_panel.rectify_image') as rectify:panel.analyze_camera()
            rectify.assert_not_called();self.assertEqual(panel.caption.text(),'Camera'+IMAGE_HINT);self.assertIn('Image resolution differs from camera intrinsics',panel.status.text())
    def test_colouring_uses_the_rectified_image_and_zero_distortion(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,K,D=self.panel(Path(d));panel.result={'rotation':np.eye(3),'translation_m':np.zeros(3)}
            panel.rgb.blockSignals(True);panel.rgb.setChecked(True);panel.rgb.blockSignals(False)
            colors=np.ones((2,4),np.float32)
            with patch('cortex_perception.lidar_camera_panel.colorize_cloud',return_value=(colors,np.ones(2,bool))) as colorize:
                panel.draw_cloud();self.assertIsNot(colorize.call_args.args[1],panel.pair[2]);np.testing.assert_array_equal(colorize.call_args.args[5],np.zeros(5))
                panel.rectify.blockSignals(True);panel.rectify.setChecked(False);panel.rectify.blockSignals(False);panel.draw_cloud()
                self.assertIs(colorize.call_args.args[1],panel.pair[2]);np.testing.assert_array_equal(colorize.call_args.args[5],D)

class BatchSixTests(unittest.TestCase):
    def ring_message(self,xyz,rings):
        import numpy as np
        from types import SimpleNamespace
        dtype=np.dtype({'names':['x','y','z','ring'],'formats':['<f4','<f4','<f4','u1'],'offsets':[0,4,8,12],'itemsize':16})
        raw=np.zeros(len(xyz),dtype=dtype);raw['x']=xyz[:,0];raw['y']=xyz[:,1];raw['z']=xyz[:,2];raw['ring']=rings
        fields=[SimpleNamespace(name=name,offset=offset,datatype=datatype,count=1) for name,offset,datatype in [('x',0,7),('y',4,7),('z',8,7),('ring',12,2)]]
        return SimpleNamespace(fields=fields,width=len(xyz),height=1,point_step=16,row_step=16*len(xyz),is_bigendian=False,data=raw.tobytes())
    def edge_panel(self,root):
        import numpy as np
        from types import SimpleNamespace
        w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None;panel=w.lidar_camera_page
        width=.594;rows=(-.15,-.05,.05,.15);xs=np.linspace(-width/2,width/2,60);points=[];rings=[]
        for ring,y in enumerate(rows):
            for x in xs:points.append([x,y,0.]);rings.append(ring)
        xyz=np.asarray(points,np.float32);rings=np.asarray(rings);panel.xyz=xyz;panel.colors=np.ones((len(xyz),4),np.float32);panel.selection=np.abs(xyz[:,0])<=.11
        im=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000,message=self.ring_message(xyz,rings))
        panel.pair=(im,pc,None,'/camera','/cloud');panel.key='k';panel.reviews={};panel.fit=None;panel.clear_edges()
        return panel,xyz
    def test_sheet_width_control_defaults_reset_and_tooltip(self):
        with tempfile.TemporaryDirectory() as d:
            w=Window(settings=settings(Path(d)));self.addCleanup(w.close);sw=w.lidar_camera_page.sheet_width
            self.assertAlmostEqual(sw.minimum(),0);self.assertAlmostEqual(sw.maximum(),3);self.assertEqual(sw.decimals(),3);self.assertAlmostEqual(sw.singleStep(),.005);self.assertEqual(sw.suffix(),' m');self.assertAlmostEqual(sw.value(),.594)
            self.assertEqual(sw.toolTip(),'Full width of the printed sheet or panel, along the pattern columns. The pattern must be centered on it. Set 0 to ignore the edges.')
            resets=[reset for reset in w.lidar_camera_page.inspector.resets if reset.widget is sw];self.assertEqual(len(resets),1);reset=resets[0]
            sw.setValue(.7);self.assertFalse(reset.isHidden());reset.click();self.assertAlmostEqual(sw.value(),.594);self.assertTrue(reset.isHidden())
    def test_panel_computes_edges_after_fit_colours_them_and_caption_responds(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,xyz=self.edge_panel(Path(d));width=.594
            with patch.object(panel.view,'set_cloud') as set_cloud:
                panel.fit_selected()
                self.assertEqual(len(panel.edges['midpoints']),4);self.assertIn(' · edges on 4 rows',panel.metrics.text());self.assertEqual(panel.metrics.toolTip(),'')
                colors=set_cloud.call_args.args[1];ends=np.abs(xyz[:,0])>width/2-1e-4
                self.assertEqual(int(ends.sum()),8);np.testing.assert_allclose(colors[ends],np.tile(EDGE_COLOR,(8,1)),atol=1e-6)
                panel.sheet_width.setValue(0);self.assertIsNone(panel.edges);self.assertNotIn('edges',panel.metrics.text());self.assertEqual(panel.metrics.toolTip(),'')
                colors=set_cloud.call_args.args[1];self.assertFalse(np.allclose(colors[ends],np.tile(EDGE_COLOR,(8,1))))
    def test_panel_no_edges_tooltip_and_oversized_warning_survive(self):
        import numpy as np
        from cortex_perception import theme
        with tempfile.TemporaryDirectory() as d:
            panel,xyz=self.edge_panel(Path(d))
            panel.fit={'normal':np.array([0,0,1.]),'center':np.zeros(3),'rms_m':.001,'extent_m':np.array([.4,.28]),'inliers':np.ones(len(xyz),bool)}
            panel.sheet_width.setValue(1.0)
            self.assertTrue(panel.edges_available);self.assertEqual(len(panel.edges['midpoints']),0);self.assertIn(' · no edges found',panel.metrics.text())
            self.assertEqual(panel.metrics.toolTip(),'The sheet edges were not found. Check the sheet width, or keep the pair for its plane only.')
            panel.fit['extent_m']=np.array([.8,.5]);panel.update_metrics()
            self.assertTrue(panel.metrics.text().startswith('Larger than the board · Plane'));self.assertEqual(panel.metrics.color,theme.WARNING)
            tip=panel.metrics.toolTip();self.assertIn('The pattern is 0.40 × 0.28 m.',tip);self.assertIn('The sheet edges were not found.',tip)
            panel.fit['extent_m']=np.array([.4,.28]);panel.sheet_width.setValue(.594)
            panel.pair[1].message.fields=panel.pair[1].message.fields[:3];panel.update_edges();panel.draw_cloud()
            self.assertFalse(panel.edges_available);self.assertNotIn('edges',panel.metrics.text());self.assertEqual(panel.metrics.toolTip(),'')
    def test_loaded_pair_recomputes_edges_from_its_cloud_rings(self):
        import json,numpy as np
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);panel,xyz=self.edge_panel(root);panel.window.project_path=root/'p.cortex.json'
            panel.xyz=None;panel.pair=None;panel.clear_edges();panel.fit=None
            im=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000,message=self.ring_message(xyz,np.repeat(np.arange(4),60)))
            key=panel.pair_key(im,pc,'/camera','/cloud');panel.review_path=panel.review_file();panel.review_path.parent.mkdir(parents=True,exist_ok=True)
            entry={'decision':'keep','plane':{'normal':[0,0,1],'center':[0,0,0],'rms_m':.001,'extent_m':[.4,.28],'inlier_count':len(xyz),'inlier_indices':list(range(len(xyz)))}}
            panel.review_path.write_text(json.dumps({'version':1,'pairs':{key:entry}}))
            image=np.zeros((8,8,3),np.uint8);panel.loaded((im,pc,image,(xyz,np.ones((len(xyz),4),np.float32)),'/camera','/cloud'))
            self.assertEqual(panel.key,key);self.assertEqual(len(panel.edges['midpoints']),4);self.assertIn(' · edges on 4 rows',panel.metrics.text())
    def test_keep_saves_edge_fields_and_plane_points_round_trip(self):
        import json,numpy as np
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);panel,xyz=self.edge_panel(root);panel.review_path=root/'lidar_camera_calibration'/'reviews.json';panel.review_path.parent.mkdir(parents=True,exist_ok=True)
            panel.sheet_width.setValue(.7)
            count=250;panel.xyz=np.column_stack([np.arange(count),np.zeros(count),np.zeros(count)]).astype(np.float32);panel.colors=np.ones((count,4),np.float32);panel.selection=None
            panel.fit={'normal':np.array([0,0,1.]),'center':np.array([0,0,1.]),'rms_m':.001,'extent_m':np.array([.4,.28]),'inliers':np.ones(count,bool)}
            panel.edges={'left':np.array([[1.,2,3]]),'right':np.array([[4.,5,6]]),'midpoints':np.array([[2.5,3.5,4.5]])};panel.edges_available=True
            panel.pose={'camera_normal':[0,0,1.],'camera_center':[0,0,1.],'reprojection_rms_px':.1,'rvec':[.1,.2,.3],'tvec':[.4,.5,.6]};panel.analyze_camera=lambda:None
            panel.decision('keep')
            saved=json.loads(panel.review_path.read_text())['pairs']['k'];self.assertEqual(saved,panel.reviews['k'])
            self.assertEqual(saved['camera_rvec'],[.1,.2,.3]);self.assertEqual(saved['camera_tvec'],[.4,.5,.6]);self.assertAlmostEqual(saved['sheet_width_m'],.7)
            self.assertEqual(len(saved['plane_points_m']),200);self.assertEqual(saved['plane_points_m'][0],[0.,0.,0.]);self.assertEqual(saved['plane_points_m'][-1],[249.,0.,0.]);self.assertEqual(len({point[0] for point in saved['plane_points_m']}),200)
            self.assertEqual(saved['edges'],{'left':[[1.,2.,3.]],'right':[[4.,5.,6.]],'midpoints':[[2.5,3.5,4.5]]})
    def solve_panel(self,root):
        import hashlib,numpy as np
        from cortex_perception.camera_calibration import Board
        w=Window(settings=settings(root));self.addCleanup(w.close);panel=w.lidar_camera_page
        folder=root/'lidar_camera_calibration';folder.mkdir();panel.review_path=folder/'reviews.json'
        intrinsics=root/'cam.yaml';intrinsics.write_text('intrinsics');digest=hashlib.sha256(intrinsics.read_bytes()).hexdigest();panel.intrinsics_path=str(intrinsics);panel.intrinsics_hash=digest
        board=Board('checkerboard',9,6,.04,.015);translation=np.array([.3,-.2,.5]);panel.reviews={}
        for i,n in enumerate(np.eye(3)):
            c=n*2;panel.reviews[f'k{i}']={'id':f'k{i}','decision':'keep','source':'a.mcap','image_record_ns':i+1,'lidar_record_ns':i+2,'camera_topic':'/camera','cloud_topic':'/cloud','intrinsics_sha256':digest,'board':board.to_dict(),'plane':{'normal':n.tolist(),'center':c.tolist()},'camera_normal':n.tolist(),'camera_center':(c+translation).tolist(),'sheet_width_m':.594}
        return panel,folder
    def test_solve_refuses_mixed_nonzero_sheet_widths(self):
        with tempfile.TemporaryDirectory() as d:
            panel,folder=self.solve_panel(Path(d));panel.reviews['k1']['sheet_width_m']=.7;panel.reviews['k2']['sheet_width_m']=0
            with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'question') as question,patch.object(QtWidgets.QMessageBox,'information') as information:
                panel.solve()
            warning.assert_called_once();self.assertEqual(warning.call_args.args[1],'Incompatible observations');self.assertIn('sheet width',warning.call_args.args[2]);question.assert_not_called();information.assert_not_called();self.assertFalse((folder/'experimental_extrinsics.json').exists())
    def test_solve_message_reports_planes_only_and_edge_median(self):
        with tempfile.TemporaryDirectory() as d:
            panel,folder=self.solve_panel(Path(d))
            for row in panel.reviews.values():row.pop('sheet_width_m',None)
            with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'information') as information:
                panel.solve()
            warning.assert_not_called();text=information.call_args.args[2];self.assertIn('Matched board planes only. Sideways position may be weak.',text);self.assertIn('Normal condition number:',text);self.assertIn('Translation (m):',text);self.assertIn('Saved experimental_extrinsics.json.',text)
            result={'status':'experimental_unvalidated','method':'planes_and_edges','rotation':[[1,0,0],[0,1,0],[0,0,1]],'translation_m':[.3,-.2,.5],'pair_count':3,'edge_pair_count':2,'normal_condition_number':4.5,'residuals':[{'normal_error_deg':0.,'plane_error_m':0.,'side_error_m':.004},{'normal_error_deg':0.,'plane_error_m':0.,'side_error_m':-.006},{'normal_error_deg':0.,'plane_error_m':0.,'side_error_m':.002}]}
            with patch('cortex_perception.lidar_camera_panel.solve_reviews',return_value=result),patch.object(QtWidgets.QMessageBox,'information') as information:
                panel.solve()
            text=information.call_args.args[2];self.assertIn('Matched board planes and side edges (edges from 2 of 3 pairs).',text);self.assertIn('4.0 mm',text);self.assertIn('Normal condition number: 4.5.',text)

class ReviewModeTests(unittest.TestCase):
    def panel(self,root):
        w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None;w.project=Project('P');w.project_path=root/'p.cortex.json'
        return w,w.lidar_camera_page
    def dataset(self,panel,root,decisions):
        import json
        from types import SimpleNamespace
        source='a.mcap';directory=root/'lidar_camera_calibration'/'dataset';directory.mkdir(parents=True,exist_ok=True)
        pairs=[{'sample_source':source,'sample_record_ns':100+i,'image_source':source,'image_record_ns':100+i,'cloud_source':source,'cloud_record_ns':200+i} for i in range(len(decisions))]
        reviews={f'r{i}':{'decision':state,'source':source,'image_record_ns':100+i,'lidar_record_ns':200+i} for i,state in enumerate(decisions)}
        (directory/'reviews.json').write_text(json.dumps({'version':1,'pairs':reviews}))
        manifest={'version':1,'camera_topic':'/camera','cloud_topic':'/cloud','max_skew_ns':50_000_000,'pairs':pairs}
        if panel.camera.findText('/camera')<0:panel.camera.addItem('/camera')
        if panel.cloud.findText('/cloud')<0:panel.cloud.addItem('/cloud')
        panel.window.timeline=SimpleNamespace(bags=[SimpleNamespace(path=source)])
        return directory,manifest,reviews
    def test_state_badge_words_note_and_reviewed_list(self):
        import numpy as np
        from types import SimpleNamespace
        from cortex_perception import theme
        with tempfile.TemporaryDirectory() as d:
            w,panel=self.panel(Path(d));self.assertEqual(panel.state_badge.text(),'')
            im=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000)
            panel.pair=(im,pc,np.zeros((8,8,3),np.uint8),'/camera','/cloud');panel.key='k'
            for state,word,color in (('keep','Kept',theme.STATE_COLORS['keep']),('reject','Rejected',theme.STATE_COLORS['reject']),('unreviewed','Unreviewed',theme.SECONDARY)):
                panel.reviews={'k':{'decision':state,'note':'board cut off in the photo'}};panel.update_keep()
                self.assertEqual(panel.state_badge.text(),word);self.assertEqual(panel.state_badge.toolTip(),'board cut off in the photo');self.assertIn(color,panel.state_badge.styleSheet())
                panel.analyze_camera();self.assertTrue(panel.status.text().startswith(f'{word}: board cut off in the photo · camera 0.1 ms from LiDAR'))
            panel.reviews={'k':{'decision':'reject','note':123}};panel.update_keep();self.assertEqual(panel.state_badge.toolTip(),'');panel.analyze_camera();self.assertTrue(panel.status.text().startswith('Rejected · camera'))
            panel.reviews={'a':{'decision':'keep','image_record_ns':1},'b':{'decision':'reject','image_record_ns':2},'c':{'decision':'unreviewed','image_record_ns':3}};panel.refresh_saved()
            items=[panel.saved.itemText(i).split(' · ')[0] for i in range(1,panel.saved.count())];self.assertEqual(items,['Kept','Rejected','Unreviewed'])
    def test_each_next_step_message_and_constant_hint_height(self):
        import numpy as np
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as d:
            w,panel=self.panel(Path(d));w.resize(1600,950);w.sidebar.show();w.show();w.show_lidar_camera_calibration();app.processEvents()
            im=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000)
            heights=[]
            def check(message):
                panel.update_keep();self.assertEqual(panel.next_step(),message);self.assertIn(f'<b>{message}</b>',panel.hint.text());self.assertIn(MOUSE_HINT,panel.hint.text());app.processEvents();heights.append(panel.hint.height())
            panel.pair=None;check('Open a dataset or load a pair to begin.')
            panel.pair=(im,pc,np.zeros((8,8,3),np.uint8),'/camera','/cloud');panel.key='k';panel.reviews={'k':{'decision':'unreviewed'}};panel.intrinsics=None;panel.pose=None;panel.selection=None;panel.fit=None;panel.review_changed=False
            check('Next: load the camera intrinsics, so the board can be found in the photo.')
            panel.intrinsics=('K','D',(60,40));panel.pose=None;check('The board was not found in this photo. Reject the pair (R) or check the target settings.')
            saved=panel.reviews;panel.reviews={panel.key:{'decision':'reject'}};check('This pair is rejected. The board was not found in its photo.');panel.reviews=saved
            panel.pose={};panel.reviews={'k':{'decision':'reject'}};panel.selection=None;check('This pair is rejected. To keep it, select the board and fit it.')
            panel.reviews={'k':{'decision':'unreviewed'}};check('Next: hold Shift and drag a box around the board.')
            panel.selection=np.array([True,False]);panel.fit=None;check('Next: press Fit plane (F), drag another box to trim the selection, or hold Ctrl + Shift and drag to remove points.')
            panel.fit={'inliers':np.zeros(2,bool),'rms_m':.001,'extent_m':(.1,.1)};panel.reviews={'k':{'decision':'keep'}};panel.review_changed=True;check('Next: check that red covers only the board. Cut out anything else with Ctrl + Shift + drag, then press Keep (K) to save it.')
            panel.review_changed=False;check('Saved. Go to the next pair.')
            self.assertEqual(len(set(heights)),1)
    def test_keep_is_disabled_until_refit_and_shortcuts_respect_button_state(self):
        import numpy as np
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as d:
            w,panel=self.panel(Path(d))
            im=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000)
            panel.pair=(im,pc,np.zeros((8,8,3),np.uint8),'/camera','/cloud');panel.key='k';panel.reviews={'k':{'decision':'keep'}}
            panel.xyz=np.array([[0,0,0],[1,0,0],[0,1,0]],np.float32);panel.colors=np.ones((3,4),np.float32);panel.selection=np.array([True,True,False]);panel.fit={'inliers':np.array([True,False,False]),'rms_m':.001,'extent_m':(.1,.1)};panel.pose={};panel.intrinsics=('K','D',(60,40));panel.review_changed=False;panel.update_keep()
            self.assertFalse(panel.keep_button.isEnabled());self.assertEqual(panel.keep_button.toolTip(),'Already kept.');self.assertEqual(panel.next_step(),'Saved. Go to the next pair.')
            shortcuts={shortcut.key().toString():shortcut for shortcut in panel.findChildren(QtWidgets.QShortcut)}
            with patch.object(panel,'decision') as decision:
                shortcuts['K'].activated.emit();decision.assert_not_called()
                panel.reviews={'k':{'decision':'reject'}};panel.update_keep();shortcuts['R'].activated.emit();decision.assert_not_called()
                panel.reviews={'k':{'decision':'unreviewed'}};panel.update_keep();shortcuts['U'].activated.emit();decision.assert_not_called()
                panel.reviews={'k':{'decision':'keep'}};panel.review_changed=True;panel.update_keep();shortcuts['R'].activated.emit();self.assertEqual(decision.call_args.args[0],'reject')
            with patch('cortex_perception.lidar_camera_panel.fit_plane',return_value={'normal':np.array([0,0,1.]),'center':np.zeros(3),'rms_m':.001,'extent_m':np.array([.1,.1]),'inliers':np.array([True,False])}),patch.object(panel.view,'set_cloud'):
                panel.review_changed=False;panel.fit_selected()
            self.assertTrue(panel.keep_button.isEnabled());self.assertEqual(panel.keep_button.toolTip(),'Save the new fit (K)');self.assertEqual(panel.next_step(),'Next: check that red covers only the board. Cut out anything else with Ctrl + Shift + drag, then press Keep (K) to save it.')
            with patch.object(panel,'decision') as decision:
                shortcuts['K'].activated.emit();self.assertEqual(decision.call_args.args[0],'keep')
    def test_filter_steps_in_both_directions_and_stops_at_the_ends(self):
        with tempfile.TemporaryDirectory() as d:
            w,panel=self.panel(Path(d));decisions=['reject','unreviewed','keep','reject','unreviewed','keep']
            panel.window.timeline=object();panel.dataset={'pairs':[{'image_source':'a.mcap','image_record_ns':100+i,'cloud_record_ns':200+i} for i in range(len(decisions))]}
            panel.reviews={f'r{i}':{'source':'a.mcap','image_record_ns':100+i,'lidar_record_ns':200+i,'decision':state} for i,state in enumerate(decisions)}
            panel.filter_combo.setCurrentText('Unreviewed');panel.dataset_index=0
            def open_pair(index):panel.dataset_index=index
            with patch.object(panel,'open_dataset_pair',side_effect=open_pair):
                panel.step(500_000_000);self.assertEqual(panel.dataset_index,1)
                panel.step(500_000_000);self.assertEqual(panel.dataset_index,4)
                panel.step(500_000_000);self.assertEqual(panel.dataset_index,4);self.assertEqual(panel.status.text(),'No more unreviewed pairs after this one.')
                panel.step(-500_000_000);self.assertEqual(panel.dataset_index,1)
                panel.step(-500_000_000);self.assertEqual(panel.dataset_index,1);self.assertEqual(panel.status.text(),'No more unreviewed pairs before this one.')
                panel.filter_combo.setCurrentText('Kept');self.assertEqual(panel.dataset_index,1)
                panel.dataset_index=5;panel.filter_combo.setCurrentText('All pairs');panel.step(500_000_000);self.assertEqual(panel.dataset_index,5);self.assertEqual(panel.status.text(),'No more pairs after this one.')
    def test_dataset_opens_on_the_first_pair_matching_the_filter(self):
        with tempfile.TemporaryDirectory() as d:
            w,panel=self.panel(Path(d));directory,manifest,_=self.dataset(panel,Path(d),['reject','unreviewed','reject'])
            with patch.object(panel,'open_dataset_pair') as opened:
                panel.set_dataset(directory,manifest)
            opened.assert_called_once_with(1);self.assertEqual(panel.filter_combo.currentText(),'Not rejected')
            directory,manifest,_=self.dataset(panel,Path(d),['reject','unreviewed']);panel.filter_combo.setCurrentText('Kept')
            with patch.object(panel,'open_dataset_pair') as opened:
                panel.set_dataset(directory,manifest)
            opened.assert_called_once_with(0)
    def test_progress_counts_update_after_a_decision(self):
        import numpy as np
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w,panel=self.panel(root);directory,manifest,_=self.dataset(panel,root,['keep','reject','unreviewed','unreviewed'])
            with patch.object(panel,'open_dataset_pair'):
                panel.set_dataset(directory,manifest)
            self.assertEqual(panel.progress.text(),'1 kept · 2 to review · 1 rejected')
            im=SimpleNamespace(source='a.mcap',record_ns=100,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=200,header_ns=900_000)
            panel.pair=(im,pc,np.zeros((8,8,3),np.uint8),'/camera','/cloud');panel.key='r0';panel.reviews['r0']['note']='old note';panel.analyze_camera=lambda:None
            panel.decision('reject')
            self.assertEqual(panel.progress.text(),'0 kept · 2 to review · 2 rejected');self.assertNotIn('note',panel.reviews['r0'])
    def test_intrinsics_auto_loads_most_common_matching_file(self):
        import hashlib
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w,panel=self.panel(root);path=root/'cam.yaml';path.write_text('distortion_model: plumb_bob\ncamera_matrix:\n  data: [80, 0, 30, 0, 80, 20, 0, 0, 1]\ndistortion_coefficients:\n  data: [0, 0, 0, 0, 0]\nimage_width: 60\nimage_height: 40\n');digest=hashlib.sha256(path.read_bytes()).hexdigest()
            directory,manifest,reviews=self.dataset(panel,root,['keep'])
            reviews['r0'].update(intrinsics_path=str(path),intrinsics_sha256=digest);reviews['r1']=dict(reviews['r0']);reviews['r2']={**reviews['r0'],'intrinsics_path':str(root/'other.yaml'),'intrinsics_sha256':'other'}
            (directory/'reviews.json').write_text(__import__('json').dumps({'version':1,'pairs':reviews}))
            with patch.object(panel,'open_dataset_pair'),patch.object(QtWidgets.QMessageBox,'warning') as warning:
                panel.set_dataset(directory,manifest)
            warning.assert_not_called();self.assertIsNotNone(panel.intrinsics);self.assertEqual(panel.intrinsics[2],(60,40));self.assertEqual(panel.intrinsics_path,str(path.resolve()));self.assertEqual(panel.intrinsics_hash,digest)
            self.assertEqual(panel.intrinsic_label.text(),'cam.yaml');self.assertIn(str(path.resolve()),panel.intrinsic_label.toolTip());self.assertIn('automatically',panel.intrinsic_label.toolTip())
    def test_intrinsics_autoload_ignores_changed_or_missing_files_and_loaded_intrinsics(self):
        import hashlib
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);w,panel=self.panel(root);path=root/'cam.yaml';path.write_text('distortion_model: plumb_bob\ncamera_matrix:\n  data: [80, 0, 30, 0, 80, 20, 0, 0, 1]\ndistortion_coefficients:\n  data: [0, 0, 0, 0, 0]\nimage_width: 60\nimage_height: 40\n');digest=hashlib.sha256(path.read_bytes()).hexdigest()
            path.write_text('changed')
            directory,manifest,reviews=self.dataset(panel,root,['keep']);reviews['r0'].update(intrinsics_path=str(path),intrinsics_sha256=digest);(directory/'reviews.json').write_text(__import__('json').dumps({'version':1,'pairs':reviews}))
            with patch.object(panel,'open_dataset_pair'),patch.object(QtWidgets.QMessageBox,'warning') as warning:
                panel.set_dataset(directory,manifest)
            warning.assert_not_called();self.assertIsNone(panel.intrinsics);self.assertEqual(panel.intrinsic_label.text(),'No intrinsics selected')
            missing=root/'gone.yaml';reviews['r0'].update(intrinsics_path=str(missing),intrinsics_sha256=digest);(directory/'reviews.json').write_text(__import__('json').dumps({'version':1,'pairs':reviews}))
            with patch.object(panel,'open_dataset_pair'),patch.object(QtWidgets.QMessageBox,'warning') as warning:
                panel.set_dataset(directory,manifest)
            warning.assert_not_called();self.assertIsNone(panel.intrinsics)
            sentinel=('K','D',(60,40));panel.intrinsics=sentinel;panel.intrinsics_path='/keep.yaml';panel.intrinsics_hash='abc';panel.intrinsic_label.setText('keep.yaml');panel.intrinsic_label.setToolTip('/keep.yaml')
            reviews['r0'].update(intrinsics_path=str(path),intrinsics_sha256=hashlib.sha256(path.read_bytes()).hexdigest());(directory/'reviews.json').write_text(__import__('json').dumps({'version':1,'pairs':reviews}))
            with patch.object(panel,'open_dataset_pair'):
                panel.set_dataset(directory,manifest)
            self.assertIs(panel.intrinsics,sentinel);self.assertEqual(panel.intrinsics_path,'/keep.yaml');self.assertEqual(panel.intrinsics_hash,'abc');self.assertEqual(panel.intrinsic_label.text(),'keep.yaml');self.assertEqual(panel.intrinsic_label.toolTip(),'/keep.yaml')

class RemoveZoneTests(unittest.TestCase):
    def panel(self,root,rows=5,cols=8):
        import numpy as np
        from types import SimpleNamespace
        w=Window(settings=settings(root));self.addCleanup(w.close);w.schedule=lambda:None;w.project_path=root/'p.cortex.json';panel=w.lidar_camera_page
        panel.review_path=root/'lidar_camera_calibration'/'reviews.json';panel.review_path.parent.mkdir(parents=True,exist_ok=True)
        x=np.repeat(np.linspace(-.2,.2,cols),rows);y=np.tile(np.linspace(-.1,.1,rows),cols);xyz=np.column_stack([x,y,np.zeros(len(x))]).astype(np.float32)
        im=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000)
        panel.pair=(im,pc,None,'/camera','/cloud');panel.key=panel.pair_key(im,pc,'/camera','/cloud');panel.xyz=xyz;panel.colors=np.ones((len(xyz),4),np.float32);panel.selection=np.ones(len(xyz),bool);panel.removed=None;panel.fit=None;panel.pose={};panel.reviews={};panel.analyze_camera=lambda:None
        return panel,xyz
    def rect(self):return QtCore.QRect(0,0,10,10)
    def test_removal_before_fit_shrinks_selection_and_records_removed(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,xyz=self.panel(Path(d));mask=np.zeros(len(xyz),bool);mask[:8]=True
            with patch.object(panel,'rectangle_mask',return_value=mask),patch.object(panel.view,'set_cloud') as set_cloud:panel.remove_rectangle(self.rect())
            self.assertIsNone(panel.fit);self.assertTrue(np.array_equal(panel.selection,~mask));self.assertTrue(np.array_equal(panel.removed,mask));self.assertTrue(panel.review_changed)
            self.assertTrue(set_cloud.called);self.assertEqual(panel.metrics.text(),'32 points selected');self.assertTrue(panel.fit_button.isEnabled());self.assertFalse(panel.keep_button.isEnabled())
    def test_removal_after_fit_refits_and_excludes_removed_points(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,xyz=self.panel(Path(d));mask=np.zeros(len(xyz),bool);mask[:8]=True
            with patch.object(panel.view,'set_cloud'):panel.fit_selected()
            self.assertIsNotNone(panel.fit)
            with patch.object(panel,'rectangle_mask',return_value=mask),patch.object(panel.view,'set_cloud') as set_cloud:panel.remove_rectangle(self.rect())
            self.assertIsNotNone(panel.fit);self.assertTrue(np.array_equal(panel.selection,~mask));self.assertTrue(np.array_equal(panel.removed,mask));self.assertFalse(panel.fit['inliers'][mask].any());self.assertTrue(panel.fit['inliers'].any());self.assertTrue(set_cloud.called)
    def test_no_hit_and_whole_selection_are_refused(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,xyz=self.panel(Path(d));sentinel={'inliers':np.zeros(len(xyz),bool)};panel.fit=sentinel;panel.review_changed=False
            with patch.object(panel,'rectangle_mask',return_value=np.zeros(len(xyz),bool)),patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(panel.view,'set_cloud') as set_cloud:
                panel.remove_rectangle(self.rect());warning.assert_not_called();set_cloud.assert_not_called()
            self.assertIn('No selected points',panel.status.text());self.assertTrue(panel.selection.all());self.assertIsNone(panel.removed);self.assertIs(panel.fit,sentinel);self.assertFalse(panel.review_changed)
            selection=panel.selection.copy()
            with patch.object(panel,'rectangle_mask',return_value=selection.copy()),patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(panel.view,'set_cloud') as set_cloud:
                panel.remove_rectangle(self.rect());warning.assert_called_once();set_cloud.assert_not_called()
            self.assertEqual(warning.call_args.args[1],'Whole selection');self.assertIn('whole selection',warning.call_args.args[2]);self.assertIn('Clear',warning.call_args.args[2]);self.assertTrue(np.array_equal(panel.selection,selection));self.assertIsNone(panel.removed);self.assertIs(panel.fit,sentinel);self.assertFalse(panel.review_changed)
    def test_failed_refit_keeps_the_removal_and_clears_the_plane_and_edges(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,xyz=self.panel(Path(d),rows=3,cols=4);mask=np.zeros(len(xyz),bool);mask[:4]=True
            with patch.object(panel.view,'set_cloud'):panel.fit_selected()
            self.assertIsNotNone(panel.fit);panel.edges={'left':np.zeros((1,3))};panel.edges_available=True
            with patch.object(panel,'rectangle_mask',return_value=mask),patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(panel.view,'set_cloud') as set_cloud:panel.remove_rectangle(self.rect())
            warning.assert_called_once();self.assertEqual(warning.call_args.args[1],'Plane fit failed');self.assertIsNone(panel.fit);self.assertIsNone(panel.edges);self.assertFalse(panel.edges_available);self.assertTrue(np.array_equal(panel.selection,~mask));self.assertTrue(np.array_equal(panel.removed,mask));self.assertTrue(panel.review_changed);self.assertEqual(panel.metrics.text(),'8 points selected');self.assertTrue(set_cloud.called)
    def test_clear_resets_removed(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,xyz=self.panel(Path(d));panel.removed=np.zeros(len(xyz),bool);panel.removed[:3]=True;panel.selection=np.ones(len(xyz),bool);panel.fit={'inliers':np.ones(len(xyz),bool)}
            with patch.object(panel.view,'set_cloud'):panel.clear_selection()
            self.assertIsNone(panel.selection);self.assertIsNone(panel.removed);self.assertIsNone(panel.fit);self.assertTrue(panel.review_changed)
    def test_keep_becomes_available_after_removal_on_a_kept_pair(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,xyz=self.panel(Path(d));mask=np.zeros(len(xyz),bool);mask[:8]=True
            with patch.object(panel.view,'set_cloud'):panel.fit_selected()
            panel.pose={};panel.reviews={panel.key:{'decision':'keep'}};panel.mark_saved();panel.update_keep();self.assertFalse(panel.keep_button.isEnabled())
            with patch.object(panel,'rectangle_mask',return_value=mask),patch.object(panel.view,'set_cloud'):panel.remove_rectangle(self.rect())
            self.assertTrue(panel.keep_button.isEnabled());self.assertEqual(panel.keep_button.toolTip(),'Save the new fit (K)')
    def test_corner_removal_does_not_make_a_normal_plane_oversized(self):
        import numpy as np
        with tempfile.TemporaryDirectory() as d:
            panel,_=self.panel(Path(d));width,height=.594,.42;xs,ys=np.meshgrid(np.linspace(-width/2,width/2,33),np.linspace(-height/2,height/2,23));xyz=np.column_stack([xs.ravel(),ys.ravel(),np.zeros(xs.size)]).astype(np.float32)
            panel.xyz=xyz;panel.colors=np.ones((len(xyz),4),np.float32);panel.selection=np.ones(len(xyz),bool);panel.removed=None;panel.fit=None;mask=(xyz[:,0]>width/2-.14)&(xyz[:,1]>height/2-.10)
            with patch.object(panel.view,'set_cloud'):panel.fit_selected()
            with patch.object(panel,'rectangle_mask',return_value=mask),patch.object(panel.view,'set_cloud'):panel.remove_rectangle(self.rect())
            self.assertIsNotNone(panel.fit);np.testing.assert_allclose(panel.fit['extent_m'],[width,height],atol=.005);self.assertFalse(panel.metrics.text().startswith('Larger than the board'))
    def test_save_and_reload_round_trip_and_old_review_without_removed(self):
        import json,numpy as np
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);panel,xyz=self.panel(root);mask=np.zeros(len(xyz),bool);mask[:8]=True
            with patch.object(panel.view,'set_cloud'):panel.fit_selected()
            with patch.object(panel,'rectangle_mask',return_value=mask),patch.object(panel.view,'set_cloud'):panel.remove_rectangle(self.rect())
            selection=panel.selection.copy();removed=panel.removed.copy()
            with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'question') as question,patch.object(panel.view,'set_cloud'):
                panel.decision('keep')
            warning.assert_not_called();question.assert_not_called();saved=json.loads(panel.review_path.read_text())['pairs'][panel.key];self.assertEqual(saved['removed_indices'],np.flatnonzero(removed).tolist());self.assertEqual(saved['selection_indices'],np.flatnonzero(selection).tolist())
            panel.selection=None;panel.removed=None;panel.fit=None;panel.xyz=None;panel.pair=None;panel.reviews={}
            from types import SimpleNamespace
            im=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);pc=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000)
            with patch.object(panel.view,'set_cloud'),patch.object(panel,'refresh_track'):panel.loaded((im,pc,np.zeros((8,8,3),np.uint8),(xyz,np.ones((len(xyz),4),np.float32)),'/camera','/cloud'))
            self.assertTrue(np.array_equal(panel.selection,selection));self.assertTrue(np.array_equal(panel.removed,removed))
            data=json.loads(panel.review_path.read_text());data['pairs'][panel.key].pop('removed_indices',None);panel.review_path.write_text(json.dumps(data))
            panel.selection=None;panel.removed=None;panel.fit=None;panel.xyz=None;panel.pair=None;panel.reviews={}
            with patch.object(panel.view,'set_cloud'),patch.object(panel,'refresh_track'):panel.loaded((im,pc,np.zeros((8,8,3),np.uint8),(xyz,np.ones((len(xyz),4),np.float32)),'/camera','/cloud'))
            self.assertTrue(np.array_equal(panel.selection,selection));self.assertIsNone(panel.removed)
