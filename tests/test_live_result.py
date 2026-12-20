import copy
import hashlib
import json
import tempfile
import threading
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import cv2
import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
from PyQt5.QtTest import QTest
from cortex_perception.app import Window
from cortex_perception.camera_calibration import Board
from cortex_perception.lidar_camera import pair_errors, solve_reviews
import cortex_perception.lidar_camera_panel as panel_module
from cortex_perception.lidar_camera_panel import PROJECTION_TIP, tilt_message
from cortex_perception.project import Project
from cortex_perception.timeline import BagInfo, SequenceTimeline
from cortex_perception.widgets import to_qimage

if QtWidgets.QApplication.instance() is None: QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

W,H=1280,720
K=np.array([[800.,0,640.],[0,800.,360.],[0,0,1.]])
BOARD=Board('checkerboard',9,6,.04,.015);BOARD_DICT=BOARD.to_dict();WIDTH=.594;CX=.16;CY=(6-1)*.04/2
TRUE_R=np.eye(3);TRUE_T=np.array([.05,-.03,.1])

def synthetic_row(tilt=(.05,-.03,.02),position=(.15,-.08,1.5),translation=TRUE_T):
    rb=cv2.Rodrigues(np.asarray(tilt,float))[0];tb=np.asarray(position,float)
    normal=rb[:,2];center=rb@np.array([CX,CY,0.])+tb;cn=normal if normal@center>0 else -normal
    pcenter=TRUE_R.T@(center-translation);pnormal=TRUE_R.T@normal
    if pnormal@pcenter<0:pnormal=-pnormal
    xs,ys=np.meshgrid(np.linspace(-.12,.12,5),np.linspace(-.08,.08,4))
    board_pts=np.column_stack([CX+xs.ravel(),CY+ys.ravel(),np.zeros(xs.size)])
    plane_points=(TRUE_R@(rb@board_pts.T+tb[:,None]-translation[:,None])).T
    left=[];right=[];midpoints=[]
    for y in CY+np.array([-.12,-.06,0,.06,.12]):
        for x,store in ((CX-WIDTH/2,left),(CX+WIDTH/2,right),(CX,midpoints)):
            cam=rb@np.array([x,y,0.])+tb;store.append(TRUE_R.T@(cam-translation))
    return {'decision':'keep','camera_normal':cn.tolist(),'camera_center':center.tolist(),'plane':{'normal':pnormal.tolist(),'center':pcenter.tolist(),'rms_m':.001,'extent_m':[WIDTH,.42],'inlier_count':len(plane_points),'inlier_indices':list(range(len(plane_points)))},'camera_rvec':cv2.Rodrigues(rb)[0].ravel().tolist(),'camera_tvec':tb.tolist(),'board':copy.deepcopy(BOARD_DICT),'sheet_width_m':WIDTH,'plane_points_m':plane_points.tolist(),'edges':{'left':np.array(left).tolist(),'right':np.array(right).tolist(),'midpoints':np.array(midpoints).tolist()},'plane_points':plane_points.tolist()}

def settings(folder):return QtCore.QSettings(str(Path(folder)/'settings.ini'),QtCore.QSettings.IniFormat)

class PanelCase(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        self.root=Path(self.temp.name);self.w=Window(settings=settings(self.root));self.addCleanup(self.w.close);self.w.schedule=lambda:None;self.w.project_path=self.root/'P.cortex.json';self.w.project=Project('P')
        self.panel=self.w.lidar_camera_page;self.panel.review_path=self.root/'lidar_camera_calibration'/'reviews.json';self.panel.review_path.parent.mkdir(parents=True,exist_ok=True)
        self.intrinsics_file=self.root/'camera.yaml';self.intrinsics_file.write_bytes(b'intrinsics: test\n');self.digest=hashlib.sha256(self.intrinsics_file.read_bytes()).hexdigest()
        self.panel.intrinsics=(K,np.zeros(5),(W,H));self.panel.intrinsics_path=str(self.intrinsics_file.resolve());self.panel.intrinsics_hash=self.digest;self.panel.intrinsic_label.setText(self.intrinsics_file.name);self.panel.intrinsic_label.setToolTip(self.panel.intrinsics_path);self.panel.sync_intrinsics()
    def wait_live(self,timeout=10.):
        deadline=time.monotonic()+timeout
        while (self.panel.live_active is not None or self.panel.live_pending is not None) and time.monotonic()<deadline:QTest.qWait(10)
        self.assertIsNone(self.panel.live_active);self.assertIsNone(self.panel.live_pending)
    def make_rows(self,tilts):
        rows=[]
        for index,tilt in enumerate(tilts):
            row=synthetic_row(tilt);row.update({'_tilt':tilt,'id':f'k{index}','key':f'k{index}','source':'a.mcap','image_record_ns':100+index,'lidar_record_ns':200+index,'camera_topic':'/camera','cloud_topic':'/cloud','intrinsics_sha256':self.digest});rows.append(row)
        return rows
    def install(self,rows):
        self.panel.reviews={row['key']:copy.deepcopy(row) for row in rows};self.panel.refresh_saved();self.panel.update_kept();return rows
    def set_current(self,row,key=None,image=None):
        panel=self.panel;key=row.get('key','k') if key is None else key;xyz=np.asarray(row['plane_points_m'],float)
        panel.xyz=xyz;panel.colors=np.ones((len(xyz),4),np.float32);panel.selection=None;panel.removed=None;panel.review_changed=False
        panel.fit={'normal':np.asarray(row['plane']['normal'],float),'center':np.asarray(row['plane']['center'],float),'rms_m':.001,'extent_m':np.asarray(row['plane']['extent_m'],float),'inliers':np.ones(len(xyz),bool)}
        panel.edges={'left':np.asarray(row['edges']['left'],float),'right':np.asarray(row['edges']['right'],float),'midpoints':np.asarray(row['edges']['midpoints'],float),'indices':np.zeros(0,dtype=int)};panel.edges_available=True
        panel.pose={'rvec':row['camera_rvec'],'tvec':row['camera_tvec'],'camera_normal':row['camera_normal'],'camera_center':row['camera_center'],'corners':[[400.,300.],[500.,300.],[400.,400.]],'corner_count':3,'reprojection_rms_px':.1}
        image=np.zeros((H,W,3),np.uint8) if image is None else image
        im=SimpleNamespace(source=row.get('source','a.mcap'),record_ns=row.get('image_record_ns',100),header_ns=1_000_000)
        pc=SimpleNamespace(source=row.get('source','a.mcap'),record_ns=row.get('lidar_record_ns',200),header_ns=900_000)
        panel.pair=(im,pc,image,row.get('camera_topic','/camera'),row.get('cloud_topic','/cloud'));panel.key=key;panel.mark_saved();return panel

class LiveUpdateTests(PanelCase):
    def test_window_construction_does_not_solve(self):
        with patch.object(panel_module,'solve_reviews') as solve:
            window=Window(settings=settings(self.root/'constructed'));self.addCleanup(window.close);window.schedule=lambda:None
        solve.assert_not_called()
        self.assertFalse(hasattr(panel_module,'live_solver_ms'));self.assertFalse(hasattr(panel_module,'live_solver_benchmark'))

    def test_live_updates_on_keep_reject_reset_refit_and_opening(self):
        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04),(.3,.25,.1))))
        self.panel.request_live_result(reset_history=True);self.wait_live()
        self.assertEqual(self.panel.result['pair_count'],4);self.assertTrue(self.panel.result['view_count']>=3)
        self.assertFalse((self.panel.review_path.parent/'experimental_extrinsics.json').exists())
        saved_before=self.panel.review_path.read_bytes() if self.panel.review_path.exists() else None
        self.panel.request_live_result();self.wait_live()
        self.assertEqual(self.panel.review_path.read_bytes() if self.panel.review_path.exists() else None,saved_before)
        self.set_current(rows[0],key=rows[0]['key']);self.panel.analyze_camera=lambda:None
        with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'question') as question:
            self.panel.decision('reject');self.wait_live();self.assertEqual(self.panel.result['pair_count'],3);warning.assert_not_called();question.assert_not_called()
        self.set_current(rows[1],key=rows[1]['key']);self.panel.analyze_camera=lambda:None
        with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'question') as question:
            self.panel.decision('unreviewed');self.wait_live()
        warning.assert_not_called();question.assert_not_called();self.assertIsNone(self.panel.result);self.assertEqual(self.panel.live_reason,'Fewer than 3 kept pairs.')
        self.assertFalse(self.panel.rgb.isEnabled());self.assertFalse(self.panel.projection.isEnabled());self.assertFalse(self.panel.rgb.isChecked());self.assertFalse(self.panel.projection.isChecked());self.assertIn('Fewer than 3',self.panel.rgb.toolTip());self.assertIn('Fewer than 3',self.panel.projection.toolTip())
        self.assertFalse((self.panel.review_path.parent/'experimental_extrinsics.json').exists())

        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04))))
        self.panel.request_live_result(reset_history=True);self.wait_live();before=copy.deepcopy(self.panel.result)
        self.set_current(rows[0],key=rows[0]['key']);self.panel.analyze_camera=lambda:None
        self.panel.fit['center']=np.asarray(self.panel.fit['center'])+np.array([.003,0,0]);self.panel.review_changed=True
        with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'question') as question:
            self.panel.decision('keep');self.wait_live()
        warning.assert_not_called();question.assert_not_called();saved=json.loads(self.panel.review_path.read_text())['pairs'][rows[0]['key']]
        np.testing.assert_allclose(saved['plane']['center'],self.panel.fit['center'].tolist(),atol=1e-9)
        self.assertEqual(self.panel.result['pair_count'],3)
        self.assertGreater(float(np.linalg.norm(np.asarray(self.panel.result['translation_m'])-np.asarray(before['translation_m']))),0)

        dataset_rows=self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04)))
        reviews={row['key']:row for row in dataset_rows};directory=self.root/'dataset';directory.mkdir();(directory/'reviews.json').write_text(json.dumps({'version':1,'pairs':reviews}))
        self.w.timeline=SimpleNamespace(bags=[SimpleNamespace(path='a.mcap')])
        self.panel.camera.addItem('/camera');self.panel.cloud.addItem('/cloud')
        manifest={'version':1,'camera_topic':'/camera','cloud_topic':'/cloud','max_skew_ns':50_000_000,'pairs':[{'sample_source':'a.mcap','sample_record_ns':row['image_record_ns'],'image_source':'a.mcap','image_record_ns':row['image_record_ns'],'cloud_source':'a.mcap','cloud_record_ns':row['lidar_record_ns']} for row in dataset_rows]}
        with patch.object(self.panel,'open_dataset_pair'),patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'question') as question:
            self.panel.set_dataset(directory,manifest);self.wait_live()
        warning.assert_not_called();question.assert_not_called();self.assertIsNotNone(self.panel.result);self.assertEqual(self.panel.result['pair_count'],3)
        self.assertFalse((directory/'experimental_extrinsics.json').exists())

        timeline_rows=self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04)))
        timeline_reviews={row['key']:row for row in timeline_rows}
        (self.root/'lidar_camera_calibration'/'reviews.json').write_text(json.dumps({'version':1,'pairs':timeline_reviews}))
        bag=BagInfo('/data/a.mcap',0,1_000_000_000,{'/camera':'sensor_msgs/msg/Image','/cloud':'sensor_msgs/msg/PointCloud2'})
        self.w.timeline=SequenceTimeline([bag]);self.w.project=Project('P');self.w.project.image_topic='/camera';self.w.project.cloud_topic='/cloud';self.w.project_path=self.root/'P.cortex.json';self.panel.dataset=None;self.panel.dataset_dir=None;self.panel.reviews={}
        self.panel.refresh();self.wait_live()
        self.assertIsNotNone(self.panel.result);self.assertEqual(self.panel.result['pair_count'],3)

    def test_live_never_dialogs_includes_oversized_and_writes_no_extrinsics(self):
        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04))))
        for row in self.panel.reviews.values():row['plane']['extent_m']=[1.6,.74]
        with patch.object(panel_module,'save_json') as save,patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'information') as information,patch.object(QtWidgets.QMessageBox,'question') as question:
            self.panel.request_live_result(reset_history=True);self.wait_live()
        save.assert_not_called();warning.assert_not_called();information.assert_not_called();question.assert_not_called()
        self.assertIsNotNone(self.panel.result);self.assertEqual(self.panel.live_readout.warning.text(),'3 of 3 kept pairs have a plane larger than the board.');self.assertFalse((self.panel.review_path.parent/'experimental_extrinsics.json').exists())
        mixed=self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.37,-.04)));mixed[1]['sheet_width_m']=.7;self.install(mixed)
        with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'information') as information,patch.object(QtWidgets.QMessageBox,'question') as question:
            self.panel.request_live_result();self.wait_live()
        warning.assert_not_called();information.assert_not_called();question.assert_not_called();self.assertIsNone(self.panel.result);self.assertEqual(self.panel.live_readout.reason.text(),'Use the same sheet width for all kept pairs.')
        self.assertIn('same sheet width',self.panel.projection.toolTip())

    def test_button_and_live_produce_the_same_transform_and_only_button_writes(self):
        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04))))
        self.panel.request_live_result(reset_history=True);self.wait_live()
        live=copy.deepcopy(self.panel.result);self.assertFalse((self.panel.review_path.parent/'experimental_extrinsics.json').exists())
        with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'information') as information,patch.object(QtWidgets.QMessageBox,'question') as question:
            self.panel.solve()
        warning.assert_not_called();information.assert_called_once();question.assert_not_called()
        target=self.panel.review_path.parent/'experimental_extrinsics.json';self.assertTrue(target.exists())
        button=json.loads(target.read_text());np.testing.assert_allclose(button['rotation'],live['rotation'],atol=1e-12);np.testing.assert_allclose(button['translation_m'],live['translation_m'],atol=1e-12)
        self.assertEqual(button['pair_count'],live['pair_count']);self.assertEqual(button['view_count'],live['view_count']);self.assertEqual(button['tilt_count'],live['tilt_count'])
        for left,right in zip(button['residuals'],live['residuals']):
            for key in ('normal_error_deg','plane_error_m','side_error_m','edge_error_px'):
                if left.get(key) is None:self.assertIsNone(right.get(key))
                else:self.assertAlmostEqual(left[key],right[key],places=10)

    def test_background_applies_only_the_newest_request(self):
        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04),(.3,.25,.1),(-.3,-.2,.15))))
        started=threading.Event();release=threading.Event();calls=[]
        def fake(rows,matrix=None):
            calls.append(len(rows))
            if len(calls)==1:started.set();release.wait(5)
            return {'rotation':np.eye(3).tolist(),'translation_m':[len(rows)*.01,0,0],'pair_count':len(rows),'view_count':1,'tilt_count':1,'residuals':[],'method':'planes'}
        with patch.object(panel_module,'solve_reviews',side_effect=fake),patch.object(QtWidgets.QMessageBox,'warning') as warning:
            self.panel.reviews={row['key']:copy.deepcopy(row) for row in rows[:3]};self.panel.request_live_result(reset_history=True)
            self.assertTrue(started.wait(2))
            self.panel.reviews={row['key']:copy.deepcopy(row) for row in rows[:4]};self.panel.request_live_result()
            self.panel.reviews={row['key']:copy.deepcopy(row) for row in rows[:5]};self.panel.request_live_result()
            self.assertEqual(calls,[3]);self.assertIsNotNone(self.panel.live_pending);release.set()
            self.wait_live();QTest.qWait(40)
        warning.assert_not_called();self.assertEqual(calls,[3,5]);self.assertEqual(self.panel.result['pair_count'],5);np.testing.assert_allclose(self.panel.result['translation_m'],[.05,0,0]);self.assertIsNone(self.panel.live_pending);self.assertFalse((self.panel.review_path.parent/'experimental_extrinsics.json').exists())

class ReadoutTests(PanelCase):
    def test_no_result_reasons_and_checkbox_state(self):
        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05))))
        self.panel.request_live_result(reset_history=True);self.wait_live()
        self.assertIsNone(self.panel.result);self.assertEqual(self.panel.live_readout.reason.text(),'Fewer than 3 kept pairs.')
        toggles=self.make_rows(((.05,-.03,.02),));rows=[copy.deepcopy(toggles[0]) for _ in range(3)]
        for index,row in enumerate(rows):row.update(id=f'c{index}',key=f'c{index}',image_record_ns=300+index,lidar_record_ns=400+index)
        self.install(rows)
        self.panel.request_live_result();self.wait_live()
        reason=tilt_message(1);self.assertEqual(self.panel.live_readout.reason.text(),reason);self.assertIn('show only 1 clearly different board tilt.',reason)
        self.assertFalse(self.panel.projection.isEnabled());self.assertEqual(self.panel.projection.toolTip(),reason)
        self.panel.result={'rotation':np.eye(3).tolist(),'translation_m':[0,0,0],'pair_count':3,'view_count':2,'tilt_count':1,'residuals':[]}
        self.panel.update_rgb();self.assertTrue(self.panel.rgb.isEnabled());self.assertTrue(self.panel.projection.isEnabled());self.assertEqual(self.panel.projection.toolTip(),PROJECTION_TIP)

    def test_pair_readout_states_same_view_and_last_change(self):
        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04))))
        self.panel.dataset={'pairs':[{'image_source':'x','image_record_ns':1,'cloud_record_ns':2} for _ in range(11)]+[{'image_source':rows[0]['source'],'image_record_ns':rows[0]['image_record_ns'],'cloud_record_ns':rows[0]['lidar_record_ns']}]}
        self.panel.request_live_result(reset_history=True);self.wait_live();first=copy.deepcopy(self.panel.result)
        self.set_current(rows[0],key=rows[0]['key']);self.panel.update_readout()
        self.assertEqual(self.panel.live_readout.summary.text(),'3 kept · 3 views · 3 tilts');self.assertEqual(self.panel.live_readout.state.text(),'in the result')
        errors=pair_errors(rows[0],np.asarray(first['rotation']),np.asarray(first['translation_m']),self.panel.intrinsics[0])
        self.assertEqual(self.panel.live_readout.values['Tilt'].text(),f"{errors['normal_error_deg']:.1f}°");self.assertEqual(self.panel.live_readout.values['Distance'].text(),f"{errors['plane_error_m']*1000:.1f} mm");self.assertEqual(self.panel.live_readout.values['Sideways'].text(),f"{errors['side_error_m']*1000:.1f} mm");self.assertEqual(self.panel.live_readout.values['Edges'].text(),f"{errors['edge_error_px']:.1f} px")
        self.panel.fit['center']=np.asarray(self.panel.fit['center'])+np.array([.003,0,0]);self.panel.review_changed=True;self.panel.update_keep()
        self.assertEqual(self.panel.live_readout.state.text(),'not in the result yet');self.assertNotEqual(self.panel.live_readout.values['Distance'].text(),'0.0 mm')
        same=copy.deepcopy(rows[0]);same.update(id='same',key='same',source='b.mcap',image_record_ns=501,lidar_record_ns=502);self.set_current(same,key='same')
        self.panel.review_entry()
        self.panel.reviews.pop('same',None);self.panel.update_readout()
        self.assertEqual(self.panel.live_readout.state.text(),'not in the result yet');self.assertEqual(self.panel.live_readout.same_view.text(),'Same view as pair 12')
        self.panel.reviews['extra']=synthetic_row(tilt=(.3,.25,.1),position=(.2,-.12,1.55),translation=TRUE_T+np.array([.03,-.02,.01]))
        self.panel.reviews['extra'].update({'_tilt':(.3,.25,.1),'id':'extra','key':'extra','source':'a.mcap','image_record_ns':900,'lidar_record_ns':901,'camera_topic':'/camera','cloud_topic':'/cloud','intrinsics_sha256':self.digest})
        self.panel.request_live_result();self.wait_live()
        second=self.panel.result;self.assertIsNotNone(second);self.assertEqual(second['pair_count'],4);angle,movement=panel_module.result_change(first,second);self.assertGreater(angle+movement,0)
        self.assertEqual(self.panel.live_readout.change_value.text(),f'{angle:.2f}° · {movement:.1f} mm');self.assertFalse(self.panel.live_readout.change.isHidden())
        self.assertEqual(panel_module.result_change({'rotation':np.eye(3).tolist(),'translation_m':[0,0,0]},{'rotation':np.eye(3).tolist(),'translation_m':[.01,0,0]})[1],10.0)

    def test_readout_membership_uses_shown_rows_and_saved_plane(self):
        all_rows=self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04),(.3,.25,.1)));rows=all_rows[:3];self.install(rows)
        self.panel.request_live_result(reset_history=True);self.wait_live()
        self.set_current(rows[0],key=rows[0]['key']);self.panel.update_readout();self.assertEqual(self.panel.live_readout.state.text(),'in the result')
        saved=self.panel.reviews[rows[0]['key']]['plane'];center=saved['center'];saved['center']=[center[0]+.002,center[1],center[2]];self.panel.update_readout();self.assertEqual(self.panel.live_readout.state.text(),'not in the result yet')
        saved['center']=center;self.panel.update_readout();self.assertEqual(self.panel.live_readout.state.text(),'in the result')
        extra=all_rows[3];self.panel.reviews[extra['key']]=copy.deepcopy(extra);self.set_current(extra,key=extra['key']);self.panel.update_readout()
        self.assertEqual(self.panel.live_readout.state.text(),'not in the result yet')
        started=threading.Event();release=threading.Event()
        def fake(rows,matrix=None):
            if not started.is_set():started.set();release.wait(5)
            return {'rotation':np.eye(3).tolist(),'translation_m':[len(rows)*.01,0,0],'pair_count':len(rows),'view_count':1,'tilt_count':1,'residuals':[],'method':'planes'}
        with patch.object(panel_module,'solve_reviews',side_effect=fake):
            self.panel.request_live_result();self.assertTrue(started.wait(2))
            self.assertEqual(self.panel.live_readout.state.text(),'updating…');self.assertFalse(self.panel.live_readout.details.isHidden())
            release.set();self.wait_live()
        self.assertEqual(self.panel.live_readout.state.text(),'in the result')

    def test_removed_pair_readout_updates_while_solving_and_after(self):
        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04),(.3,.25,.1))))
        self.panel.request_live_result(reset_history=True);self.wait_live()
        self.set_current(rows[3],key=rows[3]['key']);self.panel.update_readout();self.assertEqual(self.panel.live_readout.state.text(),'in the result')
        started=threading.Event();release=threading.Event()
        def fake(rows,matrix=None):
            if not started.is_set():started.set();release.wait(5)
            return {'rotation':np.eye(3).tolist(),'translation_m':[len(rows)*.01,0,0],'pair_count':len(rows),'view_count':1,'tilt_count':1,'residuals':[],'method':'planes'}
        self.panel.analyze_camera=lambda:None
        with patch.object(panel_module,'solve_reviews',side_effect=fake):
            self.panel.decision('reject');self.assertTrue(started.wait(2))
            self.assertEqual(self.panel.live_readout.state.text(),'updating…');self.assertFalse(self.panel.live_readout.details.isHidden());self.assertEqual(self.panel.live_readout.same_view.text(),'')
            release.set();self.wait_live()
        self.assertEqual(self.panel.result['pair_count'],3);self.assertEqual(self.panel.live_readout.state.text(),'not in the result yet')

    def test_unchanged_button_solve_keeps_last_change(self):
        all_rows=self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04),(.3,.25,.1)));rows=all_rows[:3];self.install(rows)
        self.panel.request_live_result(reset_history=True);self.wait_live();first=copy.deepcopy(self.panel.result)
        self.panel.reviews[all_rows[3]['key']]=copy.deepcopy(all_rows[3]);self.panel.update_kept()
        self.panel.request_live_result();self.wait_live();second=self.panel.result
        angle,movement=panel_module.result_change(first,second);self.assertGreater(angle+movement,0)
        before=f'{angle:.2f}° · {movement:.1f} mm';self.assertEqual(self.panel.live_readout.change_value.text(),before)
        with patch.object(QtWidgets.QMessageBox,'warning') as warning,patch.object(QtWidgets.QMessageBox,'information') as information,patch.object(QtWidgets.QMessageBox,'question') as question:
            self.panel.solve()
        warning.assert_not_called();question.assert_not_called();information.assert_called_once()
        self.assertEqual(self.panel.live_readout.change_value.text(),before);self.assertFalse(self.panel.live_readout.change.isHidden())

class OverlayTests(PanelCase):
    def setup_overlay(self):
        rows=self.install(self.make_rows(((.05,-.03,.02),(-.4,.1,.05),(.2,-.35,-.04))))
        self.panel.request_live_result(reset_history=True);self.wait_live()
        self.set_current(rows[0],key=rows[0]['key']);return rows

    def test_overlay_draws_colours_and_skips_points_behind_or_outside(self):
        rows=self.setup_overlay();draw=np.zeros((H,W,3),np.uint8)
        self.panel.draw_projection(draw,K,np.zeros(5))
        self.assertGreater(int(((draw[:,:,2]>200)&(draw[:,:,1]<80)&(draw[:,:,0]<80)).sum()),0)
        self.assertGreater(int(((draw[:,:,2]>200)&(draw[:,:,1]>150)&(draw[:,:,0]<120)).sum()),0)
        self.assertGreater(int(((draw[:,:,2]<80)&(draw[:,:,1]>200)&(draw[:,:,0]>200)).sum()),0)
        uv,good=self.panel.overlay_project(np.array([[0,0,-1],[1000,0,5]]),np.eye(3),np.zeros(3),K,np.zeros(5))
        self.assertFalse(bool(good[0]));self.assertTrue(bool(good[1]));self.assertTrue(np.isfinite(uv[1]).all() and (uv[1,0]<0 or uv[1,0]>W or uv[1,1]<0 or uv[1,1]>H))
        self.panel.pose=None;self.panel.edges=None;self.panel.xyz=np.array([[0,0,-1],[1000,0,5]],float);self.panel.fit={'normal':np.array(rows[0]['plane']['normal']),'center':np.array(rows[0]['plane']['center']),'inliers':np.array([True,True]),'extent_m':np.array([WIDTH,.42]),'rms_m':.001}
        blank=np.zeros((H,W,3),np.uint8);self.panel.draw_projection(blank,K,np.zeros(5));self.assertEqual(int(blank.sum()),0)

    def test_overlay_uses_display_image_missing_fit_caption_and_keeps_view(self):
        rows=self.setup_overlay();panel=self.panel;panel.intrinsics=(K,np.array([-.1,.01,0,0,0.]),(W,H))
        panel.draw_camera_view();panel.image.zoom=2.0;panel.image.center=QtCore.QPointF(500,300)
        panel.projection.blockSignals(True);panel.projection.setChecked(True);panel.projection.blockSignals(False)
        with patch.object(panel,'draw_projection') as projection:
            panel.rectify.blockSignals(True);panel.rectify.setChecked(True);panel.rectify.blockSignals(False);panel.draw_camera_view()
            np.testing.assert_array_equal(projection.call_args.args[1],K);np.testing.assert_array_equal(projection.call_args.args[2],np.zeros(5))
            panel.rectify.blockSignals(True);panel.rectify.setChecked(False);panel.rectify.blockSignals(False);panel.draw_camera_view()
            np.testing.assert_array_equal(projection.call_args.args[2],panel.intrinsics[1])
        self.assertEqual(projection.call_count,2)
        panel.projection.setChecked(True);self.assertAlmostEqual(panel.image.zoom,2.0);self.assertAlmostEqual(panel.image.center.x(),500);self.assertAlmostEqual(panel.image.center.y(),300)
        panel.pair=(panel.pair[0],panel.pair[1],np.zeros((H,W,3),np.uint8),'/camera','/cloud');panel.draw_camera_view();self.assertAlmostEqual(panel.image.zoom,2.0);self.assertAlmostEqual(panel.image.center.x(),500);self.assertAlmostEqual(panel.image.center.y(),300)
        panel.fit=None;panel.draw_camera_view();self.assertIn('fit the board first',panel.caption.text());self.assertIn('Red',PROJECTION_TIP);self.assertIn('gold',PROJECTION_TIP);self.assertIn('cyan',PROJECTION_TIP)
        panel.projection.setChecked(False);panel.draw_camera_view();self.assertNotIn('fit the board first',panel.caption.text())
