"""Direct bag-based experimental LiDAR-camera plane review workspace."""
import copy
from datetime import datetime
import hashlib
import json
from pathlib import Path
import threading
import time
import cv2
import numpy as np
from PyQt5 import QtCore, QtGui, QtWidgets
from . import theme
from .bags import decode_rings, read_window, decode_image, decode_cloud
from .camera_panel import Work
from .cloud_view import COLOR_MODES, PLANE, SELECTED, CloudView, display_colors
from .timeline import CLOUD_TYPES, IMAGE_TYPES, topics_of
from .track import Track, bag_segments, state_segments
from .widgets import BoardFields, ElidedLabel, IMAGE_HINT, ImageView, Inspector, caption, footer, page_header, to_qimage, topic_tooltip, view_column, views_splitter
from .lidar_camera import board_distances, camera_board_pose, count_tilts, disagrees, edge_segments, group_views, load_intrinsics, oversized_plane, pair_errors, pattern_size, rectify_image, rectify_points, save_json, solve_reviews
from .dataset_ui import confirm_resample
from .lidar_camera_dataset import sample_pairs, load_pairs
from .lidar_camera_core import board_edges, fit_plane, screen_rectangle_mask, serialize_plane, restore_plane, colorize_cloud

LIVE_SOLVE_LIMIT_MS=100.
PROJECTION_TIP='Red dots are fitted board points; gold points and lines are LiDAR edges; cyan lines are paper edges from the camera.'
PROJECTION_GOLD=(0,170,255);PROJECTION_RED=(0,0,255);PROJECTION_CYAN=(255,255,0)
_LIVE_SOLVE_MS=None;_LIVE_BENCHMARK_SOLVER=solve_reviews

def tilt_message(count):
    noun='tilt' if count==1 else 'tilts'
    return f'The kept pairs show only {count} clearly different board {noun}. At least 3 are needed. Tilt the board another way.'

def live_solver_benchmark():
    board={'kind':'checkerboard','columns':9,'rows':6,'square_m':.04,'marker_m':.015,'dictionary':'DICT_6X6_250'}
    K=np.array([[800.,0,640.],[0,800.,360.],[0,0,1.]]);width=.594;cx=.16;cy=.1
    rotation=cv2.Rodrigues(np.array([.05,-.02,.03]))[0];translation=np.array([.05,-.03,.1])
    u,v=np.meshgrid(np.linspace(-.16,.16,9),np.linspace(-.1,.1,7));base=np.column_stack([cx+u.ravel(),cy+v.ravel(),np.zeros(u.size)])
    rows=[]
    for i in range(50):
        ax=np.radians(((i%10)-4.5)*7.5);ay=np.radians(((i//10)-2)*11.5);az=np.radians(((i%7)-3)*3.)
        rb=cv2.Rodrigues(np.array([ax,ay,az]))[0];tb=np.array([.05*((i%5)-2),.04*((i%3)-1),1.45+.01*(i%4)])
        normal=rb[:,2];center=rb@np.array([cx,cy,0.])+tb;cn=normal if normal@center>0 else -normal
        pnormal=rotation.T@normal;pcenter=rotation.T@(center-translation)
        if pnormal@pcenter<0:pnormal=-pnormal
        points=(rotation@(rb@base.T+tb[:,None]-translation[:,None])).T
        left=[];right=[];midpoints=[]
        for y in cy+np.array([-.12,-.07,-.02,.03,.08,.13]):
            for x,store in ((cx-width/2,left),(cx+width/2,right),(cx,midpoints)):
                cam=rb@np.array([x,y,0.])+tb;store.append(rotation.T@(cam-translation))
        rows.append({'id':f'k{i}','decision':'keep','camera_normal':cn.tolist(),'camera_center':center.tolist(),'plane':{'normal':pnormal.tolist(),'center':pcenter.tolist()},'camera_rvec':cv2.Rodrigues(rb)[0].ravel().tolist(),'camera_tvec':tb.tolist(),'board':board,'sheet_width_m':width,'plane_points_m':points.tolist(),'edges':{'left':np.array(left).tolist(),'right':np.array(right).tolist(),'midpoints':np.array(midpoints).tolist()}})
    return rows,K

def live_solver_ms():
    global _LIVE_SOLVE_MS
    if _LIVE_SOLVE_MS is None:
        rows,K=live_solver_benchmark();start=time.perf_counter();_LIVE_BENCHMARK_SOLVER(rows,camera_matrix=K);_LIVE_SOLVE_MS=(time.perf_counter()-start)*1000.
    return _LIVE_SOLVE_MS

def result_change(previous,current):
    R0=np.asarray(previous['rotation'],float);t0=np.asarray(previous['translation_m'],float)
    R1=np.asarray(current['rotation'],float);t1=np.asarray(current['translation_m'],float)
    relative=R1@R0.T
    angle=float(np.degrees(np.arccos(np.clip((np.trace(relative)-1)/2,-1,1))))
    point=np.array([0.,0.,2.]);before=R0.T@(point-t0);after=R1.T@(point-t1)
    return angle,float(np.linalg.norm(after-before)*1000.)

class LiveReadout(QtWidgets.QWidget):
    def __init__(self,parent=None):
        super().__init__(parent)
        outer=QtWidgets.QVBoxLayout(self);outer.setContentsMargins(0,0,0,0);outer.setSpacing(3)
        self.summary=QtWidgets.QLabel('');self.summary.setObjectName('secondary');self.summary.setWordWrap(True);outer.addWidget(self.summary)
        self.details=QtWidgets.QWidget();grid=QtWidgets.QGridLayout(self.details);grid.setContentsMargins(0,0,0,0);grid.setHorizontalSpacing(8);grid.setVerticalSpacing(2)
        self.state_label=QtWidgets.QLabel('This pair');self.state_label.setObjectName('muted');self.state_label.setFixedWidth(84);grid.addWidget(self.state_label,0,0)
        self.state=QtWidgets.QLabel('');self.state.setObjectName('secondary');self.state.setAlignment(QtCore.Qt.AlignRight|QtCore.Qt.AlignVCenter);grid.addWidget(self.state,0,1)
        self.names=('Tilt','Distance','Sideways','Edges');self.values={}
        for row,name in enumerate(self.names,1):
            label=QtWidgets.QLabel(name);label.setObjectName('muted');label.setFixedWidth(84);grid.addWidget(label,row,0)
            value=QtWidgets.QLabel('');value.setObjectName('secondary');value.setFont(theme.mono(12));value.setAlignment(QtCore.Qt.AlignRight|QtCore.Qt.AlignVCenter);grid.addWidget(value,row,1);self.values[name]=value
        grid.setColumnStretch(1,1);outer.addWidget(self.details)
        self.same_view=QtWidgets.QLabel('');self.same_view.setObjectName('muted');self.same_view.setWordWrap(True);outer.addWidget(self.same_view)
        self.change=QtWidgets.QWidget();change_row=QtWidgets.QHBoxLayout(self.change);change_row.setContentsMargins(0,0,0,0);change_row.setSpacing(8)
        change_label=QtWidgets.QLabel('Last change');change_label.setObjectName('muted');change_label.setFixedWidth(84);change_row.addWidget(change_label)
        self.change_value=QtWidgets.QLabel('');self.change_value.setObjectName('secondary');self.change_value.setFont(theme.mono(12));self.change_value.setAlignment(QtCore.Qt.AlignRight|QtCore.Qt.AlignVCenter);change_row.addWidget(self.change_value,1);outer.addWidget(self.change)
        self.warning=QtWidgets.QLabel('');self.warning.setObjectName('muted');self.warning.setWordWrap(True);outer.addWidget(self.warning)
        self.reason=QtWidgets.QLabel('');self.reason.setObjectName('secondary');self.reason.setWordWrap(True);outer.addWidget(self.reason)

SELECT_HINT='Point cloud · nothing selected';EDGE_COLOR=(.95,.82,.25,1.)
MOUSE_HINT='Shift + left-drag selects · Ctrl + Shift + left-drag removes · left-drag rotates · middle-drag pans · scroll zooms · double-click resets'
STATE_WORDS={'keep':'Kept','reject':'Rejected','unreviewed':'Unreviewed'}
NEXT_STEPS=('Open a dataset or load a pair to begin.','Next: load the camera intrinsics, so the board can be found in the photo.','The board was not found in this photo. Reject the pair (R) or check the target settings.','This pair is rejected. To keep it, select the board and fit it.','Next: hold Shift and drag a box around the board.','Next: press Fit plane (F), drag another box to trim the selection, or hold Ctrl + Shift and drag to remove points.','Next: check that red covers only the board. Cut out anything else with Ctrl + Shift + drag, then press Keep (K) to save it.','Saved. Go to the next pair.','This pair is rejected. The board was not found in its photo.')
FILTERS=('All pairs','Not rejected','Unreviewed','Kept')
FILTER_PHRASES={'All pairs':'pairs','Not rejected':'pairs that aren\'t rejected','Unreviewed':'unreviewed pairs','Kept':'kept pairs'}
def review_state(entry):
    value=entry.get('decision','unreviewed') if isinstance(entry,dict) else 'unreviewed'
    return value if value in STATE_WORDS else 'unreviewed'
def state_color(state):return theme.SECONDARY if state=='unreviewed' else theme.STATE_COLORS[state]
def filter_matches(name,state):
    if name=='All pairs':return True
    if name=='Not rejected':return state!='reject'
    if name=='Unreviewed':return state=='unreviewed'
    if name=='Kept':return state=='keep'
    return True

START_HINT='Add recordings in Bag viewer, choose topics and intrinsics, then load a pair.'

class LidarCameraPanel(QtWidgets.QWidget):
    def __init__(self,window):
        super().__init__();self.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Ignored);self.window=window;self.worker=None;self.pair=None;self.key=None;self.xyz=None;self.colors=None;self.selection=None;self.removed=None;self.fit=None;self.edges=None;self.edges_available=False;self.pose=None;self.intrinsics=None;self.intrinsics_path=None;self.intrinsics_hash=None;self._rectified=None;self._rectified_for=None;self.cursor=0;self.reviews={};self.review_path=None;self.result=None;self.dataset_dir=None;self.dataset=None;self.dataset_index=0;self.review_changed=False;self._has_baseline=False;self._saved_selection=None;self._saved_plane=None;self.live_reason='Fewer than 3 kept pairs.';self.live_warning='';self._live_rows=None;self._previous_live_result=None;self._live_change=None;self.live_token=0;self.live_active=None;self.live_pending=None
        outer=QtWidgets.QVBoxLayout(self);outer.setContentsMargins(0,0,0,0);outer.setSpacing(0)
        self.dataset_label=QtWidgets.QLabel('No dataset open · browsing timeline');self.dataset_label.setObjectName('secondary')
        header,top=page_header('Camera-LiDAR calibration',window);top.addWidget(self.dataset_label);outer.addWidget(header)
        body=QtWidgets.QHBoxLayout();body.setContentsMargins(0,0,0,0);body.setSpacing(0);outer.addLayout(body,1)
        split=views_splitter();self.image=ImageView('Camera image');self.caption=caption('Camera'+IMAGE_HINT)
        self.projection=QtWidgets.QCheckBox('Show projection');self.projection.setToolTip(PROJECTION_TIP);self.projection.toggled.connect(self.projection_changed)
        camera_head=QtWidgets.QWidget();camera_row=QtWidgets.QHBoxLayout(camera_head);camera_row.setContentsMargins(0,0,8,0);camera_row.setSpacing(4);camera_row.addWidget(self.caption,1);camera_row.addWidget(self.projection,0,QtCore.Qt.AlignVCenter)
        split.addWidget(view_column(camera_head,self.image))
        self.metrics=caption(SELECT_HINT)
        self.fit_button=QtWidgets.QPushButton('Fit plane');self.fit_button.setToolTip('Fit a plane to the selected points (F)');self.fit_button.clicked.connect(self.fit_selected);self.fit_button.setEnabled(False)
        self.clear_button=QtWidgets.QPushButton('Clear');self.clear_button.setToolTip('Clear the selection (C)');self.clear_button.clicked.connect(self.clear_selection)
        head=QtWidgets.QHBoxLayout();head.setContentsMargins(0,0,12,0);head.setSpacing(8);head.addWidget(self.metrics,1);head.addWidget(self.clear_button);head.addWidget(self.fit_button)
        self.view=CloudView(selectable=True,point_size=3);self.view.rectangle_selected.connect(self.select_rectangle);self.view.rectangle_removed.connect(self.remove_rectangle);column=view_column(head,self.view);self.hint=QtWidgets.QLabel('');self.hint.setObjectName('hint');self.hint.setWordWrap(True);column.layout().addWidget(self.hint);split.addWidget(column);split.setSizes([600,800])
        body.addWidget(split,1)
        self.camera=QtWidgets.QComboBox();self.cloud=QtWidgets.QComboBox();topic_tooltip(self.camera);topic_tooltip(self.cloud)
        self.boards=BoardFields(self);self.kind=self.boards.kind;self.cols=self.boards.cols;self.rows=self.boards.rows;self.square=self.boards.square;self.marker=self.boards.marker;self.dictionary=self.boards.dictionary
        self.skew=QtWidgets.QDoubleSpinBox();self.skew.setRange(1,350);self.skew.setValue(50);self.skew.setSuffix(' ms')
        self.sample_rate=QtWidgets.QDoubleSpinBox();self.sample_rate.setRange(.01,10);self.sample_rate.setValue(.5);self.sample_rate.setSuffix(' Hz')
        self.sample_button=QtWidgets.QPushButton('Sample bags');self.sample_button.clicked.connect(self.start_sampling)
        self.dataset_button=QtWidgets.QPushButton('Open dataset');self.dataset_button.clicked.connect(self.open_dataset)
        self.manual_button=QtWidgets.QPushButton('Browse timeline');self.manual_button.setToolTip('Close the dataset and pick pairs by time');self.manual_button.clicked.connect(self.manual_mode)
        self.intrinsic_button=QtWidgets.QPushButton('Load intrinsics');self.intrinsic_button.clicked.connect(self.choose_intrinsics)
        self.intrinsic_reset=QtWidgets.QToolButton();self.intrinsic_reset.setObjectName('reset');self.intrinsic_reset.setFixedSize(24,24);self.intrinsic_reset.setIcon(theme.icon('reset',theme.SECONDARY,14));self.intrinsic_reset.setIconSize(QtCore.QSize(14,14));self.intrinsic_reset.setToolTip('Remove the loaded intrinsics');self.intrinsic_reset.clicked.connect(self.clear_intrinsics)
        policy=self.intrinsic_reset.sizePolicy();policy.setRetainSizeWhenHidden(True);self.intrinsic_reset.setSizePolicy(policy);self.intrinsic_reset.hide()
        self.intrinsic_label=QtWidgets.QLabel('No intrinsics selected');self.intrinsic_label.setObjectName('muted');self.intrinsic_label.setWordWrap(True)
        self.rectify=QtWidgets.QCheckBox('Rectify image');self.rectify.setChecked(True);self.rectify.toggled.connect(self.rectify_changed)
        self.threshold=QtWidgets.QDoubleSpinBox();self.threshold.setRange(.001,.2);self.threshold.setDecimals(3);self.threshold.setValue(.025);self.threshold.setSingleStep(.005);self.threshold.setSuffix(' m')
        self.threshold.setToolTip('How far a point may lie from the fitted board plane')
        self.sheet_width=QtWidgets.QDoubleSpinBox();self.sheet_width.setRange(0,3);self.sheet_width.setDecimals(3);self.sheet_width.setSingleStep(.005);self.sheet_width.setValue(.594);self.sheet_width.setSuffix(' m');self.sheet_width.setToolTip('Full width of the printed sheet or panel, along the pattern columns. The pattern must be centered on it. Set 0 to ignore the edges.')
        self.sheet_width.valueChanged.connect(self.sheet_width_changed);self.solve_button=QtWidgets.QPushButton('Solve kept pairs');self.solve_button.setObjectName('primary');self.solve_button.clicked.connect(self.solve)
        self.kept_label=QtWidgets.QLabel('0 of at least 3 pairs kept');self.kept_label.setObjectName('secondary');self.kept_label.setWordWrap(True)
        self.rgb=QtWidgets.QCheckBox('Color points from camera');self.rgb.toggled.connect(self.draw_cloud)
        self.cloud_mode=QtWidgets.QComboBox();self.cloud_mode.addItems(COLOR_MODES);self.cloud_mode.setCurrentText('Gray');self.cloud_mode.currentTextChanged.connect(self.draw_cloud)
        self.saved=QtWidgets.QComboBox();self.saved.setMinimumContentsLength(15);self.saved.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon);self.saved.activated.connect(self.open_saved)
        inspector=Inspector();self.inspector=inspector
        inspector.section('Dataset')
        inspector.field('Camera',self.camera,lambda:self.window.project.image_topic if self.window.project else None);inspector.field('LiDAR',self.cloud,lambda:self.window.project.cloud_topic if self.window.project else None);inspector.field('Max skew',self.skew,50);inspector.field('Sample rate',self.sample_rate,.5)
        inspector.row(self.sample_button,self.dataset_button);inspector.add(self.manual_button)
        inspector.section('Target')
        for (label,widget),default in zip(self.boards.fields(),self.boards.defaults()):inspector.field(label,widget,default)
        self.boards.changed.connect(inspector.sync_resets)
        inspector.field('Plane fit',self.threshold,.025)
        inspector.field('Sheet width',self.sheet_width,.594)
        inspector.section('Camera intrinsics');inspector.row(self.intrinsic_button,self.intrinsic_reset);inspector.add(self.intrinsic_label);inspector.add(self.rectify)
        inspector.section('Transform');inspector.add(self.solve_button);inspector.add(self.kept_label);self.live_readout=LiveReadout();inspector.add(self.live_readout);inspector.add(self.rgb);inspector.field('Color',self.cloud_mode,'Gray');inspector.field('Reviewed',self.saved)
        inspector.finish();body.addWidget(inspector)
        controls=QtWidgets.QHBoxLayout();controls.setContentsMargins(12,8,12,8);controls.setSpacing(8);outer.addLayout(controls);self.controls=controls
        self.prev=QtWidgets.QToolButton();self.prev.setIcon(theme.icon('step-back'));self.prev.clicked.connect(lambda:self.step(-500_000_000));controls.addWidget(self.prev)
        self.next=QtWidgets.QToolButton();self.next.setIcon(theme.icon('step-forward'));self.next.clicked.connect(lambda:self.step(500_000_000));controls.addWidget(self.next)
        self.slider=Track();self.slider.setRange(0,1_000_000);self.slider.sliderMoved.connect(self.preview_position);self.slider.sliderReleased.connect(self.slider_released);controls.addWidget(self.slider,1)
        self.time=QtWidgets.QLabel('00:00.000');self.time.setFont(theme.mono(13));self.time.setFixedWidth(110);controls.addWidget(self.time)
        self.state_badge=QtWidgets.QLabel('');self.state_badge.setFixedWidth(78);self.state_badge.setAlignment(QtCore.Qt.AlignVCenter|QtCore.Qt.AlignLeft);controls.addWidget(self.state_badge)
        self.load=QtWidgets.QPushButton('Load pair');self.load.clicked.connect(self.load_pair);controls.addWidget(self.load)
        self.keep_button=QtWidgets.QPushButton('Keep');self.keep_button.setIcon(theme.icon('check',theme.KEEP));self.keep_button.clicked.connect(lambda:self.decision('keep'));controls.addWidget(self.keep_button)
        self.reject_button=QtWidgets.QPushButton('Reject');self.reject_button.setIcon(theme.icon('x',theme.REJECT));self.reject_button.clicked.connect(lambda:self.decision('reject'));controls.addWidget(self.reject_button)
        self.reset_button=QtWidgets.QPushButton('Reset');self.reset_button.setIcon(theme.icon('undo'));self.reset_button.setToolTip('Mark as unreviewed');self.reset_button.clicked.connect(lambda:self.decision('unreviewed'));controls.addWidget(self.reset_button)
        self.filter_combo=QtWidgets.QComboBox();self.filter_combo.addItems(FILTERS);self.filter_combo.setCurrentText('Not rejected');self.filter_combo.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon);self.filter_combo.setToolTip(self.filter_combo.currentText());self.filter_combo.currentTextChanged.connect(self.filter_changed);self.filter_combo.hide();controls.addWidget(self.filter_combo)
        bar,foot=footer();self.status=ElidedLabel(START_HINT);self.status.setObjectName('secondary');foot.addWidget(self.status,1);self.progress=QtWidgets.QLabel('');self.progress.setObjectName('secondary');self.progress.hide();foot.addWidget(self.progress);outer.addWidget(bar)
        for key,fn in [('K',lambda:self.shortcut_decision('keep')),('R',lambda:self.shortcut_decision('reject')),('U',lambda:self.shortcut_decision('unreviewed')),('F',self.fit_selected),('C',self.clear_selection),('Left',lambda:self.step(-500_000_000)),('Right',lambda:self.step(500_000_000))]:
            shortcut=QtWidgets.QShortcut(QtGui.QKeySequence(key),self);shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut);shortcut.activated.connect(fn)
        self.board_timer=QtCore.QTimer(self);self.board_timer.setSingleShot(True);self.board_timer.setInterval(150);self.board_timer.timeout.connect(self.reanalyze)
        self.live_timer=QtCore.QTimer(self);self.live_timer.setInterval(20);self.live_timer.timeout.connect(self._poll_live)
        self.boards.changed.connect(self.board_edited);self.update_transport();self.update_keep();self.update_rgb();self.sync_intrinsics();self.refresh_saved();self.update_kept();live_solver_ms()
    def busy(self):return self.worker is not None and self.worker.isRunning()
    def board(self):return self.boards.board()
    def board_edited(self):
        if self.fit is not None:self.update_metrics()
        if self.pair is not None and not self.busy():self.board_timer.start()
    def reanalyze(self):
        if self.pair is not None and not self.busy():self.analyze_camera()
    def update_rgb(self):
        if self.result is None:
            reason=self.live_reason or 'Fewer than 3 kept pairs.'
            changed_color=self.rgb.isChecked();changed_projection=self.projection.isChecked()
            for box in (self.rgb,self.projection):
                if box.isChecked():box.blockSignals(True);box.setChecked(False);box.blockSignals(False)
            self.rgb.setEnabled(False);self.projection.setEnabled(False);self.rgb.setToolTip(reason);self.projection.setToolTip(reason)
            if self.pair is not None and self.pair[2] is not None:
                if changed_color and self.xyz is not None and self.colors is not None:self.draw_cloud()
                if changed_projection:self.draw_camera_view()
            return
        ok=bool(self.result and self.intrinsics)
        self.rgb.setEnabled(ok);self.projection.setEnabled(ok)
        self.rgb.setToolTip('' if ok else 'Load camera intrinsics to use the result.')
        self.projection.setToolTip(PROJECTION_TIP if ok else 'Load camera intrinsics to show the projection.')
    def projection_changed(self,*_):
        if self.pair is not None and self.pair[2] is not None:self.draw_camera_view()
    def kept_rows(self):return [x for x in self.reviews.values() if isinstance(x,dict) and x.get('decision')=='keep']
    def eligible_rows(self,rows):return [x for x in rows if x.get('plane') and x.get('camera_normal') and x.get('camera_center')]
    def oversized_rows(self,rows):
        oversized=[]
        for row in rows:
            plane=row.get('plane');extent=plane.get('extent_m') if isinstance(plane,dict) else None
            if not row.get('board') or not extent:continue
            try:large=oversized_plane(extent,row['board'])
            except (TypeError,ValueError,KeyError):continue
            if large:oversized.append(row)
        return oversized
    def compatibility_error(self,rows):
        if not rows:return ''
        signatures={json.dumps([x.get('intrinsics_sha256'),x.get('board'),x.get('camera_topic'),x.get('cloud_topic')],sort_keys=True) for x in rows}
        if len(signatures)>1:return 'Use the same intrinsics, target and topics for all kept pairs.'
        widths={round(float(x['sheet_width_m']),6) for x in rows if isinstance(x.get('sheet_width_m'),(int,float)) and x['sheet_width_m']>0}
        if len(widths)>1:return 'Use the same sheet width for all kept pairs.'
        try:current=hashlib.sha256(Path(self.intrinsics_path).read_bytes()).hexdigest() if self.intrinsics_path else None
        except OSError as e:return 'Intrinsics unavailable: '+str(e)
        if not current or current!=self.intrinsics_hash or any(x.get('intrinsics_sha256')!=current for x in rows):return 'Reload the same intrinsics file used for the kept observations.'
        return ''
    def clear_live_history(self,reason='Fewer than 3 kept pairs.'):
        self.live_token+=1;self.live_pending=None;self.live_active=None;self.live_timer.stop()
        self._previous_live_result=None;self._live_change=None;self._live_rows=None;self.result=None;self.live_reason=reason;self.live_warning=''
    def request_live_result(self,reset_history=False):
        self.live_token+=1;token=self.live_token
        if reset_history:
            self._previous_live_result=None;self._live_change=None;self._live_rows=None
        rows=self.kept_rows();compat=self.compatibility_error(rows) if rows else ''
        if compat:self.live_pending=None;self.show_no_result(compat);return
        eligible=self.eligible_rows(rows)
        if len(eligible)<3:self.live_pending=None;self.show_no_result('Fewer than 3 kept pairs.');return
        tilts=count_tilts(eligible)
        if tilts<3:self.live_pending=None;self.show_no_result(tilt_message(tilts));return
        oversized=self.oversized_rows(rows);warning=f'{len(oversized)} of {len(rows)} kept pairs have a plane larger than the board.' if oversized else ''
        job={'token':token,'rows':copy.deepcopy(eligible),'camera_matrix':self.intrinsics[0] if self.intrinsics else None,'warning':warning}
        if live_solver_ms()<LIVE_SOLVE_LIMIT_MS:
            self.live_pending=None
            try:result=solve_reviews(job['rows'],job['camera_matrix'])
            except Exception as exc:self.show_no_result(str(exc) or type(exc).__name__);return
            self.finish_live_job(job,result);return
        self.live_pending=job
        if self.live_active is None:self.start_live_job()
    def start_live_job(self):
        job=self.live_pending;self.live_pending=None
        if job is None or job['token']!=self.live_token:return
        results=[];lock=threading.Lock();rows=job['rows'];matrix=job['camera_matrix'];token=job['token']
        def work():
            try:outcome=('ok',solve_reviews(rows,matrix))
            except Exception as exc:outcome=('error',str(exc) or type(exc).__name__)
            with lock:results.append((token,outcome))
        self.live_active={'token':token,'results':results,'lock':lock,'job':job}
        threading.Thread(target=work,daemon=True).start();self.live_timer.start()
    def poll_live(self):
        active=self.live_active
        if active is None:self.live_timer.stop();return
        with active['lock']:
            if not active['results']:return
            item=active['results'][0];active['results'].clear()
        self.live_active=None;token,outcome=item
        if token==self.live_token:
            if outcome[0]=='ok':self.finish_live_job(active['job'],outcome[1])
            else:self.show_no_result(outcome[1])
        if self.live_pending is not None and self.live_pending['token']==self.live_token:self.start_live_job()
        elif self.live_active is None:self.live_timer.stop()
    _poll_live=poll_live
    def finish_live_job(self,job,result):
        result=dict(result);result['intrinsics_path']=self.intrinsics_path;result['intrinsics_sha256']=self.intrinsics_hash
        self.apply_result(result,job['rows'],job['warning'])
    def apply_result(self,result,rows,warning=''):
        previous=self._previous_live_result
        self._live_change=result_change(previous,result) if previous is not None else None
        self._previous_live_result=result;self._live_rows=rows;self.result=result;self.live_reason='';self.live_warning=warning
        self.update_rgb();self.update_readout()
        if self.rgb.isChecked() and self.xyz is not None and self.colors is not None and self.intrinsics:self.draw_cloud()
        if self.projection.isChecked() and self.pair is not None and self.pair[2] is not None:self.draw_camera_view()
        self.update_keep()
    def show_no_result(self,reason):
        self.live_reason=reason or 'Fewer than 3 kept pairs.';self.live_warning='';self._live_rows=None;self.result=None
        self.update_rgb();self.update_readout()
    def current_row(self):
        if not self.pair or self.fit is None or not self.pose:return None
        try:
            board=self.board().to_dict();normal=np.asarray(self.fit['normal'],float);center=np.asarray(self.fit['center'],float)
            rvec=self.pose.get('rvec');tvec=self.pose.get('tvec')
        except (KeyError,TypeError,ValueError,AttributeError):return None
        if rvec is None or tvec is None:return None
        edges={}
        for key in ('left','right','midpoints'):
            value=self.edges.get(key) if isinstance(self.edges,dict) else None
            edges[key]=[] if value is None else np.asarray(value,float).reshape(-1,3).tolist()
        return {'id':self.key,'camera_normal':self.pose.get('camera_normal'),'camera_center':self.pose.get('camera_center'),'plane':{'normal':normal.tolist(),'center':center.tolist()},'camera_rvec':rvec,'camera_tvec':tvec,'board':board,'edges':edges,'sheet_width_m':float(self.sheet_width.value())}
    def same_view_text(self,row):
        if row is None or self.result is None or self.saved_state()=='keep':return ''
        if row.get('camera_normal') is None or row.get('camera_center') is None:return ''
        rows=list(self._live_rows) if self._live_rows is not None else self.eligible_rows(self.kept_rows())
        if not rows:return ''
        existing=len(set(group_views(rows)));combined=group_views(rows+[row]);assigned=combined[-1]
        if assigned>=existing:return ''
        first=next(item for item,group in zip(rows,combined) if group==assigned);number=self.review_pair_number(first)
        return f'Same view as pair {number}' if number else ''
    def update_readout(self):
        readout=self.live_readout
        if self.result is None:
            readout.summary.hide();readout.details.hide();readout.same_view.hide();readout.change.hide();readout.warning.hide()
            readout.reason.setText(self.live_reason or 'Fewer than 3 kept pairs.');readout.reason.show();return
        result=self.result
        rows=self._live_rows if self._live_rows is not None else self.eligible_rows(self.kept_rows())
        pair_count=result.get('pair_count',len(rows));view_count=result.get('view_count');tilt_count=result.get('tilt_count')
        if view_count is None or tilt_count is None:
            groups=group_views(rows);view_count=len(set(groups)) if view_count is None else view_count;tilt_count=count_tilts(rows) if tilt_count is None else tilt_count
        readout.summary.setText(f'{pair_count} kept · {view_count} views · {tilt_count} tilts');readout.summary.show();readout.reason.hide()
        row=self.current_row();errors=None
        if row is not None and row.get('camera_normal') is not None and row.get('camera_center') is not None:
            try:
                R=np.asarray(result['rotation'],float);t=np.asarray(result['translation_m'],float)
                errors=pair_errors(row,R,t,self.intrinsics[0] if self.intrinsics else None)
            except (KeyError,TypeError,ValueError,np.linalg.LinAlgError):errors=None
        if errors is not None:
            in_result=self.saved_state()=='keep' and not self.changed()
            readout.details.show();readout.state.setText('in the result' if in_result else 'not in the result yet')
            readout.values['Tilt'].setText(f"{errors['normal_error_deg']:.1f}°");readout.values['Distance'].setText(f"{errors['plane_error_m']*1000:.1f} mm")
            side=errors['side_error_m'];readout.values['Sideways'].setText('n/a' if side is None else f'{side*1000:.1f} mm')
            edge=errors['edge_error_px'];readout.values['Edges'].setText('n/a' if edge is None else f'{edge:.1f} px')
        else:readout.details.hide()
        same=self.same_view_text(row);readout.same_view.setText(same);readout.same_view.setVisible(bool(same))
        if self._live_change is not None:
            angle,movement=self._live_change;readout.change_value.setText(f'{angle:.2f}° · {movement:.1f} mm');readout.change.show()
        else:readout.change.hide()
        if self.live_warning:readout.warning.setText(self.live_warning);readout.warning.show()
        else:readout.warning.hide()
    def sync_intrinsics(self):
        loaded=self.intrinsics is not None
        self.intrinsic_reset.setVisible(loaded and not self.busy())
        self.rectify.setEnabled(loaded);self.rectify.setToolTip('Remove lens distortion from the image. The board is still detected on the original pixels.' if loaded else 'Load camera intrinsics to straighten the image.')
    def display_image(self):
        """The image to show and its distortion: rectified plus zeros when possible, otherwise raw."""
        if not self.pair:return None,None
        image=self.pair[2]
        if not self.intrinsics:return image,None
        K,D,size=self.intrinsics
        if self.rectify.isChecked() and (image.shape[1],image.shape[0])==size:
            key=(self.key,id(image),repr(self.intrinsics))
            if self._rectified_for!=key:self._rectified=rectify_image(image,K,D);self._rectified_for=key
            return self._rectified,np.zeros(5,dtype=float)
        return image,D
    def rectify_changed(self):
        if self.busy():return
        if self.pair:self.analyze_camera();self.draw_cloud()
        else:self.caption.setText('Camera'+IMAGE_HINT)
    def clear_intrinsics(self):
        self.intrinsics=None;self.intrinsics_path=None;self.intrinsics_hash=None;self.pose=None;self._rectified=None;self._rectified_for=None
        self.clear_live_history();self.intrinsic_label.setText('No intrinsics selected');self.intrinsic_label.setToolTip('');self.update_rgb();self.sync_intrinsics()
        if self.pair:self.analyze_camera();self.draw_cloud()
        self.request_live_result(reset_history=True)
        self.update_keep()
    def review_entry(self):return self.reviews.get(self.key,{}) if self.key is not None else {}
    def saved_state(self):return review_state(self.review_entry()) if self.pair else None
    def plane_snapshot(self):
        if self.fit is None:return None
        try:return serialize_plane(self.fit)
        except (KeyError,TypeError,ValueError):return self.fit
    def reset_changes(self):self.review_changed=False;self._has_baseline=False;self._saved_selection=None;self._saved_plane=None
    def mark_saved(self):
        self.review_changed=False;self._has_baseline=True;self._saved_selection=None if self.selection is None else np.asarray(self.selection,dtype=bool).copy();self._saved_plane=self.plane_snapshot()
    def changed(self):
        if self.review_changed:return True
        if not self._has_baseline:return False
        if (self._saved_selection is None)!=(self.selection is None):return True
        if self.selection is not None and (np.shape(self._saved_selection)!=np.shape(self.selection) or not np.array_equal(self._saved_selection,np.asarray(self.selection,dtype=bool))):return True
        current=self.plane_snapshot()
        if (self._saved_plane is None)!=(current is None):return True
        if current is None:return False
        if isinstance(self._saved_plane,dict) and isinstance(current,dict):
            try:
                if not all(np.allclose(np.asarray(self._saved_plane[key]),np.asarray(current[key])) for key in ('normal','center','extent_m')):return True
                if abs(float(self._saved_plane['rms_m'])-float(current['rms_m']))>1e-12:return True
                return self._saved_plane.get('inlier_indices')!=current.get('inlier_indices')
            except (KeyError,TypeError,ValueError):pass
        return self._saved_plane!=current
    def update_state_badge(self):
        if not self.pair:self.state_badge.setText('');self.state_badge.setToolTip('');self.state_badge.setStyleSheet('');return
        state=self.saved_state();self.state_badge.setText(STATE_WORDS[state]);self.state_badge.setStyleSheet(f'color: {state_color(state)}; font-weight: 600;')
        note=self.review_entry().get('note');self.state_badge.setToolTip(note if isinstance(note,str) and note else '')
    def next_step(self):
        if not self.pair:return NEXT_STEPS[0]
        if not self.intrinsics:return NEXT_STEPS[1]
        state=self.saved_state()
        if self.pose is None:return NEXT_STEPS[8 if state=='reject' else 2]
        if state=='reject' and self.selection is None:return NEXT_STEPS[3]
        if self.selection is None:return NEXT_STEPS[4]
        if self.fit is None:return NEXT_STEPS[5]
        if state=='keep' and not self.changed():return NEXT_STEPS[7]
        return NEXT_STEPS[6]
    def update_hint(self):self.hint.setText(f'<b>{self.next_step()}</b><br>{MOUSE_HINT}')
    def update_keep(self):
        state=self.saved_state();ready=bool(self.pair and self.pose is not None and self.fit is not None)
        if ready and state=='keep' and not self.changed():self.keep_button.setEnabled(False);tip='Already kept.'
        else:
            self.keep_button.setEnabled(ready)
            if ready:tip='Save the new fit (K)' if state=='keep' else 'Keep (K)'
            elif not self.pair:tip='Load a pair before keeping it.'
            elif self.pose is None and self.fit is None:tip='Fit the board plane and estimate the camera board pose first.'
            elif self.pose is None:tip='Estimate the camera board pose first.'
            else:tip='Fit the board plane first.'
        self.keep_button.setToolTip(tip)
        for button,value,tip,done in ((self.reject_button,'reject','Reject (R)','Already rejected. To keep this pair, select the board, fit it and press Keep.'),(self.reset_button,'unreviewed','Mark as unreviewed (U)','Already unreviewed.')):
            button.setEnabled(state is not None and state!=value);button.setToolTip('Load a pair first.' if state is None else done if state==value else tip)
        self.update_state_badge();self.update_hint()
        if hasattr(self,'live_readout'):self.update_readout()
    def shortcut_decision(self,value):
        button={'keep':self.keep_button,'reject':self.reject_button,'unreviewed':self.reset_button}[value]
        if button.isEnabled():self.decision(value)
    def update_fit(self):self.fit_button.setEnabled(self.selection is not None)
    def clear_edges(self):self.edges=None;self.edges_available=False
    def cloud_rings(self):
        if not self.pair:return None
        try:return decode_rings(self.pair[1].message)
        except (AttributeError,ValueError):return None
    def update_edges(self):
        if self.fit is None or self.xyz is None or self.sheet_width.value()<=0 or 'normal' not in self.fit or 'center' not in self.fit:
            self.clear_edges();return
        rings=self.cloud_rings()
        if rings is None or len(rings)!=len(self.xyz):
            self.clear_edges();return
        try:self.edges=board_edges(self.xyz,rings,self.fit['inliers'],self.fit['normal'],self.fit['center'],self.sheet_width.value(),excluded=self.removed)
        except ValueError:self.edges={'left':np.empty((0,3)),'right':np.empty((0,3)),'midpoints':np.empty((0,3)),'indices':np.empty(0,dtype=int)}
        self.edges_available=True
    def sheet_width_changed(self,*_):
        if self.fit is None:return
        self.update_edges()
        if self.xyz is not None:self.draw_cloud()
        else:self.update_metrics()
        if hasattr(self,'live_readout'):self.update_readout()
        if self.projection.isChecked() and self.pair is not None and self.pair[2] is not None:self.draw_camera_view()
    def distance_problem(self):
        """Explain a fitted plane that cannot be the board the camera sees, or return an empty string."""
        if self.fit is None or not self.pose or self.pose.get('camera_center') is None or self.fit.get('center') is None:return ''
        camera,lidar,wrong=board_distances(self.pose['camera_center'],self.fit['center'])
        return f'The camera sees the board {camera:.1f} m away, but the fitted plane is {lidar:.1f} m from the LiDAR. It may be a wall.' if wrong else ''
    def update_metrics(self):
        if self.fit is not None:
            board=self.board();pattern=pattern_size(board);large=oversized_plane(self.fit['extent_m'],board)
            text=f"Plane {self.fit['extent_m'][0]:.2f} × {self.fit['extent_m'][1]:.2f} m, {self.fit['rms_m']*1000:.1f} mm error"
            tooltip=f'The pattern is {pattern[0]:.2f} × {pattern[1]:.2f} m. Select only the board and fit again.' if large else ''
            far=self.distance_problem()
            if far:tooltip=(tooltip+'\n' if tooltip else '')+far
            if self.edges_available:
                count=len(self.edges['midpoints']) if self.edges is not None else 0
                if count:text+=f' · edges on {count} rows'
                else:
                    text+=' · no edges found';edge_tip='The sheet edges were not found. Check the sheet width, or keep the pair for its plane only.'
                    tooltip=(tooltip+'\n' if tooltip else '')+edge_tip
            text+=f" · {self.fit['inliers'].sum():,} points"
            self.metrics.set_color(theme.WARNING if large or far else None);self.metrics.setToolTip(tooltip)
            self.metrics.setText(('Not the board? · ' if far else '')+('Larger than the board · ' if large else '')+text)
        elif self.selection is not None:
            self.metrics.set_color(None);self.metrics.setToolTip('');self.metrics.setText(f'{int(self.selection.sum()):,} points selected')
        else:
            self.metrics.set_color(None);self.metrics.setToolTip('');self.metrics.setText(SELECT_HINT)
    def update_transport(self):
        if self.dataset:
            self.prev.setToolTip('Previous pair (Left)');self.next.setToolTip('Next pair (Right)');self.load.setVisible(False)
        else:
            self.prev.setToolTip('Back 0.5 s (Left)');self.next.setToolTip('Forward 0.5 s (Right)');self.load.setVisible(True)
    def resizeEvent(self,event):
        super().resizeEvent(event);self.apply_compact_layout()
        if hasattr(self,'hint'):self.fit_hint_height();QtCore.QTimer.singleShot(0,self.fit_hint_height)
    def fit_hint_height(self):
        if not hasattr(self,'hint'):return
        self.hint.ensurePolished();regular=self.hint.font();bold=QtGui.QFont(regular);bold.setWeight(QtGui.QFont.DemiBold);fm=QtGui.QFontMetrics(regular);fmb=QtGui.QFontMetrics(bold)
        width=max(80,self.hint.width()-24);flags=QtCore.Qt.TextWordWrap|QtCore.Qt.AlignLeft
        top=max(fmb.boundingRect(QtCore.QRect(0,0,width,100000),flags,text).height() for text in NEXT_STEPS)
        self.hint.setFixedHeight(max(54,top+fm.boundingRect(QtCore.QRect(0,0,width,100000),flags,MOUSE_HINT).height()+16))
    def refresh(self):
        self.camera.clear();self.cloud.clear()
        if not self.window.timeline:return
        self.camera.addItems(topics_of(self.window.timeline.bags,IMAGE_TYPES));self.cloud.addItems(topics_of(self.window.timeline.bags,CLOUD_TYPES))
        lost=False
        if self.dataset:
            entry=self.dataset['pairs'][self.dataset_index]
            try:
                self.cursor=self.window.timeline.position_of(entry['sample_source'],entry['sample_record_ns']);self.dataset_index=max(0,min(len(self.dataset['pairs'])-1,self.dataset_index))
                self.camera.setCurrentText(self.dataset['camera_topic']);self.cloud.setCurrentText(self.dataset['cloud_topic']);self.update_time();self.load_reviews();self.update_transport();self.refresh_track();self.update_keep();self.request_live_result();return
            except ValueError:self.manual_mode();lost=True
        preferred=self.window.project.image_topic if self.window.project else ''
        self.camera.setCurrentText(preferred);self.cloud.setCurrentText(self.window.project.cloud_topic if self.window.project else '')
        self.cursor=max(0,min(self.window.timeline.end_ns,self.window.cursor));self.update_time();self.load_reviews();self.update_transport();self.refresh_track();self.update_keep();self.request_live_result()
        if lost:self.status.setText('The dataset recording is no longer in this project. Switched to the timeline.')
    def reset(self):
        self.pair=None;self.xyz=None;self.selection=None;self.removed=None;self.fit=None;self.reset_changes();self.clear_edges();self.reviews={};self.review_path=None;self.dataset_dir=None;self.dataset=None;self.dataset_index=0;self._rectified=None;self._rectified_for=None;self.clear_live_history();self.dataset_label.setText('No dataset open · browsing timeline');self.camera.setEnabled(True);self.cloud.setEnabled(True);self.skew.setEnabled(True);self.clear_intrinsics();self.image.set_message('Camera image');self.image.reset_view();self.caption.setText('Camera'+IMAGE_HINT);self.view.clear_cloud();self.cloud_mode.setCurrentText('Gray');self.update_metrics();self.saved.clear();self.refresh_saved();self.update_kept();self.update_fit();self.update_keep();self.update_transport();self.slider.set_segments([]);self.cursor=0;self.slider.setValue(0);self.time.setText('00:00.000');self.status.setText(START_HINT);self.sync_dataset_controls()
    def start_sampling(self):
        if not self.window.ensure_project():return
        timeline=self.window.timeline
        if not timeline or not timeline.bags:
            QtWidgets.QMessageBox.warning(self,'No project recordings','There are no bags in this project. Sampling requires a project recording sequence.');return
        cameras=set(topics_of(timeline.bags,IMAGE_TYPES))
        clouds=set(topics_of(timeline.bags,CLOUD_TYPES))
        if not cameras or not clouds:
            QtWidgets.QMessageBox.warning(self,'Required topics unavailable','The project recordings must contain both a camera image topic and a LiDAR point cloud topic.');return
        for combo,choices,preferred in ((self.camera,cameras,self.window.project.image_topic),(self.cloud,clouds,self.window.project.cloud_topic)):
            selected=combo.currentText()
            if selected not in choices:selected=preferred if preferred in choices else sorted(choices)[0]
            combo.blockSignals(True);combo.clear();combo.addItems(sorted(choices));combo.setCurrentText(selected);combo.blockSignals(False)
        folder=self.window.project_path.parent/'lidar_camera_calibration'
        if not confirm_resample(self,folder):return
        directory=folder/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_pairs')
        timeline=self.window.timeline;camera=self.camera.currentText();cloud=self.cloud.currentText();interval=1/self.sample_rate.value();skew=int(self.skew.value()*1e6)
        self.start_dataset_worker(lambda progress:sample_pairs(timeline,camera,cloud,interval,skew,directory,progress),lambda data:self.sampling_done(directory,data))
    def sampling_done(self,directory,data):
        try:self.set_dataset(directory,data)
        except (OSError,ValueError,KeyError,TypeError) as e:self.status.setText('Dataset saved, but could not be opened: '+str(e))
    def start_dataset_worker(self,fn,done):
        if self.busy():return
        self.status.setText('Sampling paired messages…');self.sample_button.setEnabled(False);self.dataset_button.setEnabled(False)
        for widget in (self.load,self.prev,self.next,self.slider,self.manual_button):widget.setEnabled(False)
        self.worker=Work(fn,self);self.worker.message.connect(self.status.setText);self.worker.done.connect(done);self.worker.error.connect(self.read_error);self.worker.finished.connect(self.read_finished);self.worker.start();self.sync_intrinsics()
    def open_dataset(self):
        if not self.window.ensure_project():return
        path=QtWidgets.QFileDialog.getExistingDirectory(self,'Open camera-LiDAR dataset',str(self.window.project_path.parent/'lidar_camera_calibration'))
        if not path:return
        try:self.set_dataset(Path(path),load_pairs(path))
        except (OSError,ValueError,KeyError,TypeError) as e:QtWidgets.QMessageBox.warning(self,'Cannot open dataset',str(e))
    def set_dataset(self,directory,manifest):
        if not self.window.timeline:raise ValueError('Add the dataset recordings to the project first')
        available={b.path for b in self.window.timeline.bags}
        missing={p['sample_source'] for p in manifest['pairs']} - available
        if missing:raise ValueError('Add the dataset recordings to this project first: '+', '.join(sorted(missing)))
        if self.camera.findText(manifest['camera_topic'])<0 or self.cloud.findText(manifest['cloud_topic'])<0:raise ValueError('Dataset topics are unavailable in the project recordings')
        self.dataset_dir=Path(directory);self.dataset=manifest;self.dataset_index=0;self.reset_changes();self.pair=None;self.xyz=None;self.pose=None;self.fit=None;self.clear_edges();self.selection=None;self.removed=None;self._rectified=None;self._rectified_for=None;self.clear_live_history();self.view.clear_cloud();self.caption.setText('Camera'+IMAGE_HINT);self.update_metrics();self.update_fit();self.update_rgb()
        self.camera.setCurrentText(manifest['camera_topic']);self.cloud.setCurrentText(manifest['cloud_topic']);self.skew.setValue(manifest['max_skew_ns']/1e6);self.dataset_label.setText(f"Dataset: {self.dataset_dir.name} · {len(manifest['pairs'])} pairs")
        self.load_reviews();self.auto_load_intrinsics();self.update_transport();self.refresh_track();self.update_keep();self.request_live_result(reset_history=True);self.camera.setEnabled(False);self.cloud.setEnabled(False);self.skew.setEnabled(False)
        start=self.first_matching_pair()
        if self.busy():self.worker.finished.connect(lambda:QtCore.QTimer.singleShot(0,lambda:self.open_dataset_pair(start)))
        else:self.open_dataset_pair(start)
    def manual_mode(self):
        self.dataset_dir=None;self.dataset=None;self.dataset_index=0;self.reset_changes();self.dataset_label.setText('No dataset open · browsing timeline');self.camera.setEnabled(True);self.cloud.setEnabled(True);self.skew.setEnabled(True);self.pair=None;self.xyz=None;self.pose=None;self.fit=None;self.clear_edges();self.selection=None;self.removed=None;self._rectified=None;self._rectified_for=None;self.clear_live_history();self.view.clear_cloud();self.caption.setText('Camera'+IMAGE_HINT);self.update_metrics();self.update_fit();self.update_rgb();self.load_reviews();self.update_transport();self.update_time();self.refresh_track();self.update_keep();self.request_live_result(reset_history=True)
    def open_dataset_pair(self,index):
        if not self.dataset:return
        self.dataset_index=max(0,min(len(self.dataset['pairs'])-1,index));entry=self.dataset['pairs'][self.dataset_index]
        try:self.cursor=self.window.timeline.position_of(entry['sample_source'],entry['sample_record_ns'])
        except ValueError:self.status.setText('Dataset recording is not in this project.');return
        self.update_time();self.load_pair()
    def load_intrinsics_file(self,path,automatic=False,recalculate=True):
        path=Path(path);intrinsics=load_intrinsics(path);raw=path.read_bytes()
        self.intrinsics=intrinsics;self.intrinsics_path=str(path.resolve());self.intrinsics_hash=hashlib.sha256(raw).hexdigest();self.intrinsic_label.setText(path.name);self.intrinsic_label.setToolTip(('Loaded automatically from saved reviews.\n' if automatic else '')+self.intrinsics_path);self.pose=None;self._rectified=None;self._rectified_for=None
        self.clear_live_history();self.update_rgb();self.sync_intrinsics()
        if self.pair:self.analyze_camera();self.draw_cloud()
        if recalculate:self.request_live_result(reset_history=True)
    def choose_intrinsics(self):
        if not self.window.ensure_project():return
        start=str(self.window.project_path.parent/'camera_calibration');path,_=QtWidgets.QFileDialog.getOpenFileName(self,'Select ROS camera intrinsics',start,'ROS camera calibration (*.yaml *.yml)')
        if not path:return
        try:self.load_intrinsics_file(path)
        except Exception as exc:QtWidgets.QMessageBox.warning(self,'Invalid intrinsics',str(exc));return
    def auto_load_intrinsics(self):
        if self.intrinsics is not None:return
        counts={}
        for entry in self.reviews.values():
            if not isinstance(entry,dict):continue
            path=entry.get('intrinsics_path');digest=entry.get('intrinsics_sha256')
            if isinstance(path,str) and path and isinstance(digest,str) and digest:counts[(path,digest)]=counts.get((path,digest),0)+1
        if not counts:return
        (path,digest),_=max(counts.items(),key=lambda item:item[1])
        try:
            source=Path(path)
            if not source.is_file() or hashlib.sha256(source.read_bytes()).hexdigest()!=digest:return
            self.load_intrinsics_file(source,automatic=True,recalculate=False)
        except Exception:return
    def update_time(self):
        if not self.window.timeline:return
        if self.dataset:
            n=len(self.dataset['pairs']);self.slider.setValue(self.dataset_index);self.time.setText(f'{self.dataset_index+1} / {n}');return
        duration=self.window.timeline.end_ns;self.slider.setValue(round(self.cursor/max(1,duration)*1_000_000));seconds=self.cursor/1e9;self.time.setText(f'{int(seconds//60):02d}:{seconds%60:06.3f}')
    def preview_position(self,value):
        """Show where a drag will land; the pair is read on release."""
        if not self.window.timeline:return
        if self.dataset:self.time.setText(f"{value+1} / {len(self.dataset['pairs'])}")
        else:seconds=value/1e15*self.window.timeline.end_ns;self.time.setText(f'{int(seconds//60):02d}:{seconds%60:06.3f}')
    def slider_released(self):
        if not self.window.timeline:return
        if self.dataset:self.open_dataset_pair(self.slider.value());return
        self.cursor=round(self.slider.value()/1_000_000*self.window.timeline.end_ns);self.update_time();self.load_pair()
    def filter_changed(self,text=None):self.filter_combo.setToolTip(self.filter_combo.currentText())
    def first_matching_pair(self):
        decisions=self.pair_decisions();name=self.filter_combo.currentText()
        return next((i for i,state in enumerate(decisions) if filter_matches(name,state)),0)
    def step(self,amount):
        if self.busy() or not self.window.timeline:return
        if self.dataset:
            delta=1 if amount>0 else -1;name=self.filter_combo.currentText();decisions=self.pair_decisions()
            index=next((i for i in range(self.dataset_index+delta,len(decisions) if delta>0 else -1,delta) if filter_matches(name,decisions[i])),None)
            if index is None:self.status.setText(f"No more {FILTER_PHRASES.get(name,name.lower())} {'after' if delta>0 else 'before'} this one.");return
            self.open_dataset_pair(index);return
        self.cursor=max(0,min(self.window.timeline.end_ns,self.cursor+amount));self.update_time();self.load_pair()
    def load_pair(self):
        if not self.window.ensure_project() or not self.window.timeline:return
        if self.busy():return
        if not self.camera.currentText() or not self.cloud.currentText():QtWidgets.QMessageBox.warning(self,'Missing topics','Choose camera and LiDAR topics in the project recording sequence.');return
        timeline=self.window.timeline;cursor=self.cursor;camera=self.camera.currentText();cloud=self.cloud.currentText();skew=int(self.skew.value()*1e6)
        self.status.setText('Reading paired messages…');self.load.setEnabled(False);self.prev.setEnabled(False);self.next.setEnabled(False);self.slider.setEnabled(False);self.sample_button.setEnabled(False);self.dataset_button.setEnabled(False);self.manual_button.setEnabled(False)
        def read(progress):
            im,pc=read_window(timeline,cursor,camera,cloud,max_skew_ns=skew)
            return im,pc,decode_image(im.message) if im else None,decode_cloud(pc.message) if pc else None,camera,cloud
        self.worker=Work(read,self);self.worker.done.connect(self.loaded);self.worker.error.connect(self.read_error);self.worker.finished.connect(self.read_finished);self.worker.start();self.sync_intrinsics()
    def read_error(self,message):self.status.setText('Read failed: '+message)
    def read_finished(self):
        for widget in (self.load,self.prev,self.next,self.slider,self.sample_button,self.dataset_button,self.manual_button):widget.setEnabled(True)
        self.load.setEnabled(not self.dataset);self.sync_intrinsics()
    def load_reviews(self):
        self.review_path=self.review_file();self.reviews={}
        try:
            if self.review_path.exists():self.reviews=json.loads(self.review_path.read_text()).get('pairs',{})
        except (OSError,ValueError) as e:self.status.setText('Could not load reviews: '+str(e))
        self.refresh_saved();self.update_kept();self.refresh_track()
    def refresh_saved(self):
        numbers={(p['image_source'],p['image_record_ns'],p['cloud_record_ns']):f'pair {i+1}' for i,p in enumerate(self.dataset['pairs'])} if self.dataset else {}
        self.saved.clear();self.saved.addItem('Saved reviews…',None)
        for key,entry in sorted(self.reviews.items(),key=lambda item:item[1].get('image_record_ns',0)):
            self.saved.addItem(f"{STATE_WORDS[review_state(entry)]} · {numbers.get((entry.get('source'),entry.get('image_record_ns'),entry.get('lidar_record_ns')),entry.get('image_record_ns'))}",key)
    def decision_lookup(self):return {(entry.get('source'),entry.get('image_record_ns'),entry.get('lidar_record_ns')):review_state(entry) for entry in self.reviews.values() if isinstance(entry,dict)}
    def pair_decision(self,index,lookup=None):
        entry=self.dataset['pairs'][index];lookup=self.decision_lookup() if lookup is None else lookup
        return lookup.get((entry['image_source'],entry['image_record_ns'],entry['cloud_record_ns']),'unreviewed')
    def pair_decisions(self):
        if not self.dataset:return []
        lookup=self.decision_lookup();return [self.pair_decision(i,lookup) for i in range(len(self.dataset['pairs']))]
    def update_progress(self):
        if not self.dataset:self.progress.setText('');return
        decisions=self.pair_decisions();kept=sum(state=='keep' for state in decisions);rejected=sum(state=='reject' for state in decisions)
        self.progress.setText(f'{kept} kept · {len(decisions)-kept-rejected} to review · {rejected} rejected')
    def sync_dataset_controls(self):
        if not hasattr(self,'filter_combo'):return
        has=self.dataset is not None;self.filter_combo.setVisible(has)
        if not has:self.progress.setText('');self.progress.hide();return
        self.apply_compact_layout()
    def apply_compact_layout(self):
        if not hasattr(self,'filter_combo'):return
        has=self.dataset is not None;width=self.width()
        if hasattr(self,'controls'):
            narrow=width<1000;self.controls.setContentsMargins(2 if narrow else 12,8,2 if narrow else 12,8);self.controls.setSpacing(2 if narrow else 8)
            self.time.setFixedWidth(72 if narrow or has else 110);self.slider.setMinimumWidth(50 if narrow else 120)
        if not has:return
        compact=width<1000
        self.filter_combo.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon if compact else QtWidgets.QComboBox.AdjustToContents)
        self.filter_combo.setMinimumContentsLength(5 if compact else 0);self.filter_combo.setMinimumWidth(118 if compact else 0)
        self.progress.setVisible(True)
    def refresh_track(self):
        if self.dataset:
            decisions=self.pair_decisions();n=len(self.dataset['pairs']);self.slider.setRange(0,max(0,n-1));self.slider.set_segments(state_segments(decisions),cells=True)
            self.slider.blockSignals(True);self.slider.setValue(self.dataset_index);self.slider.blockSignals(False)
        else:
            self.slider.setRange(0,1_000_000);self.slider.set_segments(bag_segments(self.window.timeline))
        self.update_progress();self.sync_dataset_controls()
    def open_saved(self,index):
        key=self.saved.itemData(index)
        if not key or not self.window.timeline:return
        entry=self.reviews[key]
        if self.dataset:
            indices=[i for i,p in enumerate(self.dataset['pairs']) if p['image_source']==entry['source'] and p['image_record_ns']==entry['image_record_ns'] and p['cloud_record_ns']==entry['lidar_record_ns']]
            if not indices:QtWidgets.QMessageBox.warning(self,'Pair missing','This review is not present in the open dataset.');return
            board=entry.get('board',{});self.boards.set_board(board);self.open_dataset_pair(indices[0]);return
        try:self.cursor=self.window.timeline.position_of(entry['source'],entry['lidar_record_ns'])
        except ValueError:QtWidgets.QMessageBox.warning(self,'Recording missing','This review references a recording not present in the current sequence.');return
        board=entry.get('board',{});self.boards.set_board(board)
        self.camera.setCurrentText(entry['camera_topic']);self.cloud.setCurrentText(entry['cloud_topic']);self.update_time();self.load_pair()
    def review_file(self):
        project=self.window.project_path.parent
        return (self.dataset_dir if self.dataset_dir else project/'lidar_camera_calibration')/'reviews.json'
    def pair_key(self,im,pc,camera,cloud):
        raw=json.dumps([im.source,im.record_ns,pc.source,pc.record_ns,camera,cloud],separators=(',',':'))
        return hashlib.sha256(raw.encode()).hexdigest()[:20]
    def loaded(self,data):
        im,pc,image,cloud,camera,topic=data;self.pair=None;self.xyz=None;self.selection=None;self.removed=None;self.fit=None;self.reset_changes();self.clear_edges();self.pose=None;self._rectified=None;self._rectified_for=None
        self.image.set_message('No matched image');self.caption.setText('Camera'+IMAGE_HINT);self.view.clear_cloud();self.update_metrics();self.update_fit();self.update_keep()
        if im is None or pc is None or image is None or cloud is None:self.status.setText('No pair within the selected header skew at this position. Try another time or increase the limit; missing headers cannot be paired.');return
        if self.dataset:
            expected=self.dataset['pairs'][self.dataset_index]
            if (im.source,im.record_ns,pc.source,pc.record_ns)!=(expected['image_source'],expected['image_record_ns'],expected['cloud_source'],expected['cloud_record_ns']):
                self.status.setText('The matched messages differ from this saved dataset. Check recording contents and pairing settings.');return
        self.pair=(im,pc,image,camera,topic);self.xyz,self.colors=cloud;self.key=self.pair_key(im,pc,camera,topic);self.review_path=self.review_file()
        try:self.reviews=json.loads(self.review_path.read_text()).get('pairs',{}) if self.review_path.exists() else {}
        except (OSError,ValueError) as e:self.status.setText('Could not load reviews: '+str(e));return
        entry=self.reviews.get(self.key,{});indices=entry.get('selection_indices');removed=entry.get('removed_indices')
        if indices is not None and all(0<=x<len(self.xyz) for x in indices):self.selection=np.zeros(len(self.xyz),dtype=bool);self.selection[indices]=True
        if removed is not None and all(0<=x<len(self.xyz) for x in removed):self.removed=np.zeros(len(self.xyz),dtype=bool);self.removed[removed]=True
        if entry.get('plane'):
            try:self.fit=restore_plane(entry['plane'],len(self.xyz))
            except (ValueError,KeyError):self.fit=None
        self.mark_saved();self.update_edges();self.update_fit();self.analyze_camera();self.draw_cloud();self.refresh_track()
        if self.result is None and self.reviews and self.live_active is None and self.live_pending is None:self.request_live_result()
    def overlay_project(self,points,R,t,K,D):
        points=np.asarray(points,float).reshape(-1,3)
        if not len(points):return np.empty((0,2)),np.zeros(0,bool)
        camera=points@R.T+t
        good=np.isfinite(camera).all(axis=1)&(camera[:,2]>1e-6)
        uv=np.full((len(points),2),np.nan)
        if good.any():
            projected,_=cv2.projectPoints(camera[good],np.zeros(3),np.zeros(3),K,np.zeros(5) if D is None else D)
            uv[good]=projected.reshape(-1,2)
        return uv,good
    def draw_projection(self,draw,K,D):
        if self.result is None or self.fit is None:return
        try:R=np.asarray(self.result['rotation'],float);t=np.asarray(self.result['translation_m'],float)
        except (KeyError,TypeError,ValueError):return
        h,w=draw.shape[:2]
        def draw_points(points,color,radius):
            uv,good=self.overlay_project(points,R,t,K,D)
            inside=good & np.isfinite(uv).all(axis=1) & (uv[:,0]>=0) & (uv[:,0]<w) & (uv[:,1]>=0) & (uv[:,1]<h)
            for x,y in uv[inside]:
                cv2.circle(draw,(int(round(float(x))),int(round(float(y)))),radius,color,-1)
        if self.xyz is not None and self.fit.get('inliers') is not None:
            try:mask=np.asarray(self.fit['inliers'],bool)
            except (TypeError,ValueError):mask=None
            if mask is not None and mask.shape==(len(self.xyz),) and mask.any():draw_points(np.asarray(self.xyz[mask],float),PROJECTION_RED,2)
        row=self.current_row()
        if row is not None:
            segments=edge_segments(row,R,t,K,D)
            if segments:
                for side in ('negative','positive'):
                    item=segments.get(side) or {}
                    for key,color,thickness in (('fitted',PROJECTION_GOLD,4),('reference',PROJECTION_CYAN,2)):
                        segment=item.get(key)
                        if segment is None:continue
                        segment=np.asarray(segment,float).reshape(-1,2)
                        if len(segment)!=2 or not np.isfinite(segment).all():continue
                        cv2.line(draw,(int(round(float(segment[0,0]))),int(round(float(segment[0,1])))),(int(round(float(segment[1,0]))),int(round(float(segment[1,1])))),color,thickness,cv2.LINE_AA)
        if self.edges is not None:
            for key in ('left','right'):
                value=self.edges.get(key)
                if value is not None and len(value):draw_points(np.asarray(value,float).reshape(-1,3),PROJECTION_GOLD,3)
    def draw_camera_view(self):
        if not self.pair:return
        im,pc,image,_,_=self.pair
        if image is None:return
        display,Ddisplay=self.display_image()
        if display is None:return
        rectified=display is not image;draw=display.copy()
        if self.pose is not None and self.intrinsics is not None:
            K,D,size=self.intrinsics
            if (image.shape[1],image.shape[0])==size:
                try:
                    corners=rectify_points(self.pose['corners'],K,D) if rectified else self.pose['corners'];h,w=draw.shape[:2]
                    for x,y in corners:
                        if 0<=x<w and 0<=y<h:cv2.circle(draw,(round(float(x)),round(float(y))),4,(0,255,0),-1)
                    cv2.drawFrameAxes(draw,K,Ddisplay,np.asarray(self.pose['rvec']),np.asarray(self.pose['tvec']),.12,2)
                except (KeyError,TypeError,ValueError,cv2.error):pass
        if self.projection.isChecked() and self.result is not None and self.fit is not None and self.intrinsics is not None:
            K,_,size=self.intrinsics
            if (image.shape[1],image.shape[0])==size:self.draw_projection(draw,K,Ddisplay)
        self.image.set_image(to_qimage(draw))
        base='Camera · rectified' if rectified else 'Camera'
        if self.projection.isChecked() and self.fit is None:base+=' · fit the board first'
        self.caption.setText(base+IMAGE_HINT)
    def analyze_camera(self):
        if not self.pair:return
        im,pc,image,_,_=self.pair;self.pose=None;reason='load intrinsics to find the board';detail=''
        if self.intrinsics:
            try:
                K,D,size=self.intrinsics
                if image is None or (image.shape[1],image.shape[0])!=size:raise ValueError('Image resolution differs from camera intrinsics')
                self.pose=camera_board_pose(image,self.board(),K,D)
                reason=f"board found, {self.pose['reprojection_rms_px']:.2f} px error"
                detail=f"Camera: {self.pose['corner_count']} corners, RMS {self.pose['reprojection_rms_px']:.3f} px, normal {np.round(self.pose['camera_normal'],3)}"
            except (ValueError,cv2.error) as exc:reason=str(exc);detail=reason
        self.draw_camera_view()
        skew=(im.header_ns-pc.header_ns)/1e6 if im.header_ns is not None and pc.header_ns is not None else None
        entry=self.review_entry();state=review_state(entry);word=STATE_WORDS[state];note=entry.get('note');parts=[f'{word}: {note}' if isinstance(note,str) and note else word]
        if skew is not None:parts.append(f'camera {skew:.1f} ms from LiDAR')
        parts.append(reason);self.status.setText(' · '.join(parts))
        self.status.setToolTip((detail+'\n' if detail else '')+'Header times being close does not prove the sensors were synchronized.')
        self.update_keep()
    def rectangle_mask(self,rect):
        w,h=self.view.width(),self.view.height();viewport=(0,0,w,h);q=self.view.projectionMatrix(viewport,viewport)*self.view.viewMatrix();matrix=np.array([[q.row(i)[j] for j in range(4)] for i in range(4)])
        return screen_rectangle_mask(self.xyz,matrix,(w,h),(rect.left(),rect.top(),rect.right(),rect.bottom()))
    def refresh_projection(self):
        if self.projection.isChecked() and self.pair is not None and self.pair[2] is not None:self.draw_camera_view()
    def select_rectangle(self,rect):
        if self.xyz is None:return
        selected=self.rectangle_mask(rect)
        if self.selection is not None:selected &= self.selection
        if not selected.any():QtWidgets.QMessageBox.warning(self,'No points selected','Rotate the cloud or clear the selection and try again.');return
        self.selection=selected;self.fit=None;self.review_changed=True;self.clear_edges();self.update_fit();self.draw_cloud();self.update_keep();self.refresh_projection()
    def remove_rectangle(self,rect):
        if self.xyz is None or self.selection is None:return
        hit=self.rectangle_mask(rect)&self.selection
        if not hit.any():self.status.setText('No selected points in the box to remove.');return
        if np.array_equal(hit,self.selection):QtWidgets.QMessageBox.warning(self,'Whole selection','Removing this box would remove the whole selection. Use Clear to start again.');return
        had_fit=self.fit is not None;self.selection=self.selection & ~hit;self.removed=hit.copy() if self.removed is None else (self.removed | hit);self.review_changed=True
        if had_fit:self.fit=None;self.clear_edges()
        self.update_fit()
        if had_fit:
            self.fit_selected()
            if self.fit is None:self.draw_cloud();self.update_keep()
        else:self.clear_edges();self.draw_cloud();self.update_keep()
        self.refresh_projection()
    def clear_selection(self):
        self.selection=None;self.removed=None;self.fit=None;self.review_changed=True;self.clear_edges();self.update_fit();self.draw_cloud();self.update_keep();self.refresh_projection()
    def fit_selected(self):
        if self.xyz is None or self.selection is None:QtWidgets.QMessageBox.warning(self,'Select the board','Shift-drag around board points first.');return
        try:
            result=fit_plane(self.xyz[self.selection],self.threshold.value());full=np.zeros(len(self.xyz),bool);full[np.flatnonzero(self.selection)[result['inliers']]]=True;result['inliers']=full;self.fit=result;self.review_changed=True;self.update_edges();self.draw_cloud();self.update_keep();self.refresh_projection()
        except ValueError as e:QtWidgets.QMessageBox.warning(self,'Plane fit failed',str(e))
    def draw_cloud(self):
        if self.xyz is None:return
        colors=display_colors(self.xyz,self.colors,self.cloud_mode.currentText())
        if self.rgb.isChecked() and self.result and self.intrinsics:
            K,_,_=self.intrinsics;image,distortion=self.display_image()
            if image is not None:colors,_=colorize_cloud(self.xyz,image,self.result['rotation'],self.result['translation_m'],K,distortion)
        colors=np.asarray(colors).copy()
        if self.selection is not None:colors[self.selection]=SELECTED
        if self.fit is not None:colors[self.fit['inliers']]=PLANE
        if self.edges is not None:colors[self.edges['indices']]=EDGE_COLOR
        self.view.set_cloud(self.xyz,colors)
        self.update_metrics()
    def update_kept(self):
        kept=sum(1 for entry in self.reviews.values() if entry.get('decision')=='keep');self.kept_label.setText(f'{kept} of at least 3 pairs kept')
    def review_pair_number(self,row):
        if not self.dataset:return None
        for index,entry in enumerate(self.dataset['pairs']):
            if entry.get('image_source')==row.get('source') and entry.get('image_record_ns')==row.get('image_record_ns') and entry.get('cloud_record_ns')==row.get('lidar_record_ns'):return index+1
        return None
    def decision(self,value):
        if not self.pair or self.busy():return
        was_kept=self.review_entry().get('decision')=='keep'
        if self.intrinsics_path:
            try:current_hash=hashlib.sha256(Path(self.intrinsics_path).read_bytes()).hexdigest()
            except OSError as e:QtWidgets.QMessageBox.warning(self,'Intrinsics unavailable',str(e));return
            if current_hash!=self.intrinsics_hash:QtWidgets.QMessageBox.warning(self,'Intrinsics changed','Reload the camera intrinsics before saving this observation.');return
        self.analyze_camera()
        if value=='keep' and (self.fit is None or self.pose is None):QtWidgets.QMessageBox.warning(self,'Incomplete observation','Detect the camera board and fit its LiDAR plane before keeping this pair.');return
        if value=='keep' and self.fit is not None:
            board=self.board();extent=self.fit['extent_m']
            if oversized_plane(extent,board):
                pattern=pattern_size(board)
                if QtWidgets.QMessageBox.question(self,'Plane larger than the board',f'The fitted plane is {extent[0]:.2f} × {extent[1]:.2f} m, larger than the {pattern[0]:.2f} × {pattern[1]:.2f} m pattern. A wall or other background would spoil the calibration.\n\nKeep it anyway?',QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)!=QtWidgets.QMessageBox.Yes:return
        far=self.distance_problem() if value=='keep' else ''
        if far and QtWidgets.QMessageBox.question(self,'Plane is not at the board distance',far+'\n\nKeep it anyway?',QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)!=QtWidgets.QMessageBox.Yes:return
        im,pc,_,camera,cloud=self.pair
        plane_points=None
        if self.fit is not None and self.xyz is not None:
            indices=np.flatnonzero(self.fit['inliers']);n=len(indices)
            if n>200:indices=indices[np.linspace(0,n-1,200).round().astype(int)]
            plane_points=np.asarray(self.xyz[indices],dtype=float).tolist()
        edges={key:np.asarray(self.edges[key],dtype=float).reshape(-1,3).tolist() for key in ('left','right','midpoints')} if self.edges is not None else {'left':[],'right':[],'midpoints':[]}
        entry={'id':self.key,'decision':value,'source':im.source,'image_record_ns':im.record_ns,'lidar_record_ns':pc.record_ns,'image_header_ns':im.header_ns,'lidar_header_ns':pc.header_ns,'camera_topic':camera,'cloud_topic':cloud,'intrinsics_path':self.intrinsics_path,'intrinsics_sha256':self.intrinsics_hash,'board':self.board().to_dict(),'selection_indices':None if self.selection is None else np.flatnonzero(self.selection).tolist(),'removed_indices':None if self.removed is None else np.flatnonzero(self.removed).tolist(),'plane':serialize_plane(self.fit) if self.fit is not None else None,'plane_points_m':plane_points,'sheet_width_m':float(self.sheet_width.value()),'edges':edges,'camera_rvec':self.pose.get('rvec') if self.pose else None,'camera_tvec':self.pose.get('tvec') if self.pose else None}
        if self.pose:entry.update(camera_normal=self.pose['camera_normal'],camera_center=self.pose['camera_center'],reprojection_rms_px=self.pose['reprojection_rms_px'])
        self.reviews[self.key]=entry
        try:save_json(self.review_path,{'version':1,'pairs':self.reviews})
        except OSError as e:QtWidgets.QMessageBox.warning(self,'Save failed',str(e));return
        self.mark_saved();self.refresh_saved();self.update_kept();self.refresh_track();self.analyze_camera()
        if value=='keep' or was_kept:self.request_live_result()
        else:self.update_keep()
        self.status.setToolTip(self.status.toolTip()+'\nReview saved.')
    def solve(self):
        if not self.reviews:QtWidgets.QMessageBox.warning(self,'No observations','Keep multiple varied board observations first.');return
        rows=self.kept_rows();error=self.compatibility_error(rows)
        if error:
            title='Intrinsics unavailable' if error.startswith('Intrinsics unavailable') else 'Camera intrinsics differ' if error.startswith('Reload the same intrinsics') else 'Incompatible observations'
            QtWidgets.QMessageBox.warning(self,title,error);return
        oversized=self.oversized_rows(rows);warning=f'{len(oversized)} of {len(rows)} kept pairs have a plane larger than the board.' if oversized else ''
        if oversized:
            text=warning
            numbers=[number for number in (self.review_pair_number(row) for row in oversized) if number]
            if numbers:
                extra=len(numbers)-5;text+=f"\nPairs {', '.join(str(number) for number in numbers[:5])}"+(f' and {extra} more' if extra>0 else '')+'.'
            if QtWidgets.QMessageBox.question(self,'Planes larger than the board',text+'\n\nSolve anyway?',QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)!=QtWidgets.QMessageBox.Yes:return
        self.live_token+=1;self.live_pending=None;self.live_active=None;self.live_timer.stop()
        try:
            result=solve_reviews(rows,self.intrinsics[0] if self.intrinsics else None);result['intrinsics_path']=self.intrinsics_path;result['intrinsics_sha256']=hashlib.sha256(Path(self.intrinsics_path).read_bytes()).hexdigest();save_json(self.review_path.parent/'experimental_extrinsics.json',result)
        except (ValueError,OSError,np.linalg.LinAlgError) as e:QtWidgets.QMessageBox.warning(self,'Cannot solve',str(e));return
        self.apply_result(result,copy.deepcopy(rows),warning);cond=result['normal_condition_number']
        if result.get('method')=='planes_and_edges':
            errors=[abs(item['side_error_m']) for item in result['residuals'] if item.get('side_error_m') is not None]
            median=f'{np.median(errors)*1000:.1f} mm' if errors else 'not available'
            matched=f"Matched board planes and side edges (edges from {result['edge_pair_count']} of {result['pair_count']} pairs). Median absolute sideways error: {median}."
        else:matched='Matched board planes only. Sideways position may be weak.'
        bad=[row for row,item in zip(self.eligible_rows(rows),result['residuals']) if disagrees(item)]
        if bad:
            numbers=[str(n) for n in map(self.review_pair_number,bad) if n]
            matched+=f"\n\n{len(bad)} of {result['pair_count']} pairs disagree with the rest"+(f": {', '.join(numbers)}" if numbers else '')+'. Check their selection, or reject them and solve again.\n'
        (QtWidgets.QMessageBox.warning if bad else QtWidgets.QMessageBox.information)(self,'Experimental calibration',f"Used {result['pair_count']} pairs. {matched}\nNormal condition number: {cond:.1f}.\nTranslation (m): {np.round(result['translation_m'],4)}\n\nSaved experimental_extrinsics.json. Large condition numbers indicate weak pose diversity. Inspect projections and validate independently before use.")
        self.status.setText('Experimental transform solved. Turn on "Color points from camera" to inspect this pair.')
