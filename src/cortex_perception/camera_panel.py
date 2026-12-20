"""Project-scoped camera calibration workspace."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
import yaml
from PyQt5 import QtCore, QtGui, QtWidgets
from . import theme
from .camera_calibration import sample_bags, save_dataset, load_dataset, calibrate
from .dataset_ui import confirm_resample
from .timeline import IMAGE_TYPES, topics_of
from .track import Track, state_segments
from .widgets import BoardFields, ElidedLabel, IMAGE_HINT, ImageView, Inspector, caption, footer, page_header, to_qimage, topic_tooltip, view_column, views_splitter

HOLDOUT_NOTE='Every fifth kept frame is held out to check the result.'

def result_text(result):
    text=f"Training error {result['train_rms_px']:.3f} px over {result['train_count']} views";hold=result['holdout_mean_rms_px']
    return text+(f"\nHeld-out error {hold:.3f} px over {result['holdout_count']} views" if hold is not None else '')

def dot(color):
    """Eight-pixel state dot for list rows."""
    pixmap=QtGui.QPixmap(8,8);pixmap.fill(QtCore.Qt.transparent);painter=QtGui.QPainter(pixmap);painter.setRenderHint(QtGui.QPainter.Antialiasing);painter.setPen(QtCore.Qt.NoPen);painter.setBrush(QtGui.QColor(color));painter.drawEllipse(0,0,8,8);painter.end()
    icon=QtGui.QIcon();icon.addPixmap(pixmap,QtGui.QIcon.Normal);icon.addPixmap(pixmap,QtGui.QIcon.Selected);return icon

class Work(QtCore.QThread):
    message=QtCore.pyqtSignal(str)
    done=QtCore.pyqtSignal(object)
    error=QtCore.pyqtSignal(str)
    def __init__(self, fn, parent=None): super().__init__(parent); self.fn=fn
    def run(self):
        try: self.done.emit(self.fn(self.message.emit))
        except Exception as exc: self.error.emit(f'{type(exc).__name__}: {exc}')

class CameraPanel(QtWidgets.QWidget):
    def __init__(self, window):
        super().__init__(); self.window=window; self.directory=None; self.manifest=None; self.worker=None
        layout=QtWidgets.QVBoxLayout(self); layout.setContentsMargins(0,0,0,0); layout.setSpacing(0)
        self.count=QtWidgets.QLabel('No dataset open');self.count.setObjectName('secondary')
        header,top=page_header('Camera calibration',window);top.addWidget(self.count);layout.addWidget(header)
        self.boards=BoardFields(self); self.kind=self.boards.kind; self.cols=self.boards.cols; self.rows=self.boards.rows; self.square=self.boards.square; self.marker=self.boards.marker; self.dictionary=self.boards.dictionary
        self.topic=QtWidgets.QComboBox();topic_tooltip(self.topic)
        self.rate=QtWidgets.QDoubleSpinBox(); self.rate.setRange(.01,30); self.rate.setValue(2); self.rate.setSuffix(' Hz')
        self.prepare=QtWidgets.QPushButton('Sample bags'); self.prepare.clicked.connect(self.start_sampling)
        self.open=QtWidgets.QPushButton('Open dataset');self.open.clicked.connect(self.open_dataset)
        self.calibrate_button=QtWidgets.QPushButton('Calibrate kept frames');self.calibrate_button.setObjectName('primary');self.calibrate_button.clicked.connect(self.start_calibration)
        body=QtWidgets.QHBoxLayout();body.setContentsMargins(0,0,0,0);body.setSpacing(0);layout.addLayout(body,1)
        split=QtWidgets.QSplitter(QtCore.Qt.Horizontal);split.setHandleWidth(8)
        self.list=QtWidgets.QListWidget();self.list.setFixedWidth(200);self.list.setIconSize(QtCore.QSize(8,8));self.list.currentRowChanged.connect(self.select);split.addWidget(self.list)
        images=QtWidgets.QWidget();image_layout=QtWidgets.QVBoxLayout(images);image_layout.setContentsMargins(0,0,0,0);image_layout.setSpacing(0)
        pair=views_splitter();image_layout.addWidget(pair,1)
        self.labels=[]
        for i,text in enumerate(('Detected corners','Undistorted with latest calibration')):
            label=ImageView('No image');pair.addWidget(view_column(caption(text+IMAGE_HINT if i==0 else text),label));self.labels.append(label)
        pair.setSizes([500,500])
        self.detail=ElidedLabel('Open or sample a dataset to review frames.');self.detail.setObjectName('secondary');self.detail.setWordWrap(False);self.detail.setFixedHeight(32);self.detail.setContentsMargins(12,4,12,0);image_layout.addWidget(self.detail)
        controls=QtWidgets.QHBoxLayout();controls.setContentsMargins(12,4,12,8);controls.setSpacing(8);image_layout.addLayout(controls)
        self.prev=QtWidgets.QToolButton();self.prev.setIcon(theme.icon('step-back'));self.prev.setToolTip('Previous frame (Left)');self.prev.clicked.connect(lambda:self.move(-1));controls.addWidget(self.prev)
        self.next=QtWidgets.QToolButton();self.next.setIcon(theme.icon('step-forward'));self.next.setToolTip('Next frame (Right)');self.next.clicked.connect(lambda:self.move(1));controls.addWidget(self.next)
        self.slider=Track();self.slider.valueChanged.connect(self.track_changed);controls.addWidget(self.slider,1)
        self.keep_button=QtWidgets.QPushButton('Keep');self.keep_button.setIcon(theme.icon('check',theme.KEEP));self.keep_button.setToolTip('Keep (K)');self.keep_button.clicked.connect(lambda:self.mark('keep'));controls.addWidget(self.keep_button)
        self.reject_button=QtWidgets.QPushButton('Reject');self.reject_button.setIcon(theme.icon('x',theme.REJECT));self.reject_button.setToolTip('Reject (R)');self.reject_button.clicked.connect(lambda:self.mark('reject'));controls.addWidget(self.reject_button)
        split.addWidget(images);split.setSizes([200,1000]);split.setStretchFactor(1,1);body.addWidget(split,1)
        inspector=Inspector();self.inspector=inspector
        inspector.section('Target')
        for (label,widget),default in zip(self.boards.fields(),self.boards.defaults()):inspector.field(label,widget,default)
        self.boards.changed.connect(inspector.sync_resets)
        note=QtWidgets.QLabel('Checkerboard counts inner corners. ChArUco counts squares. Measure the printed size.');note.setObjectName('muted');note.setWordWrap(True);inspector.add(note)
        inspector.section('Dataset');inspector.field('Image topic',self.topic,lambda:self.window.project.image_topic if self.window.project else None);inspector.field('Sample rate',self.rate,2);inspector.row(self.prepare,self.open)
        inspector.section('Calibration');inspector.add(self.calibrate_button)
        self.result=QtWidgets.QLabel(HOLDOUT_NOTE);self.result.setObjectName('secondary');self.result.setWordWrap(True);inspector.add(self.result);inspector.finish()
        body.addWidget(inspector)
        bar,foot=footer();self.status=ElidedLabel('Open or sample a dataset to review frames.');self.status.setObjectName('secondary');foot.addWidget(self.status,1);layout.addWidget(bar)
        self.prepare.setEnabled(True);self.open.setEnabled(True)
        for widget in (self.calibrate_button,self.keep_button,self.reject_button,self.prev,self.next,self.slider):widget.setEnabled(False)
        for key,fn in [('K',lambda:self.mark('keep')),('R',lambda:self.mark('reject')),('Left',lambda:self.move(-1)),('Right',lambda:self.move(1))]:
            shortcut=QtWidgets.QShortcut(QtGui.QKeySequence(key),self);shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut);shortcut.activated.connect(fn)
    def refresh(self):
        current=self.topic.currentText();self.topic.clear()
        if self.window.timeline:
            self.topic.addItems(topics_of(self.window.timeline.bags,IMAGE_TYPES));self.topic.setCurrentText(current or self.window.project.image_topic)
    def run_work(self,fn,done):
        self.prepare.setEnabled(False);self.open.setEnabled(False);self.calibrate_button.setEnabled(False)
        self.worker=Work(fn,self);self.worker.message.connect(self.status.setText);self.worker.done.connect(done);self.worker.error.connect(lambda msg: QtWidgets.QMessageBox.warning(self,'Camera calibration',msg));self.worker.finished.connect(self.work_finished);self.worker.start()
    def work_finished(self):
        self.prepare.setEnabled(True);self.open.setEnabled(True);self.calibrate_button.setEnabled(self.directory is not None)
    def start_sampling(self):
        if not self.window.ensure_project():return
        if not self.window.timeline or not self.topic.currentText():QtWidgets.QMessageBox.warning(self,'No image data','Add recordings in Bag viewer and select an image topic.');return
        try:board=self.boards.board()
        except ValueError as e:QtWidgets.QMessageBox.warning(self,'Invalid target',str(e));return
        folder=self.window.project_path.parent/'camera_calibration'
        if not confirm_resample(self,folder):return
        directory=folder/(datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+board.kind)
        bags=list(self.window.timeline.bags);topic=self.topic.currentText();interval=1/self.rate.value();self.status.setText('Sampling recordings…')
        self.run_work(lambda progress:sample_bags(bags,topic,board,interval,directory,progress),lambda manifest:self.set_dataset(directory,manifest))
    def open_dataset(self):
        if not self.window.ensure_project():return
        path=QtWidgets.QFileDialog.getExistingDirectory(self,'Open calibration dataset',str(self.window.project_path.parent/'camera_calibration'))
        if path:
            try:self.set_dataset(Path(path),load_dataset(path))
            except Exception as e:QtWidgets.QMessageBox.warning(self,'Cannot open dataset',str(e))
    def clear_dataset(self):
        self.directory=None;self.manifest=None;self.list.clear();self.count.setText('No dataset open');self.slider.set_segments([]);self.slider.setRange(0,0)
        for label in self.labels:label.set_message('No image');label.reset_view()
        self.detail.setText('Open or sample a dataset to review frames.');self.detail.setToolTip('');self.status.setText('Open or sample a dataset to review frames.')
        self.result.setText(HOLDOUT_NOTE)
        for widget in (self.calibrate_button,self.keep_button,self.reject_button,self.prev,self.next,self.slider):widget.setEnabled(False)
    def set_dataset(self,directory,manifest):
        self.directory=Path(directory);self.manifest=manifest;self.list.clear()
        for i,f in enumerate(manifest['frames']):self.list.addItem(self.frame_item(i,f))
        self.update_count();self.update_track()
        for widget in (self.calibrate_button,self.reject_button,self.prev,self.next,self.slider):widget.setEnabled(True)
        self.show_result();self.list.setCurrentRow(0);self.status.setText('Dataset: '+str(directory))
    def show_result(self):
        """Show the errors saved with this dataset, so a result never carries over from another one."""
        self.result.setText(HOLDOUT_NOTE)
        try:result=json.loads((self.directory/'calibration.json').read_text());text=result_text(result)
        except (OSError,ValueError,KeyError,TypeError):return
        # Same fingerprint as calibrate(): decisions may have changed since.
        current=hashlib.sha256(json.dumps([(f['filename'],f['decision']) for f in self.manifest['frames']]).encode()).hexdigest()
        self.result.setText(text+('' if result.get('decision_fingerprint')==current else '\nDecisions changed since. Calibrate again to update.'))
    def frame_item(self,i,f):
        item=QtWidgets.QListWidgetItem(f'Frame {i+1}');item.setIcon(dot(theme.STATE_COLORS[f['decision']]));return item
    def update_count(self):
        frames=self.manifest['frames'];self.count.setText(f'{len(frames)} sampled · {sum(f["detected"] for f in frames)} detected · {sum(f["decision"]=="keep" for f in frames)} kept')
    def update_track(self):
        if not self.manifest:self.slider.setRange(0,0);self.slider.set_segments([]);return
        frames=self.manifest['frames'];self.slider.setRange(0,max(0,len(frames)-1));self.slider.set_segments(state_segments([f['decision'] for f in frames]),cells=True)
    def track_changed(self,value):
        if self.manifest and 0<=value<len(self.manifest['frames']) and self.list.currentRow()!=value:self.list.setCurrentRow(value)
    def select(self,row):
        if not self.manifest or not 0<=row<len(self.manifest['frames']):return
        self.slider.blockSignals(True);self.slider.setValue(row);self.slider.blockSignals(False)
        f=self.manifest['frames'][row];total=len(self.manifest['frames']);img=cv2.imread(str(self.directory/'images'/f['filename']))
        self.keep_button.setEnabled(bool(f.get('detected')))
        if img is None:
            for label in self.labels:label.set_message('Image unavailable')
            self.detail.setText('Image unavailable: '+f['filename']);self.detail.setToolTip(f"{f.get('source','')}\nRecord time {f.get('timestamp_ns','')}");return
        self.labels[1].set_message('No usable calibration yet')
        try:
            cal=yaml.safe_load((self.directory/'camera_intrinsics.yaml').read_text());h,w=img.shape[:2]
            if [w,h]!=[cal['image_width'],cal['image_height']]:raise ValueError('Resolution differs')
            K=np.asarray(cal['camera_matrix']['data']).reshape(3,3);D=np.asarray(cal['distortion_coefficients']['data']);self.labels[1].set_image(to_qimage(cv2.undistort(img,K,D)))
        except (OSError,KeyError,TypeError,ValueError,yaml.YAMLError,cv2.error):pass
        for x,y in f['corners']:cv2.circle(img,(round(x),round(y)),4,(0,255,0),-1)
        self.labels[0].set_image(to_qimage(img))
        if f.get('detected'):text=f"Frame {row+1} of {total} · {f['corner_count']} corners · sharpness {f['sharpness']:.0f} · covers {f['coverage']*100:.1f}% of the image"
        else:text=f'Frame {row+1} of {total} · target not found'
        self.detail.setText(text);self.detail.setToolTip(f"{f.get('source','')}\nRecord time {f.get('timestamp_ns','')}\n{f.get('hint','')}")
    def move(self,offset):
        if self.manifest:self.list.setCurrentRow(max(0,min(self.list.count()-1,self.list.currentRow()+offset)))
    def mark(self,decision):
        row=self.list.currentRow()
        if not self.manifest or row<0 or (self.worker is not None and self.worker.isRunning()):return
        f=self.manifest['frames'][row]
        if decision=='keep' and not f.get('detected'):return
        old=f['decision'];f['decision']=decision
        try:save_dataset(self.directory,self.manifest)
        except OSError as e:f['decision']=old;QtWidgets.QMessageBox.warning(self,'Could not save decision',str(e));return
        self.list.item(row).setIcon(dot(theme.STATE_COLORS[decision]));self.update_count();self.update_track();self.select(row);self.show_result();self.status.setText('Decisions saved. Calibrate to update the intrinsics and undistorted preview.')
    def start_calibration(self):
        if self.directory is None:QtWidgets.QMessageBox.information(self,'No dataset','Open or sample a dataset first.');return
        directory=self.directory;self.status.setText('Calibrating…')
        self.run_work(lambda progress:calibrate(directory),self.calibration_finished)
    def calibration_finished(self,result):
        self.select(self.list.currentRow())
        text=result_text(result)
        self.result.setText(text);self.status.setText('Calibration saved. Compare the undistorted preview.')
        QtWidgets.QMessageBox.information(self,'Calibration complete',text+'\n\nSaved camera_intrinsics.yaml and calibration.json in '+str(self.directory)+'\nValidate against an independent capture.')
