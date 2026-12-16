"""Project-scoped camera calibration workspace."""
from datetime import datetime
from pathlib import Path
import cv2
import numpy as np
import yaml
from PyQt5 import QtCore, QtGui, QtWidgets
from .camera_calibration import Board, sample_bags, save_dataset, load_dataset, calibrate
from .dataset_ui import confirm_resample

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
        super().__init__(); self.window=window; self.directory=None; self.manifest=None; self.worker=None; self.original=None; self.corrected=None
        layout=QtWidgets.QVBoxLayout(self); layout.setContentsMargins(16,10,16,10)
        heading=QtWidgets.QHBoxLayout(); layout.addLayout(heading)
        title=QtWidgets.QLabel('Camera Calibration'); title.setObjectName('heading'); heading.addWidget(title,1)
        back=QtWidgets.QToolButton(); back.setText('← Project'); back.clicked.connect(window.show_welcome); heading.addWidget(back)
        settings=QtWidgets.QGroupBox('Prepare a dataset from the project bag sequence'); form=QtWidgets.QGridLayout(settings); layout.addWidget(settings)
        self.topic=QtWidgets.QComboBox(); self.kind=QtWidgets.QComboBox(); self.kind.addItems(['checkerboard','charuco']); self.kind.currentTextChanged.connect(self.board_changed)
        self.cols=QtWidgets.QSpinBox(); self.cols.setRange(2,100); self.cols.setValue(9)
        self.rows=QtWidgets.QSpinBox(); self.rows.setRange(2,100); self.rows.setValue(6)
        self.square=QtWidgets.QDoubleSpinBox(); self.square.setRange(.001,10); self.square.setDecimals(4); self.square.setValue(.04); self.square.setSuffix(' m')
        self.marker=QtWidgets.QDoubleSpinBox(); self.marker.setRange(.001,10); self.marker.setDecimals(4); self.marker.setValue(.015); self.marker.setSuffix(' m')
        self.dictionary=QtWidgets.QComboBox(); self.dictionary.addItems([x for x in dir(cv2.aruco) if x.startswith('DICT_') and isinstance(getattr(cv2.aruco,x),int)]); self.dictionary.setCurrentText('DICT_6X6_250')
        self.rate=QtWidgets.QDoubleSpinBox(); self.rate.setRange(.01,30); self.rate.setValue(2); self.rate.setSuffix(' Hz')
        for i,(label,widget) in enumerate([('Image topic',self.topic),('Target',self.kind),('Columns',self.cols),('Rows',self.rows),('Square',self.square),('Marker',self.marker),('Dictionary',self.dictionary),('Sample rate',self.rate)]):
            form.addWidget(QtWidgets.QLabel(label),i//4*2,i%4); form.addWidget(widget,i//4*2+1,i%4)
        self.target_hint=QtWidgets.QLabel('Checkerboard: enter inner-corner counts. ChArUco: enter square counts. Measure printed sizes.'); self.target_hint.setObjectName('muted'); self.target_hint.setWordWrap(True); layout.addWidget(self.target_hint)
        actions=QtWidgets.QHBoxLayout();layout.addLayout(actions)
        self.prepare=QtWidgets.QPushButton('Sample project bags'); self.prepare.clicked.connect(self.start_sampling);actions.addWidget(self.prepare)
        self.open=QtWidgets.QPushButton('Open dataset…');self.open.clicked.connect(self.open_dataset);actions.addWidget(self.open)
        self.calibrate_button=QtWidgets.QPushButton('Calibrate kept frames');self.calibrate_button.clicked.connect(self.start_calibration);actions.addWidget(self.calibrate_button)
        actions.addStretch();self.count=QtWidgets.QLabel('No dataset open');actions.addWidget(self.count)
        split=QtWidgets.QSplitter();layout.addWidget(split,1)
        self.list=QtWidgets.QListWidget(); self.list.currentRowChanged.connect(self.select);split.addWidget(self.list)
        images=QtWidgets.QWidget();image_layout=QtWidgets.QHBoxLayout(images);split.addWidget(images); split.setSizes([280,1000])
        self.labels=[]
        for text in ('Original / detections','Undistorted / latest calibration'):
            col=QtWidgets.QVBoxLayout(); col.addWidget(QtWidgets.QLabel(text)); label=QtWidgets.QLabel('No image');label.setObjectName('cameraImage');label.setAlignment(QtCore.Qt.AlignCenter);label.setWordWrap(True);label.setMinimumSize(150,120);label.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Ignored);col.addWidget(label,1);image_layout.addLayout(col,1);self.labels.append(label)
        self.detail=QtWidgets.QLabel('Open or sample a dataset to review images.');self.detail.setWordWrap(True);layout.addWidget(self.detail)
        controls=QtWidgets.QHBoxLayout();layout.addLayout(controls)
        for text,fn in [('Previous',lambda:self.move(-1)),('Keep (K)',lambda:self.mark('keep')),('Reject (R)',lambda:self.mark('reject')),('Next',lambda:self.move(1))]:
            button=QtWidgets.QPushButton(text);button.clicked.connect(fn);controls.addWidget(button)
        controls.addStretch();self.status=QtWidgets.QLabel('Calibration uses all kept, detected frames; every fifth view is held out.');self.status.setWordWrap(True);layout.addWidget(self.status)
        for key,fn in [('K',lambda:self.mark('keep')),('R',lambda:self.mark('reject')),('Left',lambda:self.move(-1)),('Right',lambda:self.move(1))]:
            shortcut=QtWidgets.QShortcut(QtGui.QKeySequence(key),self);shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut);shortcut.activated.connect(fn)
        self.board_changed('checkerboard')
    def board_changed(self,kind):
        self.marker.setEnabled(kind=='charuco');self.dictionary.setEnabled(kind=='charuco')
        self.cols.setValue(10 if kind=='charuco' else 9);self.rows.setValue(7 if kind=='charuco' else 6)
    def refresh(self):
        current=self.topic.currentText();self.topic.clear()
        if self.window.timeline:
            topics={name for bag in self.window.timeline.bags for name,typ in bag.topics.items() if typ in ('sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage')}
            self.topic.addItems(sorted(topics));self.topic.setCurrentText(current or self.window.project.image_topic)
    def run_work(self,fn,done):
        self.prepare.setEnabled(False);self.open.setEnabled(False);self.calibrate_button.setEnabled(False)
        self.worker=Work(fn,self);self.worker.message.connect(self.status.setText);self.worker.done.connect(done);self.worker.error.connect(lambda msg: QtWidgets.QMessageBox.warning(self,'Camera calibration',msg));self.worker.finished.connect(self.work_finished);self.worker.start()
    def work_finished(self):
        self.prepare.setEnabled(True);self.open.setEnabled(True);self.calibrate_button.setEnabled(True)
    def start_sampling(self):
        if not self.window.ensure_project():return
        if not self.window.timeline or not self.topic.currentText():QtWidgets.QMessageBox.warning(self,'No image data','Add bags in Bag Viewer and select an image topic.');return
        try:board=Board(self.kind.currentText(),self.cols.value(),self.rows.value(),self.square.value(),self.marker.value(),self.dictionary.currentText())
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
        self.directory=None;self.manifest=None;self.list.clear();self.count.setText('No dataset open');self.original=None;self.corrected=None
        for label in self.labels:label.clear();label.setText('No image')
        self.detail.setText('Open or sample a dataset to review images.');self.status.setText('Calibration uses all kept, detected frames; every fifth view is held out.')
    def set_dataset(self,directory,manifest):
        self.directory=Path(directory);self.manifest=manifest;self.list.clear()
        for i,f in enumerate(manifest['frames']):self.list.addItem(self.frame_label(i,f))
        self.update_count();self.list.setCurrentRow(0);self.status.setText('Dataset: '+str(directory))
    def frame_label(self,i,f):return f'{i+1:04d}  {f["decision"].upper():6}  {f["corner_count"]} corners'
    def update_count(self):
        frames=self.manifest['frames'];self.count.setText(f'{len(frames)} sampled · {sum(f["detected"] for f in frames)} detected · {sum(f["decision"]=="keep" for f in frames)} kept')
    def select(self,row):
        if not self.manifest or not 0<=row<len(self.manifest['frames']):return
        f=self.manifest['frames'][row];img=cv2.imread(str(self.directory/'images'/f['filename']));self.original=None;self.corrected=None
        if img is None:self.detail.setText('Image unavailable: '+f['filename']);return
        self.labels[1].setText('No usable calibration yet')
        try:
            cal=yaml.safe_load((self.directory/'camera_intrinsics.yaml').read_text());h,w=img.shape[:2]
            if [w,h]!=[cal['image_width'],cal['image_height']]:raise ValueError('Resolution differs')
            K=np.asarray(cal['camera_matrix']['data']).reshape(3,3);D=np.asarray(cal['distortion_coefficients']['data']);self.corrected=self.qimage(cv2.undistort(img,K,D))
        except (OSError,KeyError,TypeError,ValueError,yaml.YAMLError,cv2.error):pass
        for x,y in f['corners']:cv2.circle(img,(round(x),round(y)),4,(0,255,0),-1)
        self.original=self.qimage(img);self.render();metric=f" | sharpness {f['sharpness']:.1f} | coverage {f['coverage']*100:.1f}%" if f.get('detected') else ''
        self.detail.setText(f"{row+1}/{len(self.manifest['frames'])} | {f['decision'].upper()} | {f['corner_count']} corners{metric}\n{f['hint']}\n{f.get('source','')} · record time {f['timestamp_ns']}")
    @staticmethod
    def qimage(img):
        rgb=cv2.cvtColor(img,cv2.COLOR_BGR2RGB);h,w=rgb.shape[:2];return QtGui.QImage(rgb.data,w,h,rgb.strides[0],QtGui.QImage.Format_RGB888).copy()
    def render(self):
        for label,img in zip(self.labels,[self.original,self.corrected]):
            if img is not None:label.setPixmap(QtGui.QPixmap.fromImage(img).scaled(label.size(),QtCore.Qt.KeepAspectRatio,QtCore.Qt.SmoothTransformation))
    def resizeEvent(self,event):super().resizeEvent(event);self.render()
    def move(self,offset):self.list.setCurrentRow(max(0,min(self.list.count()-1,self.list.currentRow()+offset)))
    def mark(self,decision):
        row=self.list.currentRow()
        if not self.manifest or row<0 or (self.worker is not None and self.worker.isRunning()):return
        f=self.manifest['frames'][row];old=f['decision'];f['decision']=decision
        try:save_dataset(self.directory,self.manifest)
        except OSError as e:f['decision']=old;QtWidgets.QMessageBox.warning(self,'Could not save decision',str(e));return
        self.list.item(row).setText(self.frame_label(row,f));self.update_count();self.select(row);self.status.setText('Decisions saved. Recalibrate to update the intrinsics and undistorted preview.')
    def start_calibration(self):
        if self.directory is None:QtWidgets.QMessageBox.information(self,'No dataset','Open or sample a dataset first.');return
        directory=self.directory;self.status.setText('Calibrating…')
        self.run_work(lambda progress:calibrate(directory),self.calibration_finished)
    def calibration_finished(self,result):
        self.select(self.list.currentRow());hold=result['holdout_mean_rms_px'];self.status.setText(f"Training: {result['train_count']} views, RMS {result['train_rms_px']:.3f} px · Holdout: {result['holdout_count']} views, mean RMS {hold:.3f} px" if hold is not None else f"Training RMS {result['train_rms_px']:.3f} px; no holdout solutions")
        QtWidgets.QMessageBox.information(self,'Calibration complete',self.status.text()+'\n\nSaved camera_intrinsics.yaml and calibration.json in '+str(self.directory)+'\nValidate against an independent capture.')
