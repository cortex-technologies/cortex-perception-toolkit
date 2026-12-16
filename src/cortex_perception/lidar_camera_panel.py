"""Direct bag-based experimental LiDAR–camera plane review workspace."""
from datetime import datetime
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
import pyqtgraph.opengl as gl
from PyQt5 import QtCore, QtGui, QtWidgets
from .bags import read_window, decode_image, decode_cloud
from .camera_calibration import Board
from .camera_panel import Work
from .lidar_camera import camera_board_pose, load_intrinsics, save_json, solve_reviews
from .dataset_ui import confirm_resample
from .lidar_camera_dataset import sample_pairs, load_pairs
from .lidar_camera_core import fit_plane, screen_rectangle_mask, serialize_plane, restore_plane, colorize_cloud

class CloudView(gl.GLViewWidget):
    rectangle_selected=QtCore.pyqtSignal(object)
    def __init__(self):
        super().__init__();self.rubber=QtWidgets.QRubberBand(QtWidgets.QRubberBand.Rectangle,self);self.start=None
    def mousePressEvent(self,event):
        if event.button()==QtCore.Qt.LeftButton and event.modifiers() & QtCore.Qt.ShiftModifier:
            self.start=event.pos();self.rubber.setGeometry(QtCore.QRect(self.start,QtCore.QSize()));self.rubber.show();event.accept();return
        super().mousePressEvent(event)
    def mouseMoveEvent(self,event):
        if self.start is not None:self.rubber.setGeometry(QtCore.QRect(self.start,event.pos()).normalized());event.accept();return
        super().mouseMoveEvent(event)
    def mouseReleaseEvent(self,event):
        if self.start is not None and event.button()==QtCore.Qt.LeftButton:
            rect=QtCore.QRect(self.start,event.pos()).normalized();self.rubber.hide();self.start=None
            if rect.width()>3 and rect.height()>3:self.rectangle_selected.emit(rect)
            event.accept();return
        super().mouseReleaseEvent(event)

class LidarCameraPanel(QtWidgets.QWidget):
    def __init__(self,window):
        super().__init__();self.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Ignored);self.window=window;self.worker=None;self.pair=None;self.xyz=None;self.colors=None;self.selection=None;self.fit=None;self.pose=None;self.intrinsics=None;self.intrinsics_path=None;self.intrinsics_hash=None;self.cursor=0;self.reviews={};self.review_path=None;self.result=None;self.qimage=None;self.dataset_dir=None;self.dataset=None;self.dataset_index=0
        outer=QtWidgets.QVBoxLayout(self);outer.setContentsMargins(16,10,16,10)
        top=QtWidgets.QHBoxLayout();outer.addLayout(top);title=QtWidgets.QLabel('Camera–LiDAR Calibration');title.setObjectName('heading');top.addWidget(title,1);back=QtWidgets.QToolButton();back.setText('← Project');back.clicked.connect(window.show_welcome);top.addWidget(back)
        config=QtWidgets.QGridLayout();outer.addLayout(config)
        self.camera=QtWidgets.QComboBox();self.cloud=QtWidgets.QComboBox();self.kind=QtWidgets.QComboBox();self.kind.addItems(['checkerboard','charuco']);self.kind.currentTextChanged.connect(self.board_changed)
        self.cols=QtWidgets.QSpinBox();self.cols.setRange(2,100);self.cols.setValue(9);self.rows=QtWidgets.QSpinBox();self.rows.setRange(2,100);self.rows.setValue(6)
        self.square=QtWidgets.QDoubleSpinBox();self.square.setRange(.001,10);self.square.setDecimals(4);self.square.setValue(.04);self.square.setSuffix(' m')
        self.marker=QtWidgets.QDoubleSpinBox();self.marker.setRange(.001,10);self.marker.setDecimals(4);self.marker.setValue(.015);self.marker.setSuffix(' m')
        self.dictionary=QtWidgets.QComboBox();self.dictionary.addItems([x for x in dir(cv2.aruco) if x.startswith('DICT_') and isinstance(getattr(cv2.aruco,x),int)]);self.dictionary.setCurrentText('DICT_6X6_250')
        self.skew=QtWidgets.QDoubleSpinBox();self.skew.setRange(1,350);self.skew.setValue(50);self.skew.setSuffix(' ms')
        controls=[('Camera topic',self.camera),('LiDAR topic',self.cloud),('Target',self.kind),('Columns',self.cols),('Rows',self.rows),('Square size',self.square),('Marker size',self.marker),('Dictionary',self.dictionary),('Max header skew',self.skew)]
        for i,(label,w) in enumerate(controls):config.addWidget(QtWidgets.QLabel(label),i//5*2,i%5);config.addWidget(w,i//5*2+1,i%5)
        intr=QtWidgets.QHBoxLayout();outer.addLayout(intr);button=QtWidgets.QPushButton('Load camera intrinsics…');button.clicked.connect(self.choose_intrinsics);intr.addWidget(button);self.intrinsic_label=QtWidgets.QLabel('No intrinsics selected');self.intrinsic_label.setObjectName('muted');intr.addWidget(self.intrinsic_label,1)
        datasets=QtWidgets.QHBoxLayout();outer.addLayout(datasets)
        self.sample_rate=QtWidgets.QDoubleSpinBox();self.sample_rate.setRange(.01,10);self.sample_rate.setValue(.5);self.sample_rate.setSuffix(' Hz');datasets.addWidget(QtWidgets.QLabel('Sample rate'));datasets.addWidget(self.sample_rate)
        self.sample_button=QtWidgets.QPushButton('Sample project bags');self.sample_button.clicked.connect(self.start_sampling);datasets.addWidget(self.sample_button)
        self.dataset_button=QtWidgets.QPushButton('Open dataset…');self.dataset_button.clicked.connect(self.open_dataset);datasets.addWidget(self.dataset_button)
        self.manual_button=QtWidgets.QPushButton('Manual timeline');self.manual_button.clicked.connect(self.manual_mode);datasets.addWidget(self.manual_button)
        self.dataset_label=QtWidgets.QLabel('No dataset open · manual timeline');self.dataset_label.setObjectName('muted');datasets.addWidget(self.dataset_label,1)
        self.status=QtWidgets.QLabel('Add bags in Bag Viewer, choose topics and intrinsics, then load a pair.');self.status.setWordWrap(True);self.status.setObjectName('dataStatus');outer.addWidget(self.status)
        split=QtWidgets.QSplitter();outer.addWidget(split,1)
        self.image=QtWidgets.QLabel('Camera image');self.image.setObjectName('cameraImage');self.image.setAlignment(QtCore.Qt.AlignCenter);self.image.setMinimumSize(160,120);self.image.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Ignored);split.addWidget(self.image)
        self.view=CloudView();self.view.rectangle_selected.connect(self.select_rectangle);self.view.setBackgroundColor((21,25,34));self.view.setCameraPosition(distance=8,elevation=25,azimuth=45);self.scatter=gl.GLScatterPlotItem(pos=np.empty((0,3),dtype=np.float32),size=4,pxMode=True);self.view.addItem(self.scatter);axes=gl.GLAxisItem();axes.setSize(1,1,1);self.view.addItem(axes);split.addWidget(self.view);split.setSizes([600,800])
        navigation=QtWidgets.QHBoxLayout();outer.addLayout(navigation)
        self.prev=QtWidgets.QPushButton('◀ 0.5 s');self.prev.clicked.connect(lambda:self.step(-500_000_000));navigation.addWidget(self.prev)
        self.load=QtWidgets.QPushButton('Load pair');self.load.clicked.connect(self.load_pair);navigation.addWidget(self.load)
        self.next=QtWidgets.QPushButton('0.5 s ▶');self.next.clicked.connect(lambda:self.step(500_000_000));navigation.addWidget(self.next)
        self.slider=QtWidgets.QSlider(QtCore.Qt.Horizontal);self.slider.setRange(0,1_000_000);self.slider.sliderReleased.connect(self.slider_released);navigation.addWidget(self.slider,1);self.time=QtWidgets.QLabel('00:00.000');navigation.addWidget(self.time)
        self.saved=QtWidgets.QComboBox();self.saved.setMinimumContentsLength(15);self.saved.setSizeAdjustPolicy(QtWidgets.QComboBox.AdjustToMinimumContentsLengthWithIcon);self.saved.activated.connect(self.open_saved);navigation.addWidget(self.saved)
        row=QtWidgets.QHBoxLayout();outer.addLayout(row);row.addWidget(QtWidgets.QLabel('Plane tolerance'))
        self.threshold=QtWidgets.QDoubleSpinBox();self.threshold.setRange(.001,.2);self.threshold.setDecimals(3);self.threshold.setValue(.025);self.threshold.setSingleStep(.005);self.threshold.setSuffix(' m');row.addWidget(self.threshold)
        for text,fn in [('Fit selected plane',self.fit_selected),('Clear selection',self.clear_selection),('Keep',lambda:self.decision('keep')),('Reject',lambda:self.decision('reject')),('Unkeep',lambda:self.decision('unreviewed')),('Solve kept pairs',self.solve)]:
            b=QtWidgets.QPushButton(text);b.clicked.connect(fn);row.addWidget(b)
        self.rgb=QtWidgets.QCheckBox('RGB projection');self.rgb.toggled.connect(self.draw_cloud);row.addWidget(self.rgb);row.addStretch()
        self.metrics=QtWidgets.QLabel('Shift + left drag selects points; rotate and select again to refine. Blue: selected, red: fitted plane. Checkerboard uses inner corners; ChArUco uses squares.');self.metrics.setWordWrap(True);outer.addWidget(self.metrics);self.board_changed('checkerboard')
    def board_changed(self,kind):
        self.marker.setEnabled(kind=='charuco');self.dictionary.setEnabled(kind=='charuco');self.cols.setValue(10 if kind=='charuco' else 9);self.rows.setValue(7 if kind=='charuco' else 6)
    def board(self):return Board(self.kind.currentText(),self.cols.value(),self.rows.value(),self.square.value(),self.marker.value(),self.dictionary.currentText())
    def refresh(self):
        self.camera.clear();self.cloud.clear()
        if not self.window.timeline:return
        cameras=set();clouds=set()
        for bag in self.window.timeline.bags:
            for name,typ in bag.topics.items():
                if typ in ('sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage'):cameras.add(name)
                if typ=='sensor_msgs/msg/PointCloud2':clouds.add(name)
        self.camera.addItems(sorted(cameras));self.cloud.addItems(sorted(clouds));self.camera.setCurrentText(self.window.project.image_topic);self.cloud.setCurrentText(self.window.project.cloud_topic)
        self.cursor=max(0,min(self.window.timeline.end_ns,self.window.cursor));self.update_time();self.load_reviews()
    def reset(self):
        self.pair=None;self.xyz=None;self.selection=None;self.fit=None;self.pose=None;self.intrinsics=None;self.intrinsics_path=None;self.intrinsics_hash=None;self.reviews={};self.review_path=None;self.result=None;self.qimage=None;self.dataset_dir=None;self.dataset=None;self.dataset_index=0;self.dataset_label.setText('No dataset open · manual timeline');self.camera.setEnabled(True);self.cloud.setEnabled(True);self.skew.setEnabled(True);self.prev.setText('◀ 0.5 s');self.next.setText('0.5 s ▶');self.image.clear();self.image.setText('Camera image');self.intrinsic_label.setText('No intrinsics selected');self.scatter.setData(pos=np.empty((0,3),dtype=np.float32),size=4,pxMode=True)
    def start_sampling(self):
        if not self.window.ensure_project():return
        timeline=self.window.timeline
        if not timeline or not timeline.bags:
            QtWidgets.QMessageBox.warning(self,'No project bags','There are no bags in this project. Sampling requires a project bag sequence.');return
        cameras={name for bag in timeline.bags for name,typ in bag.topics.items() if typ in ('sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage')}
        clouds={name for bag in timeline.bags for name,typ in bag.topics.items() if typ=='sensor_msgs/msg/PointCloud2'}
        if not cameras or not clouds:
            QtWidgets.QMessageBox.warning(self,'Required topics unavailable','The project bags must contain both a camera image topic and a LiDAR point cloud topic.');return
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
        if self.worker and self.worker.isRunning():return
        self.status.setText('Sampling bag pairs…');self.sample_button.setEnabled(False);self.dataset_button.setEnabled(False)
        for widget in (self.load,self.prev,self.next,self.slider,self.manual_button):widget.setEnabled(False)
        self.worker=Work(fn,self);self.worker.message.connect(self.status.setText);self.worker.done.connect(done);self.worker.error.connect(self.read_error);self.worker.finished.connect(self.read_finished);self.worker.start()
    def open_dataset(self):
        if not self.window.ensure_project():return
        path=QtWidgets.QFileDialog.getExistingDirectory(self,'Open camera–LiDAR dataset',str(self.window.project_path.parent/'lidar_camera_calibration'))
        if not path:return
        try:self.set_dataset(Path(path),load_pairs(path))
        except (OSError,ValueError,KeyError,TypeError) as e:QtWidgets.QMessageBox.warning(self,'Cannot open dataset',str(e))
    def set_dataset(self,directory,manifest):
        if not self.window.timeline:raise ValueError('Add the dataset recordings to the project first')
        available={b.path for b in self.window.timeline.bags}
        missing={p['sample_source'] for p in manifest['pairs']} - available
        if missing:raise ValueError('Add the dataset recordings to this project first: '+', '.join(sorted(missing)))
        if self.camera.findText(manifest['camera_topic'])<0 or self.cloud.findText(manifest['cloud_topic'])<0:raise ValueError('Dataset topics are unavailable in the project bags')
        self.dataset_dir=Path(directory);self.dataset=manifest;self.dataset_index=0;self.result=None;self.rgb.setChecked(False)
        self.camera.setCurrentText(manifest['camera_topic']);self.cloud.setCurrentText(manifest['cloud_topic']);self.skew.setValue(manifest['max_skew_ns']/1e6);self.dataset_label.setText(f"Dataset: {self.dataset_dir.name} · {len(manifest['pairs'])} pairs")
        self.load_reviews();self.prev.setText('◀ Previous pair');self.next.setText('Next pair ▶');self.camera.setEnabled(False);self.cloud.setEnabled(False);self.skew.setEnabled(False)
        if self.worker and self.worker.isRunning():self.worker.finished.connect(lambda:QtCore.QTimer.singleShot(0,lambda:self.open_dataset_pair(0)))
        else:self.open_dataset_pair(0)
    def manual_mode(self):
        self.dataset_dir=None;self.dataset=None;self.dataset_index=0;self.dataset_label.setText('No dataset open · manual timeline');self.prev.setText('◀ 0.5 s');self.next.setText('0.5 s ▶');self.camera.setEnabled(True);self.cloud.setEnabled(True);self.skew.setEnabled(True);self.result=None;self.rgb.setChecked(False);self.load_reviews();self.update_time()
    def open_dataset_pair(self,index):
        if not self.dataset:return
        self.dataset_index=max(0,min(len(self.dataset['pairs'])-1,index));entry=self.dataset['pairs'][self.dataset_index]
        try:self.cursor=self.window.timeline.position_of(entry['sample_source'],entry['sample_record_ns'])
        except ValueError:self.status.setText('Dataset recording is not in this project.');return
        self.update_time();self.load_pair()
    def choose_intrinsics(self):
        if not self.window.ensure_project():return
        start=str(self.window.project_path.parent/'camera_calibration');path,_=QtWidgets.QFileDialog.getOpenFileName(self,'Select ROS camera intrinsics',start,'ROS camera calibration (*.yaml *.yml)')
        if not path:return
        try:intrinsics=load_intrinsics(path)
        except Exception as exc:QtWidgets.QMessageBox.warning(self,'Invalid intrinsics',str(exc));return
        self.intrinsics=intrinsics;self.intrinsics_path=str(Path(path).resolve());self.intrinsics_hash=hashlib.sha256(Path(path).read_bytes()).hexdigest();self.intrinsic_label.setText(self.intrinsics_path);self.pose=None;self.result=None;self.rgb.setChecked(False)
        if self.pair:self.analyze_camera();self.draw_cloud()
    def update_time(self):
        if not self.window.timeline:return
        if self.dataset:
            n=len(self.dataset['pairs']);self.slider.setValue(round(self.dataset_index/max(1,n-1)*1_000_000));self.time.setText(f'{self.dataset_index+1} / {n}');return
        duration=self.window.timeline.end_ns;self.slider.setValue(round(self.cursor/max(1,duration)*1_000_000));seconds=self.cursor/1e9;self.time.setText(f'{int(seconds//60):02d}:{seconds%60:06.3f}')
    def slider_released(self):
        if not self.window.timeline:return
        if self.dataset:self.open_dataset_pair(round(self.slider.value()/1_000_000*(len(self.dataset['pairs'])-1)));return
        self.cursor=round(self.slider.value()/1_000_000*self.window.timeline.end_ns);self.update_time();self.load_pair()
    def step(self,amount):
        if not self.window.timeline:return
        if self.dataset:self.open_dataset_pair(self.dataset_index+(1 if amount>0 else -1));return
        self.cursor=max(0,min(self.window.timeline.end_ns,self.cursor+amount));self.update_time();self.load_pair()
    def load_pair(self):
        if not self.window.ensure_project() or not self.window.timeline:return
        if self.worker and self.worker.isRunning():return
        if not self.camera.currentText() or not self.cloud.currentText():QtWidgets.QMessageBox.warning(self,'Missing topics','Choose camera and LiDAR topics in the project bag sequence.');return
        timeline=self.window.timeline;cursor=self.cursor;camera=self.camera.currentText();cloud=self.cloud.currentText();skew=int(self.skew.value()*1e6)
        self.status.setText('Reading paired messages…');self.load.setEnabled(False);self.prev.setEnabled(False);self.next.setEnabled(False);self.slider.setEnabled(False);self.sample_button.setEnabled(False);self.dataset_button.setEnabled(False);self.manual_button.setEnabled(False)
        def read(progress):
            im,pc=read_window(timeline,cursor,camera,cloud,max_skew_ns=skew)
            return im,pc,decode_image(im.message) if im else None,decode_cloud(pc.message) if pc else None,camera,cloud
        self.worker=Work(read,self);self.worker.done.connect(self.loaded);self.worker.error.connect(self.read_error);self.worker.finished.connect(self.read_finished);self.worker.start()
    def read_error(self,message):self.status.setText('Read failed: '+message)
    def read_finished(self):
        for widget in (self.load,self.prev,self.next,self.slider,self.sample_button,self.dataset_button,self.manual_button):widget.setEnabled(True)
    def load_reviews(self):
        self.review_path=self.review_file();self.reviews={}
        try:
            if self.review_path.exists():self.reviews=json.loads(self.review_path.read_text()).get('pairs',{})
        except (OSError,ValueError) as e:self.status.setText('Could not load reviews: '+str(e))
        self.refresh_saved()
    def refresh_saved(self):
        self.saved.clear();self.saved.addItem('Saved reviews…',None)
        for key,entry in sorted(self.reviews.items(),key=lambda item:item[1].get('image_record_ns',0)):
            self.saved.addItem(f"{entry.get('decision','unreviewed').upper()} · {entry.get('image_record_ns')}",key)
    def open_saved(self,index):
        key=self.saved.itemData(index)
        if not key or not self.window.timeline:return
        entry=self.reviews[key]
        if self.dataset:
            indices=[i for i,p in enumerate(self.dataset['pairs']) if p['image_source']==entry['source'] and p['image_record_ns']==entry['image_record_ns'] and p['cloud_record_ns']==entry['lidar_record_ns']]
            if not indices:QtWidgets.QMessageBox.warning(self,'Pair missing','This review is not present in the open dataset.');return
            board=entry.get('board',{});self.kind.setCurrentText(board.get('kind','checkerboard'));self.cols.setValue(board.get('columns',9));self.rows.setValue(board.get('rows',6));self.square.setValue(board.get('square_m',.04));self.marker.setValue(board.get('marker_m',.015));self.dictionary.setCurrentText(board.get('dictionary','DICT_6X6_250'));self.open_dataset_pair(indices[0]);return
        try:self.cursor=self.window.timeline.position_of(entry['source'],entry['lidar_record_ns'])
        except ValueError:QtWidgets.QMessageBox.warning(self,'Recording missing','This review references a recording not present in the current sequence.');return
        board=entry.get('board',{});self.kind.setCurrentText(board.get('kind','checkerboard'));self.cols.setValue(board.get('columns',9));self.rows.setValue(board.get('rows',6));self.square.setValue(board.get('square_m',.04));self.marker.setValue(board.get('marker_m',.015));self.dictionary.setCurrentText(board.get('dictionary','DICT_6X6_250'))
        self.camera.setCurrentText(entry['camera_topic']);self.cloud.setCurrentText(entry['cloud_topic']);self.update_time();self.load_pair()
    def review_file(self):
        project=self.window.project_path.parent
        return (self.dataset_dir if self.dataset_dir else project/'lidar_camera_calibration')/'reviews.json'
    def pair_key(self,im,pc,camera,cloud):
        raw=json.dumps([im.source,im.record_ns,pc.source,pc.record_ns,camera,cloud],separators=(',',':'))
        return hashlib.sha256(raw.encode()).hexdigest()[:20]
    def loaded(self,data):
        im,pc,image,cloud,camera,topic=data;self.pair=None;self.xyz=None;self.selection=None;self.fit=None;self.pose=None;self.qimage=None
        self.image.clear();self.image.setText('No matched image');self.scatter.setData(pos=np.empty((0,3),dtype=np.float32),size=4,pxMode=True)
        if im is None or pc is None or image is None or cloud is None:self.status.setText('No pair within the selected header skew at this position. Try another time or increase the limit; missing headers cannot be paired.');return
        if self.dataset:
            expected=self.dataset['pairs'][self.dataset_index]
            if (im.source,im.record_ns,pc.source,pc.record_ns)!=(expected['image_source'],expected['image_record_ns'],expected['cloud_source'],expected['cloud_record_ns']):
                self.status.setText('The matched messages differ from this saved dataset. Check bag contents and pairing settings.');return
        self.pair=(im,pc,image,camera,topic);self.xyz,self.colors=cloud;self.key=self.pair_key(im,pc,camera,topic);self.review_path=self.review_file()
        try:self.reviews=json.loads(self.review_path.read_text()).get('pairs',{}) if self.review_path.exists() else {}
        except (OSError,ValueError) as e:self.status.setText('Could not load reviews: '+str(e));return
        entry=self.reviews.get(self.key,{});indices=entry.get('selection_indices')
        if indices is not None and all(0<=x<len(self.xyz) for x in indices):self.selection=np.zeros(len(self.xyz),dtype=bool);self.selection[indices]=True
        if entry.get('plane'):
            try:self.fit=restore_plane(entry['plane'],len(self.xyz))
            except (ValueError,KeyError):self.fit=None
        self.analyze_camera();self.draw_cloud()
    def analyze_camera(self):
        if not self.pair:return
        im,pc,image,_,_=self.pair;draw=image.copy();self.pose=None;reason='Load intrinsics to estimate the camera board pose.'
        if self.intrinsics:
            try:
                K,D,size=self.intrinsics
                if (image.shape[1],image.shape[0])!=size:raise ValueError('Image resolution differs from camera intrinsics')
                self.pose=camera_board_pose(image,self.board(),K,D)
                for x,y in self.pose['corners']:cv2.circle(draw,(round(x),round(y)),4,(0,255,0),-1)
                cv2.drawFrameAxes(draw,K,D,np.asarray(self.pose['rvec']),np.asarray(self.pose['tvec']),.12,2)
                reason=f"Camera: {self.pose['corner_count']} corners, RMS {self.pose['reprojection_rms_px']:.3f} px, normal {np.round(self.pose['camera_normal'],3)}"
            except (ValueError,cv2.error) as exc:reason=str(exc)
        self.qimage=self.make_image(draw);self.render_image();skew=(im.header_ns-pc.header_ns)/1e6
        d=self.reviews.get(self.key,{}).get('decision','unreviewed');self.status.setText(f'Image − LiDAR header: {skew:.1f} ms | {d.upper()} | {reason}. Header proximity does not establish exposure/sweep synchronization.')
    @staticmethod
    def make_image(image):
        rgb=cv2.cvtColor(image,cv2.COLOR_BGR2RGB);h,w=rgb.shape[:2];return QtGui.QImage(rgb.data,w,h,rgb.strides[0],QtGui.QImage.Format_RGB888).copy()
    def render_image(self):
        if self.qimage is not None:self.image.setPixmap(QtGui.QPixmap.fromImage(self.qimage).scaled(self.image.size(),QtCore.Qt.KeepAspectRatio,QtCore.Qt.SmoothTransformation))
    def resizeEvent(self,event):super().resizeEvent(event);self.render_image()
    def select_rectangle(self,rect):
        if self.xyz is None:return
        w,h=self.view.width(),self.view.height();viewport=(0,0,w,h);q=self.view.projectionMatrix(viewport,viewport)*self.view.viewMatrix();matrix=np.array([[q.row(i)[j] for j in range(4)] for i in range(4)])
        selected=screen_rectangle_mask(self.xyz,matrix,(w,h),(rect.left(),rect.top(),rect.right(),rect.bottom()))
        if self.selection is not None:selected &= self.selection
        if not selected.any():QtWidgets.QMessageBox.warning(self,'No points selected','Rotate the cloud or clear the selection and try again.');return
        self.selection=selected;self.fit=None;self.draw_cloud()
    def clear_selection(self):self.selection=None;self.fit=None;self.draw_cloud()
    def fit_selected(self):
        if self.xyz is None or self.selection is None:QtWidgets.QMessageBox.warning(self,'Select the board','Shift-drag around board points first.');return
        try:
            result=fit_plane(self.xyz[self.selection],self.threshold.value());full=np.zeros(len(self.xyz),bool);full[np.flatnonzero(self.selection)[result['inliers']]]=True;result['inliers']=full;self.fit=result;self.draw_cloud()
        except ValueError as e:QtWidgets.QMessageBox.warning(self,'Plane fit failed',str(e))
    def draw_cloud(self):
        if self.xyz is None:return
        colors=self.colors.copy()
        if self.rgb.isChecked() and self.result and self.intrinsics:
            K,D,_=self.intrinsics;colors,_=colorize_cloud(self.xyz,self.pair[2],self.result['rotation'],self.result['translation_m'],K,D)
        if self.selection is not None:colors[self.selection]=[0,.4,1,1]
        if self.fit is not None:colors[self.fit['inliers']]=[1,0,0,1]
        self.scatter.setData(pos=self.xyz,color=colors,size=4,pxMode=True)
        info=f'Full cloud: {len(self.xyz):,} points | Selected: {0 if self.selection is None else self.selection.sum():,}'
        if self.fit is not None:info+=f" | Plane: {self.fit['inliers'].sum():,} points, RMS {self.fit['rms_m']*1000:.1f} mm, extent {self.fit['extent_m'][0]:.2f} × {self.fit['extent_m'][1]:.2f} m"
        self.metrics.setText(info+' | Shift-drag to select and repeat from another angle to refine. Verify the plane is the board.')
    def decision(self,value):
        if not self.pair:return
        if self.intrinsics_path:
            try:current_hash=hashlib.sha256(Path(self.intrinsics_path).read_bytes()).hexdigest()
            except OSError as e:QtWidgets.QMessageBox.warning(self,'Intrinsics unavailable',str(e));return
            if current_hash!=self.intrinsics_hash:QtWidgets.QMessageBox.warning(self,'Intrinsics changed','Reload the camera intrinsics before saving this observation.');return
        self.analyze_camera()
        if value=='keep' and (self.fit is None or self.pose is None):QtWidgets.QMessageBox.warning(self,'Incomplete observation','Detect the camera board and fit its LiDAR plane before keeping this pair.');return
        im,pc,_,camera,cloud=self.pair
        entry={'id':self.key,'decision':value,'source':im.source,'image_record_ns':im.record_ns,'lidar_record_ns':pc.record_ns,'image_header_ns':im.header_ns,'lidar_header_ns':pc.header_ns,'camera_topic':camera,'cloud_topic':cloud,'intrinsics_path':self.intrinsics_path,'intrinsics_sha256':self.intrinsics_hash,'board':self.board().to_dict(),'selection_indices':None if self.selection is None else np.flatnonzero(self.selection).tolist(),'plane':serialize_plane(self.fit) if self.fit is not None else None}
        if self.pose:entry.update(camera_normal=self.pose['camera_normal'],camera_center=self.pose['camera_center'],reprojection_rms_px=self.pose['reprojection_rms_px'])
        self.reviews[self.key]=entry
        try:save_json(self.review_path,{'version':1,'pairs':self.reviews})
        except OSError as e:QtWidgets.QMessageBox.warning(self,'Save failed',str(e));return
        self.refresh_saved();self.result=None;self.rgb.setChecked(False);self.analyze_camera();self.status.setText(self.status.text()+' | Review saved; re-solve after changes.')
    def solve(self):
        if not self.reviews:QtWidgets.QMessageBox.warning(self,'No observations','Keep multiple varied board observations first.');return
        rows=[x for x in self.reviews.values() if x.get('decision')=='keep']
        if len({json.dumps([x.get('intrinsics_sha256'),x.get('board'),x.get('camera_topic'),x.get('cloud_topic')],sort_keys=True) for x in rows})>1:QtWidgets.QMessageBox.warning(self,'Incompatible observations','Use the same intrinsics, target and topics for all kept pairs.');return
        try:current_hash=hashlib.sha256(Path(self.intrinsics_path).read_bytes()).hexdigest() if self.intrinsics_path else None
        except OSError as e:QtWidgets.QMessageBox.warning(self,'Intrinsics unavailable',str(e));return
        if not current_hash or current_hash!=self.intrinsics_hash or any(x.get('intrinsics_sha256') != current_hash for x in rows):QtWidgets.QMessageBox.warning(self,'Camera intrinsics differ','Reload the same intrinsics file used for the kept observations.');return
        try:
            result=solve_reviews(rows);result['intrinsics_path']=self.intrinsics_path;result['intrinsics_sha256']=hashlib.sha256(Path(self.intrinsics_path).read_bytes()).hexdigest();save_json(self.review_path.parent/'experimental_extrinsics.json',result);self.result=result
        except (ValueError,OSError,np.linalg.LinAlgError) as e:QtWidgets.QMessageBox.warning(self,'Cannot solve',str(e));return
        cond=result['normal_condition_number'];QtWidgets.QMessageBox.information(self,'Experimental calibration',f"Used {result['pair_count']} pairs. Normal condition number: {cond:.1f}.\nTranslation (m): {np.round(result['translation_m'],4)}\n\nSaved experimental_extrinsics.json. Large condition numbers indicate weak pose diversity. Inspect projections and validate independently before use.")
        self.status.setText('Experimental transform solved. Enable RGB projection to inspect this pair; projection ignores occlusion and motion.')
