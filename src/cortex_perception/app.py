"""Cortex Perception offline bag viewer."""
import argparse
import sys
import time
from pathlib import Path
import cv2
import numpy as np
import pyqtgraph.opengl as gl
from PyQt5 import QtCore, QtGui, QtWidgets
from .bags import inspect_bag, read_window, decode_image, decode_cloud
from .project import Project, load_project, save_project
from .timeline import Timeline

ROOT=Path(__file__).resolve().parents[2]

class Decoder(QtCore.QObject):
    ready=QtCore.pyqtSignal(int,object)
    failed=QtCore.pyqtSignal(int,str)
    @QtCore.pyqtSlot(int,object,object,str,str)
    def read(self,token,timeline,cursor,image_topic,cloud_topic):
        try:
            image,cloud=read_window(timeline,cursor,image_topic,cloud_topic)
            decoded_image=decode_image(image.message) if image else None
            decoded_cloud=decode_cloud(cloud.message) if cloud else None
            self.ready.emit(token,(image,cloud,decoded_image,decoded_cloud))
        except Exception as exc:self.failed.emit(token,f'{type(exc).__name__}: {exc}')

class Window(QtWidgets.QMainWindow):
    request=QtCore.pyqtSignal(int,object,object,str,str)
    def __init__(self,project_path=None):
        super().__init__();self.project_path=None;self.project=None;self.timeline=None;self.cursor=0;self.pending=None;self.busy=False;self.generation=0;self.image_data=None;self.last_tick=None;self.min_valid_generation=0
        self.setWindowTitle('Cortex Perception');self.resize(1600,950)
        self.worker_thread=QtCore.QThread(self);self.worker=Decoder();self.worker.moveToThread(self.worker_thread);self.request.connect(self.worker.read);self.worker.ready.connect(self.completed);self.worker.failed.connect(self.failed);self.worker_thread.start()
        self.timer=QtCore.QTimer(self);self.timer.setInterval(200);self.timer.timeout.connect(self.tick)
        self.build_ui()
        if project_path:self.open_project_path(project_path)
    def build_ui(self):
        menu=self.menuBar().addMenu('Project')
        for text,fn in [('New project…',self.new_project),('Open project…',self.open_project),('Add bag directory…',self.add_directory),('Add MCAP files…',self.add_files),('Save project',self.save)]:
            action=menu.addAction(text);action.triggered.connect(fn)
        central=QtWidgets.QWidget();self.setCentralWidget(central);layout=QtWidgets.QVBoxLayout(central)
        top=QtWidgets.QHBoxLayout();layout.addLayout(top)
        logo=QtWidgets.QLabel();pix=QtGui.QPixmap(str(ROOT/'assets/branding/logo-dark.png'))
        if not pix.isNull():logo.setPixmap(pix.scaledToHeight(38,QtCore.Qt.SmoothTransformation));top.addWidget(logo)
        self.title=QtWidgets.QLabel('Cortex Perception — create or open a project');top.addWidget(self.title,1)
        for text,fn in [('New project',self.new_project),('Open project',self.open_project),('Add bag',self.add_directory),('Add MCAP',self.add_files)]:
            b=QtWidgets.QPushButton(text);b.clicked.connect(fn);top.addWidget(b)
        source=QtWidgets.QHBoxLayout();layout.addLayout(source);source.addWidget(QtWidgets.QLabel('Camera:'))
        self.image_topic=QtWidgets.QComboBox();source.addWidget(self.image_topic,1);source.addWidget(QtWidgets.QLabel('LiDAR:'));self.cloud_topic=QtWidgets.QComboBox();source.addWidget(self.cloud_topic,1)
        self.image_topic.currentTextChanged.connect(self.topics_changed);self.cloud_topic.currentTextChanged.connect(self.topics_changed)
        self.status=QtWidgets.QLabel('Create a project and add a bag to begin.');self.status.setWordWrap(True);layout.addWidget(self.status)
        self.timestamps=QtWidgets.QLabel('');self.timestamps.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse);self.timestamps.setWordWrap(True);layout.addWidget(self.timestamps)
        split=QtWidgets.QSplitter();layout.addWidget(split,1)
        self.image=QtWidgets.QLabel('Camera image');self.image.setAlignment(QtCore.Qt.AlignCenter);self.image.setMinimumWidth(300);split.addWidget(self.image)
        self.view=gl.GLViewWidget();self.view.setBackgroundColor((16,18,23));self.view.setCameraPosition(distance=8,elevation=25,azimuth=45);self.scatter=gl.GLScatterPlotItem(pos=np.empty((0,3),dtype=np.float32),size=3,pxMode=True);self.view.addItem(self.scatter);axes=gl.GLAxisItem();axes.setSize(1,1,1);self.view.addItem(axes);split.addWidget(self.view);split.setSizes([700,900])
        controls=QtWidgets.QHBoxLayout();layout.addLayout(controls)
        for text,fn in [('◀ 0.1s',lambda:self.step(-100_000_000)),('Play',self.toggle_play),('0.1s ▶',lambda:self.step(100_000_000))]:
            button=QtWidgets.QPushButton(text);button.clicked.connect(fn);controls.addWidget(button)
            if text=='Play':self.play_button=button
        self.speed=QtWidgets.QComboBox();self.speed.addItems(['0.25×','0.5×','1×']);self.speed.setCurrentIndex(0);controls.addWidget(self.speed)
        self.slider=QtWidgets.QSlider(QtCore.Qt.Horizontal);self.slider.setRange(0,1_000_000);self.slider.sliderMoved.connect(self.slider_changed);self.slider.sliderReleased.connect(self.save);controls.addWidget(self.slider,1)
        self.time_label=QtWidgets.QLabel('00:00.000');controls.addWidget(self.time_label)
        hint=QtWidgets.QLabel('Left-drag to rotate; middle-drag to pan; wheel to zoom. Intensity colors are normalized per scan. Times are bag record times; matching uses message headers and does not establish sensor synchronization.');hint.setWordWrap(True);layout.addWidget(hint)
    def new_project(self):
        path,_=QtWidgets.QFileDialog.getSaveFileName(self,'Create project',str(Path.home()/'cortex-project.cortex.json'),'Cortex project (*.cortex.json)')
        if not path:return
        if not path.endswith('.cortex.json'):path+='.cortex.json'
        if Path(path).exists():
            QtWidgets.QMessageBox.warning(self,'Project exists','Choose a new filename, or open the existing project.');return
        self.pause();self.image_data=None;self.image.clear();self.image.setText('Camera image');self.scatter.setData(pos=np.empty((0,3),dtype=np.float32),color=(1,1,1,1),size=3,pxMode=True);self.project_path=Path(path);self.project=Project(self.project_path.name.removesuffix('.cortex.json'));self.timeline=None;self.generation+=1;self.min_valid_generation=self.generation;self.pending=None;self.refresh_topics();self.save();self.title.setText('Project: '+self.project.name);self.status.setText('Project created. Add a bag directory or MCAP files.')
    def open_project(self):
        path,_=QtWidgets.QFileDialog.getOpenFileName(self,'Open project',str(Path.home()),'Cortex project (*.cortex.json)')
        if path:self.open_project_path(path)
    def open_project_path(self,path):
        try:
            project=load_project(path);bags=[inspect_bag(x) for x in project.bags]
        except Exception as e:QtWidgets.QMessageBox.warning(self,'Cannot open project',str(e));return
        self.pause();self.project_path=Path(path);self.project=project;self.generation+=1;self.min_valid_generation=self.generation;self.pending=None;self.timeline=Timeline(bags) if bags else None;self.title.setText('Project: '+project.name);self.refresh_topics()
        if self.timeline:self.cursor=max(self.timeline.start_ns,min(self.timeline.end_ns,project.cursor_ns or self.timeline.start_ns));self.show_cursor();self.schedule()
        else:self.status.setText('Project has no bags. Add a bag directory or MCAP files.')
    def ensure_project(self):
        if self.project is None:QtWidgets.QMessageBox.information(self,'Create a project','Create or open a project first.');return False
        return True
    def add_directory(self):
        if not self.ensure_project():return
        path=QtWidgets.QFileDialog.getExistingDirectory(self,'Select rosbag2 directory')
        if path:self.add_paths([path])
    def add_files(self):
        if not self.ensure_project():return
        paths,_=QtWidgets.QFileDialog.getOpenFileNames(self,'Select MCAP files',str(Path.home()),'MCAP (*.mcap)')
        if paths:self.add_paths(paths)
    def add_paths(self,paths):
        try:
            resolved=[str(Path(p).resolve()) for p in paths];new=[p for p in resolved if p not in self.project.bags];new=list(dict.fromkeys(new));infos=[inspect_bag(p) for p in self.project.bags+new]
        except Exception as e:QtWidgets.QMessageBox.warning(self,'Cannot add bag',str(e));return
        if not new:return
        self.pause();self.project.bags.extend(new);self.timeline=Timeline(infos);self.generation+=1;self.pending=None;self.refresh_topics();self.cursor=self.timeline.start_ns if self.project.cursor_ns is None else max(self.timeline.start_ns,min(self.timeline.end_ns,self.project.cursor_ns));self.show_cursor();self.save();self.schedule()
    def refresh_topics(self):
        topics={}
        if self.timeline:
            for bag in self.timeline.bags:
                for name,typ in bag.topics.items():topics.setdefault(name,set()).add(typ)
        images=sorted(k for k,v in topics.items() if len(v)==1 and next(iter(v)) in ('sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage'))
        clouds=sorted(k for k,v in topics.items() if v=={'sensor_msgs/msg/PointCloud2'})
        for combo,choices,preferred in [(self.image_topic,images,self.project.image_topic if self.project else ''),(self.cloud_topic,clouds,self.project.cloud_topic if self.project else '')]:
            combo.blockSignals(True);combo.clear();combo.addItem('');combo.addItems(choices)
            if preferred in choices:combo.setCurrentText(preferred)
            elif choices:combo.setCurrentText('/image_raw/compressed' if '/image_raw/compressed' in choices else '/hesai/pandar' if '/hesai/pandar' in choices else choices[0])
            combo.blockSignals(False)
        if self.project:self.project.image_topic=self.image_topic.currentText();self.project.cloud_topic=self.cloud_topic.currentText()
    def topics_changed(self):
        if not self.project:return
        self.project.image_topic=self.image_topic.currentText();self.project.cloud_topic=self.cloud_topic.currentText();self.save();self.schedule()
    def save(self):
        if self.project and self.project_path:
            self.project.cursor_ns=self.cursor if self.timeline else None
            try:save_project(self.project_path,self.project)
            except OSError as e:self.status.setText('Project save failed: '+str(e))
    def slider_changed(self,value):
        if self.timeline:
            self.cursor=self.timeline.start_ns+round(value/1_000_000*(self.timeline.end_ns-self.timeline.start_ns));self.show_cursor();self.schedule()
    def show_cursor(self):
        if not self.timeline:return
        span=max(1,self.timeline.end_ns-self.timeline.start_ns);self.slider.blockSignals(True);self.slider.setValue(round((self.cursor-self.timeline.start_ns)/span*1_000_000));self.slider.blockSignals(False);s=(self.cursor-self.timeline.start_ns)/1e9;self.time_label.setText(f'{int(s//60):02d}:{s%60:06.3f} / {span/1e9:.1f}s')
    def step(self,delta):
        if self.timeline:self.pause();self.cursor=max(self.timeline.start_ns,min(self.timeline.end_ns,self.cursor+delta));self.show_cursor();self.schedule();self.save()
    def toggle_play(self):
        if not self.timeline:return
        if self.timer.isActive():self.pause();self.save()
        else:self.last_tick=time.monotonic();self.timer.start();self.play_button.setText('Pause')
    def pause(self):self.timer.stop();self.play_button.setText('Play');self.last_tick=None
    def tick(self):
        if not self.timeline:return
        now=time.monotonic();delta=now-self.last_tick;self.last_tick=now;rate=[.25,.5,1.][self.speed.currentIndex()];self.cursor=min(self.timeline.end_ns,self.cursor+round(delta*rate*1e9));self.show_cursor();self.schedule()
        if self.cursor>=self.timeline.end_ns:self.pause();self.save()
    def schedule(self):
        if not self.timeline:return
        self.generation+=1;req=(self.generation,self.timeline,self.cursor,self.image_topic.currentText(),self.cloud_topic.currentText())
        if self.busy:self.pending=req
        else:self.busy=True;self.request.emit(*req)
    def completed(self,token,result):
        self.busy=False
        if token==self.generation or (self.timer.isActive() and token>=self.min_valid_generation):self.render(*result)
        if self.pending:
            req=self.pending;self.pending=None;self.busy=True;self.request.emit(*req)
    def failed(self,token,message):
        self.busy=False
        if token==self.generation:self.status.setText('Read failed: '+message)
        if self.pending:
            req=self.pending;self.pending=None;self.busy=True;self.request.emit(*req)
    def render(self,image,cloud,bgr,cloud_data):
        self.image_data=None
        if bgr is not None:
            rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB);h,w=rgb.shape[:2];self.image_data=QtGui.QImage(rgb.data,w,h,rgb.strides[0],QtGui.QImage.Format_RGB888).copy();self.render_image()
        else:self.image.clear();self.image.setText('No matching image near this time')
        if cloud_data is not None:
            xyz,colors=cloud_data;self.scatter.setData(pos=xyz,color=colors,size=3,pxMode=True)
        else:self.scatter.setData(pos=np.empty((0,3),dtype=np.float32),color=(1,1,1,1),size=3,pxMode=True)
        gap=f'{(image.header_ns-cloud.header_ns)/1e6:+.1f} ms' if image and cloud and image.header_ns is not None and cloud.header_ns is not None else 'unavailable'
        name=lambda m: Path(m.source).name if m else 'none'
        parts=[f'Project: {self.project.name}',f'Bags: {len(self.timeline.bags)}',f'Pair header difference: {gap}',f'Image source: {name(image)}',f'Cloud source: {name(cloud)}',f'Cloud frame: {cloud.message.header.frame_id if cloud else "none"}',f'Points: {len(cloud_data[0]):,}' if cloud_data else 'No cloud near this time']
        if not self.timeline.overlapping(self.cursor):parts.append('Timeline gap')
        if len(self.timeline.overlapping(self.cursor))>1:parts.append('Overlapping bags')
        self.status.setText(' | '.join(parts))
        describe=lambda label,m: f'{label}: record {m.record_ns}, header {m.header_ns if m.header_ns is not None else "missing"}' if m else f'{label}: no message'
        self.timestamps.setText(describe('Camera',image)+'  |  '+describe('LiDAR',cloud)+'  (nanoseconds)')
    def render_image(self):
        if self.image_data is not None:self.image.setPixmap(QtGui.QPixmap.fromImage(self.image_data).scaled(self.image.size(),QtCore.Qt.KeepAspectRatio,QtCore.Qt.SmoothTransformation))
    def resizeEvent(self,event):super().resizeEvent(event);self.render_image()
    def closeEvent(self,event):
        self.pause();self.save();self.worker_thread.quit();self.worker_thread.wait();super().closeEvent(event)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('project',nargs='?');a=p.parse_args();app=QtWidgets.QApplication(sys.argv);window=Window(a.project);window.show();sys.exit(app.exec_())
if __name__=='__main__':main()
