"""Cortex Perception offline bag viewer."""
import argparse
import os
import sys
import time
import traceback
from pathlib import Path
from PyQt5 import QtCore, QtGui, QtWidgets
from . import theme
from .bags import inspect_bag, read_window, decode_image, decode_cloud, close_readers
from .cloud_view import COLOR_MODES, CloudView, display_colors
from .project import Project, load_project, save_project, move_bag, create_project_scaffold
from .timeline import SequenceTimeline
from .camera_panel import CameraPanel
from .lidar_camera_panel import LidarCameraPanel
from .interrupts import install_interrupt_handler
from .track import Track, bag_segments
from .widgets import IMAGE_HINT, ElidedLabel, ImageView, ResetButton, caption, footer, page_header, to_qimage, topic_tooltip, view_column, views_splitter

def default_topic(topics):
    """The rig's usual topic when present, otherwise the first one; blank means 'none' and is never a default."""
    topics=[t for t in topics if t];return next((t for t in ('/image_raw/compressed','/hesai/pandar') if t in topics),topics[0] if topics else None)

def clock(ns):
    """mm:ss.mmm for a duration, so timestamps keep a constant width."""
    total=max(0,int(ns//1_000_000));return f'{total//60_000:02d}:{total//1000%60:02d}.{total%1000:03d}'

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

class ProjectTree(QtWidgets.QTreeWidget):
    reorder_requested=QtCore.pyqtSignal(str,str,bool)
    def dropEvent(self,event):
        source=self.currentItem();target=self.itemAt(event.pos())
        src=source.data(0,QtCore.Qt.UserRole) if source else None
        dst=target.data(0,QtCore.Qt.UserRole) if target else None
        if not src or src[0]!='bag' or not dst or dst[0]!='bag':event.ignore();return
        after=event.pos().y()>self.visualItemRect(target).center().y()
        self.reorder_requested.emit(src[1],dst[1],after);event.acceptProposedAction()

class Window(QtWidgets.QMainWindow):
    request=QtCore.pyqtSignal(int,object,object,str,str)
    def __init__(self,project_path=None,settings=None):
        super().__init__();self.project_path=None;self.project=None;self.timeline=None;self.cursor=0;self.pending=None;self.busy=False;self.generation=0;self.last_tick=None;self.min_valid_generation=0;self.bag_infos={};self.missing_bags=[];self.cloud_data=None
        self.settings=settings if settings is not None else QtCore.QSettings('Cortex Technologies','Cortex Perception')
        self.setWindowTitle('Cortex Perception');self.resize(1600,950)
        self.worker_thread=QtCore.QThread(self);self.worker=Decoder();self.worker.moveToThread(self.worker_thread);self.request.connect(self.worker.read);self.worker.ready.connect(self.completed);self.worker.failed.connect(self.failed);self.worker_thread.start()
        self.timer=QtCore.QTimer(self);self.timer.setInterval(100);self.timer.timeout.connect(self.tick)
        self.build_ui()
        if project_path:self.open_project_path(project_path)
    def build_ui(self):
        self.setStyleSheet(theme.stylesheet())
        file_menu=self.menuBar().addMenu('File')
        for text,fn,shortcut in [('New project…',self.new_project,'Ctrl+N'),('Open project…',self.open_project,'Ctrl+O'),('Save project',self.save,'Ctrl+S'),('Close project',self.close_project,'Ctrl+W'),(None,None,None),('Add bag folder…',self.add_directory,None),('Add MCAP files…',self.add_files,None),(None,None,None),('Exit',self.close,'Ctrl+Q')]:
            if text is None:file_menu.addSeparator();continue
            action=file_menu.addAction(text);action.triggered.connect(fn)
            if shortcut:action.setShortcut(shortcut)
            if text=='Close project':self.close_project_action=action;action.setEnabled(False)
            if text=='Open project…':
                self.recent_menu=file_menu.addMenu('Open recent');self.recent_menu.aboutToShow.connect(self.refresh_recent_menu)
        self.refresh_recent_menu()
        self.sidebar_action=QtWidgets.QAction('Project files',self);self.sidebar_action.setCheckable(True);self.sidebar_action.setChecked(False);self.sidebar_action.setEnabled(False);self.sidebar_action.toggled.connect(self.set_sidebar_visible)
        view_menu=self.menuBar().addMenu('View');view_menu.addAction(self.sidebar_action);self.home_action=view_menu.addAction('Project home');self.home_action.triggered.connect(self.show_welcome)
        self.central_container=QtWidgets.QWidget();central_layout=QtWidgets.QVBoxLayout(self.central_container);central_layout.setContentsMargins(0,0,0,0);central_layout.setSpacing(0)
        self.sidebar_splitter=QtWidgets.QSplitter(QtCore.Qt.Horizontal);self.sidebar_splitter.setHandleWidth(8);self.sidebar_splitter.setChildrenCollapsible(False);central_layout.addWidget(self.sidebar_splitter);self.setCentralWidget(self.central_container)
        workspace=QtWidgets.QWidget()
        sidebar=QtWidgets.QFrame();self.sidebar=sidebar;sidebar.setObjectName('sidebar');sidebar.setMinimumWidth(150);sidebar_layout=QtWidgets.QVBoxLayout(sidebar);sidebar_layout.setContentsMargins(12,16,12,12);sidebar_layout.setSpacing(8)
        brand=QtWidgets.QLabel();logo=QtGui.QPixmap(str(theme.RESOURCES/'logo.png'))
        if not logo.isNull():brand.setPixmap(logo.scaledToWidth(132,QtCore.Qt.SmoothTransformation))
        sidebar_layout.addWidget(brand);sidebar_layout.addSpacing(16)
        section=QtWidgets.QLabel('Project files');section.setObjectName('section');sidebar_layout.addWidget(section)
        self.file_model=QtWidgets.QFileSystemModel(self);self.file_model.setReadOnly(True);self.file_model.setFilter(QtCore.QDir.AllEntries|QtCore.QDir.NoDotAndDotDot)
        self.project_tree=QtWidgets.QTreeView();self.project_tree.setModel(self.file_model);self.project_tree.setHeaderHidden(True);self.project_tree.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers);self.project_tree.setDragDropMode(QtWidgets.QAbstractItemView.NoDragDrop)
        for column in (1,2,3):self.project_tree.hideColumn(column)
        self.project_tree.doubleClicked.connect(self.project_file_activated);self.project_tree.setContextMenuPolicy(QtCore.Qt.CustomContextMenu);self.project_tree.customContextMenuRequested.connect(self.project_file_menu);self.project_delete_action=QtWidgets.QAction('Move to trash',self.project_tree);self.project_delete_action.setShortcut(QtGui.QKeySequence.Delete);self.project_delete_action.setShortcutContext(QtCore.Qt.WidgetWithChildrenShortcut);self.project_delete_action.triggered.connect(self.delete_selected_project_file);self.project_tree.addAction(self.project_delete_action);sidebar_layout.addWidget(self.project_tree,1)
        self.welcome_page=self.create_welcome_page();self.bag_page=workspace;self.workspace_stack=QtWidgets.QStackedWidget();self.workspace_stack.setMinimumWidth(1);self.workspace_stack.addWidget(self.welcome_page);self.workspace_stack.addWidget(self.bag_page);self.camera_page=CameraPanel(self);self.workspace_stack.addWidget(self.camera_page);self.lidar_camera_page=LidarCameraPanel(self);self.workspace_stack.addWidget(self.lidar_camera_page);self.sidebar_splitter.addWidget(sidebar);self.sidebar_splitter.addWidget(self.workspace_stack);self.sidebar_splitter.setStretchFactor(0,0);self.sidebar_splitter.setStretchFactor(1,1);self.sidebar_splitter.setSizes([280,1000]);sidebar.hide()
        bag_layout=QtWidgets.QHBoxLayout(workspace);bag_layout.setContentsMargins(0,0,0,0);bag_layout.setSpacing(0)
        bag_splitter=QtWidgets.QSplitter(QtCore.Qt.Horizontal);self.bag_splitter=bag_splitter;bag_splitter.setHandleWidth(8);bag_layout.addWidget(bag_splitter)
        bag_nav=QtWidgets.QFrame();self.bag_nav=bag_nav;bag_nav.setObjectName('sidebar');bag_nav.setMinimumWidth(200);bag_nav_layout=QtWidgets.QVBoxLayout(bag_nav);bag_nav_layout.setContentsMargins(12,12,12,12);bag_nav_layout.setSpacing(8)
        section=QtWidgets.QLabel('Bag sequence');section.setObjectName('section');bag_nav_layout.addWidget(section)
        tools=QtWidgets.QHBoxLayout();tools.setSpacing(8);bag_nav_layout.addLayout(tools)
        add=QtWidgets.QToolButton();add.setIcon(theme.icon('plus'));add.setText('Add');add.setToolButtonStyle(QtCore.Qt.ToolButtonTextBesideIcon);add.setToolTip('Add recordings');add.setPopupMode(QtWidgets.QToolButton.InstantPopup);add_menu=QtWidgets.QMenu(add);add_menu.addAction('Bag folder…',self.add_directory);add_menu.addAction('MCAP files…',self.add_files);add.setMenu(add_menu);tools.addWidget(add)
        for name,tip,fn in [('up','Move recording up',lambda:self.move_selected(-1)),('down','Move recording down',lambda:self.move_selected(1)),('minus','Remove recording from project',self.remove_selected)]:
            button=QtWidgets.QToolButton();button.setIcon(theme.icon(name));button.setToolTip(tip);button.clicked.connect(fn);tools.addWidget(button)
        tools.addStretch(1)
        self.bag_tree=ProjectTree();self.bag_tree.setHeaderHidden(True);self.bag_tree.setIndentation(16);self.bag_tree.setTextElideMode(QtCore.Qt.ElideMiddle);self.bag_tree.setDragDropMode(QtWidgets.QAbstractItemView.InternalMove);self.bag_tree.setDefaultDropAction(QtCore.Qt.MoveAction);self.bag_tree.setDragEnabled(True);self.bag_tree.setAcceptDrops(True);self.bag_tree.setDropIndicatorShown(True);self.bag_tree.setAutoScroll(True);self.bag_tree.setAutoScrollMargin(32);self.bag_tree.itemDoubleClicked.connect(self.tree_activated);self.bag_tree.reorder_requested.connect(self.reorder_drop);self.bag_tree.setContextMenuPolicy(QtCore.Qt.CustomContextMenu);self.bag_tree.customContextMenuRequested.connect(self.tree_menu);bag_nav_layout.addWidget(self.bag_tree,1)
        note=QtWidgets.QLabel('Drag to change playback order. Removing a recording only unlinks it.');note.setObjectName('muted');note.setWordWrap(True);bag_nav_layout.addWidget(note);bag_nav_layout.addSpacing(24)
        self.viewer=viewer=QtWidgets.QWidget();bag_splitter.addWidget(viewer);bag_splitter.addWidget(bag_nav);bag_splitter.setSizes([1000,280]);bag_splitter.setStretchFactor(0,1)
        for key,fn in [('Space',self.toggle_play),('Left',lambda:self.step(-100_000_000)),('Right',lambda:self.step(100_000_000))]:
            shortcut=QtWidgets.QShortcut(QtGui.QKeySequence(key),self.viewer);shortcut.setContext(QtCore.Qt.WidgetWithChildrenShortcut);shortcut.activated.connect(fn)
        layout=QtWidgets.QVBoxLayout(viewer);layout.setContentsMargins(0,0,0,0);layout.setSpacing(0)
        header,heading=page_header('Bag viewer',self);layout.addWidget(header)
        self.image_topic=QtWidgets.QComboBox();self.image_topic.setMinimumWidth(150);self.cloud_topic=QtWidgets.QComboBox();self.cloud_topic.setMinimumWidth(150);topic_tooltip(self.image_topic);topic_tooltip(self.cloud_topic)
        self.cloud_color=QtWidgets.QComboBox();self.cloud_color.addItems(COLOR_MODES);self.cloud_color.setCurrentText('Intensity')
        self.image_topic.currentTextChanged.connect(self.topics_changed);self.cloud_topic.currentTextChanged.connect(self.topics_changed);self.cloud_color.currentTextChanged.connect(self.draw_cloud)
        self.resets=[];usual=lambda combo:default_topic([combo.itemText(i) for i in range(combo.count())])
        for label,widget,default in (('Camera',self.image_topic,lambda:usual(self.image_topic)),('Point cloud',self.cloud_topic,lambda:usual(self.cloud_topic)),('Color',self.cloud_color,'Intensity')):
            heading.addWidget(QtWidgets.QLabel(label));heading.addWidget(widget);reset=ResetButton(widget,default);self.resets.append(reset);heading.addWidget(reset)
        split=views_splitter();layout.addWidget(split,1)
        self.image=ImageView('Open a project and add a recording to inspect camera data.');split.addWidget(view_column(caption('Camera'+IMAGE_HINT),self.image))
        self.view=CloudView(point_size=2);self.scatter=self.view.scatter;split.addWidget(view_column(caption('Point cloud · drag to rotate, middle-drag to pan, scroll to zoom, double-click to reset'),self.view));split.setMinimumHeight(240);split.setSizes([550,750])
        controls=QtWidgets.QHBoxLayout();controls.setContentsMargins(12,8,12,8);controls.setSpacing(8);layout.addLayout(controls)
        for name,tip,fn in (('step-back','Back 0.1 s (Left)',lambda:self.step(-100_000_000)),('play','Play (Space)',self.toggle_play),('step-forward','Forward 0.1 s (Right)',lambda:self.step(100_000_000))):
            button=QtWidgets.QToolButton();button.setIcon(theme.icon(name));button.setToolTip(tip);button.clicked.connect(fn);controls.addWidget(button)
            if name=='play':self.play_button=button
        self.speed=QtWidgets.QComboBox();self.speed.addItems(['0.25×','0.5×','1×']);self.speed.setCurrentIndex(2);controls.addWidget(self.speed);reset=ResetButton(self.speed,'1×');self.resets.append(reset);controls.addWidget(reset)
        self.slider=Track();self.slider.setRange(0,1_000_000);self.slider.sliderMoved.connect(self.slider_changed);self.slider.sliderReleased.connect(self.save);controls.addWidget(self.slider,1)
        self.time_label=QtWidgets.QLabel('00:00.000');self.time_label.setFont(theme.mono(13));self.time_label.setFixedWidth(QtGui.QFontMetrics(theme.mono(13)).horizontalAdvance('00:00.000 / 00:00.000')+8);controls.addWidget(self.time_label)
        bar,foot=footer();self.status=ElidedLabel('No project open.');foot.addWidget(self.status,1)
        self.timestamps=QtWidgets.QLabel('');self.timestamps.setObjectName('muted');self.timestamps.setFont(theme.mono(11));self.timestamps.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse);self.timestamps.setWordWrap(False);self.timestamps.setSizePolicy(QtWidgets.QSizePolicy.Preferred,QtWidgets.QSizePolicy.Preferred);foot.addWidget(self.timestamps);layout.addWidget(bar)
        self.project_toggle=QtWidgets.QToolButton(self.central_container);self.project_toggle.setObjectName('panelArrow');self.project_toggle.setFixedSize(26,26);self.project_toggle.clicked.connect(lambda:self.sidebar_action.setChecked(not self.sidebar_action.isChecked()))
        self.bag_toggle=QtWidgets.QToolButton(self.bag_page);self.bag_toggle.setObjectName('panelArrow');self.bag_toggle.setFixedSize(26,26);self.bag_toggle.clicked.connect(self.toggle_bag_panel)
        self.sidebar_splitter.splitterMoved.connect(lambda *_:self.position_panel_arrows());self.bag_splitter.splitterMoved.connect(lambda *_:self.position_panel_arrows());self.workspace_stack.currentChanged.connect(lambda *_:QtCore.QTimer.singleShot(0,self.position_panel_arrows))
        self.refresh_tree();QtCore.QTimer.singleShot(0,self.position_panel_arrows)
    def tile(self,name,title,description,slot):
        button=QtWidgets.QPushButton();button.setObjectName('tile');button.setFixedHeight(148);button.setAccessibleName(title);button.clicked.connect(slot)
        box=QtWidgets.QVBoxLayout(button);box.setContentsMargins(16,16,16,16);box.setSpacing(8)
        badge=QtWidgets.QLabel();badge.setPixmap(theme.icon(name,theme.ACCENT_INK,28).pixmap(28,28));badge.setFixedSize(28,28);badge.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents);box.addWidget(badge)
        heading=QtWidgets.QLabel(title);heading.setObjectName('section');heading.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents);box.addWidget(heading)
        note=QtWidgets.QLabel(description);note.setObjectName('muted');note.setWordWrap(True);note.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents);box.addWidget(note);box.addStretch(1)
        return button
    def create_welcome_page(self):
        page=QtWidgets.QWidget();outer=QtWidgets.QHBoxLayout(page);outer.setContentsMargins(32,48,32,32);outer.addStretch(1)
        column=QtWidgets.QWidget();column.setMaximumWidth(880);column.setSizePolicy(QtWidgets.QSizePolicy.Expanding,QtWidgets.QSizePolicy.Preferred)
        inner=QtWidgets.QVBoxLayout(column);inner.setContentsMargins(0,0,0,0);inner.setSpacing(12);outer.addWidget(column,10);outer.addStretch(1)
        self.welcome_project=QtWidgets.QLabel('Cortex Perception');self.welcome_project.setObjectName('display');inner.addWidget(self.welcome_project)
        self.welcome_detail=QtWidgets.QLabel('Inspect ROS 2 recordings and calibrate cameras and LiDAR');self.welcome_detail.setObjectName('secondary');self.welcome_detail.setWordWrap(True);inner.addWidget(self.welcome_detail)
        actions=QtWidgets.QHBoxLayout();actions.setSpacing(8)
        self.welcome_new=QtWidgets.QPushButton('New project');self.welcome_new.setObjectName('primary');self.welcome_new.clicked.connect(self.new_project)
        self.welcome_open=QtWidgets.QPushButton('Open project');self.welcome_open.clicked.connect(self.open_project)
        actions.addWidget(self.welcome_new);actions.addWidget(self.welcome_open);actions.addStretch(1);inner.addLayout(actions)
        inner.addSpacing(16);tiles=QtWidgets.QHBoxLayout();tiles.setSpacing(16)
        self.bag_viewer_launch=self.tile('bag-viewer','Bag viewer','Play recordings and check camera and LiDAR pairing',self.show_bag_viewer)
        self.camera_calibration_launch=self.tile('camera-calibration','Camera calibration','Review target images and solve lens intrinsics',self.show_camera_calibration)
        self.lidar_calibration_launch=self.tile('lidar-calibration','Camera-LiDAR calibration','Fit board planes and solve the sensor transform (experimental)',self.show_lidar_camera_calibration)
        for button in (self.bag_viewer_launch,self.camera_calibration_launch,self.lidar_calibration_launch):tiles.addWidget(button,1)
        inner.addLayout(tiles)
        inner.addSpacing(16);self.recent_heading=QtWidgets.QLabel('Open recent');self.recent_heading.setObjectName('section');inner.addWidget(self.recent_heading)
        self.recent_frame=recent=QtWidgets.QFrame();recent.setObjectName('list');self.recent_layout=QtWidgets.QVBoxLayout(recent);self.recent_layout.setContentsMargins(4,4,4,4);self.recent_layout.setSpacing(0);inner.addWidget(recent)
        inner.addStretch(1)
        self.refresh_recent_list()
        return page
    def show_welcome(self):
        self.pause();self.workspace_stack.setCurrentWidget(self.welcome_page)
        if self.project:self.sidebar_action.setChecked(True)
    def show_bag_viewer(self):
        self.workspace_stack.setCurrentWidget(self.bag_page);self.sidebar_action.setChecked(False)
    def show_camera_calibration(self):
        self.pause();self.camera_page.refresh();self.workspace_stack.setCurrentWidget(self.camera_page)
    def show_lidar_camera_calibration(self):
        self.pause();self.lidar_camera_page.refresh();self.workspace_stack.setCurrentWidget(self.lidar_camera_page)
    def update_welcome_project(self):
        if self.project:
            self.welcome_project.setText(self.project.name);self.welcome_detail.setText(str(self.project_path.parent) if self.project_path else '')
        else:
            self.welcome_project.setText('Cortex Perception');self.welcome_detail.setText('Inspect ROS 2 recordings and calibrate cameras and LiDAR')
        self.welcome_new.setVisible(self.project is None);self.welcome_open.setVisible(self.project is None);self.close_project_action.setEnabled(self.project is not None)

    def refresh_recent_list(self):
        if not hasattr(self,'recent_layout'):return
        while self.recent_layout.count():
            widget=self.recent_layout.takeAt(0).widget()
            if widget:widget.deleteLater()
        self.recent_buttons=[];paths=self.recent_paths()[:6];self.recent_heading.setVisible(bool(paths));self.recent_frame.setVisible(bool(paths))
        for path in paths:
            exists=Path(path).is_file();name=Path(path).name
            if name.endswith('.cortex.json'):name=name[:-len('.cortex.json')]
            button=QtWidgets.QPushButton();button.setObjectName('recent');button.setFixedHeight(44);button.setEnabled(exists);button.setToolTip(path)
            row=QtWidgets.QHBoxLayout(button);row.setContentsMargins(12,4,12,4);row.setSpacing(8)
            title=QtWidgets.QLabel(name);title.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)
            folder=QtWidgets.QLabel();folder.setObjectName('muted');folder.setAttribute(QtCore.Qt.WA_TransparentForMouseEvents)
            text=str(Path(path).parent)+(' (missing)' if not exists else '')
            folder.setText(QtGui.QFontMetrics(folder.font()).elidedText(text,QtCore.Qt.ElideMiddle,520))
            row.addWidget(title);row.addStretch(1);row.addWidget(folder)
            if exists:button.clicked.connect(lambda checked=False,p=path:self.open_project_path(p))
            self.recent_layout.addWidget(button);self.recent_buttons.append(button)

    def refresh_project_files(self):
        if not self.project_path:return
        root=str(self.project_path.parent.resolve());index=self.file_model.setRootPath(root);self.project_tree.setRootIndex(index);self.sidebar_action.setEnabled(True);self.sidebar_action.setChecked(True)
    def project_file_activated(self,index):
        path=Path(self.file_model.filePath(index))
        if path.is_file() and path.suffix.lower()=='.mcap':self.show_bag_viewer();self.add_paths([str(path)])
        elif path.is_dir() and (path/'metadata.yaml').is_file():self.show_bag_viewer();self.add_paths([str(path)])

    def project_file_menu(self,pos):
        index=self.project_tree.indexAt(pos)
        if not index.isValid():return
        self.project_tree.setCurrentIndex(index);menu=QtWidgets.QMenu(self);menu.addAction('Open in File Explorer',lambda:self.open_project_item_in_file_explorer(Path(self.file_model.filePath(index))));menu.addSeparator();menu.addAction(self.project_delete_action);menu.exec_(self.project_tree.viewport().mapToGlobal(pos))
    def open_project_item_in_file_explorer(self,path):
        path=Path(path)
        if not path.exists():
            QtWidgets.QMessageBox.warning(self,'Cannot open file explorer','The selected item no longer exists.');return
        folder=path if path.is_dir() else path.parent
        if not QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(str(folder))):
            QtWidgets.QMessageBox.warning(self,'Cannot open file explorer','Could not open the folder using the default file manager.')
    def delete_selected_project_file(self):
        index=self.project_tree.currentIndex()
        if index.isValid():self.delete_project_path(Path(self.file_model.filePath(index)))
    def delete_project_path(self,path):
        if not self.project_path or not self.project:return
        path=Path(path).absolute();root=self.project_path.parent.resolve()
        # Resolve only the parent, so a symlink itself can be removed without following it.
        if not path.parent.resolve().is_relative_to(root) or path==root:
            QtWidgets.QMessageBox.warning(self,'Cannot delete','Only files and folders inside the project can be moved to Trash.');return
        if not path.exists() and not path.is_symlink():
            QtWidgets.QMessageBox.warning(self,'Cannot delete','The selected item no longer exists.');return
        if any(worker and worker.isRunning() for worker in (self.camera_page.worker,self.lidar_camera_page.worker)):
            QtWidgets.QMessageBox.warning(self,'Work in progress','Wait for camera or LiDAR processing to finish before deleting project files.');return
        item_is_dir=path.is_dir() and not path.is_symlink()
        linked=[p for p in self.project.bags if Path(p)==path or (item_is_dir and Path(p).is_relative_to(path)) or (Path(p).is_dir() and path.is_relative_to(Path(p)))]
        project_file=self.project_path.absolute();closing=path==project_file or (item_is_dir and project_file.is_relative_to(path))
        detail='The folder and all of its contents will be moved to Trash.' if item_is_dir else 'The selected item will be moved to Trash.'
        if linked:detail+=f"\n{len(linked)} linked recording{'' if len(linked)==1 else 's'} will also be removed from this project."
        if closing:detail+='\nThe current project will be closed.'
        answer=QtWidgets.QMessageBox.question(self,'Move to Trash',f'{detail}\n\n{path}',QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)
        if answer!=QtWidgets.QMessageBox.Yes:return
        self.pause();close_readers();ok,_=QtCore.QFile.moveToTrash(str(path))
        if not ok:
            QtWidgets.QMessageBox.warning(self,'Cannot move to Trash','The desktop Trash could not accept this item. No files were deleted.');return
        self.clear_panels_under(path)
        self.generation+=1;self.min_valid_generation=self.generation;self.pending=None
        if closing:
            self.clear_project();return
        if linked:
            self.project.bags=[p for p in self.project.bags if p not in linked]
            for bag in linked:
                self.bag_infos.pop(bag,None)
                if bag in self.missing_bags:self.missing_bags.remove(bag)
            self.timeline=self.make_timeline()
            self.cursor=max(0,min(self.cursor,self.timeline.end_ns)) if self.timeline else 0
            self.refresh_topics();self.show_cursor() if self.timeline else None;self.save()
            if self.timeline:self.schedule()
            else:self.image.set_message('No recordings in project');self.cloud_data=None;self.view.clear_cloud();self.timestamps.clear()
    def set_sidebar_visible(self,visible):
        self.sidebar.setVisible(visible)
        if hasattr(self,'project_toggle'):QtCore.QTimer.singleShot(0,self.position_panel_arrows)
    def toggle_bag_panel(self):
        self.bag_nav.setVisible(self.bag_nav.isHidden());QtCore.QTimer.singleShot(0,self.position_panel_arrows)
    def position_panel_arrows(self):
        if not hasattr(self,'project_toggle'):return
        has_project=self.project is not None
        self.project_toggle.setVisible(has_project);self.project_toggle.setText('‹' if self.sidebar_action.isChecked() else '›');self.project_toggle.setToolTip('Hide project files' if self.sidebar_action.isChecked() else 'Show project files')
        left_x=self.sidebar_splitter.x()+(max(2,self.sidebar.width()-self.project_toggle.width()-4) if self.sidebar_action.isChecked() else 3)
        self.project_toggle.move(left_x,max(0,self.sidebar_splitter.y()+self.sidebar_splitter.height()-self.project_toggle.height()-8));self.project_toggle.raise_()
        bag_visible=not self.bag_nav.isHidden();self.bag_toggle.setText('›' if bag_visible else '‹');self.bag_toggle.setToolTip('Hide bag sequence' if bag_visible else 'Show bag sequence')
        self.bag_toggle.move(max(0,self.bag_page.width()-self.bag_toggle.width()-6),max(0,self.bag_page.height()-self.bag_toggle.height()-8));self.bag_toggle.raise_()

    def refresh_tree(self):
        self.bag_tree.clear()
        if not self.project:
            item=QtWidgets.QTreeWidgetItem(['No project open']);item.setDisabled(True);self.bag_tree.addTopLevelItem(item);self.refresh_track();return
        root=QtWidgets.QTreeWidgetItem([self.project.name]);root.setToolTip(0,str(self.project_path or ''));self.bag_tree.addTopLevelItem(root)
        recordings=QtWidgets.QTreeWidgetItem(['Recordings']);root.addChild(recordings)
        for index,bag in enumerate(self.project.bags):
            missing=bag not in self.bag_infos
            child=QtWidgets.QTreeWidgetItem([f'{index+1}  {Path(bag).name}'+(' (missing)' if missing else '')]);child.setToolTip(0,bag);child.setData(0,QtCore.Qt.UserRole,('bag',bag));recordings.addChild(child)
        if not recordings.childCount():
            child=QtWidgets.QTreeWidgetItem(['No recordings']);child.setDisabled(True);recordings.addChild(child)
        topics=QtWidgets.QTreeWidgetItem(['Topics']);root.addChild(topics)
        for combo,kind in ((self.image_topic,'image'),(self.cloud_topic,'cloud')):
            for i in range(1,combo.count()):
                value=combo.itemText(i);child=QtWidgets.QTreeWidgetItem([value]);child.setData(0,QtCore.Qt.UserRole,(kind,value));topics.addChild(child)
        root.setExpanded(True);recordings.setExpanded(True);topics.setExpanded(True);self.refresh_track()
    def tree_activated(self,item,column):
        payload=item.data(0,QtCore.Qt.UserRole)
        if not payload:return
        kind,value=payload
        if kind=='bag':
            if not self.timeline or value not in self.bag_infos:self.status.setText('Recording is missing: '+str(value));return
            self.show_bag_viewer();self.pause();self.cursor=self.timeline.position_of(value) if isinstance(self.timeline,SequenceTimeline) else next(b.start_ns for b in self.timeline.bags if b.path==value);self.show_cursor();self.schedule();self.save()
        elif kind=='image':self.image_topic.setCurrentText(value)
        elif kind=='cloud':self.cloud_topic.setCurrentText(value)
    def recent_paths(self):
        value=self.settings.value('recent_projects',[],type=list)
        return [str(path) for path in value if path]
    def remember_project(self,path):
        path=str(Path(path).resolve());paths=[p for p in self.recent_paths() if p!=path]
        self.settings.setValue('recent_projects',([path]+paths)[:10]);self.settings.sync();self.refresh_recent_menu()
    def clear_recent(self):
        self.settings.remove('recent_projects');self.settings.sync();self.refresh_recent_menu()
    def refresh_recent_menu(self):
        self.recent_menu.clear();paths=self.recent_paths();self.refresh_recent_list()
        if not paths:
            empty=self.recent_menu.addAction('No recent projects');empty.setEnabled(False);return
        for path in paths:
            exists=Path(path).is_file();label=Path(path).name+' - '+str(Path(path).parent)
            if not exists:label+=' (missing)'
            action=self.recent_menu.addAction(label);action.setToolTip(path);action.setEnabled(exists)
            action.triggered.connect(lambda checked=False,p=path:self.open_project_path(p))
        self.recent_menu.addSeparator();self.recent_menu.addAction('Clear recent projects',self.clear_recent)
    def new_project(self):
        path,_=QtWidgets.QFileDialog.getSaveFileName(self,'Create project',str(Path.home()/'cortex-project.cortex.json'),'Cortex project (*.cortex.json)')
        if not path:return
        if not path.endswith('.cortex.json'):path+='.cortex.json'
        try:project_path=create_project_scaffold(path)
        except (OSError,ValueError) as exc:QtWidgets.QMessageBox.warning(self,'Cannot create project',str(exc));return
        self.open_project_path(project_path);self.show_welcome()
    def open_project(self):
        path,_=QtWidgets.QFileDialog.getOpenFileName(self,'Open project',str(Path.home()),'Cortex project (*.cortex.json)')
        if path:self.open_project_path(path)
    def close_project(self):
        if not self.project:return
        if any(worker and worker.isRunning() for worker in (self.camera_page.worker,self.lidar_camera_page.worker)):
            QtWidgets.QMessageBox.information(self,'Work in progress','Wait for camera or LiDAR processing to finish before closing the project.');return
        self.pause()
        if not self.save() and QtWidgets.QMessageBox.question(self,'Project not saved',f'The project file could not be saved. Close the project anyway?\n\n{self.project_path}',QtWidgets.QMessageBox.Yes|QtWidgets.QMessageBox.No,QtWidgets.QMessageBox.No)!=QtWidgets.QMessageBox.Yes:return
        self.clear_project()
    def clear_project(self):
        self.pause();close_readers();self.generation+=1;self.min_valid_generation=self.generation;self.pending=None
        self.project=None;self.project_path=None;self.timeline=None;self.cursor=0;self.bag_infos={};self.missing_bags=[];self.cloud_data=None
        self.camera_page.clear_dataset();self.camera_page.refresh();self.lidar_camera_page.reset();self.lidar_camera_page.refresh()
        self.image.set_message('Open a project and add a recording to inspect camera data.');self.view.clear_cloud();self.timestamps.clear();self.timestamps.setToolTip('');self.slider.setValue(0);self.time_label.setText('00:00.000');self.status.setText('No project open.');self.status.setToolTip('')
        self.sidebar_action.setChecked(False);self.sidebar_action.setEnabled(False);self.workspace_stack.setCurrentWidget(self.welcome_page);self.update_welcome_project();self.update_title();self.refresh_topics();self.refresh_recent_menu();QtCore.QTimer.singleShot(0,self.position_panel_arrows)
    def make_timeline(self):
        bags=[self.bag_infos[p] for p in self.project.bags if p in self.bag_infos]
        return SequenceTimeline(bags) if bags else None
    def inspect_paths(self,paths,title):
        if not paths:return [], []
        progress=QtWidgets.QProgressDialog('Inspecting recordings…','Cancel',0,len(paths),self);progress.setWindowTitle(title);progress.setWindowModality(QtCore.Qt.WindowModal);progress.setMinimumDuration(400);infos=[];failures=[]
        try:
            for i,p in enumerate(paths):
                progress.setLabelText(f'Inspecting {i+1}/{len(paths)}: {Path(p).name}');progress.setValue(i);QtWidgets.QApplication.processEvents()
                if progress.wasCanceled():return None
                try:infos.append(inspect_bag(p))
                except Exception as exc:failures.append((p,f'{type(exc).__name__}: {exc}'))
        finally:progress.close()
        return infos,failures
    def clear_panels_under(self,path):
        root=Path(path).resolve()
        for panel,attr,clear in ((self.camera_page,'directory',self.camera_page.clear_dataset),(self.lidar_camera_page,'dataset_dir',self.lidar_camera_page.manual_mode)):
            current=getattr(panel,attr)
            if current is None:continue
            try:current=Path(current).resolve()
            except OSError:continue
            if current==root or current.is_relative_to(root):clear()
    def update_title(self):
        self.setWindowTitle(f'{self.project.name} - Cortex Perception' if self.project else 'Cortex Perception')
    def open_project_path(self,path):
        if (self.camera_page.worker is not None and self.camera_page.worker.isRunning()) or (self.lidar_camera_page.worker is not None and self.lidar_camera_page.worker.isRunning()):
            QtWidgets.QMessageBox.information(self,'Work in progress','Wait for camera processing to finish before switching projects.');return
        try:project=load_project(path)
        except Exception as e:QtWidgets.QMessageBox.warning(self,'Cannot open project',str(e));return
        project.bags=[str(Path(p).resolve()) for p in project.bags]
        inspected=self.inspect_paths(project.bags,'Open project')
        if inspected is None:return
        infos,failures=inspected
        self.pause();close_readers();self.cloud_data=None;self.image.set_message('Camera image');self.view.clear_cloud();self.timestamps.clear();self.project_path=Path(path);self.project=project;self.camera_page.clear_dataset();self.lidar_camera_page.reset();self.generation+=1;self.min_valid_generation=self.generation;self.pending=None
        self.bag_infos={b.path:b for b in infos};self.missing_bags=[p for p in project.bags if p not in self.bag_infos]
        if project.timeline_mode=='record_time':
            available=sorted(infos,key=lambda b:(b.start_ns,b.path));project.bags=[b.path for b in available]+self.missing_bags
        self.timeline=self.make_timeline();self.update_welcome_project();self.update_title();self.refresh_project_files();self.refresh_topics()
        if self.timeline:
            if project.timeline_mode=='record_time' and project.cursor_ns is not None:
                matches=[b for b in self.timeline.bags if b.start_ns<=project.cursor_ns<=b.end_ns];self.cursor=self.timeline.position_of(matches[0].path,project.cursor_ns) if matches else 0
            else:self.cursor=max(0,min(self.timeline.end_ns,project.cursor_ns or 0))
            project.timeline_mode='sequence';self.show_cursor();self.schedule()
        else:
            self.cursor=0;self.slider.setValue(0);self.time_label.setText('00:00.000');self.status.setText('No recording in this project can be read. Check that the drive is mounted.' if self.missing_bags else 'Project has no recordings. Add a bag folder or MCAP files.')
        self.remember_project(self.project_path)
        if self.missing_bags:
            names=[Path(p).name for p in self.missing_bags];shown=', '.join(names[:8])+(f' and {len(names)-8} more' if len(names)>8 else '')
            QtWidgets.QMessageBox.warning(self,'Recordings missing',f"{len(names)} recording{'' if len(names)==1 else 's'} could not be read and were kept in the project:\n{shown}")
    def ensure_project(self):
        if self.project is None:QtWidgets.QMessageBox.information(self,'Create a project','Create or open a project first.');return False
        return True
    def add_directory(self):
        if not self.ensure_project():return
        path=QtWidgets.QFileDialog.getExistingDirectory(self,'Select a rosbag or a folder containing recordings',str(self.project_path.parent.resolve()))
        if not path:return
        folder=Path(path)
        if (folder/'metadata.yaml').is_file():self.add_paths([path]);return
        paths=sorted([str(p) for p in folder.iterdir() if (p.is_file() and p.suffix.lower()=='.mcap') or (p.is_dir() and (p/'metadata.yaml').is_file())])
        if not paths:QtWidgets.QMessageBox.information(self,'No recordings found','Choose a rosbag directory, or a folder containing MCAP files or rosbag directories. Archives must be extracted first.');return
        self.add_paths(paths)
    def add_files(self):
        if not self.ensure_project():return
        paths,_=QtWidgets.QFileDialog.getOpenFileNames(self,'Select MCAP files',str(self.project_path.parent.resolve()),'MCAP (*.mcap)')
        if paths:self.add_paths(paths)
    def add_paths(self,paths):
        resolved=[str(Path(p).resolve()) for p in paths];new=[p for p in resolved if p not in self.project.bags or p in self.missing_bags];new=list(dict.fromkeys(new))
        if not new:return
        inspected=self.inspect_paths(new,'Add recordings')
        if inspected is None:return
        infos,failures=inspected
        names=[f'{Path(p).name}: {m}' for p,m in failures];detail='\n'.join(names[:8])+(f'\nand {len(names)-8} more' if len(names)>8 else '')
        if not infos:
            QtWidgets.QMessageBox.warning(self,'Cannot add recordings','None of the selected recordings could be read.\n'+detail);return
        self.pause();self.project.bags.extend([b.path for b in infos if b.path not in self.project.bags]);self.bag_infos.update({b.path:b for b in infos});self.missing_bags=[p for p in self.missing_bags if p not in self.bag_infos];self.timeline=self.make_timeline();self.generation+=1;self.pending=None;self.refresh_topics();self.cursor=self.timeline.start_ns if self.project.cursor_ns is None else max(self.timeline.start_ns,min(self.timeline.end_ns,self.project.cursor_ns));self.show_cursor();self.save();self.schedule()
        if failures:QtWidgets.QMessageBox.warning(self,'Some recordings failed',detail)
    def tree_menu(self,pos):
        item=self.bag_tree.itemAt(pos)
        if item:self.bag_tree.setCurrentItem(item)
        menu=QtWidgets.QMenu(self);menu.addAction('Add bag folder…',self.add_directory);menu.addAction('Add MCAP files…',self.add_files)
        payload=item.data(0,QtCore.Qt.UserRole) if item else None
        if payload and payload[0]=='bag':
            menu.addSeparator();menu.addAction('Move up',lambda:self.move_selected(-1));menu.addAction('Move down',lambda:self.move_selected(1));menu.addAction('Remove from project',self.remove_selected)
        menu.exec_(self.bag_tree.viewport().mapToGlobal(pos))
    def selected_bag(self):
        item=self.bag_tree.currentItem();payload=item.data(0,QtCore.Qt.UserRole) if item else None
        return payload[1] if payload and payload[0]=='bag' else None
    def move_selected(self,delta):
        path=self.selected_bag()
        if path is None:return
        old=self.project.bags.index(path);new=max(0,min(len(self.project.bags)-1,old+delta));self.reorder_bag(old,new)
    def reorder_drop(self,source,target,after):
        if source==target:return
        old=self.project.bags.index(source);new=self.project.bags.index(target)+(1 if after else 0)
        if old<new:new-=1
        self.reorder_bag(old,new)
    def reorder_bag(self,old,new):
        if old==new:return
        current_bag,record_time=(self.timeline.resolve(self.cursor) if self.timeline else (None,None));self.pause();move_bag(self.project,old,new)
        self.timeline=self.make_timeline()
        if self.timeline:
            if current_bag is not None and current_bag.path in self.bag_infos:self.cursor=self.timeline.position_of(current_bag.path,record_time)
            else:self.cursor=self.timeline.position_of(next(p for p in self.project.bags if p in self.bag_infos))
        self.generation+=1;self.min_valid_generation=self.generation;self.pending=None
        selected=self.project.bags[new];self.refresh_tree();self.select_bag_in_tree(selected);self.show_cursor();self.save();self.schedule()
    def select_bag_in_tree(self,path):
        root=self.bag_tree.topLevelItem(0)
        if not root or not root.childCount():return
        parent=root.child(0)
        for i in range(parent.childCount()):
            item=parent.child(i);payload=item.data(0,QtCore.Qt.UserRole)
            if payload and payload==('bag',path):self.bag_tree.setCurrentItem(item);self.bag_tree.scrollToItem(item);return
    def remove_selected(self):
        path=self.selected_bag()
        if path is None:return
        current_bag,record_time=(self.timeline.resolve(self.cursor) if self.timeline else (None,None));self.pause();index=self.project.bags.index(path);self.project.bags.pop(index);self.bag_infos.pop(path,None)
        if path in self.missing_bags:self.missing_bags.remove(path)
        self.generation+=1;self.min_valid_generation=self.generation;self.pending=None
        self.timeline=self.make_timeline()
        if self.timeline:
            readable=[p for p in self.project.bags if p in self.bag_infos]
            if current_bag is not None and current_bag.path in self.bag_infos:next_path=current_bag.path;self.cursor=self.timeline.position_of(next_path,record_time)
            else:next_path=readable[min(index,len(readable)-1)];self.cursor=self.timeline.position_of(next_path)
            self.refresh_topics();self.select_bag_in_tree(next_path);self.show_cursor();self.save();self.schedule()
        else:
            self.cursor=0;self.refresh_topics();self.image.set_message('No recordings in project');self.cloud_data=None;self.view.clear_cloud();self.timestamps.clear();self.slider.setValue(0);self.time_label.setText('00:00.000');self.status.setText('Recording removed from project; source file was not changed.');self.save()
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
            elif choices:combo.setCurrentText(default_topic(choices))
            combo.blockSignals(False)
        for reset in self.resets:reset.sync()
        # An unreadable recording may hold the chosen topic, so keep the saved choice until something replaces it.
        if self.project:self.project.image_topic=self.image_topic.currentText() or (self.project.image_topic if self.missing_bags else '');self.project.cloud_topic=self.cloud_topic.currentText() or (self.project.cloud_topic if self.missing_bags else '')
        self.refresh_tree()
    def topics_changed(self):
        if not self.project:return
        self.project.image_topic=self.image_topic.currentText();self.project.cloud_topic=self.cloud_topic.currentText();self.save();self.schedule()
    def save(self):
        if self.project and self.project_path:
            if self.timeline or not self.missing_bags:self.project.cursor_ns=self.cursor if self.timeline else None
            try:save_project(self.project_path,self.project)
            except OSError as e:self.status.setText('Project save failed: '+str(e));return False
        return True
    def slider_changed(self,value):
        if self.timeline:
            self.cursor=self.timeline.start_ns+round(value/1_000_000*(self.timeline.end_ns-self.timeline.start_ns));self.show_cursor();self.schedule()
    def refresh_track(self):
        self.slider.set_segments(bag_segments(self.timeline))
    def show_cursor(self):
        if not self.timeline:return
        span=max(1,self.timeline.end_ns-self.timeline.start_ns);self.slider.blockSignals(True);self.slider.setValue(round((self.cursor-self.timeline.start_ns)/span*1_000_000));self.slider.blockSignals(False);self.time_label.setText(f'{clock(self.cursor-self.timeline.start_ns)} / {clock(span)}')
    def step(self,delta):
        if self.timeline:self.pause();self.cursor=max(self.timeline.start_ns,min(self.timeline.end_ns,self.cursor+delta));self.show_cursor();self.schedule();self.save()
    def toggle_play(self):
        if not self.timeline:return
        if self.timer.isActive():self.pause();self.save()
        else:self.last_tick=time.monotonic();self.timer.start();self.play_button.setIcon(theme.icon('pause'));self.play_button.setToolTip('Pause (Space)')
    def pause(self):
        self.timer.stop();self.play_button.setIcon(theme.icon('play'));self.play_button.setToolTip('Play (Space)');self.last_tick=None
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
    def draw_cloud(self):
        if self.cloud_data is None:return
        xyz,grey=self.cloud_data;self.view.set_cloud(xyz,display_colors(xyz,grey,self.cloud_color.currentText()))
    def render(self,image,cloud,bgr,cloud_data):
        if bgr is not None:self.image.set_image(to_qimage(bgr))
        else:self.image.set_message('No image within 50 ms of this time')
        if cloud_data is not None:self.cloud_data=cloud_data;self.draw_cloud()
        else:self.cloud_data=None;self.view.clear_cloud()
        gap=f'{(image.header_ns-cloud.header_ns)/1e6:+.1f} ms' if image and cloud and image.header_ns is not None and cloud.header_ns is not None else 'unavailable'
        if cloud_data is not None:
            text=f'{len(cloud_data[0]):,} points'
            if gap!='unavailable':text+=f' · camera {gap} from LiDAR'
            if image is None:text+=' · No image within 50 ms'
        else:text='No point cloud near this time'
        self.status.setText(text)
        name=lambda m: Path(m.source).name if m else 'none'
        parts=[f'Project: {self.project.name}',f'Recordings: {len(self.timeline.bags)}',f'Pair header difference: {gap}',f'Image source: {name(image)}',f'Cloud source: {name(cloud)}',f'Cloud frame: {cloud.message.header.frame_id if cloud else "none"}',f'Points: {len(cloud_data[0]):,}' if cloud_data else 'No cloud near this time']
        if not self.timeline.overlapping(self.cursor):parts.append('Timeline gap')
        if len(self.timeline.overlapping(self.cursor))>1:parts.append('Overlapping recordings')
        parts.append('Header times being close does not prove the sensors were synchronized.')
        self.status.setToolTip(' · '.join(parts))
        self.timestamps.setText(f'Camera {image.header_ns if image and image.header_ns is not None else "none"}   LiDAR {cloud.header_ns if cloud and cloud.header_ns is not None else "none"}')
        self.timestamps.setToolTip(f'Camera record time {image.record_ns if image else "none"} ns\nLiDAR record time {cloud.record_ns if cloud else "none"} ns')
    def resizeEvent(self,event):
        super().resizeEvent(event)
        if hasattr(self,'project_toggle'):QtCore.QTimer.singleShot(0,self.position_panel_arrows)
    def closeEvent(self,event):
        if (self.camera_page.worker is not None and self.camera_page.worker.isRunning()) or (self.lidar_camera_page.worker is not None and self.lidar_camera_page.worker.isRunning()):
            QtWidgets.QMessageBox.information(self,'Work in progress','Wait for camera calibration processing to finish before closing.');event.ignore();return
        self.pause();self.save();self.worker_thread.quit();self.worker_thread.wait();close_readers();super().closeEvent(event)

def install_excepthook():
    active=False
    def hook(exc_type,exc,tb):
        nonlocal active
        if issubclass(exc_type,KeyboardInterrupt):os._exit(130);return
        if active:return
        active=True
        try:
            traceback.print_exception(exc_type,exc,tb)
            QtWidgets.QMessageBox.critical(None,'Unexpected error',f'{exc_type.__name__}: {exc}')
        finally:active=False
    sys.excepthook=hook

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('project',nargs='?');a=p.parse_args();app=QtWidgets.QApplication(sys.argv);app.setApplicationName('Cortex Perception');install_excepthook();window=Window(a.project);handler=install_interrupt_handler(app,window);window.show();code=app.exec_();handler.uninstall();sys.exit(130 if handler.interrupted else code)
if __name__=='__main__':main()
