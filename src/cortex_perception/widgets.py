"""Shared Qt widgets: page chrome, image display and calibration board fields."""
import cv2
from PyQt5 import QtCore, QtGui, QtWidgets
from . import theme
from .camera_calibration import Board

def to_qimage(bgr):
    rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB);h,w=rgb.shape[:2];return QtGui.QImage(rgb.data,w,h,rgb.strides[0],QtGui.QImage.Format_RGB888).copy()

def page_header(title,window):
    """Tall page bar with a back button; callers append their own controls."""
    frame=QtWidgets.QFrame();frame.setObjectName('toolbar');frame.setFixedHeight(48)
    row=QtWidgets.QHBoxLayout(frame);row.setContentsMargins(12,0,12,0);row.setSpacing(8)
    back=QtWidgets.QToolButton();back.setIcon(theme.icon('left'));back.setToolTip('Back to project home');back.clicked.connect(window.show_welcome);row.addWidget(back)
    label=QtWidgets.QLabel(title);label.setObjectName('heading');row.addWidget(label);row.addStretch(1)
    return frame,row

def footer():
    frame=QtWidgets.QFrame();frame.setObjectName('footer');frame.setFixedHeight(34)
    row=QtWidgets.QHBoxLayout(frame);row.setContentsMargins(40,0,40,0);row.setSpacing(16)
    return frame,row

def views_splitter():
    """Sensor views side by side, flush with the window edges."""
    split=QtWidgets.QSplitter(QtCore.Qt.Horizontal);split.setObjectName('views');split.setHandleWidth(4);split.setChildrenCollapsible(False);return split

def view_column(head,view):
    column=QtWidgets.QWidget();layout=QtWidgets.QVBoxLayout(column);layout.setContentsMargins(0,0,0,0);layout.setSpacing(0)
    layout.addWidget(head) if isinstance(head,QtWidgets.QWidget) else layout.addLayout(head);layout.addWidget(view,1);return column

class ElidedLabel(QtWidgets.QLabel):
    """One line that shortens with an ellipsis instead of being cut off or widening the window."""
    def __init__(self,text=''):
        super().__init__(text);self.color=None;self.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Preferred)
    def set_color(self,color):
        """Override the palette color for this label; None returns to the shared style."""
        self.color=color;self.update()
    def paintEvent(self,event):
        painter=QtGui.QPainter(self);painter.setPen(QtGui.QColor(self.color) if self.color else self.palette().color(self.foregroundRole()));area=self.contentsRect();painter.drawText(area,QtCore.Qt.AlignVCenter|QtCore.Qt.AlignLeft,self.fontMetrics().elidedText(self.text(),QtCore.Qt.ElideRight,area.width()))

def caption(text):
    label=ElidedLabel(text);label.setObjectName('secondary');label.setFixedHeight(36);label.setContentsMargins(12,0,12,0);label.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Fixed);return label

def topic_tooltip(combo):
    """Keep a topic combo's tooltip equal to its current text, since long names are clipped."""
    combo.currentTextChanged.connect(lambda text:combo.setToolTip(text));combo.setToolTip(combo.currentText());return combo

class ResetButton(QtWidgets.QToolButton):
    """Sits beside an input and appears only while its value differs from the default.

    default is a value, or a callable when it depends on something else; None means there is nothing to reset to.
    """
    def __init__(self,widget,default):
        super().__init__();self.widget=widget;self.default=default;self.setObjectName('reset');self.setFixedSize(24,24);self.setIcon(theme.icon('reset',theme.SECONDARY,14));self.setIconSize(QtCore.QSize(14,14))
        policy=self.sizePolicy();policy.setRetainSizeWhenHidden(True);self.setSizePolicy(policy);self.hide()
        self.is_combo=isinstance(widget,QtWidgets.QComboBox);(widget.currentTextChanged if self.is_combo else widget.valueChanged).connect(lambda *_:self.sync())
        widget.installEventFilter(self);self.clicked.connect(self.reset)
    def default_value(self):
        value=self.default() if callable(self.default) else self.default
        return None if value is None or (self.is_combo and self.widget.findText(value)<0) else value
    def changed(self):
        value=self.default_value()
        if value is None:return False
        return self.widget.currentText()!=value if self.is_combo else abs(self.widget.value()-value)>1e-9
    def sync(self):
        changed=self.widget.isEnabled() and self.changed()
        if changed:text=self.default_value() if self.is_combo else self.widget.textFromValue(self.default_value())+self.widget.suffix();self.setToolTip(f'Reset to {text}');self.setAccessibleName(self.toolTip())
        self.setVisible(changed)
    def reset(self):
        value=self.default_value()
        if value is None:return
        self.widget.setFocus();self.widget.setCurrentText(value) if self.is_combo else self.widget.setValue(value)
    def eventFilter(self,watched,event):
        if event.type() in (QtCore.QEvent.EnabledChange,QtCore.QEvent.Show):self.sync()
        return False

class Inspector(QtWidgets.QFrame):
    """Fixed side panel: one scrollable column of labelled rows."""
    def __init__(self,parent=None):
        super().__init__(parent);self.setObjectName('inspector');self.setFixedWidth(348)
        outer=QtWidgets.QVBoxLayout(self);outer.setContentsMargins(0,0,0,0);outer.setSpacing(0)
        self.scroll=QtWidgets.QScrollArea();self.scroll.setWidgetResizable(True);self.scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff);outer.addWidget(self.scroll)
        body=QtWidgets.QWidget();self.scroll.setWidget(body);self.vbox=QtWidgets.QVBoxLayout(body);self.vbox.setContentsMargins(16,16,16,48);self.vbox.setSpacing(8)
        self.sections=0;self.resets=[]
    def fit(self,widget):
        policy=widget.sizePolicy();policy.setHorizontalPolicy(QtWidgets.QSizePolicy.Ignored);widget.setSizePolicy(policy);return widget
    def section(self,title):
        if self.sections:self.vbox.addSpacing(16)
        self.sections+=1
        label=QtWidgets.QLabel(title);label.setObjectName('section');self.vbox.addWidget(label);return label
    def field(self,label,widget,default=None):
        """A labelled input; with a default it also gets a reset button."""
        row=QtWidgets.QHBoxLayout();row.setSpacing(8)
        text=QtWidgets.QLabel(label);text.setObjectName('field');text.setFixedWidth(84);row.addWidget(text);row.addWidget(self.fit(widget),1)
        if default is not None:reset=ResetButton(widget,default);self.resets.append(reset);row.addWidget(reset)
        else:row.addSpacing(32)
        self.vbox.addLayout(row);return row
    def row(self,*widgets):
        row=QtWidgets.QHBoxLayout();row.setSpacing(8)
        for widget in widgets:row.addWidget(self.fit(widget),1)
        self.vbox.addLayout(row);return row
    def add(self,widget):self.vbox.addWidget(self.fit(widget))
    def finish(self):self.vbox.addStretch(1)
    def sync_resets(self):
        for reset in self.resets:reset.sync()

IMAGE_HINT=' · scroll to zoom, drag to move'

class ImageView(QtWidgets.QLabel):
    def __init__(self,text='',parent=None):
        super().__init__(text,parent);self.image=None;self.zoom=1.0;self.center=None;self._last_size=None;self._drag=None;self._panning=False
        self.setObjectName('cameraImage');self.setAlignment(QtCore.Qt.AlignCenter);self.setWordWrap(True)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Ignored);self.setMinimumSize(160,120)
        for attr,name,tip in (('zoom_out','minus','Zoom out'),('zoom_fit','reset','Fit image (double-click)'),('zoom_in','plus','Zoom in')):
            button=QtWidgets.QToolButton(self);button.setObjectName('panelArrow');button.setFixedSize(26,26);button.setIcon(theme.icon(name));button.setIconSize(QtCore.QSize(14,14));button.setToolTip(tip);button.setAccessibleName(tip);button.setFocusPolicy(QtCore.Qt.NoFocus);setattr(self,attr,button)
        self.zoom_out.clicked.connect(lambda:self.zoom_at(1/1.25,QtCore.QPointF(self.width()/2,self.height()/2)))
        self.zoom_fit.clicked.connect(self.reset_view)
        self.zoom_in.clicked.connect(lambda:self.zoom_at(1.25,QtCore.QPointF(self.width()/2,self.height()/2)))
        self._update_controls()
    def _place_buttons(self):
        x=self.width()-8-26;y=8;self.zoom_in.move(x,y);x-=30;self.zoom_fit.move(x,y);x-=30;self.zoom_out.move(x,y)
    def _update_controls(self):
        has=self.image is not None
        for button in (self.zoom_out,self.zoom_fit,self.zoom_in):button.setVisible(has)
        if not has:self.unsetCursor();return
        self.zoom_out.setEnabled(self.zoom>1.0);self.zoom_fit.setEnabled(self.zoom>1.0);self.zoom_in.setEnabled(self.zoom<self.max_zoom())
        if self._panning:self.setCursor(QtCore.Qt.ClosedHandCursor)
        elif self.zoom>1.0:self.setCursor(QtCore.Qt.OpenHandCursor)
        else:self.unsetCursor()
        self._place_buttons()
    def max_zoom(self):
        if self.image is None or not self.width() or not self.height() or not self.image.width() or not self.image.height():return 1.0
        return max(1.0,16/min(self.width()/self.image.width(),self.height()/self.image.height()))
    def visible_source(self):
        if self.image is None:return QtCore.QRectF()
        W,H=self.width(),self.height();iw,ih=self.image.width(),self.image.height()
        if W<=0 or H<=0 or iw<=0 or ih<=0:return QtCore.QRectF()
        s0=min(W/iw,H/ih);s=s0*self.zoom
        if s<=0:return QtCore.QRectF()
        vw=W/s;vh=H/s;gx=(W-iw*s0)/2;gy=(H-ih*s0)/2
        centre=self.center if self.center is not None else QtCore.QPointF(iw/2,ih/2)
        x=max(-gx/s,min(iw+gx/s-vw,centre.x()-vw/2));y=max(-gy/s,min(ih+gy/s-vh,centre.y()-vh/2))
        self.center=QtCore.QPointF(x+vw/2,y+vh/2);return QtCore.QRectF(x,y,vw,vh)
    def image_point(self,pos):
        if self.image is None:return QtCore.QPointF()
        W,H=self.width(),self.height();iw,ih=self.image.width(),self.image.height()
        if W<=0 or H<=0 or iw<=0 or ih<=0:return QtCore.QPointF()
        s=min(W/iw,H/ih)*self.zoom
        if s<=0:return QtCore.QPointF()
        source=self.visible_source()
        return QtCore.QPointF(source.x()+pos.x()/s,source.y()+pos.y()/s)
    def zoom_at(self,factor,pos):
        if self.image is None:return
        W,H=self.width(),self.height();iw,ih=self.image.width(),self.image.height()
        if W<=0 or H<=0 or iw<=0 or ih<=0:return
        s0=min(W/iw,H/ih)
        if s0<=0:return
        anchor=self.image_point(pos);new=max(1.0,min(self.max_zoom(),self.zoom*factor))
        if abs(new-self.zoom)<1e-12:self.refresh_pixmap();return
        self.zoom=new;s=s0*self.zoom;vw=W/s;vh=H/s
        self.center=QtCore.QPointF(anchor.x()-pos.x()/s+vw/2,anchor.y()-pos.y()/s+vh/2);self.refresh_pixmap()
    def reset_view(self):
        self.zoom=1.0;self.center=None;self._panning=False;self._drag=None;self.refresh_pixmap()
    def set_image(self,qimage):
        if qimage is None:self.zoom=1.0;self.center=None;self._panning=False;self._drag=None;self.image=None;self._update_controls();return
        if self._last_size is not None and qimage.size()!=self._last_size:self.zoom=1.0;self.center=None;self._panning=False;self._drag=None
        self.image=qimage;self._last_size=qimage.size();self.refresh_pixmap()
    def set_message(self,text):
        if self.image is not None:self._last_size=self.image.size()
        self.image=None;self._panning=False;self._drag=None;self.setPixmap(QtGui.QPixmap());self.setText(text);self._update_controls()
    def refresh_pixmap(self):
        self._update_controls()
        if self.image is None:return
        W,H=self.width(),self.height();iw,ih=self.image.width(),self.image.height()
        if W<=0 or H<=0 or iw<=0 or ih<=0:return
        dpr=self.devicePixelRatioF()
        if self.zoom<=1.0:
            target=QtCore.QSize(round(W*dpr),round(H*dpr))
            if target.width()<=0 or target.height()<=0:return
            pixmap=QtGui.QPixmap.fromImage(self.image).scaled(target,QtCore.Qt.KeepAspectRatio,QtCore.Qt.SmoothTransformation)
        else:
            source=self.visible_source();s=min(W/iw,H/ih)*self.zoom
            pixmap=QtGui.QPixmap(round(W*dpr),round(H*dpr))
            if pixmap.isNull():return
            pixmap.setDevicePixelRatio(dpr);pixmap.fill(QtCore.Qt.transparent)
            visible=source.intersected(QtCore.QRectF(0,0,iw,ih))
            painter=QtGui.QPainter(pixmap);painter.setRenderHint(QtGui.QPainter.SmoothPixmapTransform,s*dpr<4)
            if not visible.isEmpty():painter.drawImage(QtCore.QRectF((visible.x()-source.x())*s,(visible.y()-source.y())*s,visible.width()*s,visible.height()*s),self.image,visible)
            painter.end()
        pixmap.setDevicePixelRatio(dpr);self.setPixmap(pixmap)
    def wheelEvent(self,event):
        if self.image is None:return super().wheelEvent(event)
        dy=event.angleDelta().y()
        if not dy:return
        self.zoom_at(1.25**(dy/120),event.posF());event.accept()
    def mousePressEvent(self,event):
        if self.image is None:return super().mousePressEvent(event)
        if event.button() in (QtCore.Qt.LeftButton,QtCore.Qt.MiddleButton) and self.zoom>1.0:
            self._panning=True;self._drag=event.pos();self._update_controls();event.accept();return
        super().mousePressEvent(event)
    def mouseMoveEvent(self,event):
        if self._panning and self.image is not None and self.zoom>1.0:
            delta=event.pos()-self._drag;self._drag=event.pos();source=self.visible_source();s=min(self.width()/self.image.width(),self.height()/self.image.height())*self.zoom
            if s>0:self.center=QtCore.QPointF(source.center().x()-delta.x()/s,source.center().y()-delta.y()/s)
            self.refresh_pixmap();event.accept();return
        super().mouseMoveEvent(event)
    def mouseReleaseEvent(self,event):
        if self._panning and event.button() in (QtCore.Qt.LeftButton,QtCore.Qt.MiddleButton):
            self._panning=False;self._drag=None;self._update_controls();event.accept();return
        super().mouseReleaseEvent(event)
    def mouseDoubleClickEvent(self,event):
        if self.image is not None and event.button()==QtCore.Qt.LeftButton:self.reset_view();event.accept();return
        super().mouseDoubleClickEvent(event)
    def resizeEvent(self,event):
        super().resizeEvent(event);self._place_buttons();self.refresh_pixmap()

class BoardFields(QtCore.QObject):
    changed=QtCore.pyqtSignal()
    COUNTS={'checkerboard':(9,6),'charuco':(10,7)}  # inner corners, squares
    LABELS=('Target','Columns','Rows','Square','Marker','Dictionary')
    def __init__(self,parent=None):
        super().__init__(parent);self._blocked=False
        self.kind=QtWidgets.QComboBox();self.kind.addItems(['checkerboard','charuco'])
        self.cols=QtWidgets.QSpinBox();self.cols.setRange(2,100);self.cols.setValue(9)
        self.rows=QtWidgets.QSpinBox();self.rows.setRange(2,100);self.rows.setValue(6)
        self.square=QtWidgets.QDoubleSpinBox();self.square.setRange(.001,10);self.square.setDecimals(4);self.square.setValue(.04);self.square.setSuffix(' m')
        self.marker=QtWidgets.QDoubleSpinBox();self.marker.setRange(.001,10);self.marker.setDecimals(4);self.marker.setValue(.015);self.marker.setSuffix(' m')
        self.dictionary=QtWidgets.QComboBox();self.dictionary.addItems([x for x in dir(cv2.aruco) if x.startswith('DICT_') and isinstance(getattr(cv2.aruco,x),int)]);self.dictionary.setCurrentText('DICT_6X6_250')
        self._blocked=True
        self.kind.currentTextChanged.connect(self._kind_changed);self.kind.currentTextChanged.connect(lambda *_:self._emit())
        for widget in (self.cols,self.rows,self.square,self.marker):widget.valueChanged.connect(lambda *_:self._emit())
        self.dictionary.currentTextChanged.connect(lambda *_:self._emit())
        self._kind_changed(self.kind.currentText());self._blocked=False
    def _emit(self):
        if not self._blocked:self.changed.emit()
    def _kind_changed(self,kind):
        self.marker.setEnabled(kind=='charuco');self.dictionary.setEnabled(kind=='charuco')
        self.cols.setValue(self.COUNTS[kind][0]);self.rows.setValue(self.COUNTS[kind][1])
    def defaults(self):
        """Reset values in the order of fields(); the counts follow the selected target."""
        return ('checkerboard',lambda:self.COUNTS[self.kind.currentText()][0],lambda:self.COUNTS[self.kind.currentText()][1],.04,.015,'DICT_6X6_250')
    def fields(self,labels=LABELS):
        return [(labels[i],widget) for i,widget in enumerate((self.kind,self.cols,self.rows,self.square,self.marker,self.dictionary))]
    def board(self):return Board(self.kind.currentText(),self.cols.value(),self.rows.value(),self.square.value(),self.marker.value(),self.dictionary.currentText())
    def set_board(self,board):
        board=board or {};self._blocked=True
        try:
            self.kind.setCurrentText(board.get('kind','checkerboard'));self._kind_changed(self.kind.currentText())
            self.cols.setValue(board.get('columns',9));self.rows.setValue(board.get('rows',6));self.square.setValue(board.get('square_m',.04));self.marker.setValue(board.get('marker_m',.015));self.dictionary.setCurrentText(board.get('dictionary','DICT_6X6_250'))
        finally:self._blocked=False
        self.changed.emit()
