"""Point cloud canvas shared by the viewer and the calibration workspace."""
import numpy as np
import pyqtgraph.opengl as gl
from PyQt5 import QtCore, QtGui, QtWidgets
from . import theme

# Lightness rises steadily, so brighter always means a higher value even without color vision.
RAMP=np.array([[.22,.27,.48],[.24,.45,.66],[.28,.67,.66],[.71,.80,.50],[1.,.95,.78]],dtype=np.float32)
COLOR_MODES=('Intensity','Height','Gray')
SELECTED=(.25,.62,1.,1.);PLANE=(1.,.30,.25,1.)

def ramp_colors(values):
    """Map 0..1 values to opaque RGBA."""
    values=np.clip(np.asarray(values,dtype=np.float32),0,1);stops=np.linspace(0,1,len(RAMP));colors=np.ones((len(values),4),dtype=np.float32)
    for channel in range(3):colors[:,channel]=np.interp(values,stops,RAMP[:,channel])
    return colors

def display_colors(xyz,grey,mode):
    """Colors for a decoded cloud; grey is the normalized intensity from decode_cloud."""
    if mode=='Gray' or not len(xyz):return np.asarray(grey).copy()
    if mode=='Intensity':return ramp_colors((np.asarray(grey)[:,0]-.15)/.85)
    z=xyz[:,2];low,high=np.percentile(z,[2,98]);return ramp_colors((z-low)/max(float(high-low),1e-6))

class SelectionRubber(QtWidgets.QRubberBand):
    def __init__(self,parent=None):
        super().__init__(QtWidgets.QRubberBand.Rectangle,parent);self.removing=False
    def paintEvent(self,event):
        if not self.removing:return super().paintEvent(event)
        painter=QtGui.QPainter(self);edge=QtGui.QColor(theme.REJECT);fill=QtGui.QColor(edge);fill.setAlpha(45);painter.fillRect(self.rect(),fill);painter.setPen(QtGui.QPen(edge,2));painter.drawRect(self.rect().adjusted(1,1,-1,-1));painter.end()

class CloudView(gl.GLViewWidget):
    """Opaque depth-tested points, so dense areas keep their color and highlights stay visible."""
    rectangle_selected=QtCore.pyqtSignal(object)
    rectangle_removed=QtCore.pyqtSignal(object)
    def __init__(self,selectable=False,point_size=2):
        super().__init__();self.selectable=selectable;self.point_size=point_size;self.rubber=SelectionRubber(self);self.start=None;self.removing=False
        self.setBackgroundColor(QtGui.QColor(theme.CANVAS));self.setMinimumSize(160,140);self.reset_camera()
        self.scatter=gl.GLScatterPlotItem(pos=np.empty((0,3),dtype=np.float32),size=point_size,pxMode=True,glOptions='opaque');self.addItem(self.scatter)
        for axis,color in enumerate(((.90,.36,.36,1),(.40,.78,.45,1),(.40,.58,.95,1))):  # X red, Y green, Z blue
            end=np.zeros(3);end[axis]=1;self.addItem(gl.GLLinePlotItem(pos=np.array([np.zeros(3),end]),color=color,width=2,glOptions='opaque'))
    def reset_camera(self):self.setCameraPosition(pos=QtGui.QVector3D(0,0,0),distance=8,elevation=25,azimuth=45)
    def set_cloud(self,xyz,colors):self.scatter.setData(pos=xyz,color=colors,size=self.point_size,pxMode=True)
    def clear_cloud(self):self.scatter.setData(pos=np.empty((0,3),dtype=np.float32),color=np.empty((0,4),dtype=np.float32),size=self.point_size,pxMode=True)
    def mousePressEvent(self,event):
        if self.selectable and event.button()==QtCore.Qt.LeftButton and event.modifiers() & QtCore.Qt.ShiftModifier:
            self.start=event.pos();self.removing=bool(event.modifiers() & QtCore.Qt.ControlModifier);self.rubber.removing=self.removing;self.rubber.setGeometry(QtCore.QRect(self.start,QtCore.QSize()));self.rubber.show();self.rubber.update();event.accept();return
        super().mousePressEvent(event)
    def mouseMoveEvent(self,event):
        if self.start is not None:self.rubber.setGeometry(QtCore.QRect(self.start,event.pos()).normalized());event.accept();return
        super().mouseMoveEvent(event)
    def mouseReleaseEvent(self,event):
        if self.start is not None and event.button()==QtCore.Qt.LeftButton:
            rect=QtCore.QRect(self.start,event.pos()).normalized();self.rubber.hide();self.rubber.removing=False;self.start=None;removed=self.removing;self.removing=False
            if rect.width()>3 and rect.height()>3:(self.rectangle_removed if removed else self.rectangle_selected).emit(rect)
            event.accept();return
        super().mouseReleaseEvent(event)
    def mouseDoubleClickEvent(self,event):self.reset_camera();event.accept()
