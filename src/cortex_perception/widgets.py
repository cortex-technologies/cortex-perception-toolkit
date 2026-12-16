"""Shared Qt widgets: BGR image display and calibration board fields."""
import cv2
from PyQt5 import QtCore, QtGui, QtWidgets
from .camera_calibration import Board

def to_qimage(bgr):
    rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB);h,w=rgb.shape[:2];return QtGui.QImage(rgb.data,w,h,rgb.strides[0],QtGui.QImage.Format_RGB888).copy()

class ImageView(QtWidgets.QLabel):
    def __init__(self,text='',parent=None):
        super().__init__(text,parent);self.image=None
        self.setObjectName('cameraImage');self.setAlignment(QtCore.Qt.AlignCenter);self.setWordWrap(True)
        self.setSizePolicy(QtWidgets.QSizePolicy.Ignored,QtWidgets.QSizePolicy.Ignored);self.setMinimumSize(160,120)
    def set_image(self,qimage):
        self.image=qimage
        if qimage is not None:self.refresh_pixmap()
    def set_message(self,text):
        self.image=None;self.setPixmap(QtGui.QPixmap());self.setText(text)
    def refresh_pixmap(self):
        if self.image is None:return
        dpr=self.devicePixelRatioF();target=QtCore.QSize(round(self.width()*dpr),round(self.height()*dpr))
        if target.width()<=0 or target.height()<=0:return
        pixmap=QtGui.QPixmap.fromImage(self.image).scaled(target,QtCore.Qt.KeepAspectRatio,QtCore.Qt.SmoothTransformation)
        pixmap.setDevicePixelRatio(dpr);self.setPixmap(pixmap)
    def resizeEvent(self,event):
        super().resizeEvent(event);self.refresh_pixmap()

class BoardFields(QtCore.QObject):
    changed=QtCore.pyqtSignal()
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
        self.cols.setValue(10 if kind=='charuco' else 9);self.rows.setValue(7 if kind=='charuco' else 6)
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
