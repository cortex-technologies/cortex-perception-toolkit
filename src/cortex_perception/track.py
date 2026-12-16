"""Timeline slider drawn as the recordings, or the reviewed pairs, it moves through."""
from dataclasses import dataclass
from PyQt5 import QtCore, QtGui, QtWidgets
from . import theme

@dataclass(frozen=True)
class Segment:
    start: float          # fraction of the track, 0..1
    end: float
    label: str = ''
    state: str = ''       # '', 'keep', 'reject' or 'unreviewed'
    tooltip: str = ''

def bag_segments(timeline):
    """One segment per recording, as wide as its duration."""
    if not timeline or not timeline.bags or not hasattr(timeline,'starts'):return []
    from pathlib import Path
    total=max(1,timeline.end_ns);ends=timeline.starts[1:]+[timeline.end_ns]
    return [Segment(a/total,b/total,f'{i+1}  {Path(bag.path).name}','',f'{i+1}. {Path(bag.path).name}\n{(b-a)/1e9:.1f} s') for i,(bag,a,b) in enumerate(zip(timeline.bags,timeline.starts,ends))]

def state_segments(states,noun='Frame'):
    """One equal cell per dataset item, coloured by its decision."""
    n=len(states);return [Segment(i/n,(i+1)/n,'',s,f'{noun} {i+1}: {s}') for i,s in enumerate(states)]

class Track(QtWidgets.QSlider):
    """A QSlider (same signals and range) with click-to-seek and visible segments."""
    INSET=6
    def __init__(self,parent=None):
        super().__init__(QtCore.Qt.Horizontal,parent);self.segments=[];self.cells=False
        self.setFixedHeight(32);self.setMinimumWidth(120);self.setMouseTracking(True);self.setFocusPolicy(QtCore.Qt.NoFocus);self.setCursor(QtCore.Qt.PointingHandCursor)
    def set_segments(self,segments,cells=False):
        """cells=True: values address whole items, so the marker sits on an item rather than at a time."""
        self.segments=list(segments);self.cells=cells;self.update()
    def span(self):return max(1,self.width()-2*self.INSET)
    def fraction(self):return (self.value()-self.minimum())/max(1,self.maximum()-self.minimum())
    def cell_index(self):return round(self.fraction()*(len(self.segments)-1)) if self.segments else 0
    def value_at(self,x):
        f=min(1,max(0,(x-self.INSET)/self.span()))
        if self.cells and self.segments:n=len(self.segments);f=min(n-1,int(f*n))/max(1,n-1)
        return self.minimum()+round(f*(self.maximum()-self.minimum()))
    def mousePressEvent(self,event):
        if event.button()!=QtCore.Qt.LeftButton or not self.isEnabled():event.ignore();return
        self.setSliderDown(True);self.setSliderPosition(self.value_at(event.x()));event.accept()
    def mouseMoveEvent(self,event):
        if self.isSliderDown():self.setSliderPosition(self.value_at(event.x()))
        event.accept()
    def mouseReleaseEvent(self,event):
        if self.isSliderDown() and event.button()==QtCore.Qt.LeftButton:self.setSliderDown(False)
        event.accept()
    def wheelEvent(self,event):event.ignore()
    def segment_at(self,x):
        f=(x-self.INSET)/self.span();return next((s for s in self.segments if s.start<=f<s.end),None)
    def event(self,event):
        if event.type()==QtCore.QEvent.ToolTip:
            segment=self.segment_at(event.x())
            if segment:QtWidgets.QToolTip.showText(event.globalPos(),segment.tooltip or segment.label,self)
            else:QtWidgets.QToolTip.hideText()
            return True
        return super().event(event)
    def paintEvent(self,event):
        painter=QtGui.QPainter(self);painter.setRenderHint(QtGui.QPainter.Antialiasing);enabled=self.isEnabled();top=4;height=self.height()-8
        segments=self.segments or [Segment(0,1)];current=self.segments[self.cell_index()] if self.cells and self.segments else self.segment_at(self.INSET+self.fraction()*self.span()*.999999)
        gap=2 if self.span()/len(segments)>=6 else 0;painter.setPen(QtCore.Qt.NoPen);metrics=painter.fontMetrics()
        for segment in segments:
            rect=QtCore.QRectF(self.INSET+segment.start*self.span(),top,max(1,(segment.end-segment.start)*self.span()-gap),height);active=segment is current and bool(self.segments)
            color=QtGui.QColor(theme.STATE_COLORS[segment.state] if segment.state else theme.HOVER if active else theme.RAISED)
            if segment.state and not active:color.setAlphaF(.55)
            if not enabled:color.setAlphaF(.3)
            painter.setBrush(color);painter.drawRoundedRect(rect,3 if gap else 0,3 if gap else 0)
            if segment.label and rect.width()>32:
                painter.setPen(QtGui.QColor(theme.TEXT if active and enabled else theme.MUTED if enabled else theme.DISABLED));box=rect.adjusted(8,0,-8,0)
                painter.drawText(box,QtCore.Qt.AlignVCenter|QtCore.Qt.AlignLeft,metrics.elidedText(segment.label,QtCore.Qt.ElideMiddle,int(box.width())));painter.setPen(QtCore.Qt.NoPen)
        if not enabled:return
        if self.cells and self.segments:
            rect=QtCore.QRectF(self.INSET+current.start*self.span(),top,max(4,(current.end-current.start)*self.span()-gap),height)
            painter.setBrush(QtCore.Qt.NoBrush);painter.setPen(QtGui.QPen(QtGui.QColor(theme.TEXT),2));painter.drawRoundedRect(rect,3,3)
        else:
            x=self.INSET+self.fraction()*self.span();painter.setBrush(QtGui.QColor(theme.TEXT));painter.drawRoundedRect(QtCore.QRectF(x-1,1,2,self.height()-2),1,1);painter.drawRoundedRect(QtCore.QRectF(x-4,0,8,7),2,2)
