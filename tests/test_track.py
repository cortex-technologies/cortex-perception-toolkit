import unittest
from PyQt5 import QtCore, QtGui, QtTest, QtWidgets
from cortex_perception.timeline import BagInfo, SequenceTimeline
from cortex_perception.track import Track, bag_segments, state_segments

if QtWidgets.QApplication.instance() is None:QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class TrackTests(unittest.TestCase):
    def test_bag_segments_follow_duration(self):
        segments=bag_segments(SequenceTimeline([BagInfo('/d/a.mcap',0,100,{}),BagInfo('/d/b.mcap',900,1200,{})]))
        self.assertEqual([(s.start,s.end) for s in segments],[(0,.25),(.25,1)]);self.assertIn('b.mcap',segments[1].label)
        self.assertEqual(bag_segments(None),[])
    def test_click_seeks_and_reports_release(self):
        track=Track();track.setRange(0,1000);track.resize(212,32);track.show();moved=[];released=[]
        track.sliderMoved.connect(moved.append);track.sliderReleased.connect(lambda:released.append(track.value()))
        QtTest.QTest.mouseClick(track,QtCore.Qt.LeftButton,pos=QtCore.QPoint(106,16))
        self.assertEqual(moved,[500]);self.assertEqual(released,[500]);track.close()
    def test_cells_snap_to_items(self):
        track=Track();track.setRange(0,1000);track.resize(212,32);track.set_segments(state_segments(['keep','reject','unreviewed']),cells=True);track.show()
        for x,index in ((10,0),(106,1),(205,2)):
            QtTest.QTest.mouseClick(track,QtCore.Qt.LeftButton,pos=QtCore.QPoint(x,16));self.assertEqual(track.cell_index(),index)
        track.grab();track.close()
