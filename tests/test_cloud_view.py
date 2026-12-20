import unittest
import numpy as np
from cortex_perception.cloud_view import CloudView, display_colors, ramp_colors
from PyQt5 import QtCore, QtGui, QtWidgets, QtTest

if QtWidgets.QApplication.instance() is None:
    QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class CloudColorTests(unittest.TestCase):
    def test_brightness_rises_with_value(self):
        colors=ramp_colors(np.linspace(0,1,50));luma=colors[:,:3]@[.2126,.7152,.0722]
        self.assertTrue((np.diff(luma)>0).all());self.assertTrue((colors[:,3]==1).all())
    def test_modes(self):
        xyz=np.array([[0,0,0],[0,0,5]],np.float32);grey=np.ones((2,4),np.float32);grey[:,:3]=[[1],[.15]]
        np.testing.assert_array_equal(display_colors(xyz,grey,'Gray'),grey)
        self.assertGreater(display_colors(xyz,grey,'Intensity')[0,1],display_colors(xyz,grey,'Intensity')[1,1])
        self.assertLess(display_colors(xyz,grey,'Height')[0,1],display_colors(xyz,grey,'Height')[1,1])
        self.assertEqual(display_colors(np.empty((0,3)),np.empty((0,4)),'Height').shape,(0,4))
    def test_cleared_cloud_keeps_per_point_colors(self):
        view=CloudView();view.set_cloud(np.zeros((2,3),np.float32),np.ones((2,4),np.float32));view.clear_cloud()
        self.assertEqual(np.shape(view.scatter.pos),(0,3));self.assertEqual(np.shape(view.scatter.color),(0,4))

class CloudViewSelectionTests(unittest.TestCase):
    def make(self,selectable=True):
        view=CloudView(selectable=selectable);view.resize(320,240);view.show();self.addCleanup(view.close);app.processEvents();selected=[];removed=[];view.rectangle_selected.connect(selected.append);view.rectangle_removed.connect(removed.append)
        return view,selected,removed
    def move(self,view,pos,modifiers,button=QtCore.Qt.LeftButton):
        app.sendEvent(view,QtGui.QMouseEvent(QtCore.QEvent.MouseMove,QtCore.QPointF(pos),QtCore.Qt.NoButton,button,modifiers));app.processEvents()
    def drag(self,view,press_modifiers,release_modifiers=None):
        start=QtCore.QPoint(40,40);end=QtCore.QPoint(160,130);QtTest.QTest.mousePress(view,QtCore.Qt.LeftButton,press_modifiers,start);self.move(view,end,press_modifiers);QtTest.QTest.mouseRelease(view,QtCore.Qt.LeftButton,press_modifiers if release_modifiers is None else release_modifiers,end);app.processEvents();return QtCore.QRect(start,end).normalized()
    def test_shift_drag_emits_selected_and_plain_drag_emits_nothing(self):
        view,selected,removed=self.make();rect=self.drag(view,QtCore.Qt.ShiftModifier);self.assertEqual(len(selected),1);self.assertEqual(selected[0],rect);self.assertEqual(removed,[])
        selected.clear();rect=self.drag(view,QtCore.Qt.NoModifier);self.assertEqual(selected,[]);self.assertEqual(removed,[])
    def test_ctrl_shift_drag_emits_removed_with_a_red_box_and_uses_press_modifiers(self):
        view,selected,removed=self.make();QtTest.QTest.mousePress(view,QtCore.Qt.LeftButton,QtCore.Qt.ShiftModifier|QtCore.Qt.ControlModifier,QtCore.QPoint(40,40));self.assertTrue(view.rubber.isVisible());self.assertTrue(view.rubber.removing)
        self.move(view,QtCore.QPoint(160,130),QtCore.Qt.ShiftModifier|QtCore.Qt.ControlModifier);image=view.rubber.grab().toImage();red=any(image.pixelColor(x,y).red()>image.pixelColor(x,y).green()+40 and image.pixelColor(x,y).red()>image.pixelColor(x,y).blue()+40 for x in range(image.width()) for y in range(image.height()))
        self.assertTrue(red);QtTest.QTest.mouseRelease(view,QtCore.Qt.LeftButton,QtCore.Qt.NoModifier,QtCore.QPoint(160,130));app.processEvents();self.assertEqual(len(removed),1);self.assertEqual(selected,[]);self.assertFalse(view.rubber.isVisible())
    def test_non_selectable_view_emits_nothing(self):
        view,selected,removed=self.make(False);self.drag(view,QtCore.Qt.ShiftModifier|QtCore.Qt.ControlModifier);self.assertEqual(selected,[]);self.assertEqual(removed,[]);self.assertFalse(view.rubber.isVisible())
