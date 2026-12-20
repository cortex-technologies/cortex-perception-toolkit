import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from PyQt5 import QtCore,QtGui,QtWidgets,QtTest
from cortex_perception.app import Window
from cortex_perception.widgets import BoardFields,ImageView,to_qimage

if QtWidgets.QApplication.instance() is None:QtCore.QCoreApplication.setAttribute(QtCore.Qt.AA_ShareOpenGLContexts)
app=QtWidgets.QApplication.instance() or QtWidgets.QApplication([])

class ImageViewTests(unittest.TestCase):
    def test_keeps_source_and_rescales_on_resize(self):
        view=ImageView('No image');view.show();self.addCleanup(view.close)
        view.resize(320,240);app.processEvents()
        image=QtGui.QImage(800,600,QtGui.QImage.Format_RGB888);image.fill(QtGui.QColor('red'))
        view.set_image(image)
        self.assertIs(view.image,image);self.assertFalse(view.pixmap().isNull())
        first=view.pixmap().size();view.resize(160,120);app.processEvents()
        self.assertFalse(view.pixmap().isNull());self.assertNotEqual(view.pixmap().size(),first)
        dpr=view.devicePixelRatioF()
        self.assertLessEqual(view.pixmap().width(),round(view.width()*dpr))
        self.assertLessEqual(view.pixmap().height(),round(view.height()*dpr))
        self.assertEqual(view.pixmap().devicePixelRatio(),dpr)
    def test_set_message_drops_stored_image(self):
        view=ImageView('No image');image=QtGui.QImage(8,8,QtGui.QImage.Format_RGB888);image.fill(QtGui.QColor('blue'))
        view.set_image(image);view.set_message('Image unavailable')
        self.assertIsNone(view.image);self.assertEqual(view.text(),'Image unavailable');self.assertTrue(view.pixmap() is None or view.pixmap().isNull())
    def test_to_qimage_copies_bgr(self):
        import numpy as np
        bgr=np.zeros((4,5,3),dtype=np.uint8);bgr[:,:,2]=255
        qimage=to_qimage(bgr);self.assertEqual((qimage.width(),qimage.height()),(5,4));self.assertEqual(qimage.pixelColor(0,0).red(),255)

class BoardFieldsTests(unittest.TestCase):
    def test_board_round_trips_for_both_kinds(self):
        fields=BoardFields()
        for board in ({'kind':'checkerboard','columns':9,'rows':6,'square_m':.04,'marker_m':.015,'dictionary':'DICT_6X6_250'},
                      {'kind':'charuco','columns':11,'rows':8,'square_m':.05,'marker_m':.02,'dictionary':'DICT_5X5_100'}):
            fields.set_board(board);self.assertEqual(fields.board().to_dict(),board)
            self.assertEqual(fields.marker.isEnabled(),board['kind']=='charuco');self.assertEqual(fields.dictionary.isEnabled(),board['kind']=='charuco')
    def test_set_board_emits_changed_once(self):
        fields=BoardFields();calls=[];fields.changed.connect(lambda:calls.append(1))
        fields.set_board({'kind':'charuco','columns':10,'rows':7,'square_m':.04,'marker_m':.015,'dictionary':'DICT_6X6_250'})
        self.assertEqual(len(calls),1)
    def test_fields_lists_labels_and_widgets(self):
        fields=BoardFields();items=fields.fields()
        self.assertEqual([label for label,_ in items],['Target','Columns','Rows','Square','Marker','Dictionary'])
        self.assertEqual([widget for _,widget in items],[fields.kind,fields.cols,fields.rows,fields.square,fields.marker,fields.dictionary])

class ResetButtonTests(unittest.TestCase):
    def test_appears_only_when_changed_and_restores_default(self):
        from cortex_perception.widgets import ResetButton
        spin=QtWidgets.QDoubleSpinBox();spin.setDecimals(3);spin.setSuffix(' m');spin.setValue(.025);button=ResetButton(spin,.025)
        self.assertTrue(button.isHidden());spin.setValue(.1);self.assertFalse(button.isHidden());self.assertEqual(button.toolTip(),'Reset to 0.025 m')
        spin.setEnabled(False);self.assertTrue(button.isHidden());spin.setEnabled(True);self.assertFalse(button.isHidden())
        button.click();self.assertAlmostEqual(spin.value(),.025);self.assertTrue(button.isHidden())
        combo=QtWidgets.QComboBox();combo.addItems(['a','b']);unknown=ResetButton(combo,'gone');combo.setCurrentText('b');self.assertTrue(unknown.isHidden())
        for widget in (spin,combo,button,unknown):widget.close()
    def test_board_counts_reset_to_the_selected_target(self):
        from cortex_perception.widgets import Inspector
        boards=BoardFields();inspector=Inspector()
        for (label,widget),default in zip(boards.fields(),boards.defaults()):inspector.field(label,widget,default)
        boards.changed.connect(inspector.sync_resets);kind,cols=inspector.resets[:2]
        boards.kind.setCurrentText('charuco');self.assertFalse(kind.isHidden());self.assertTrue(cols.isHidden())
        boards.cols.setValue(9);self.assertFalse(cols.isHidden());cols.click();self.assertEqual(boards.cols.value(),10)
        boards.cols.setValue(9);boards.kind.setCurrentText('checkerboard');self.assertEqual(boards.cols.value(),9);self.assertTrue(cols.isHidden());inspector.close()

class ImageViewZoomTests(unittest.TestCase):
    def make_view(self,width=320,height=240,image_width=400,image_height=300):
        view=ImageView('No image');view.resize(width,height);view.show();self.addCleanup(view.close);app.processEvents()
        image=QtGui.QImage(image_width,image_height,QtGui.QImage.Format_RGB888);image.fill(QtGui.QColor('black'));view.set_image(image);app.processEvents()
        return view,image
    def wheel(self,view,pos,delta):
        event=QtGui.QWheelEvent(QtCore.QPointF(pos),QtCore.QPointF(view.mapToGlobal(pos)),QtCore.QPoint(0,0),QtCore.QPoint(0,delta),QtCore.Qt.NoButton,QtCore.Qt.NoModifier,QtCore.Qt.NoScrollPhase,False)
        app.sendEvent(view,event);app.processEvents()
    def move(self,view,pos,button):
        app.sendEvent(view,QtGui.QMouseEvent(QtCore.QEvent.MouseMove,QtCore.QPointF(pos),QtCore.Qt.NoButton,button,QtCore.Qt.NoModifier));app.processEvents()
    def test_zoom_keeps_point_under_cursor_and_clamps(self):
        view,_=self.make_view();pos=QtCore.QPoint(210,130);before=view.image_point(QtCore.QPointF(pos));self.wheel(view,pos,120);after=view.image_point(QtCore.QPointF(pos))
        self.assertAlmostEqual(view.zoom,1.25);self.assertLessEqual(abs(after.x()-before.x()),1);self.assertLessEqual(abs(after.y()-before.y()),1)
        view.zoom_at(view.max_zoom()*2,QtCore.QPointF(160,120));self.assertAlmostEqual(view.zoom,view.max_zoom());view.reset_view();self.wheel(view,pos,-120);self.assertEqual(view.zoom,1.0)
    def test_pan_follows_cursor_and_stops_at_edges(self):
        view,_=self.make_view(400,300,400,300);centre=QtCore.QPointF(200,150);view.zoom_at(2,centre);before=view.center
        QtTest.QTest.mousePress(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(200,150));self.move(view,QtCore.QPoint(240,170),QtCore.Qt.LeftButton);QtTest.QTest.mouseRelease(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(240,170))
        self.assertAlmostEqual(view.center.x(),before.x()-20,delta=1);self.assertAlmostEqual(view.center.y(),before.y()-10,delta=1)
        view.center=QtCore.QPointF(0,0);view.refresh_pixmap();QtTest.QTest.mousePress(view,QtCore.Qt.MiddleButton,pos=QtCore.QPoint(10,150));self.move(view,QtCore.QPoint(390,150),QtCore.Qt.MiddleButton);QtTest.QTest.mouseRelease(view,QtCore.Qt.MiddleButton,pos=QtCore.QPoint(390,150));self.assertAlmostEqual(view.visible_source().left(),0)
        view.center=QtCore.QPointF(400,300);view.refresh_pixmap();QtTest.QTest.mousePress(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(390,150));self.move(view,QtCore.QPoint(10,150),QtCore.Qt.LeftButton);QtTest.QTest.mouseRelease(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(10,150));self.assertAlmostEqual(view.visible_source().right(),400)
    def test_same_size_image_keeps_view_and_different_size_resets(self):
        view,_=self.make_view();view.zoom_at(2,QtCore.QPointF(160,120));view.center=QtCore.QPointF(250,170);view.refresh_pixmap();zoom=view.zoom;centre=QtCore.QPointF(view.center)
        view.set_image(QtGui.QImage(400,300,QtGui.QImage.Format_RGB888));app.processEvents();self.assertAlmostEqual(view.zoom,zoom);self.assertAlmostEqual(view.center.x(),centre.x());self.assertAlmostEqual(view.center.y(),centre.y())
        view.set_message('A gap');self.assertAlmostEqual(view.zoom,zoom);self.assertAlmostEqual(view.center.x(),centre.x());view.set_image(QtGui.QImage(400,300,QtGui.QImage.Format_RGB888));app.processEvents();self.assertAlmostEqual(view.zoom,zoom)
        view.set_image(QtGui.QImage(300,300,QtGui.QImage.Format_RGB888));app.processEvents();self.assertEqual(view.zoom,1.0);self.assertIsNone(view.center)
    def test_double_click_and_fit_button_reset(self):
        view,_=self.make_view();view.zoom_at(2,QtCore.QPointF(160,120));QtTest.QTest.mouseDClick(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(100,100));app.processEvents();self.assertEqual(view.zoom,1.0);self.assertIsNone(view.center)
        view.zoom_at(2,QtCore.QPointF(160,120));self.assertTrue(view.zoom_fit.isEnabled());QtTest.QTest.mouseClick(view.zoom_fit,QtCore.Qt.LeftButton);app.processEvents();self.assertEqual(view.zoom,1.0);self.assertIsNone(view.center)
    def test_buttons_visibility_enablement_and_wheel_without_image(self):
        view=ImageView('No image');view.resize(320,240);view.show();self.addCleanup(view.close);app.processEvents()
        for button in (view.zoom_out,view.zoom_fit,view.zoom_in):self.assertTrue(button.isHidden())
        self.wheel(view,QtCore.QPoint(20,20),120);self.assertEqual(view.zoom,1.0)
        view.set_image(QtGui.QImage(400,300,QtGui.QImage.Format_RGB888));app.processEvents()
        for button in (view.zoom_out,view.zoom_fit,view.zoom_in):self.assertFalse(button.isHidden())
        self.assertFalse(view.zoom_out.isEnabled());self.assertFalse(view.zoom_fit.isEnabled());self.assertTrue(view.zoom_in.isEnabled())
        QtTest.QTest.mouseClick(view.zoom_in,QtCore.Qt.LeftButton);app.processEvents();self.assertAlmostEqual(view.zoom,1.25);self.assertTrue(view.zoom_out.isEnabled());self.assertTrue(view.zoom_fit.isEnabled())
        view.zoom_at(view.max_zoom()*2,QtCore.QPointF(160,120));self.assertFalse(view.zoom_in.isEnabled());self.assertTrue(view.zoom_out.isEnabled())
    def test_zoomed_pixmap_fits_label_and_resize_keeps_view(self):
        view,_=self.make_view(320,240,800,600);view.zoom_at(3,QtCore.QPointF(160,120));pixmap=view.pixmap();dpr=view.devicePixelRatioF();self.assertLessEqual(pixmap.width(),round(view.width()*dpr));self.assertLessEqual(pixmap.height(),round(view.height()*dpr));centre=QtCore.QPointF(view.center)
        view.resize(500,400);app.processEvents();self.assertEqual(view.zoom,3.0);self.assertAlmostEqual(view.center.x(),centre.x(),delta=1);pixmap=view.pixmap();dpr=view.devicePixelRatioF();self.assertLessEqual(pixmap.width(),round(view.width()*dpr));self.assertLessEqual(pixmap.height(),round(view.height()*dpr))
    def test_rendered_block_is_at_label_centre(self):
        view,image=self.make_view(320,240,400,300)
        for x in range(290,311):
            for y in range(140,161):image.setPixelColor(x,y,QtGui.QColor('red'))
        view.set_image(image);view.zoom=4.0;view.center=QtCore.QPointF(300,150);view.refresh_pixmap();app.processEvents();rendered=view.pixmap().toImage();colour=rendered.pixelColor(rendered.width()//2,rendered.height()//2)
        self.assertGreater(colour.red(),200);self.assertLess(colour.green(),50);self.assertLess(colour.blue(),50)
    def test_loading_a_pair_keeps_the_view_and_project_reset_fits(self):
        with tempfile.TemporaryDirectory() as d:
            window=Window(settings=QtCore.QSettings(str(Path(d)/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(window.close);window.project_path=Path(d)/'pair.cortex.json';panel=window.lidar_camera_page
            panel.image.resize(320,240);panel.image.show();panel.image.set_image(QtGui.QImage(40,30,QtGui.QImage.Format_RGB888));app.processEvents()
            panel.image.zoom_at(2.0,QtCore.QPointF(160,120));QtTest.QTest.mousePress(panel.image,QtCore.Qt.LeftButton,pos=QtCore.QPoint(160,120));self.move(panel.image,QtCore.QPoint(200,140),QtCore.Qt.LeftButton);QtTest.QTest.mouseRelease(panel.image,QtCore.Qt.LeftButton,pos=QtCore.QPoint(200,140))
            zoom=panel.image.zoom;centre=QtCore.QPointF(panel.image.center)
            image=SimpleNamespace(source='a.mcap',record_ns=1,header_ns=1_000_000);cloud=SimpleNamespace(source='a.mcap',record_ns=2,header_ns=900_000);data=(image,cloud,np.zeros((30,40,3),np.uint8),(np.zeros((2,3),np.float32),np.ones((2,4),np.float32)),'/camera','/cloud')
            with patch.object(panel,'draw_cloud'),patch.object(panel,'refresh_track'):panel.loaded(data)
            self.assertAlmostEqual(panel.image.zoom,zoom);self.assertAlmostEqual(panel.image.center.x(),centre.x());self.assertAlmostEqual(panel.image.center.y(),centre.y())
            panel.image.set_message('No matched image')
            with patch.object(panel,'draw_cloud'),patch.object(panel,'refresh_track'):panel.loaded(data)
            self.assertAlmostEqual(panel.image.zoom,zoom);self.assertAlmostEqual(panel.image.center.x(),centre.x());self.assertAlmostEqual(panel.image.center.y(),centre.y())
            panel.reset();self.assertEqual(panel.image.zoom,1.0);self.assertIsNone(panel.image.center)
    def test_camera_frame_change_keeps_the_view_and_clear_fits(self):
        with tempfile.TemporaryDirectory() as d:
            window=Window(settings=QtCore.QSettings(str(Path(d)/'settings.ini'),QtCore.QSettings.IniFormat));self.addCleanup(window.close);panel=window.camera_page;directory=Path(d)/'cam';(directory/'images').mkdir(parents=True);panel.directory=directory
            for name,colour in (('0.png','red'),('1.png','green')):
                image=QtGui.QImage(40,30,QtGui.QImage.Format_RGB888);image.fill(QtGui.QColor(colour));image.save(str(directory/'images'/name))
            panel.manifest={'frames':[{'filename':'0.png','corners':[],'detected':False},{'filename':'1.png','corners':[],'detected':False}]}
            panel.labels[0].resize(320,240);panel.labels[0].show();panel.select(0);app.processEvents();panel.labels[0].zoom_at(2.0,QtCore.QPointF(160,120));QtTest.QTest.mousePress(panel.labels[0],QtCore.Qt.LeftButton,pos=QtCore.QPoint(160,120));self.move(panel.labels[0],QtCore.QPoint(200,140),QtCore.Qt.LeftButton);QtTest.QTest.mouseRelease(panel.labels[0],QtCore.Qt.LeftButton,pos=QtCore.QPoint(200,140))
            zoom=panel.labels[0].zoom;centre=QtCore.QPointF(panel.labels[0].center);panel.select(1);app.processEvents()
            self.assertAlmostEqual(panel.labels[0].zoom,zoom);self.assertAlmostEqual(panel.labels[0].center.x(),centre.x());self.assertAlmostEqual(panel.labels[0].center.y(),centre.y())
            panel.clear_dataset();self.assertEqual(panel.labels[0].zoom,1.0);self.assertIsNone(panel.labels[0].center)
    def test_cursor_anchor_holds_in_a_tall_view_and_zooms_back_to_fit(self):
        view,_=self.make_view(411,754,1280,720);points=[QtCore.QPoint(205,377),QtCore.QPoint(5,377),QtCore.QPoint(406,377),QtCore.QPoint(205,262),QtCore.QPoint(205,492),QtCore.QPoint(5,262)];view.reset_view();fit=QtCore.QRectF(view.visible_source())
        for point in points:
            view.reset_view()
            for _ in range(8):
                before=view.image_point(QtCore.QPointF(point));self.wheel(view,point,120);after=view.image_point(QtCore.QPointF(point));self.assertLessEqual(abs(after.x()-before.x()),.5);self.assertLessEqual(abs(after.y()-before.y()),.5)
            for _ in range(8):self.wheel(view,point,-120)
            self.assertEqual(view.zoom,1.0);source=view.visible_source();self.assertAlmostEqual(source.x(),fit.x());self.assertAlmostEqual(source.y(),fit.y());self.assertAlmostEqual(source.width(),fit.width());self.assertAlmostEqual(source.height(),fit.height())
    def test_wide_view_with_a_tall_image_never_makes_a_bar_wider_than_fit(self):
        view,_=self.make_view(800,300,400,800);view.reset_view();s0=min(view.width()/view.image.width(),view.height()/view.image.height());gx=(view.width()-view.image.width()*s0)/2;view.zoom_at(2.0,QtCore.QPointF(400,150));QtTest.QTest.mousePress(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(400,150));self.move(view,QtCore.QPoint(790,150),QtCore.Qt.LeftButton);QtTest.QTest.mouseRelease(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(790,150));s=s0*view.zoom;source=view.visible_source();self.assertGreaterEqual(source.left(),-gx/s-.001);self.assertLessEqual(max(0.0,-source.left())*s,gx+.001);self.assertEqual(view.pixmap().toImage().pixelColor(0,0).alpha(),0)
        view.center=QtCore.QPointF(400,400);view.refresh_pixmap();QtTest.QTest.mousePress(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(790,150));self.move(view,QtCore.QPoint(10,150),QtCore.Qt.LeftButton);QtTest.QTest.mouseRelease(view,QtCore.Qt.LeftButton,pos=QtCore.QPoint(10,150));source=view.visible_source();self.assertLessEqual(source.right(),view.image.width()+gx/s+.001);self.assertLessEqual(max(0.0,source.right()-view.image.width())*s,gx+.001)
