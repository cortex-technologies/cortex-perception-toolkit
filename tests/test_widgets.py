import unittest
from PyQt5 import QtCore,QtGui,QtWidgets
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
