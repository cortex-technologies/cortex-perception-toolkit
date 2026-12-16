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
