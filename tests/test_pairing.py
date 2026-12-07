import unittest
from cortex_perception.bags import TimedMessage, select_pair

class PairingTests(unittest.TestCase):
    def test_anchors_to_cloud_and_uses_closest_image_header(self):
        clouds=[TimedMessage(100,1000,'cloud-a','a'),TimedMessage(200,2000,'cloud-b','a')]
        images=[TimedMessage(101,1030,'late','a'),TimedMessage(90,990,'near','a')]
        image,cloud=select_pair(images,clouds,100,80)
        self.assertEqual(cloud.message,'cloud-a');self.assertEqual(image.message,'near')
    def test_does_not_guess_when_timestamps_too_far(self):
        images=[TimedMessage(101,1300,'image','a')]; clouds=[TimedMessage(100,1000,'cloud','a')]
        image,cloud=select_pair(images,clouds,100,50)
        self.assertIsNone(image);self.assertIsNotNone(cloud)
    def test_missing_headers_never_claim_pair(self):
        image,cloud=select_pair([TimedMessage(100,None,'image','a')],[TimedMessage(100,100,'cloud','a')],100,50)
        self.assertIsNone(image)

class GapTests(unittest.TestCase):
    def test_timeline_gap_returns_no_sensor_frames(self):
        from cortex_perception.bags import read_window
        from cortex_perception.timeline import BagInfo, Timeline
        timeline=Timeline([BagInfo('/a',0,100,{}),BagInfo('/b',300,400,{})])
        self.assertEqual(read_window(timeline,200,'/image','/cloud',window_ns=1), (None,None))
