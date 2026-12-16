import unittest
from types import SimpleNamespace
import numpy as np
from cortex_perception.bags import decode_cloud, decode_rings

class RosFreeCloudTests(unittest.TestCase):
    def test_organized_big_endian_cloud_with_row_padding(self):
        fields=[SimpleNamespace(name=n,offset=o,datatype=7,count=1) for n,o in [('x',0),('y',4),('z',8),('intensity',12)]]
        data=bytearray(40)
        for offset,xyz in [(0,(1,2,3,4)),(20,(5,6,7,8))]:
            data[offset:offset+16]=np.asarray(xyz,dtype='>f4').tobytes()
        cloud=SimpleNamespace(fields=fields,width=1,height=2,point_step=16,row_step=20,is_bigendian=True,data=data)
        xyz,colors=decode_cloud(cloud)
        np.testing.assert_allclose(xyz,[[1,2,3],[5,6,7]])
        self.assertEqual(colors.shape,(2,4));self.assertGreater(colors[1,0],colors[0,0])

    def test_nonfinite_xyz_are_discarded_and_missing_fields_fail(self):
        fields=[SimpleNamespace(name=n,offset=o,datatype=7,count=1) for n,o in [('x',0),('y',4),('z',8)]]
        data=np.asarray([[1,2,3],[float('nan'),2,3]],dtype='<f4').tobytes()
        cloud=SimpleNamespace(fields=fields,width=2,height=1,point_step=12,row_step=24,is_bigendian=False,data=data)
        xyz,_=decode_cloud(cloud);self.assertEqual(len(xyz),1)
        cloud.fields=fields[:2]
        with self.assertRaisesRegex(ValueError,'xyz|XYZ'):decode_cloud(cloud)

    def test_rings_follow_the_same_finite_mask_stride_and_endianness(self):
        fields=[SimpleNamespace(name=n,offset=o,datatype=t,count=1) for n,o,t in [('x',0,7),('y',4,7),('z',8,7),('ring',12,4)]]
        raw=[(1,2,3,7),(float('nan'),2,3,9),(5,6,7,11)];data=bytearray(60)
        for index,(x,y,z,ring) in enumerate(raw):
            base=index*20
            for offset,value,dtype in ((0,x,'>f4'),(4,y,'>f4'),(8,z,'>f4'),(12,ring,'>u2')):
                buffer=np.asarray(value,dtype=dtype).tobytes();data[base+offset:base+offset+len(buffer)]=buffer
        cloud=SimpleNamespace(fields=fields,width=1,height=3,point_step=16,row_step=20,is_bigendian=True,data=data)
        xyz,colors=decode_cloud(cloud);rings=decode_rings(cloud)
        np.testing.assert_allclose(xyz,[[1,2,3],[5,6,7]])
        np.testing.assert_array_equal(rings,[7,11]);self.assertEqual(len(rings),len(xyz));self.assertTrue(np.issubdtype(rings.dtype,np.integer))
        cloud.fields=fields[:3]
        self.assertIsNone(decode_rings(cloud))

    def test_reads_mcap_and_rosbag_directory_without_ros(self):
        import tempfile
        from pathlib import Path
        from rosbags.rosbag2 import Writer,StoragePlugin
        from rosbags.typesys import get_typestore,Stores
        from cortex_perception.bags import inspect_bag,read_window,decode_image
        from cortex_perception.timeline import SequenceTimeline
        ts=get_typestore(Stores.ROS2_JAZZY);types=ts.types
        stamp=types['builtin_interfaces/msg/Time'](1,0);header=types['std_msgs/msg/Header'](stamp,'sensor')
        image=types['sensor_msgs/msg/Image'](header,1,1,'rgb8',0,3,np.array([255,0,0],dtype=np.uint8))
        fields=[types['sensor_msgs/msg/PointField'](name,offset,7,1) for name,offset in [('x',0),('y',4),('z',8)]]
        data=np.frombuffer(np.array([1,2,3],dtype='<f4').tobytes(),dtype=np.uint8)
        cloud=types['sensor_msgs/msg/PointCloud2'](header,1,1,fields,False,12,12,data,True)
        with tempfile.TemporaryDirectory() as directory:
            bag=Path(directory)/'bag'
            with Writer(bag,version=9,storage_plugin=StoragePlugin.MCAP) as writer:
                i=writer.add_connection('/camera','sensor_msgs/msg/Image',typestore=ts);c=writer.add_connection('/cloud','sensor_msgs/msg/PointCloud2',typestore=ts)
                writer.write(i,1000000000,ts.serialize_cdr(image,i.msgtype));writer.write(c,1000000001,ts.serialize_cdr(cloud,c.msgtype))
            for source in (bag,next(bag.glob('*.mcap'))):
                info=inspect_bag(source);im,pc=read_window(SequenceTimeline([info]),0,'/camera','/cloud')
                self.assertIsNotNone(im);self.assertIsNotNone(pc)
                np.testing.assert_array_equal(decode_image(im.message),[[[0,0,255]]]);np.testing.assert_array_equal(decode_cloud(pc.message)[0],[[1,2,3]])

class SharedReaderTests(unittest.TestCase):
    def test_reader_is_reused_evicted_and_dropped_after_errors(self):
        import tempfile
        from pathlib import Path
        from unittest.mock import MagicMock,patch
        from cortex_perception import bags
        bags.close_readers();self.addCleanup(bags.close_readers)
        with tempfile.TemporaryDirectory() as d,patch.object(bags,'open_bag',side_effect=lambda p:MagicMock(path=str(p))) as opened:
            paths=[Path(d)/str(i) for i in range(bags.MAX_OPEN_READERS+1)]
            for p in paths:p.touch()
            with bags.shared_reader(paths[0]) as first:pass
            with bags.shared_reader(paths[0]) as again:self.assertIs(first,again)
            with self.assertRaises(RuntimeError):
                with bags.shared_reader(paths[0]):raise RuntimeError
            first.close.assert_called_once()
            for p in paths:
                with bags.shared_reader(p):pass
            self.assertEqual(len(bags._readers),bags.MAX_OPEN_READERS);self.assertEqual(opened.call_count,len(paths)+1)
