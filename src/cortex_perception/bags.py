"""Read-only access to rosbag2 sources; ROS imports are deferred until used."""
from dataclasses import dataclass
from pathlib import Path
import cv2
import numpy as np
from .timeline import BagInfo, Timeline

@dataclass
class TimedMessage:
    record_ns: int
    header_ns: int | None
    message: object
    source: str


def select_pair(images,clouds,cursor_ns,max_skew_ns):
    cloud=min(clouds,key=lambda m:abs(m.record_ns-cursor_ns),default=None)
    if cloud is None:
        return min(images,key=lambda m:abs(m.record_ns-cursor_ns),default=None),None
    usable=[m for m in images if m.header_ns is not None]
    if cloud.header_ns is None or not usable:return None,cloud
    image=min(usable,key=lambda m:abs(m.header_ns-cloud.header_ns))
    return (image if abs(image.header_ns-cloud.header_ns)<=max_skew_ns else None),cloud


def inspect_bag(path):
    import rosbag2_py
    path=Path(path).resolve()
    if not path.exists():raise FileNotFoundError(path)
    if path.is_file() and path.suffix!='.mcap':raise ValueError('Choose an MCAP file or rosbag2 directory')
    storage='mcap' if path.is_file() else ''
    meta=rosbag2_py.Info().read_metadata(str(path),storage)
    start=meta.starting_time.nanoseconds;duration=meta.duration.nanoseconds
    topics={t.topic_metadata.name:t.topic_metadata.type for t in meta.topics_with_message_count if t.message_count>0}
    return BagInfo(str(path),start,start+duration,topics)


def stamp(message):
    if not hasattr(message,'header'):return None
    value=message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
    return value if value else None


def read_window(timeline,cursor_ns,image_topic,cloud_topic,window_ns=350_000_000,max_skew_ns=50_000_000):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CompressedImage, Image, PointCloud2
    kinds={'sensor_msgs/msg/CompressedImage':CompressedImage,'sensor_msgs/msg/Image':Image,'sensor_msgs/msg/PointCloud2':PointCloud2}
    images=[];clouds=[]
    if not timeline.overlapping(cursor_ns):return None,None
    for bag in timeline.overlapping(cursor_ns,window_ns):
        topics=[x for x in (image_topic,cloud_topic) if x and x in bag.topics and bag.topics[x] in kinds]
        if not topics:continue
        reader=rosbag2_py.SequentialReader()
        reader.open(rosbag2_py.StorageOptions(uri=bag.path,storage_id='mcap' if Path(bag.path).is_file() else ''),rosbag2_py.ConverterOptions('cdr','cdr'))
        reader.set_filter(rosbag2_py.StorageFilter(topics=topics));reader.seek(max(bag.start_ns,cursor_ns-window_ns))
        while reader.has_next():
            topic,data,record_ns=reader.read_next()
            if record_ns>cursor_ns+window_ns:break
            m=deserialize_message(data,kinds[bag.topics[topic]]);record=TimedMessage(record_ns,stamp(m),m,bag.path)
            if topic==image_topic:images.append(record)
            if topic==cloud_topic:clouds.append(record)
    return select_pair(images,clouds,cursor_ns,max_skew_ns)


def decode_image(message):
    if hasattr(message,'format'):
        image=cv2.imdecode(np.frombuffer(message.data,np.uint8),cv2.IMREAD_COLOR)
        if image is None:raise ValueError('Unable to decode compressed image')
        return image
    encoding=message.encoding.lower(); specs={'bgr8':(3,None),'rgb8':(3,cv2.COLOR_RGB2BGR),'mono8':(1,cv2.COLOR_GRAY2BGR),'bgra8':(4,cv2.COLOR_BGRA2BGR),'rgba8':(4,cv2.COLOR_RGBA2BGR)}
    if encoding not in specs:raise ValueError('Unsupported raw image encoding: '+message.encoding)
    channels,conversion=specs[encoding];h=message.height;w=message.width;raw=np.frombuffer(message.data,np.uint8).reshape(h,message.step)[:,:w*channels]
    image=raw.reshape(h,w,channels) if channels>1 else raw.reshape(h,w)
    return cv2.cvtColor(image,conversion) if conversion else image.copy()


def decode_cloud(message):
    from sensor_msgs_py import point_cloud2
    available={f.name for f in message.fields};fields=['x','y','z']+(['intensity'] if 'intensity' in available else [])
    raw=point_cloud2.read_points(message,field_names=fields,skip_nans=False);xyz=np.column_stack([raw[n] for n in ('x','y','z')]);finite=np.isfinite(xyz).all(axis=1);xyz=xyz[finite].astype(np.float32)
    values=np.asarray(raw['intensity'][finite],dtype=np.float32) if 'intensity' in fields else xyz[:,2]
    colors=np.ones((len(xyz),4),dtype=np.float32);good=np.isfinite(values)
    if good.any():
        lo,hi=np.percentile(values[good],[2,98]);v=np.zeros(len(values),np.float32);v[good]=np.clip((values[good]-lo)/max(hi-lo,1e-6),0,1);colors[:,:3]=(.15+.85*v)[:,None]
    return xyz,colors
