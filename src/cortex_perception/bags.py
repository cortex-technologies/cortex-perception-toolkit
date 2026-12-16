"""Read-only access to recorded ROS messages without a ROS installation."""
from collections import OrderedDict
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path
import threading
import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore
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


def open_bag(path):
    return AnyReader([Path(path)], default_typestore=get_typestore(Stores.ROS2_JAZZY))


# Opening a recording costs far more than reading one window from it, so browsing keeps a few readers open.
CLOUD_REACH_NS=80_000_000
_readers=OrderedDict();_readers_lock=threading.Lock();MAX_OPEN_READERS=4


@contextmanager
def shared_reader(path):
    """Exclusive use of a cached reader; reopened if the recording changed on disk."""
    path=Path(path)
    with _readers_lock:
        key=str(path);signature=path.stat().st_mtime_ns;entry=_readers.pop(key,None)
        if entry and entry[0]!=signature:entry[1].close();entry=None
        if entry is None:
            reader=open_bag(path);reader.open();entry=(signature,reader)
        _readers[key]=entry
        while len(_readers)>MAX_OPEN_READERS:_readers.popitem(last=False)[1][1].close()
        try:yield entry[1]
        except Exception:
            _readers.pop(key,None);entry[1].close();raise


def close_readers():
    """Release cached file handles, for example so a drive can be unmounted."""
    with _readers_lock:
        while _readers:_readers.popitem()[1][1].close()


def inspect_bag(path):
    path=Path(path).resolve()
    if not path.exists():raise FileNotFoundError(path)
    if path.is_file() and path.suffix.lower() not in ('.mcap','.db3'):raise ValueError('Choose an MCAP file or rosbag2 directory')
    with open_bag(path) as reader:
        topics={connection.topic:connection.msgtype for connection in reader.connections if connection.msgcount>0}
        return BagInfo(str(path),reader.start_time,max(reader.start_time,reader.end_time-1),topics)


def iter_bag_messages(path,topics,start=None,stop=None):
    """Yield deserialized messages in record-time order; stop is exclusive."""
    with open_bag(path) as reader:
        connections=[c for c in reader.connections if c.topic in topics]
        if not connections:return
        for connection,timestamp,data in reader.messages(connections=connections,start=start,stop=stop):
            yield connection.topic,timestamp,reader.deserialize(data,connection.msgtype)


def stamp(message):
    if not hasattr(message,'header'):return None
    value=message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
    return value if value else None


def read_window(timeline,cursor_ns,image_topic,cloud_topic,window_ns=350_000_000,max_skew_ns=50_000_000):
    kinds={'sensor_msgs/msg/CompressedImage','sensor_msgs/msg/Image','sensor_msgs/msg/PointCloud2'}
    images=[];clouds=[]
    if hasattr(timeline,'resolve'):
        bag,cursor_ns=timeline.resolve(cursor_ns);timeline=Timeline([bag])
    if not timeline.overlapping(cursor_ns):return None,None
    for bag in timeline.overlapping(cursor_ns,window_ns):
        if not any(bag.topics.get(t) in kinds for t in (image_topic,cloud_topic)):continue
        with shared_reader(bag.path) as reader:
            def messages(topic,reach):
                connections=[c for c in reader.connections if c.topic==topic and c.msgtype in kinds]
                return reader.messages(connections=connections,start=max(bag.start_ns,cursor_ns-reach),stop=cursor_ns+reach+1) if connections else ()
            # Clouds are several MB each: look close to the cursor first, and deserialize only the nearest one.
            for reach in sorted({min(CLOUD_REACH_NS,window_ns),window_ns}):
                nearest=min(messages(cloud_topic,reach),key=lambda m:abs(m[1]-cursor_ns),default=None)
                if nearest:
                    connection,record_ns,data=nearest;message=reader.deserialize(data,connection.msgtype);clouds.append(TimedMessage(record_ns,stamp(message),message,bag.path));break
            for connection,record_ns,data in messages(image_topic,window_ns):
                message=reader.deserialize(data,connection.msgtype);images.append(TimedMessage(record_ns,stamp(message),message,bag.path))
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


def _cloud_array(message,names):
    types={1:'i1',2:'u1',3:'i2',4:'u2',5:'i4',6:'u4',7:'f4',8:'f8'}
    fields={f.name:f for f in message.fields}
    if not all(name in fields for name in ('x','y','z')):raise ValueError('Point cloud must contain XYZ fields')
    endian='>' if message.is_bigendian else '<';formats=[];offsets=[]
    for name in names:
        field=fields[name]
        if field.datatype not in types or field.count != 1:raise ValueError(f'Unsupported point field {name}')
        dtype=np.dtype(endian+types[field.datatype]);offset=int(field.offset)
        if offset<0 or offset+dtype.itemsize>message.point_step:raise ValueError(f'Invalid point field offset for {name}')
        formats.append(dtype);offsets.append(offset)
    if message.row_step < message.width*message.point_step:raise ValueError('Invalid point cloud row stride')
    if len(message.data)<message.row_step*message.height:raise ValueError('Point cloud data is truncated')
    dtype=np.dtype({'names':names,'formats':formats,'offsets':offsets,'itemsize':message.point_step})
    return np.ndarray((message.height,message.width),dtype=dtype,buffer=message.data,strides=(message.row_step,message.point_step)),fields


def decode_cloud(message):
    fields={f.name for f in message.fields};names=['x','y','z']+(['intensity'] if 'intensity' in fields else [])
    raw,_=_cloud_array(message,names)
    xyz=np.column_stack([raw[n].ravel() for n in ('x','y','z')]);finite=np.isfinite(xyz).all(axis=1);xyz=xyz[finite].astype(np.float32)
    values=np.asarray(raw['intensity'].ravel()[finite],dtype=np.float32) if 'intensity' in fields else xyz[:,2]
    colors=np.ones((len(xyz),4),dtype=np.float32);good=np.isfinite(values)
    if good.any():
        lo,hi=np.percentile(values[good],[2,98]);v=np.zeros(len(values),np.float32);v[good]=np.clip((values[good]-lo)/max(hi-lo,1e-6),0,1);colors[:,:3]=(.15+.85*v)[:,None]
    return xyz,colors


def decode_rings(message):
    if not any(f.name=='ring' for f in message.fields):return None
    raw,_=_cloud_array(message,['x','y','z','ring'])
    xyz=np.column_stack([raw[n].ravel() for n in ('x','y','z')]);finite=np.isfinite(xyz).all(axis=1)
    return raw['ring'].ravel()[finite].astype(int)
