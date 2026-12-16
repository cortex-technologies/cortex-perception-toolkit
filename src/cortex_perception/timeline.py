"""Time ranges in bag-recording time, not sensor header time."""
from dataclasses import dataclass

IMAGE_TYPES=('sensor_msgs/msg/Image','sensor_msgs/msg/CompressedImage')
CLOUD_TYPES=('sensor_msgs/msg/PointCloud2',)

def topics_of(bags,types):
    return sorted({name for bag in bags for name,typ in bag.topics.items() if typ in types})

@dataclass(frozen=True)
class BagInfo:
    path: str
    start_ns: int
    end_ns: int
    topics: dict

class Timeline:
    def __init__(self,bags):
        self.bags=sorted(bags,key=lambda x:(x.start_ns,x.path))
        self.gaps=[];end=None
        for bag in self.bags:
            if end is not None and bag.start_ns>end:self.gaps.append((end,bag.start_ns))
            end=max(end,bag.end_ns) if end is not None else bag.end_ns
    def overlapping(self,time_ns,window_ns=0):
        return [x for x in self.bags if x.start_ns<=time_ns+window_ns and x.end_ns>=time_ns-window_ns]
    @property
    def start_ns(self):return self.bags[0].start_ns
    @property
    def end_ns(self):return max(b.end_ns for b in self.bags)

class SequenceTimeline:
    """User-arranged concatenation; original source timestamps are never changed."""
    def __init__(self,bags):
        self.bags=list(bags);self.starts=[];position=0
        for bag in self.bags:
            self.starts.append(position);position+=max(1,bag.end_ns-bag.start_ns)
        self.start_ns=0;self.end_ns=position;self.gaps=[]
    def resolve(self,position):
        import bisect
        if not self.bags:raise ValueError('No bags in sequence')
        position=max(0,min(position,self.end_ns));index=max(0,min(len(self.bags)-1,bisect.bisect_right(self.starts,position)-1));bag=self.bags[index]
        return bag,min(bag.end_ns,bag.start_ns+position-self.starts[index])
    def position_of(self,path,record_ns=None):
        for index,bag in enumerate(self.bags):
            if bag.path==path:return self.starts[index]+max(0,min(bag.end_ns-bag.start_ns,(record_ns if record_ns is not None else bag.start_ns)-bag.start_ns))
        raise ValueError('Recording not in project')
    def overlapping(self,position,window_ns=0):
        if not self.bags or position<0 or position>self.end_ns:return []
        return [self.resolve(position)[0]]
