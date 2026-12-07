"""Time ranges in bag-recording time, not sensor header time."""
from dataclasses import dataclass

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
