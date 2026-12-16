"""Small, non-destructive indexes of timestamp-matched bag messages."""
import json
from pathlib import Path
from .bags import read_window
from .lidar_camera import save_json


def sample_pairs(timeline, camera, cloud, interval_s, max_skew_ns, directory, progress=lambda text: None):
    if interval_s <= 0 or max_skew_ns <= 0:raise ValueError('Sampling interval and maximum skew must be positive')
    step=max(1,round(interval_s*1e9));pairs=[];seen=set();position=0
    while position<=timeline.end_ns:
        bag,record_ns=timeline.resolve(position)
        image,pointcloud=read_window(timeline,position,camera,cloud,max_skew_ns=max_skew_ns)
        if image is not None and pointcloud is not None:
            key=(image.source,image.record_ns,pointcloud.source,pointcloud.record_ns)
            if key not in seen:
                seen.add(key);pairs.append({'sample_source':bag.path,'sample_record_ns':record_ns,'image_source':image.source,'image_record_ns':image.record_ns,'image_header_ns':image.header_ns,'cloud_source':pointcloud.source,'cloud_record_ns':pointcloud.record_ns,'cloud_header_ns':pointcloud.header_ns})
        progress(f'Sampling: {position/1e9:.1f} / {timeline.end_ns/1e9:.1f} s · {len(pairs)} pairs')
        position+=step
    if not pairs:raise ValueError('No matched pairs found; check topics, header timestamps and skew tolerance')
    manifest={'version':1,'camera_topic':camera,'cloud_topic':cloud,'interval_s':interval_s,'max_skew_ns':max_skew_ns,'pairs':pairs}
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=False)
    save_json(directory/'manifest.json',manifest)
    return manifest


def load_pairs(directory):
    manifest=json.loads((Path(directory)/'manifest.json').read_text())
    if manifest.get('version')!=1 or not isinstance(manifest.get('pairs'),list) or not manifest['pairs'] or not manifest.get('camera_topic') or not manifest.get('cloud_topic'):raise ValueError('Invalid camera–LiDAR dataset')
    for pair in manifest['pairs']:
        if not all(key in pair for key in ('sample_source','sample_record_ns','image_source','image_record_ns','cloud_source','cloud_record_ns')):raise ValueError('Invalid pair reference')
    return manifest
