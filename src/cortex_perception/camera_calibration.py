"""Camera calibration datasets, target detection, and ROS intrinsics export."""
from dataclasses import asdict, dataclass
import hashlib
import json
import os
from pathlib import Path
import tempfile
import cv2
import numpy as np
import yaml

@dataclass
class Board:
    kind: str
    columns: int
    rows: int
    square_m: float
    marker_m: float
    dictionary: str = 'DICT_6X6_250'

    def __post_init__(self):
        if self.kind not in ('checkerboard', 'charuco') or min(self.columns, self.rows) < 2 or self.square_m <= 0:
            raise ValueError('Invalid board dimensions or square size')
        if self.kind == 'charuco' and (self.marker_m <= 0 or self.marker_m >= self.square_m or not hasattr(cv2.aruco, self.dictionary)):
            raise ValueError('ChArUco marker size must be smaller than the square and the dictionary must be valid')

    def to_dict(self): return asdict(self)
    def charuco(self):
        return cv2.aruco.CharucoBoard((self.columns, self.rows), self.square_m, self.marker_m, cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary)))


def analyze(image, board):
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    if board.kind == 'checkerboard':
        found, corners = cv2.findChessboardCorners(gray, (board.columns, board.rows), cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
        ids = None
        if found: cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, .001))
    else:
        corners, ids, _, _ = cv2.aruco.CharucoDetector(board.charuco()).detectBoard(gray)
        found = corners is not None and ids is not None and len(corners) >= 6
    if not found: return {'detected': False, 'corner_count': 0, 'corners': [], 'ids': [], 'hint': 'Board not detected; inspect blur, clipping, and target settings.'}
    points = corners.reshape(-1, 2); h, w = gray.shape
    x0, y0 = np.floor(points.min(axis=0)).astype(int); x1, y1 = np.ceil(points.max(axis=0)).astype(int)
    roi = gray[max(0,y0):min(h,y1+1), max(0,x0):min(w,x1+1)]
    sharpness = float(cv2.Laplacian(roi, cv2.CV_64F).var()) if roi.size else 0.
    coverage = float((x1-x0)*(y1-y0)/(w*h))
    return {'detected': True, 'corner_count': len(points), 'corners': points.tolist(), 'ids': [] if ids is None else ids.ravel().astype(int).tolist(), 'sharpness': sharpness, 'coverage': coverage, 'hint': 'Inspect focus, coverage and pose; detection alone does not guarantee quality.'}


def save_dataset(directory, manifest):
    directory = Path(directory); directory.mkdir(parents=True, exist_ok=True)
    tmp = directory / 'manifest.json.tmp'; tmp.write_text(json.dumps(manifest, indent=2)+'\n'); tmp.replace(directory/'manifest.json')

def load_dataset(directory): return json.loads((Path(directory)/'manifest.json').read_text())

def _write_atomic(path,text):
    path=Path(path);fd,tmp=tempfile.mkstemp(prefix='.cortex-',suffix='.tmp',dir=path.parent)
    try:
        with os.fdopen(fd,'w',encoding='utf8') as f:f.write(text)
        os.replace(tmp,path)
    finally:
        if os.path.exists(tmp):os.unlink(tmp)


def sample_bags(bags, topic, board, interval, directory, progress=lambda text: None):
    from .bags import decode_image, iter_bag_messages
    directory = Path(directory); directory.mkdir(parents=True, exist_ok=False); (directory/'images').mkdir()
    manifest = {'board': board.to_dict(), 'topic': topic, 'bags': [b.path for b in bags], 'interval_s': interval, 'frames': []}
    next_sample = 0; offset = 0; size = None
    for bag in bags:
        typ = bag.topics.get(topic)
        if typ not in ('sensor_msgs/msg/CompressedImage','sensor_msgs/msg/Image'):
            offset += max(1, bag.end_ns-bag.start_ns); continue
        for _, timestamp, message in iter_bag_messages(bag.path,[topic]):
            position = offset + max(0, timestamp-bag.start_ns)
            if position < next_sample: continue
            next_sample = position + round(interval*1e9)
            image = decode_image(message); h,w = image.shape[:2]
            if size is None: size = [w,h]; manifest['image_size'] = size
            if size != [w,h]: raise ValueError('Image resolution changed within the sequence')
            name = f'{len(manifest["frames"]):06d}.jpg'
            if not cv2.imwrite(str(directory/'images'/name), image, [cv2.IMWRITE_JPEG_QUALITY,95]): raise OSError('Could not save sampled image')
            frame = analyze(image, board); frame.update(filename=name, timestamp_ns=timestamp, source=bag.path, decision='keep' if frame['detected'] else 'reject'); manifest['frames'].append(frame)
            progress(f'Sampled {len(manifest["frames"])} images')
        offset += max(1,bag.end_ns-bag.start_ns)
    if not manifest['frames']: raise ValueError('No images found on the selected topic')
    save_dataset(directory, manifest); return manifest


def calibrate(directory):
    directory=Path(directory); manifest=load_dataset(directory); board=Board(**manifest['board']); frames=[f for f in manifest['frames'] if f['decision']=='keep' and f['detected']]
    if board.kind=='charuco': frames=[f for f in frames if not board.charuco().checkCharucoCornersCollinear(np.asarray(f['ids'],dtype=np.int32))]
    if len(frames)<10: raise ValueError(f'At least 10 kept, detected views required; got {len(frames)}')
    def points(f):
        if board.kind=='checkerboard':
            obj=np.zeros((board.columns*board.rows,3),np.float32); obj[:,:2]=np.mgrid[0:board.columns,0:board.rows].T.reshape(-1,2)*board.square_m
        else: obj=board.charuco().getChessboardCorners()[np.asarray(f['ids'],dtype=int)].astype(np.float32)
        return obj, np.asarray(f['corners'],np.float32).reshape(-1,1,2)
    train=[f for i,f in enumerate(frames) if i%5]; hold=[f for i,f in enumerate(frames) if not i%5]; pairs=[points(f) for f in train]
    rms,K,D,_,_=cv2.calibrateCamera([p[0] for p in pairs],[p[1] for p in pairs],tuple(manifest['image_size']),None,None,flags=cv2.CALIB_USE_LU)
    errors=[]
    for f in hold:
        obj,img=points(f); ok,rv,tv=cv2.solvePnP(obj,img,K,D)
        if ok:
            proj,_=cv2.projectPoints(obj,rv,tv,K,D); errors.append(float(np.sqrt(np.mean(np.sum((proj.reshape(-1,2)-img.reshape(-1,2))**2,axis=1)))))
    fingerprint=hashlib.sha256(json.dumps([(f['filename'],f['decision']) for f in manifest['frames']]).encode()).hexdigest()
    result={'train_count':len(train),'holdout_count':len(hold),'train_rms_px':float(rms),'holdout_mean_rms_px':float(np.mean(errors)) if errors else None,'decision_fingerprint':fingerprint,'camera_matrix':K.tolist(),'distortion_coefficients':D.ravel().tolist()}
    ros={'image_width':manifest['image_size'][0],'image_height':manifest['image_size'][1],'camera_name':'camera','camera_matrix':{'rows':3,'cols':3,'data':K.ravel().tolist()},'distortion_model':'plumb_bob','distortion_coefficients':{'rows':1,'cols':len(D.ravel()),'data':D.ravel().tolist()},'rectification_matrix':{'rows':3,'cols':3,'data':np.eye(3).ravel().tolist()},'projection_matrix':{'rows':3,'cols':4,'data':np.column_stack((K,np.zeros(3))).ravel().tolist()}}
    _write_atomic(directory/'calibration.json',json.dumps(result,indent=2)+'\n'); _write_atomic(directory/'camera_intrinsics.yaml',yaml.safe_dump(ros,sort_keys=False)); return result
