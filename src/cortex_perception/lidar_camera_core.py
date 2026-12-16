"""Small, ROS-independent helpers for inspecting paired calibration samples."""
import json
import os
from pathlib import Path
import numpy as np


def read_pcd(path):
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline()
            if not line: raise ValueError('Missing PCD DATA header')
            text = line.decode('ascii').strip()
            if not text or text.startswith('#'): continue
            key, *values = text.split()
            header[key] = values
            if key == 'DATA': break
        if header['DATA'] != ['binary']: raise ValueError('Only binary PCD is supported')
        fields, sizes, types = header['FIELDS'], header['SIZE'], header['TYPE']
        if header.get('COUNT', ['1'] * len(fields)) != ['1'] * len(fields): raise ValueError('Multi-count PCD fields unsupported')
        kinds = {('F','4'):'<f4', ('F','8'):'<f8', ('U','2'):'<u2', ('U','4'):'<u4', ('U','1'):'u1', ('I','4'):'<i4'}
        dtype=np.dtype([(n,kinds[(t,s)]) for n,s,t in zip(fields,sizes,types)])
        count=int(header['POINTS'][0]); data=f.read()
        if len(data) != count*dtype.itemsize: raise ValueError('PCD data length does not match header')
        result=np.frombuffer(data,dtype=dtype)
        if not {'x','y','z','intensity'}.issubset(result.dtype.names): raise ValueError('PCD must contain x, y, z and intensity')
        return result


def roi_mask(xyz, low, high):
    xyz=np.asarray(xyz); low=np.asarray(low); high=np.asarray(high)
    if np.any(low >= high): raise ValueError('Each ROI minimum must be less than its maximum')
    return np.isfinite(xyz).all(axis=1) & (xyz >= low).all(axis=1) & (xyz <= high).all(axis=1)


def fit_plane(xyz, threshold, iterations=300):
    xyz=np.asarray(xyz, dtype=float)
    if len(xyz)<10: raise ValueError('Need at least 10 points in the ROI')
    if threshold<=0: raise ValueError('Plane threshold must be positive')
    rng=np.random.default_rng(42); best=None
    sample=xyz if len(xyz)<=10000 else xyz[rng.choice(len(xyz),10000,replace=False)]
    for _ in range(iterations):
        a,b,c=sample[rng.choice(len(sample),3,replace=False)]
        n=np.cross(b-a,c-a); length=np.linalg.norm(n)
        if length<1e-9: continue
        n/=length; mask=np.abs((sample-a)@n)<threshold
        if best is None or mask.sum()>best.sum(): best=mask
    if best is None or best.sum()<10: raise ValueError('Could not fit a plane with at least 10 inliers')
    pts=sample[best]; center=pts.mean(axis=0); _,singular,vt=np.linalg.svd(pts-center,full_matrices=False)
    best=np.abs((xyz-center)@vt[-1])<threshold
    pts=xyz[best]; center=pts.mean(axis=0); _,singular,vt=np.linalg.svd(pts-center,full_matrices=False)
    if singular[1]<1e-6: raise ValueError('Plane points are nearly collinear')
    normal=vt[-1]; residual=(pts-center)@normal
    extent=np.ptp((pts-center)@vt[:2].T,axis=0)
    return {'normal':normal, 'center':center, 'inliers':best, 'rms_m':float(np.sqrt(np.mean(residual**2))), 'extent_m':extent}


def load_reviews(path):
    path=Path(path)
    return json.loads(path.read_text())['pairs'] if path.exists() else {}


def save_reviews(path, pairs):
    path=Path(path); path.parent.mkdir(parents=True,exist_ok=True)
    temp=path.with_suffix(path.suffix+'.tmp')
    temp.write_text(json.dumps({'version':1,'pairs':pairs},indent=2)+'\n')
    os.replace(temp,path)


def cloud_colors(intensity, inliers=None):
    """Normalize finite intensity for display and highlight selected plane points."""
    intensity=np.asarray(intensity); finite=np.isfinite(intensity)
    brightness=np.full(len(intensity),0.15,dtype=np.float32)
    if finite.any():
        lo,hi=np.percentile(intensity[finite],[2,98])
        brightness[finite]=0.15+0.85*np.clip((intensity[finite]-lo)/max(hi-lo,1e-9),0,1)
    colors=np.ones((len(intensity),4),dtype=np.float32)
    colors[:,:3]=brightness[:,None]
    if inliers is not None: colors[np.asarray(inliers,dtype=bool)]=[1,0,0,1]
    return colors


def screen_rectangle_mask(xyz, matrix, viewport, rectangle):
    """Project XYZ into a top-left-origin screen rectangle, excluding clipped points."""
    xyz=np.asarray(xyz); matrix=np.asarray(matrix); width,height=viewport
    homogeneous=np.column_stack((xyz,np.ones(len(xyz))))
    clip=homogeneous @ matrix.T
    w=clip[:,3]; valid=np.isfinite(clip).all(axis=1) & (w>0)
    ndc=np.zeros((len(xyz),3),dtype=float)
    ndc[valid]=clip[valid,:3]/w[valid,None]
    x=(ndc[:,0]+1)*width/2; y=(1-ndc[:,1])*height/2
    left,top,right,bottom=rectangle
    return valid & (ndc[:,2]>=-1) & (ndc[:,2]<=1) & (x>=left) & (x<=right) & (y>=top) & (y<=bottom)


def serialize_plane(fit):
    return {'normal':np.asarray(fit['normal']).tolist(),
            'center':np.asarray(fit['center']).tolist(),
            'rms_m':float(fit['rms_m']), 'extent_m':np.asarray(fit['extent_m']).tolist(),
            'inlier_count':int(np.sum(fit['inliers'])),
            'inlier_indices':np.flatnonzero(fit['inliers']).tolist()}


def restore_plane(plane, point_count):
    indices=np.asarray(plane['inlier_indices'],dtype=int)
    if np.any(indices<0) or np.any(indices>=point_count): raise ValueError('Saved inlier indices do not match this point cloud')
    inliers=np.zeros(point_count,dtype=bool); inliers[indices]=True
    return {'normal':np.asarray(plane['normal']), 'center':np.asarray(plane['center']),
            'rms_m':plane['rms_m'], 'extent_m':np.asarray(plane['extent_m']), 'inliers':inliers}


def solve_plane_correspondences(camera_normals, lidar_normals, camera_distances, lidar_distances):
    """Experimental equally weighted solution p_camera = R @ p_lidar + t.

    Input normals must be unit length and consistently oriented across sensors.
    Distances use the signed plane equation n.dot(p) = d.
    """
    camera=np.asarray(camera_normals,dtype=float); lidar=np.asarray(lidar_normals,dtype=float)
    dc=np.asarray(camera_distances,dtype=float); dl=np.asarray(lidar_distances,dtype=float)
    if camera.shape != lidar.shape or camera.ndim != 2 or camera.shape[1] != 3 or len(camera)<3 or dc.shape != (len(camera),) or dl.shape != (len(camera),): raise ValueError('Need at least three matching normal and distance pairs')
    if not np.isfinite(camera).all() or not np.isfinite(lidar).all() or not np.isfinite(dc).all() or not np.isfinite(dl).all(): raise ValueError('Observations must be finite')
    if not np.allclose(np.linalg.norm(camera,axis=1),1,atol=1e-4) or not np.allclose(np.linalg.norm(lidar,axis=1),1,atol=1e-4): raise ValueError('Plane normals must be unit vectors')
    if np.linalg.matrix_rank(camera)<3: raise ValueError('Board orientations do not constrain translation')
    u,_,vt=np.linalg.svd(camera.T@lidar); correction=np.eye(3); correction[2,2]=np.linalg.det(u@vt); rotation=u@correction@vt
    translation=np.linalg.lstsq(camera,dc-dl,rcond=None)[0]
    return rotation,translation


def colorize_cloud(xyz, image_bgr, rotation, translation, camera_matrix, distortion):
    """Map raw camera pixels onto LiDAR points; no occlusion or timing correction."""
    import cv2
    xyz=np.asarray(xyz); camera=xyz @ np.asarray(rotation).T + np.asarray(translation)
    rgba=np.ones((len(xyz),4),dtype=np.float32);rgba[:,:3]=.25
    visible=np.zeros(len(xyz),dtype=bool)
    candidates=np.flatnonzero(np.isfinite(camera).all(axis=1) & (camera[:,2] > .1))
    if not len(candidates):return rgba,visible
    points,_=cv2.projectPoints(camera[candidates],np.zeros(3),np.zeros(3),camera_matrix,distortion)
    uv=points.reshape(-1,2);h,w=image_bgr.shape[:2]
    valid=np.isfinite(uv).all(axis=1)&(uv[:,0]>=0)&(uv[:,0]<w-0.5)&(uv[:,1]>=0)&(uv[:,1]<h-0.5)
    pixel=np.rint(uv[valid]).astype(int);index=candidates[valid]
    rgba[index,:3]=image_bgr[pixel[:,1],pixel[:,0],::-1]/255.;visible[index]=True
    return rgba,visible


def pack_rgb(colors):
    """Pack normalized RGB channels into ROS/RViz 0x00RRGGBB integers."""
    rgb=np.rint(np.clip(np.asarray(colors)[:,:3],0,1)*255).astype(np.uint32)
    return (rgb[:,0]<<16)|(rgb[:,1]<<8)|rgb[:,2]


class NearestImageMatcher:
    """Hold clouds until a later image arrives; reset caches when a bag loops."""
    def __init__(self,max_skew_ns,capacity=30,reset_jump_ns=500_000_000):
        from collections import deque
        self.max_skew_ns=max_skew_ns;self.capacity=capacity;self.reset_jump_ns=reset_jump_ns
        self.images=deque();self.clouds=deque();self.last_image=None;self.last_cloud=None
    def _jump(self,stamp,last):
        if last is not None and stamp < last-self.reset_jump_ns:
            self.images.clear();self.clouds.clear();self.last_image=None;self.last_cloud=None
    def add_image(self,stamp,msg):
        self._jump(stamp,self.last_image);self.last_image=stamp;self.images.append((stamp,msg))
        while len(self.images)>self.capacity:self.images.popleft()
        return self._ready()
    def add_cloud(self,stamp,msg):
        self._jump(stamp,self.last_cloud);self.last_cloud=stamp;self.clouds.append((stamp,msg));events=[]
        while len(self.clouds)>self.capacity:events.append((self.clouds.popleft()[1],None,None))
        return events+self._ready()
    def _ready(self):
        events=[]
        while self.clouds and self.images and self.images[-1][0]>=self.clouds[0][0]:
            cloud_stamp,cloud=self.clouds.popleft();stamp,image=min(self.images,key=lambda x:abs(x[0]-cloud_stamp));difference=stamp-cloud_stamp
            events.append((cloud,image,difference) if abs(difference)<=self.max_skew_ns else (cloud,None,None))
        if self.clouds:
            earliest=self.clouds[0][0]
            while len(self.images)>1 and self.images[1][0]<earliest-self.max_skew_ns:self.images.popleft()
        return events


def surface_triangles(uv, xyz, depth, max_edge_m=.12, max_depth_m=.10, max_image_edge_px=30.):
    """Conservative camera-view triangulation; return indices into original XYZ."""
    from scipy.spatial import Delaunay, QhullError
    uv=np.asarray(uv);xyz=np.asarray(xyz);depth=np.asarray(depth)
    good=np.isfinite(uv).all(axis=1)&np.isfinite(xyz).all(axis=1)&np.isfinite(depth)&(depth>0)
    ids=np.flatnonzero(good)
    if len(ids)<3:return np.empty((0,3),dtype=int)
    ordered=ids[np.argsort(depth[ids])];pixels=np.floor(uv[ordered]).astype(np.int64)
    _,first=np.unique(pixels,axis=0,return_index=True);ids=ordered[np.sort(first)]
    if len(ids)<3:return np.empty((0,3),dtype=int)
    try:tri=ids[Delaunay(uv[ids]).simplices]
    except QhullError:return np.empty((0,3),dtype=int)
    points=xyz[tri];pixels=uv[tri];ranges=depth[tri];keep=np.ptp(ranges,axis=1)<=max_depth_m
    for a,b in ((0,1),(1,2),(2,0)):
        keep &= np.linalg.norm(points[:,a]-points[:,b],axis=1)<=max_edge_m
        keep &= np.linalg.norm(pixels[:,a]-pixels[:,b],axis=1)<=max_image_edge_px
    return tri[keep]
