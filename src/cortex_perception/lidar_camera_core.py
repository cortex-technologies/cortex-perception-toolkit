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
    import cv2
    _,sides,_=cv2.minAreaRect(((pts-center)@vt[:2].T).astype(np.float32));extent=np.array(sorted(sides,reverse=True),dtype=float)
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


def board_edges(xyz, rings, inliers, normal, center, sheet_width_m, plane_tol=.03, gap=.03, width_tol=.035, excluded=None):
    """Find chords across the sheet plane per LiDAR ring and return their endpoints and midpoints."""
    empty={'left':np.empty((0,3)),'right':np.empty((0,3)),'midpoints':np.empty((0,3)),'indices':np.empty(0,dtype=int)}
    xyz=np.asarray(xyz,dtype=float);center=np.asarray(center,dtype=float);normal=np.asarray(normal,dtype=float)
    if rings is None: return empty
    rings=np.asarray(rings)
    if len(rings)!=len(xyz): raise ValueError('Ring labels must align with XYZ')
    inliers=np.asarray(inliers,dtype=bool)
    if len(inliers)!=len(xyz): raise ValueError('Inliers must align with XYZ')
    if excluded is not None:
        excluded=np.asarray(excluded,dtype=bool)
        if len(excluded)!=len(xyz): raise ValueError('Excluded points must align with XYZ')
    width=float(sheet_width_m)
    near=np.linalg.norm(xyz-center,axis=1)<1.2*width
    on=near&(np.abs((xyz-center)@normal)<plane_tol)
    left=[];right=[];midpoints=[];indices=[]
    for k in np.unique(rings[inliers]):
        i=np.flatnonzero(on&(rings==k))
        if len(i)<20: continue
        az=np.unwrap(np.arctan2(xyz[i,1],xyz[i,0]));i=i[np.argsort(az)];p=xyz[i]
        breaks=np.flatnonzero(np.linalg.norm(np.diff(p,axis=0),axis=1)>gap)
        segments=np.split(np.arange(len(i)),breaks+1)
        run=max(segments,key=lambda q:inliers[i[q]].sum())
        if inliers[i[run]].sum()<15: continue
        if excluded is not None and (excluded[i[run[0]]] or excluded[i[run[-1]]]): continue
        a,b=p[run[0]],p[run[-1]]
        if abs(np.linalg.norm(b-a)-width)<width_tol:
            left.append(a);right.append(b);midpoints.append((a+b)/2);indices+=[i[run[0]],i[run[-1]]]
    if not left: return empty
    return {'left':np.asarray(left,dtype=float).reshape(-1,3),'right':np.asarray(right,dtype=float).reshape(-1,3),'midpoints':np.asarray(midpoints,dtype=float).reshape(-1,3),'indices':np.asarray(indices,dtype=int)}


def _board_center_x(board):
    data=board.to_dict() if hasattr(board,'to_dict') else board
    return float((data['columns']-(1 if data['kind']=='checkerboard' else 0))*data['square_m']/2)


def _validate_weights(weights,count):
    if weights is None:return None
    values=np.asarray(weights,dtype=float).reshape(-1)
    if values.shape!=(count,) or not np.isfinite(values).all() or np.any(values<0):
        raise ValueError('Weights must be finite non-negative values matching the observations')
    return values


def _least_squares(fun,x0,weights=None):
    x=np.asarray(x0,dtype=float).copy();lam=1e-3
    if weights is not None:
        weights=np.asarray(weights,dtype=float).reshape(-1)
        if not np.isfinite(weights).all() or np.any(weights<0):
            raise ValueError('Weights must be finite non-negative values matching the residuals')
    def cost(r):
        rho=2*(np.sqrt(1+r*r)-1)
        return float(np.sum(rho if weights is None else weights*rho))
    r=np.asarray(fun(x),dtype=float).reshape(-1)
    if weights is not None and weights.shape!=r.shape:
        raise ValueError('Weights must match the residuals')
    c=cost(r)
    for _ in range(60):
        J=np.column_stack([(fun(x+d)-fun(x-d))/2e-6 for d in np.eye(len(x))*1e-6])
        w=1/np.sqrt(1+r*r)
        if weights is not None:w=w*weights
        H=J.T@(J*w[:,None]);g=J.T@(w*r);improved=False
        for _ in range(10):
            dx=np.linalg.solve(H+lam*np.diag(np.diag(H)),-g);rn=np.asarray(fun(x+dx),dtype=float).reshape(-1);cn=cost(rn)
            if cn<c:
                x=x+dx;r=rn;done=c-cn<1e-10*c;c=cn;lam/=5;improved=True;break
            lam*=5
        if not improved or done: break
    return x


def refine_with_edges(R, t, rows, weights=None):
    """Refine a plane-only LiDAR-to-camera pose with board-plane points and sheet-edge midpoints."""
    import cv2
    R=np.asarray(R,dtype=float);t=np.asarray(t,dtype=float).reshape(-1)
    if R.shape!=(3,3) or t.shape!=(3,) or not np.isfinite(R).all() or not np.isfinite(t).all(): raise ValueError('Rotation and translation must be finite')
    if not rows: raise ValueError('At least one observation is required')
    weights=_validate_weights(weights,len(rows))
    base=[];rotations=[];translations=[];channels=[];scales=[];offsets=[];residual_weights=[]
    for index,row in enumerate(rows):
        try:
            rvec=np.asarray(row['camera_rvec'],dtype=float).reshape(-1);tvec=np.asarray(row['camera_tvec'],dtype=float).reshape(-1)
            board=row['board'];pts=np.asarray(row['plane_points_m'],dtype=float).reshape(-1,3)
            edges=row.get('edges') or {}
            if not isinstance(edges,dict):raise ValueError('Rows need a camera pose, board, plane points and edges')
            mids=np.asarray(edges.get('midpoints',[]),dtype=float).reshape(-1,3)
            for key in ('left','right'):
                value=edges.get(key)
                if value is not None and len(value):
                    array=np.asarray(value,dtype=float).reshape(-1,3)
                    if not np.isfinite(array).all():raise ValueError('Edge points must be finite')
            Rb=cv2.Rodrigues(rvec)[0];cx=_board_center_x(board)
        except (KeyError,TypeError,AttributeError,ValueError): raise ValueError('Rows need a camera pose, board, plane points and edges')
        if rvec.shape!=(3,) or tvec.shape!=(3,) or not np.isfinite(rvec).all() or not np.isfinite(tvec).all(): raise ValueError('Camera pose must be finite')
        if not np.isfinite(cx): raise ValueError('Board dimensions must be finite')
        if not len(pts) or not np.isfinite(pts).all(): raise ValueError('Plane points must be finite')
        if not np.isfinite(mids).all(): raise ValueError('Edge midpoints must be finite')
        weight=None if weights is None else float(weights[index]);tv_board=tvec@Rb;count=len(pts)
        base.append(pts@R.T);rotations.append(np.repeat(Rb[None,:,:],count,axis=0));translations.append(np.repeat(tv_board[None,:],count,axis=0))
        channels.append(np.full(count,2,dtype=int));scales.append(np.full(count,3./(.01*np.sqrt(count))));offsets.append(np.zeros(count))
        if weight is not None:residual_weights.append(np.full(count,weight))
        if len(mids):
            count=len(mids);scale=3./(.006*np.sqrt(count));base.append(mids@R.T);rotations.append(np.repeat(Rb[None,:,:],count,axis=0));translations.append(np.repeat(tv_board[None,:],count,axis=0))
            channels.append(np.zeros(count,dtype=int));scales.append(np.full(count,scale));offsets.append(np.full(count,-cx*scale))
            if weight is not None:residual_weights.append(np.full(count,weight))
    base=np.concatenate(base);rotations=np.concatenate(rotations);translations=np.concatenate(translations)
    channels=np.concatenate(channels);scales=np.concatenate(scales);offsets=np.concatenate(offsets);indices=np.arange(len(base))
    def residual(x):
        delta=cv2.Rodrigues(x[:3])[0];tc=x[3:]
        board=np.matmul((base@delta.T+tc)[:,None,:],rotations)[:,0,:]-translations
        return board[indices,channels]*scales+offsets
    x=_least_squares(residual,np.r_[np.zeros(3),t],None if weights is None else np.concatenate(residual_weights))
    return cv2.Rodrigues(x[:3])[0]@R,x[3:]


def solve_plane_correspondences(camera_normals, lidar_normals, camera_distances, lidar_distances, weights=None):
    """Experimental solution p_camera = R @ p_lidar + t, equally weighted unless weights are given.

    Input normals must be unit length and consistently oriented across sensors.
    Distances use the signed plane equation n.dot(p) = d.
    """
    camera=np.asarray(camera_normals,dtype=float); lidar=np.asarray(lidar_normals,dtype=float)
    dc=np.asarray(camera_distances,dtype=float); dl=np.asarray(lidar_distances,dtype=float)
    if camera.shape != lidar.shape or camera.ndim != 2 or camera.shape[1] != 3 or len(camera)<3 or dc.shape != (len(camera),) or dl.shape != (len(camera),): raise ValueError('Need at least three matching normal and distance pairs')
    if not np.isfinite(camera).all() or not np.isfinite(lidar).all() or not np.isfinite(dc).all() or not np.isfinite(dl).all(): raise ValueError('Observations must be finite')
    if not np.allclose(np.linalg.norm(camera,axis=1),1,atol=1e-4) or not np.allclose(np.linalg.norm(lidar,axis=1),1,atol=1e-4): raise ValueError('Plane normals must be unit vectors')
    if np.linalg.matrix_rank(camera)<3: raise ValueError('Board orientations do not constrain translation')
    weights=_validate_weights(weights,len(camera))
    if weights is None:
        u,_,vt=np.linalg.svd(camera.T@lidar); correction=np.eye(3); correction[2,2]=np.linalg.det(u@vt); rotation=u@correction@vt
        translation=np.linalg.lstsq(camera,dc-dl,rcond=None)[0]
    else:
        u,_,vt=np.linalg.svd((camera*weights[:,None]).T@lidar); correction=np.eye(3); correction[2,2]=np.linalg.det(u@vt); rotation=u@correction@vt
        root=np.sqrt(weights); translation=np.linalg.lstsq(camera*root[:,None],(dc-dl)*root,rcond=None)[0]
    return rotation,translation


def solve_planes_robust(camera_normals, lidar_normals, camera_distances, lidar_distances, weights=None):
    """solve_plane_correspondences reweighted so one wrong plane cannot drag the whole solution."""
    cn,ln=np.asarray(camera_normals,float),np.asarray(lidar_normals,float);offset=np.asarray(camera_distances,float)-np.asarray(lidar_distances,float)
    weights=_validate_weights(weights,len(cn))
    R,t=solve_plane_correspondences(cn,ln,camera_distances,lidar_distances,weights)
    for _ in range(100):
        angle=np.degrees(np.arccos(np.clip(np.sum(cn*(ln@R.T),axis=1),-1,1)));miss=np.abs(cn@t-offset)
        wr=1/np.maximum(angle/2,1);wt=1/np.maximum(miss/.01,1)*wr  # full weight within 2 degrees and 10 mm
        if weights is None:
            u,_,vt=np.linalg.svd((cn*wr[:,None]).T@ln);R=u@np.diag([1,1,np.linalg.det(u@vt)])@vt
            root=np.sqrt(wt);new=np.linalg.lstsq(cn*root[:,None],offset*root,rcond=None)[0]
        else:
            u,_,vt=np.linalg.svd((cn*(wr*weights)[:,None]).T@ln);R=u@np.diag([1,1,np.linalg.det(u@vt)])@vt
            root=np.sqrt(wt*weights);new=np.linalg.lstsq(cn*root[:,None],offset*root,rcond=None)[0]
        done=np.linalg.norm(new-t)<1e-6;t=new
        if done:break
    return R,t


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
