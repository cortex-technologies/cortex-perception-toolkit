"""Experimental camera–LiDAR plane observations and calibration."""
import json
import os
from pathlib import Path
import cv2
import numpy as np
import yaml
from .camera_calibration import analyze
from .lidar_camera_core import refine_with_edges, solve_planes_robust

PLANE_SIZE_LIMIT=1.75  # An A2 sheet (0.594 × 0.42 m) around a 0.40 × 0.28 m pattern is about 1.5 times; the rest is measurement slack.
VIEW_ANGLE_DEG=8.
VIEW_SHIFT_M=.15
TILT_ANGLE_DEG=8.

def pattern_size(board):
    """Printed pattern (long, short) in metres; checkerboard counts are inner corners."""
    data=board.to_dict() if hasattr(board,'to_dict') else board
    corners=data['kind']=='checkerboard';extra=1 if corners else 0
    long=((data['columns']+extra)*data['square_m'],(data['rows']+extra)*data['square_m'])
    return max(long),min(long)

def oversized_plane(extent_m,board):
    """True when either measured side is well beyond the printed pattern plus slack."""
    long,short=sorted(pattern_size(board),reverse=True)
    a,b=sorted((float(extent_m[0]),float(extent_m[1])),reverse=True)
    return bool(a>PLANE_SIZE_LIMIT*long or b>PLANE_SIZE_LIMIT*short)

DISTANCE_LIMIT=.5  # Metres; the sensors share one rig, so both should see the board at a similar distance.

def board_distances(camera_center,lidar_center):
    """Board distance from each sensor, and whether they disagree too much to be the same object."""
    camera,lidar=float(np.linalg.norm(camera_center)),float(np.linalg.norm(lidar_center))
    return camera,lidar,abs(camera-lidar)>DISTANCE_LIMIT

def disagrees(residual):
    """True when a pair does not fit the solved transform, usually a wrong selection or a moving board."""
    return residual['normal_error_deg']>10 or abs(residual['plane_error_m'])>.06 or abs(residual.get('side_error_m') or 0)>.06

def pattern_center_x(board):
    """Board-frame x of the printed pattern centre; checkerboard origin is its first inner corner."""
    data=board.to_dict() if hasattr(board,'to_dict') else board
    return (data['columns']-(1 if data['kind']=='checkerboard' else 0))*data['square_m']/2

def _camera_axes(row):
    normal=np.asarray(row['camera_normal'],float);normal=normal/np.linalg.norm(normal)
    center=np.asarray(row['camera_center'],float)
    if normal@center<0:normal=-normal
    return normal,center

def group_views(rows,angle_deg=VIEW_ANGLE_DEG,shift_m=VIEW_SHIFT_M):
    groups=[];first_normal=[];first_center=[]
    for row in rows:
        normal,center=_camera_axes(row);assigned=None
        for index,(other_normal,other_center) in enumerate(zip(first_normal,first_center)):
            angle=float(np.degrees(np.arccos(np.clip(normal@other_normal,-1,1))))
            if angle<angle_deg and float(np.linalg.norm(center-other_center))<shift_m:
                assigned=index;break
        if assigned is None:
            assigned=len(first_normal);first_normal.append(normal);first_center.append(center)
        groups.append(assigned)
    return groups

def count_tilts(rows,angle_deg=TILT_ANGLE_DEG):
    normals=[]
    for row in rows:
        normal,_=_camera_axes(row)
        if not any(float(np.degrees(np.arccos(np.clip(normal@other,-1,1))))<angle_deg for other in normals):normals.append(normal)
    return len(normals)

def _project_camera(points,K,D):
    points=np.asarray(points,float).reshape(-1,3);good=np.isfinite(points).all(axis=1)&(points[:,2]>1e-6)
    uv=np.full((len(points),2),np.nan)
    if good.any():
        distortion=np.zeros(5) if D is None else np.asarray(D,float)
        projected,_=cv2.projectPoints(points[good],np.zeros(3),np.zeros(3),np.asarray(K,float),distortion)
        uv[good]=projected.reshape(-1,2)
    return uv,good

def _robust_image_line(points):
    points=np.asarray(points,float).reshape(-1,2)
    if len(points)<2 or not np.isfinite(points).all():return None
    center=points.mean(axis=0);_,singular,vt=np.linalg.svd(points-center,full_matrices=False)
    if singular[0]<1e-9:return None
    direction=vt[0]
    for _ in range(30):
        normal=np.array([-direction[1],direction[0]]);normal=normal/np.linalg.norm(normal)
        residuals=(points-center)@normal;delta=max(1.345*1.4826*float(np.median(np.abs(residuals))),1e-3)
        weights=np.where(np.abs(residuals)<=delta,1.,delta/np.maximum(np.abs(residuals),1e-12))
        if weights.sum()<=0:return None
        new_center=(points*weights[:,None]).sum(axis=0)/weights.sum();centered=points-new_center
        _,_,vectors=np.linalg.svd((centered*weights[:,None]).T@centered,full_matrices=False);new_direction=vectors[0]
        if new_direction@direction<0:new_direction=-new_direction
        settled=np.linalg.norm(new_center-center)<1e-8 and np.linalg.norm(new_direction-direction)<1e-8
        center,direction=new_center,new_direction
        if settled:break
    normal=np.array([-direction[1],direction[0]]);normal=normal/np.linalg.norm(normal)
    return center,direction,normal

def _image_line(segment):
    segment=np.asarray(segment,float);delta=segment[1]-segment[0];length=float(np.linalg.norm(delta))
    if not np.isfinite(length) or length<1e-9:return None
    direction=delta/length
    return segment[0],direction,np.array([-direction[1],direction[0]])

def edge_segments(row, rotation, translation, camera_matrix, distortion=None):
    try:
        R=np.asarray(rotation,float).reshape(3,3);t=np.asarray(translation,float).reshape(3);K=np.asarray(camera_matrix,float).reshape(3,3)
        width=float(row['sheet_width_m']);board=row['board'];cx=pattern_center_x(board)
        rvec=np.asarray(row['camera_rvec'],float).reshape(3);tvec=np.asarray(row['camera_tvec'],float).reshape(3)
        rb=cv2.Rodrigues(rvec)[0];edges=row.get('edges')
        edges=edges if isinstance(edges,dict) else {}
        arrays={}
        for key in ('left','right'):
            value=edges.get(key);arrays[key]=np.empty((0,3)) if value is None else np.asarray(value,float).reshape(-1,3)
    except (KeyError,TypeError,ValueError,cv2.error):
        return None
    if not np.isfinite(width) or width<=0 or not np.isfinite(R).all() or not np.isfinite(t).all() or not np.isfinite(tvec).all():return None
    data=board.to_dict() if hasattr(board,'to_dict') else board
    try:fallback=(0.,max(.01,float((data['rows']-1)*data['square_m'])))
    except (KeyError,TypeError,ValueError):fallback=(0.,.3)
    raw={}
    for key in ('left','right'):
        points=arrays[key]
        if not len(points):continue
        camera=points@R.T+t
        camera=np.asarray(camera,float).reshape(-1,3)
        board_points=(camera-tvec)@rb
        finite=np.isfinite(board_points).all(axis=1)
        if not finite.any():continue
        sign=1 if float(np.median(board_points[finite,0]-cx))>=0 else -1
        uv,good=_project_camera(camera,K,distortion)
        if sign in raw:sign=-sign
        raw[sign]=(board_points,uv,good)
    enough=len(arrays['left'])>=5 and len(arrays['right'])>=5
    output={'negative':None,'positive':None,'error_px':None,'enough_edges':enough}
    errors=[]
    for sign in (-1,1):
        entry=raw.get(sign);y0,y1=fallback
        if entry is not None and entry[2].sum()>=2:
            valid_y=entry[0][entry[2],1];lo,hi=float(valid_y.min()),float(valid_y.max())
            if hi-lo>1e-6:y0,y1=lo,hi
            elif abs(hi-lo)>1e-9:y0,y1=lo-1e-4,hi+1e-4
        x=cx+sign*width/2
        corners=np.array([rb@np.array([x,y0,0.])+tvec,rb@np.array([x,y1,0.])+tvec])
        ref_uv,ref_good=_project_camera(corners,K,distortion)
        reference=ref_uv if ref_good.all() else None
        fitted=None;error=None
        if entry is not None and entry[2].sum()>=2:
            uv_good=entry[1][entry[2]];line=_robust_image_line(uv_good)
            if line is not None:
                center,direction,normal=line;span=(uv_good-center)@direction;smin,smax=float(span.min()),float(span.max())
                fitted=np.array([center+smin*direction,center+smax*direction])
            reference_line=_image_line(reference) if reference is not None else None
            if line is not None and reference_line is not None:
                reference_start,_,reference_normal=reference_line
                samples=center+np.linspace(smin,smax,5)[:,None]*direction
                error=float(np.sqrt(np.mean(((samples-reference_start)@reference_normal)**2)))
        segment={'fitted':fitted,'reference':reference,'error_px':error}
        output['negative' if sign<0 else 'positive']=segment
        if error is not None:errors.append(error)
    if len(errors)==2:output['error_px']=float(np.sqrt(np.mean(np.square(errors))))
    return output

def edge_error_px(row, rotation, translation, camera_matrix=None):
    if camera_matrix is None:return None
    segments=edge_segments(row,rotation,translation,camera_matrix)
    if segments is None or not segments.get('enough_edges'):return None
    return segments.get('error_px')

def pair_errors(row, rotation, translation, camera_matrix=None):
    R=np.asarray(rotation,float).reshape(3,3);t=np.asarray(translation,float).reshape(3)
    nc=np.asarray(row['camera_normal'],float);ln=np.asarray(row['plane']['normal'],float)
    cc=np.asarray(row['camera_center'],float);cl=np.asarray(row['plane']['center'],float)
    nc=nc/np.linalg.norm(nc);ln=ln/np.linalg.norm(ln)
    if nc@cc<0:nc=-nc
    if ln@cl<0:ln=-ln
    normal=float(np.degrees(np.arccos(np.clip(nc@(R@ln),-1,1))))
    plane=float(nc@(R@cl+t-cc))
    side=None;edges=row.get('edges');midpoints=edges.get('midpoints') if isinstance(edges,dict) else None
    if midpoints is not None and len(midpoints)>0 and row.get('camera_rvec') is not None and row.get('camera_tvec') is not None and row.get('board'):
        try:
            rb=cv2.Rodrigues(np.asarray(row['camera_rvec'],float))[0];tb=np.asarray(row['camera_tvec'],float)
            q=((R@np.asarray(midpoints,float).reshape(-1,3).T).T+t-tb)@rb
            side=float(np.median(q[:,0]-pattern_center_x(row['board'])))
        except (ValueError,TypeError,KeyError):side=None
    edge=None if camera_matrix is None else edge_error_px(row,R,t,camera_matrix)
    return {'normal_error_deg':normal,'plane_error_m':plane,'side_error_m':side,'edge_error_px':edge}

def rectify_image(image,K,D):return cv2.undistort(image,K,D)

def rectify_points(points,K,D):
    """Pixel points in the original image, expressed in the rectified image."""
    points=np.asarray(points,dtype=np.float32).reshape(-1,1,2)
    if len(points)==0:return np.zeros((0,2),dtype=np.float32)
    return cv2.undistortPoints(points,K,D,P=K).reshape(-1,2).astype(np.float32)

def load_intrinsics(path):
    data=yaml.safe_load(Path(path).read_text())
    if data.get('distortion_model')!='plumb_bob':raise ValueError('Only ROS plumb_bob intrinsics are currently supported')
    K=np.asarray(data['camera_matrix']['data'],dtype=float).reshape(3,3)
    D=np.asarray(data['distortion_coefficients']['data'],dtype=float)
    if not np.isfinite(K).all() or not np.isfinite(D).all() or K[0,0]<=0 or K[1,1]<=0:raise ValueError('Invalid camera intrinsics')
    return K,D,(int(data['image_width']),int(data['image_height']))


def camera_board_pose(image,board,K,D):
    result=analyze(image,board)
    if not result['detected']:raise ValueError('Camera board not detected; check target settings and image')
    image_points=np.asarray(result['corners'],dtype=np.float32).reshape(-1,1,2)
    if board.kind=='checkerboard':
        obj=np.zeros((board.columns*board.rows,3),np.float32);obj[:,:2]=np.mgrid[0:board.columns,0:board.rows].T.reshape(-1,2)*board.square_m
    else:
        ids=np.asarray(result['ids'],dtype=np.int32)
        if board.charuco().checkCharucoCornersCollinear(ids):raise ValueError('ChArUco corners are collinear')
        obj=board.charuco().getChessboardCorners()[ids].astype(np.float32)
    ok,rv,tv=cv2.solvePnP(obj,image_points,K,D)
    if not ok or tv[2,0]<=0:raise ValueError('Camera board pose could not be estimated in front of the camera')
    rot,_=cv2.Rodrigues(rv);normal=rot[:,2];normal=normal if normal[2]>0 else -normal
    center=(rot@obj.mean(axis=0).reshape(3,1)+tv).ravel();projected,_=cv2.projectPoints(obj,rv,tv,K,D)
    rms=float(np.sqrt(np.mean(np.sum((projected.reshape(-1,2)-image_points.reshape(-1,2))**2,axis=1))))
    return {'camera_normal':normal.tolist(),'camera_center':center.tolist(),'reprojection_rms_px':rms,'corners':result['corners'],'corner_count':len(image_points),'rvec':rv.ravel().tolist(),'tvec':tv.ravel().tolist()}


def solve_reviews(reviews, camera_matrix=None):
    rows=[x for x in reviews if x.get('decision')=='keep' and x.get('plane') and x.get('camera_normal') and x.get('camera_center')]
    tilts=count_tilts(rows)
    if tilts<3:
        noun='tilt' if tilts==1 else 'tilts'
        raise ValueError(f'The kept pairs show only {tilts} clearly different board {noun}. At least 3 are needed. Tilt the board another way.')
    groups=group_views(rows);sizes={}
    for group in groups:sizes[group]=sizes.get(group,0)+1
    weights=[1./sizes[group] for group in groups]
    cn=[];ln=[];dc=[];dl=[]
    for row in rows:
        nc=np.asarray(row['camera_normal'],float);cc=np.asarray(row['camera_center'],float);nl=np.asarray(row['plane']['normal'],float);cl=np.asarray(row['plane']['center'],float)
        nc=nc/np.linalg.norm(nc);nl=nl/np.linalg.norm(nl)
        if nc@cc<0:nc=-nc
        if nl@cl<0:nl=-nl
        cn.append(nc);ln.append(nl);dc.append(nc@cc);dl.append(nl@cl)
    R,t=solve_planes_robust(cn,ln,dc,dl,weights)
    def mids(row):
        edges=row.get('edges')
        if not isinstance(edges,dict):return []
        value=edges.get('midpoints')
        return value if value is not None and len(value)>0 else []
    def complete_row(row):
        points=row.get('plane_points_m')
        return row.get('camera_rvec') is not None and row.get('camera_tvec') is not None and bool(row.get('board')) and points is not None and len(points)>0
    def agrees(row,nc,nl):  # A wrong plane must not steer the refinement; it is still reported below.
        miss=nc@(R@np.asarray(row['plane']['center'],float)+t-np.asarray(row['camera_center'],float))
        return nc@(R@nl)>np.cos(np.radians(15)) and abs(miss)<.1
    used_indices=[index for index,(row,nc,nl) in enumerate(zip(rows,cn,ln)) if agrees(row,nc,nl)]
    used=[rows[index] for index in used_indices];used_weights=[weights[index] for index in used_indices]
    edge_rows=[row for row in used if len(mids(row))>0]
    kept=[x for x in reviews if x.get('decision')=='keep']
    complete=all(complete_row(row) for row in kept)
    if complete and len(edge_rows)>=3:
        R,t=refine_with_edges(R,t,used,used_weights);method='planes_and_edges'
    else:method='planes'
    sv=np.linalg.svd(np.asarray(cn),compute_uv=False); condition=float(sv[0]/sv[-1])
    K=None if camera_matrix is None else np.asarray(camera_matrix,float).reshape(3,3)
    residuals=[{'id':row.get('id'),**pair_errors(row,R,t,K)} for row in rows]
    return {'status':'experimental_unvalidated','method':method,'equation':'p_camera_optical = rotation @ p_lidar + translation_m','rotation':R.tolist(),'translation_m':t.tolist(),'pair_count':len(rows),'edge_pair_count':len(edge_rows),'view_count':len(sizes),'tilt_count':tilts,'view_groups':groups,'normal_condition_number':condition,'residuals':residuals}


def save_json(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);tmp=path.with_suffix(path.suffix+'.tmp');tmp.write_text(json.dumps(data,indent=2)+'\n');os.replace(tmp,path)
