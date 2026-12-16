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


def solve_reviews(reviews):
    rows=[x for x in reviews if x.get('decision')=='keep' and x.get('plane') and x.get('camera_normal') and x.get('camera_center')]
    if len(rows)<3:raise ValueError('At least three kept pairs with camera poses and LiDAR planes are required')
    cn=[];ln=[];dc=[];dl=[]
    for row in rows:
        nc=np.asarray(row['camera_normal'],float);cc=np.asarray(row['camera_center'],float);nl=np.asarray(row['plane']['normal'],float);cl=np.asarray(row['plane']['center'],float)
        nc=nc/np.linalg.norm(nc);nl=nl/np.linalg.norm(nl)
        if nc@cc<0:nc=-nc
        if nl@cl<0:nl=-nl
        cn.append(nc);ln.append(nl);dc.append(nc@cc);dl.append(nl@cl)
    R,t=solve_planes_robust(cn,ln,dc,dl)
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
    used=[row for row,nc,nl in zip(rows,cn,ln) if agrees(row,nc,nl)]
    edge_rows=[row for row in used if len(mids(row))>0]
    kept=[x for x in reviews if x.get('decision')=='keep']
    complete=all(complete_row(row) for row in kept)
    if complete and len(edge_rows)>=3:
        R,t=refine_with_edges(R,t,used);method='planes_and_edges'
    else:method='planes'
    sv=np.linalg.svd(np.asarray(cn),compute_uv=False); condition=float(sv[0]/sv[-1])
    residuals=[]
    for row,nc,nl in zip(rows,cn,ln):
        cc=np.asarray(row['camera_center']);cl=np.asarray(row['plane']['center']);side=None;midpoints=mids(row)
        if len(midpoints)>0 and row.get('camera_rvec') is not None and row.get('camera_tvec') is not None and row.get('board'):
            try:
                rb=cv2.Rodrigues(np.asarray(row['camera_rvec'],float))[0];tb=np.asarray(row['camera_tvec'],float)
                q=((R@np.asarray(midpoints,float).reshape(-1,3).T).T+t-tb)@rb
                side=float(np.median(q[:,0]-pattern_center_x(row['board'])))
            except (ValueError,TypeError,KeyError):side=None
        residuals.append({'id':row.get('id'),'normal_error_deg':float(np.degrees(np.arccos(np.clip(nc@(R@nl),-1,1)))),'plane_error_m':float(nc@(R@cl+t-cc)),'side_error_m':side})
    return {'status':'experimental_unvalidated','method':method,'equation':'p_camera_optical = rotation @ p_lidar + translation_m','rotation':R.tolist(),'translation_m':t.tolist(),'pair_count':len(rows),'edge_pair_count':len(edge_rows),'normal_condition_number':condition,'residuals':residuals}


def save_json(path,data):
    path=Path(path);path.parent.mkdir(parents=True,exist_ok=True);tmp=path.with_suffix(path.suffix+'.tmp');tmp.write_text(json.dumps(data,indent=2)+'\n');os.replace(tmp,path)
