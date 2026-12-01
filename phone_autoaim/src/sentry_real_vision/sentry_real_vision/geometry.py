"""Original-resolution optical-frame projection; ranges are meters."""
import cv2
import numpy as np


def pose_geometry(armor,info,small_width_m=.135,small_height_m=.055):
    p=armor.pose.position;q=armor.pose.orientation
    t=np.array([p.x,p.y,p.z],np.float64)
    quat=np.array([q.x,q.y,q.z,q.w],np.float64)
    if not np.isfinite(t).all() or not np.isfinite(quat).all() or t[2]<=0:
        raise ValueError('Invalid optical-frame pose')
    norm=float(np.linalg.norm(quat))
    if norm<1e-6:raise ValueError('Invalid rotation quaternion')
    x,y,z,w=quat/norm
    rotation=np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                       [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                       [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])
    if not np.isfinite([small_width_m,small_height_m]).all() or min(small_width_m,small_height_m)<=0:
        raise ValueError('Model dimensions must be finite positive meters')
    width={'small':small_width_m,'large':.225}.get(armor.type)
    height=small_height_m if armor.type=='small' else .055
    if width is None:raise ValueError('Unknown armor size')
    points=np.array([[0,width/2,-height/2],[0,width/2,height/2],
                     [0,-width/2,height/2],[0,-width/2,-height/2]],np.float64)
    k=np.asarray(info.k,np.float64).reshape(3,3);d=np.asarray(info.d,np.float64)
    if k[0,0]<=0 or k[1,1]<=0 or info.distortion_model!='plumb_bob' or len(d)!=5:
        raise ValueError('Calibrated plumb_bob CameraInfo is required')
    rvec=cv2.Rodrigues(rotation)[0]
    pixels=cv2.projectPoints(points,rvec,t,k,d)[0].reshape(-1,2)
    if not np.isfinite(pixels).all():raise ValueError('Invalid projected points')
    return pixels,dict(number=armor.number,type=armor.type,xyz_m=t.tolist(),
                       range_m=float(np.linalg.norm(t)),depth_m=float(t[2]))
