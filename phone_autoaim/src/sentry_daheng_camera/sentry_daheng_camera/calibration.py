"""ROS-compatible YAML calibration with geometry binding and atomic persistence."""
from copy import deepcopy
import os
from pathlib import Path
import tempfile
import numpy as np
import yaml


def validate(data,width,height):
    if int(data['image_width'])!=width or int(data['image_height'])!=height:
        raise ValueError('Calibration resolution differs from actual acquisition; scaling is not automatic')
    for name,shape in [('camera_matrix',(3,3)),('rectification_matrix',(3,3)),('projection_matrix',(3,4))]:
        value=data[name]
        if (value['rows'],value['cols'])!=shape:raise ValueError('Invalid matrix shape: '+name)
        a=np.asarray(value['data'],dtype=float)
        if a.size!=shape[0]*shape[1] or not np.isfinite(a).all():raise ValueError('Invalid matrix data: '+name)
    k=np.asarray(data['camera_matrix']['data']).reshape(3,3)
    r=np.asarray(data['rectification_matrix']['data']).reshape(3,3)
    p=np.asarray(data['projection_matrix']['data']).reshape(3,4)
    if k[0,0]<=0 or k[1,1]<=0 or not np.allclose(k[2],[0,0,1]):raise ValueError('Invalid camera intrinsics')
    if not np.allclose(r@r.T,np.eye(3),atol=1e-3) or not np.isclose(np.linalg.det(r),1.,atol=1e-3):
        raise ValueError('Invalid rectification rotation')
    if p[0,0]<=0 or p[1,1]<=0 or not np.allclose(p[2],[0,0,1,0]):raise ValueError('Invalid projection matrix')
    d=data['distortion_coefficients'];values=np.asarray(d['data'],dtype=float)
    if d['rows']!=1 or d['cols']!=values.size or not np.isfinite(values).all():raise ValueError('Invalid distortion vector')
    model=data['distortion_model']
    allowed={'plumb_bob':{4,5},'rational_polynomial':{8,12,14}}
    if model not in allowed or values.size not in allowed[model]:raise ValueError('Unsupported distortion model/length')
    return deepcopy(data)


def bind_and_save(path,data,geometry):
    data=validate(data,int(geometry['Width']),int(geometry['Height']))
    data['daheng_geometry']=deepcopy(geometry)
    path=Path(path).expanduser();path.parent.mkdir(parents=True,exist_ok=True)
    descriptor,temporary=tempfile.mkstemp(prefix=path.name+'.',suffix='.tmp',dir=path.parent)
    try:
        with os.fdopen(descriptor,'w') as f:
            yaml.safe_dump(data,f,sort_keys=False);f.flush();os.fsync(f.fileno())
        os.replace(temporary,path)
    finally:
        if os.path.exists(temporary):os.unlink(temporary)
    return data


def load(path,geometry):
    data=yaml.safe_load(Path(path).expanduser().read_text())
    data=validate(data,int(geometry['Width']),int(geometry['Height']))
    bound=data.get('daheng_geometry')
    if bound is not None and bound!=geometry:raise ValueError('Calibration camera/lens/ROI/binning differs from actual camera profile')
    return data
