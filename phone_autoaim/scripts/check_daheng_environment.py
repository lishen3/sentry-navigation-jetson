"""Read-only SDK/ROS dependency report; no device or motor commands."""
import ctypes.util
import importlib.util
import json
import os
from pathlib import Path


def main():
    report=dict(gxiapi_library=os.environ.get('DAHENG_GXIAPI_LIBRARY') or ctypes.util.find_library('gxiapi'),modules={})
    for name in ['gxipy','rclpy','sensor_msgs','camera_calibration','cv2','yaml']:
        spec=importlib.util.find_spec(name);report['modules'][name]=spec.origin if spec else None
    if report['modules']['gxipy']:
        try:__import__('gxipy');report['sdk_import_ok']=True
        except Exception as error:report.update(sdk_import_ok=False,sdk_error=str(error))
    else:report['sdk_import_ok']=False
    report['actual_camera_verified']=False
    print(json.dumps(report,indent=2))
    return 0 if report['sdk_import_ok'] else 2


if __name__=='__main__':raise SystemExit(main())
