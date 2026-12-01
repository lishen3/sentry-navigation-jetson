"""Start standard ROS monocular calibration after one real image and service are ready."""
import argparse
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from datetime import datetime,timezone

ROOT=Path(__file__).resolve().parents[1]


def command(size,square,namespace,pattern='circles'):
    if not re.fullmatch(r'[0-9]+x[0-9]+',size):raise ValueError('--size is grid point columns x rows, e.g. 7x7')
    if min(map(int,size.split('x')))<3:raise ValueError('Need >=3 grid points in each direction')
    if not 0<square<1:raise ValueError('--square is circle center spacing (chessboard: square edge) in meters, in (0,1)')
    if pattern not in ['circles','acircles','chessboard']:raise ValueError('Unsupported calibration pattern')
    base='/'+namespace.strip('/')+'/front_industrial_camera'
    return [sys.executable,str(ROOT/'scripts/cameracalibrator_daheng.py'),'--size',size,'--square',str(square),
        '--pattern',pattern,'--camera_name','front_industrial_camera','--no-service-check','--ros-args',
        '-r','image:='+base+'/image','-r','camera/set_camera_info:='+base+'/set_camera_info']


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--size',default='7x7',help='circle columns x rows (chessboard: INNER corners); default 7x7')
    parser.add_argument('--square',default=.040,type=float,help='circle CENTER SPACING in meters; default 0.040')
    parser.add_argument('--pattern',default='circles',choices=['circles','acircles','chessboard'])
    parser.add_argument('--namespace',default='red_standard_robot1')
    parser.add_argument('--domain',type=int,default=218)
    parser.add_argument('--dry-run',action='store_true')
    args=parser.parse_args()
    try:cmd=command(args.size,args.square,args.namespace,args.pattern)
    except ValueError as error:parser.error(str(error))
    if not 0<=args.domain<=232:parser.error('domain must be 0..232')
    if args.dry_run:print(json.dumps(cmd,ensure_ascii=False));return 0
    run=ROOT/'runs'/datetime.now(timezone.utc).strftime('camera_calibration_%Y%m%dT%H%M%S_%fZ')
    run.mkdir(parents=True)
    result=dict(pattern=args.pattern,size=args.size,center_spacing_m=args.square,domain=args.domain,
                command=cmd,real_calibration_claimed=False)
    def save():
        (run/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print('Calibration session:',run,flush=True)
    import os
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),ROS_LOCALHOST_ONLY='1')
    from ament_index_python.packages import get_package_prefix,PackageNotFoundError
    try:get_package_prefix('camera_calibration')
    except PackageNotFoundError:
        print('Install the official ROS calibration tool: sudo apt install ros-humble-camera-calibration')
        result['error']='ROS camera_calibration not installed';save()
        return 2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from sensor_msgs.srv import SetCameraInfo
    rclpy.init();node=rclpy.create_node('daheng_calibration_preflight');received=[]
    base='/'+args.namespace.strip('/')+'/front_industrial_camera'
    sub=node.create_subscription(Image,base+'/image',lambda m:received.append((m.width,m.height)),qos_profile_sensor_data)
    service=node.create_client(SetCameraInfo,base+'/set_camera_info');deadline=time.monotonic()+30
    try:
        while not received or not service.service_is_ready():
            if time.monotonic()>deadline:raise TimeoutError('Start the Daheng camera first; need a real image and set_camera_info service')
            rclpy.spin_once(node,timeout_sec=.1)
        print('Calibration input dimensions:',received[-1],flush=True)
    except KeyboardInterrupt:
        result['tool_exit']=130;result['stopped_during_preflight']=True;save();return 130
    except Exception as error:
        print(str(error));result['error']=str(error);save();return 2
    finally:node.destroy_node();rclpy.shutdown()
    print('CALIBRATE → inspect result → SAVE → COMMIT. COMMIT persists YAML through the camera service.',flush=True)
    started=time.time()
    try:
        result['tool_exit']=subprocess.call(cmd)
    except KeyboardInterrupt:result['tool_exit']=130
    finally:
        archive=Path('/tmp/calibrationdata.tar.gz')
        if archive.exists() and archive.stat().st_mtime>=started:
            shutil.copy2(archive,run/archive.name);result['saved_archive']=archive.name
        save()
    return result['tool_exit']


if __name__=='__main__':raise SystemExit(main())
