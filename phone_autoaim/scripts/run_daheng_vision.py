"""Supervise real camera, selected vision backend, preview and recorded diagnostics."""
import argparse
from datetime import datetime,timezone
import fcntl
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import threading
import time
import yaml
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo,Image
from std_msgs.msg import String
from auto_aim_interfaces.msg import Armors
from ament_index_python.packages import get_package_share_directory

ROOT=Path(__file__).resolve().parents[1]


class Monitor(Node):
    def __init__(self,namespace,show_angles=False):
        super().__init__('real_vision_monitor')
        self.info=None;self.camera_status=None;self.view_status=None;self.window_status=None
        self.images=0;self.armors=0;self.pose_frames=0;self.last_image_wall=0.
        self.last_view_wall=0.
        base='/'+namespace
        self.subs=[
            self.create_subscription(CameraInfo,base+'/front_industrial_camera/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data),
            self.create_subscription(Image,base+'/front_industrial_camera/image',self.on_image,qos_profile_sensor_data),
            self.create_subscription(Armors,base+'/detector/armors',self.on_armors,qos_profile_sensor_data),
            self.create_subscription(String,base+'/front_industrial_camera/status',self.on_camera,10),
            self.create_subscription(String,base+'/vision/status',self.on_view,10)]
        self.subs.append(self.create_subscription(String,base+'/vision/window_status',lambda m:setattr(self,'window_status',json.loads(m.data)),10))
        if show_angles:
            print('[PHONE] pitch=-- yaw=-- | waiting for detection (degrees; pitch up is negative)',flush=True)
            self.angle_timer=self.create_timer(.5,self.print_angles)
    def on_image(self,_m):self.images+=1;self.last_image_wall=time.monotonic()
    def on_armors(self,m):self.armors+=1;self.pose_frames+=bool(m.armors)
    def on_camera(self,m):self.camera_status=json.loads(m.data)
    def on_view(self,m):
        self.view_status=json.loads(m.data);self.last_view_wall=time.monotonic()
    def print_angles(self):
        status=self.view_status
        if status is None:
            state='waiting for detection'
        elif time.monotonic()-self.last_view_wall>1 or status.get('input_stale'):
            state='input_stale'
        else:
            state=status.get('tracker_state','unknown')
            state+=f' | accepted={len(status.get("targets",[]))}'
            pitch,yaw=status.get('pitch_rad'),status.get('yaw_rad')
            # Display existing diagnostic candidates only; radians -> degrees,
            # preserving Tongji's negative-up pitch and reference frame.
            if (status.get('aim_control_candidate') and
                    all(isinstance(v,(int,float)) and math.isfinite(v) for v in (pitch,yaw))):
                if not status.get('observed_armor'):
                    state+=' | prediction-only'
                print(f'[PHONE] pitch={math.degrees(pitch):+.3f} deg yaw={math.degrees(yaw):+.3f} deg | {state}',flush=True)
                return
            if status.get('tracker_state')=='detecting':
                state+=' | confirming target'
            elif not status.get('targets') and status.get('tracker_state')=='lost':
                state+=' | no accepted armor'
            elif isinstance(status.get('observation_age_s'),(int,float)) and status['observation_age_s']>=.25:
                state+=f' | observation expired ({status["observation_age_s"]*1000:.0f} ms)'
            else:
                state+=' | no valid angle candidate'
        print(f'[PHONE] pitch=-- yaw=-- | {state}',flush=True)
    def camera_ready(self):
        c=self.info;s=self.camera_status
        return bool(self.images>=3 and time.monotonic()-self.last_image_wall<2 and c is not None and c.k[0]>0 and c.k[4]>0 and
                    c.distortion_model=='plumb_bob' and len(c.d)==5 and s and s.get('calibrated'))
    def snapshot(self):
        return dict(camera_images_received=self.images,detector_messages=self.armors,
            pose_frames_observed=self.pose_frames,camera_status=self.camera_status,view_status=self.view_status,window_status=self.window_status)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--color',choices=['both','blue','red'],default='both')
    parser.add_argument('--profile',choices=['standard','phone'],default='standard')
    parser.add_argument('--engine',choices=['tongji','polarbear'],default='tongji')
    parser.add_argument('--detector',choices=['traditional'],default='traditional')
    parser.add_argument('--lightbar-preprocessing',choices=['gray','hsv'],default='gray',
                        help='phone Tongji traditional detector only; hsv is an explicit comparison mode')
    parser.add_argument('--bullet-speed',type=float,default=20.,help='configured nominal m/s, not measured muzzle speed')
    parser.add_argument('--orientation-mode',choices=['fixed_camera','imu'],default='fixed_camera')
    parser.add_argument('--extrinsics',type=Path,help='measured R_camera2gimbal, t_camera2gimbal, R_gimbal2imubody YAML with calibrated:true')
    parser.add_argument('--armor-size',choices=['small','large','auto'],default='small')
    parser.add_argument('--exposure-us',type=float,default=30000.)
    parser.add_argument('--gain-db',type=float,default=12.)
    parser.add_argument('--frame-rate',type=float,default=10.)
    parser.add_argument('--binary-thres',type=int,default=160)
    parser.add_argument('--classifier-threshold',type=float,default=.7)
    parser.add_argument('--domain',type=int,default=218)
    parser.add_argument('--namespace',default='red_standard_robot1')
    parser.add_argument('--headless',action='store_true')
    parser.add_argument('--record-images',action='store_true')
    parser.add_argument('--duration',type=float,default=0.,help='bounded software/stream check in seconds; 0 runs until stopped')
    parser.add_argument('--stop',action='store_true',help='stop this entry point in the selected domain')
    args=parser.parse_args()
    if args.profile=='phone' and args.armor_size!='small':parser.error('Phone profile requires --armor-size small')
    if args.lightbar_preprocessing=='hsv' and (args.profile!='phone' or args.engine!='tongji' or args.detector!='traditional'):
        parser.error('HSV lightbar preprocessing requires the phone profile, Tongji engine and traditional detector')
    if not np.isfinite(args.bullet_speed) or args.bullet_speed<14:parser.error('Tongji bullet speed must be >=14m/s')
    if args.engine=='tongji' and args.orientation_mode=='imu' and args.extrinsics is None:parser.error('IMU mode needs --extrinsics with measured transforms')
    if not 0<=args.domain<=232:parser.error('domain must be 0..232')
    if not 0<=args.binary_thres<=255 or not 0<args.classifier_threshold<=1:parser.error('Invalid detector thresholds')
    if args.exposure_us<=0 or args.frame_rate<=0 or args.duration<0:parser.error('Invalid acquisition duration/rate/exposure')
    args.namespace=args.namespace.strip('/')
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_/]*',args.namespace):parser.error('Invalid namespace')
    pid_path=ROOT/'runs'/f'.real_vision_{args.domain}.pid'
    if args.stop:
        if not pid_path.exists():print('No managed vision session in this domain.');return 0
        pid=int(pid_path.read_text())
        try:command=Path(f'/proc/{pid}/cmdline').read_bytes()
        except FileNotFoundError:print('Session has already stopped.');return 0
        if str(Path(__file__).resolve()).encode() not in command:raise RuntimeError('PID no longer belongs to this script; refusing to signal it')
        os.kill(pid,signal.SIGINT)
        deadline=time.monotonic()+35
        while pid_path.exists() and time.monotonic()<deadline:time.sleep(.2)
        print('Stopped and saved.' if not pid_path.exists() else 'Shutdown still in progress; inspect session logs.')
        return 0 if not pid_path.exists() else 1
    (ROOT/'runs').mkdir(exist_ok=True)
    lock=(ROOT/'runs'/f'.real_vision_{args.domain}.lock').open('w')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:parser.error('Vision is already running; use --stop first')
    prefix=('tongji_phone_' if args.profile=='phone' else 'tongji_aim_') if args.engine=='tongji' else ('phone_armor_' if args.profile=='phone' else 'real_vision_')
    run=ROOT/'runs'/datetime.now(timezone.utc).strftime(prefix+'%Y%m%dT%H%M%S_%fZ');run.mkdir()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR=str(run/'ros_logs'))
    pid_path.write_text(str(os.getpid()))
    configuration={k:str(v) if isinstance(v,Path) else v for k,v in vars(args).items()}
    result=dict(running=True,configuration=configuration,camera_owned=False,
                physical_armor_accuracy_verified=False,physical_armor_validation='pending actual powered armor and measured distance')
    if args.profile=='phone':
        result.update(phone_image_range_accuracy_verified=False,
                      physical_armor_validation='phone-screen test only; not a real armor accuracy test')
    print('Real vision run:',run,flush=True)
    print('Q / ESC / close preview or Ctrl+C stops detection. No gimbal or fire nodes are launched.',flush=True)
    processes={};logs={};readers={};stopping=False;monitor=None
    def stop(_s,_f):
        nonlocal stopping
        stopping=True
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,stop)
    def save():
        if monitor is not None:result.update(monitor.snapshot())
        temporary=run/'result.json.tmp';temporary.write_text(json.dumps(result,indent=2)+'\n');temporary.replace(run/'result.json')
    def start(name,command,echo=True):
        logs[name]=(run/(name+'.log')).open('w')
        p=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,bufsize=1,start_new_session=True,cwd=run)
        processes[name]=p
        def relay():
            for line in p.stdout:
                logs[name].write(line);logs[name].flush()
                if echo:print('['+name+'] '+line,end='',flush=True)
        readers[name]=threading.Thread(target=relay,daemon=True);readers[name].start()
    def finish(name):
        p=processes.get(name)
        if p is None:return
        if p.poll() is None:
            os.killpg(p.pid,signal.SIGINT)
            try:p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                result.setdefault('forced_stops',[]).append(name);os.killpg(p.pid,signal.SIGTERM)
                try:p.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=5)
        readers[name].join(timeout=3);result[name+'_exit']=p.returncode
    def spin():
        if stopping:raise InterruptedError('Stopped during startup')
        for name,p in processes.items():
            if p.poll() is not None:
                if name=='view' and p.returncode==0:raise StopIteration('preview_closed')
                raise RuntimeError(f'{name} exited {p.returncode}; inspect {run}/{name}.log')
        rclpy.spin_once(monitor,timeout_sec=.1)
    try:
        filename='phone_detector.yaml' if args.profile=='phone' else 'detector.yaml'
        config=Path(get_package_share_directory('sentry_real_vision'))/'config'/filename
        geometry=yaml.safe_load(config.read_text())['/**']['ros__parameters']
        model_width=float(geometry['pnp.small_width_mm']);model_height=float(geometry['pnp.small_height_mm'])
        result['small_model_dimensions_mm']=[model_width,model_height]
        print(f'PROFILE: {args.profile} | bar center spacing {model_width:g} mm | bar length {model_height:g} mm',flush=True)
        shutil.copy2(config,run/'detector_base.yaml')
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
        monitor=Monitor(args.namespace,show_angles=args.profile=='phone' and args.engine=='tongji')
        base='/'+args.namespace
        topics=[base+'/front_industrial_camera/camera_info',base+'/front_industrial_camera/status',
            base+'/front_industrial_camera/frame_metadata',base+'/detector/armors',base+'/detector/debug_lights',
            base+'/detector/debug_armors',base+'/vision/status',base+'/vision/image/compressed']
        if args.record_images:topics.extend([base+'/front_industrial_camera/image',base+'/detector/debug_img'])
        if args.engine=='tongji':topics.extend([base+'/tongji/status',base+'/tongji/target',base+'/tongji/aim',base+'/tongji/gimbal_imu',base+'/vision/window_status'])
        start('bag',['ros2','bag','record','--max-bag-size','1073741824','-o',str(run/'bag'),*topics],False)
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:spin()
        if monitor.count_publishers(base+'/detector/armors'):
            raise RuntimeError('A detector is already publishing here; stop it or use a separate domain')
        if not monitor.count_publishers(base+'/front_industrial_camera/image'):
            result['camera_owned']=True
            start('camera',[str(ROOT/'start_daheng_camera.sh'),'--domain',str(args.domain),
                'namespace:='+args.namespace,'exposure_us:='+str(args.exposure_us),'gain_db:='+str(args.gain_db),
                'frame_rate:='+str(args.frame_rate)])
        else:print('Reusing running camera; its current exposure/gain remain in effect.',flush=True)
        deadline=time.monotonic()+20
        while not monitor.camera_ready():
            if time.monotonic()>deadline:raise TimeoutError('Need fresh calibrated real camera images; check calibration YAML, SDK and USB')
            spin()
        c=monitor.info
        result['loaded_calibration']=dict(width=int(c.width),height=int(c.height),distortion_model=c.distortion_model,
                                          k=[float(v) for v in c.k],d=[float(v) for v in c.d])
        color={'red':0,'blue':1,'both':2}[args.color]
        if args.engine=='tongji':
            share=Path(get_package_share_directory('sentry_tongji_autoaim'))
            core=yaml.safe_load((share/'config/core.yaml').read_text())
            core.update(camera_matrix=result['loaded_calibration']['k'],distort_coeffs=result['loaded_calibration']['d'],
                image_width=c.width,image_height=c.height,small_width_m=model_width/1000,small_height_m=model_height/1000,
                big_width_m=.225,big_height_m=.055,armor_pitch_deg=0 if args.profile=='phone' else 15,
                single_plate_mode=args.profile=='phone',enemy_color='red' if args.color=='red' else 'blue',
                min_confidence=args.classifier_threshold,threshold=args.binary_thres,
                classify_model=str(share/'vendor/tongji/assets/tiny_resnet.onnx'),
                yolo11_model_path=str(share/'vendor/tongji/assets/yolo11.xml'),extrinsics_calibrated=False)
            if args.profile=='phone':
                # A screen is one plate, with no rotating robot center. Keep
                # planar normal changes out of the translation estimate.
                core['single_plate_radius_m']=0.0
                result['phone_tracking_model']=dict(type='single_plate_point',radius_m=0.0)
                print('PHONE TRACKING: single-plate point model | radius=0.000 m',flush=True)
                if args.detector=='traditional':
                    if args.lightbar_preprocessing=='hsv':
                        core['use_hsv_preprocessing']=True
                        result['phone_lightbar_preprocessing']='hsv_value_and_hue_votes'
                        print('PHONE LIGHTBARS: HSV V threshold + hue votes | saturation>=60',flush=True)
                    else:
                        result['phone_lightbar_preprocessing']='gray_threshold_and_bgr_sums'
                        print('PHONE LIGHTBARS: grayscale threshold + BGR color sums',flush=True)
            if args.extrinsics is not None:
                extrinsics=yaml.safe_load(args.extrinsics.expanduser().read_text())
                if not extrinsics.get('calibrated'):raise ValueError('Extrinsics file is not marked calibrated')
                for key in ['R_camera2gimbal','R_gimbal2imubody']:
                    matrix=np.asarray(extrinsics[key],float).reshape(3,3)
                    if not np.isfinite(matrix).all() or not np.allclose(matrix@matrix.T,np.eye(3),atol=1e-3) or not np.isclose(np.linalg.det(matrix),1.,atol=1e-3):raise ValueError('Invalid rotation '+key)
                    core[key]=matrix.reshape(-1).tolist()
                translation=np.asarray(extrinsics['t_camera2gimbal'],float).reshape(3)
                if not np.isfinite(translation).all():raise ValueError('Invalid camera translation')
                core['t_camera2gimbal']=translation.tolist();core['extrinsics_calibrated']=True
            runtime=run/'tongji_runtime.yaml';runtime.write_text(yaml.safe_dump(core,sort_keys=False))
            (run/'logs').mkdir(exist_ok=True)
            result['reference_assumption']='fixed upright camera, virtual muzzle at camera origin' if args.orientation_mode=='fixed_camera' else 'measured transforms and time-matched IMU'
            result['hardware_command_sent']=False
            start('detector',['ros2','run','sentry_tongji_autoaim','tongji_autoaim_node','--ros-args','-r','__ns:='+base,
                '-p','config_path:='+str(runtime),'-p','profile:='+args.profile,'-p','color:='+args.color,
                '-p','expected_armor_type:='+args.armor_size,'-p','detector:='+args.detector,
                '-p','bullet_speed:='+str(args.bullet_speed),'-p','orientation_mode:='+args.orientation_mode])
            start('view',['ros2','run','sentry_tongji_autoaim','tongji_view.py','--ros-args','-r','__ns:='+base,
                '-p','display:='+str(not args.headless).lower()])
        else:
            start('detector',['ros2','run','armor_detector_opencv','armor_detector_opencv_node','--ros-args',
                '-r','__ns:='+base,'--params-file',str(config),'-p','detect_color:='+str(color),
                '-p','expected_armor_type:='+args.armor_size,'-p','binary_thres:='+str(args.binary_thres),
                '-p','classifier_threshold:='+str(args.classifier_threshold)])
            start('view',['ros2','run','sentry_real_vision','armor_view','--ros-args','-r','__ns:='+base,
                '-p','display:='+str(not args.headless).lower(),'-p','color:='+args.color,
                '-p','profile:='+args.profile,'-p','pnp.small_width_mm:='+str(model_width),
                '-p','pnp.small_height_mm:='+str(model_height)])
        deadline=time.monotonic()+20
        while not monitor.view_status or not monitor.view_status.get('processed_images') or (args.engine=='tongji' and (not monitor.window_status or not monitor.window_status.get('received_frames'))):
            if time.monotonic()>deadline:raise TimeoutError('Detector preview has not received images; inspect detector/view logs')
            spin()
        print('READY: real camera -> '+args.engine+' detection/PnP -> '+('tracking/prediction/ballistics -> ' if args.engine=='tongji' else '')+'preview. Diagnostic outputs only.',flush=True)
        if args.profile=='phone':print('PHONE TEST: keep screen zoom fixed; validate range against measured camera-to-screen distance.',flush=True)
        else:print('Physical identification/range accuracy requires an actual powered armor plate.',flush=True)
        result['ready']=True
        ready=time.monotonic();last_save=0.
        while not stopping:
            view=processes['view']
            if view.poll() is not None and view.returncode==0:
                result['stop_reason']='preview_closed';break
            spin()
            if time.monotonic()-monitor.last_image_wall>3:
                raise RuntimeError('Real camera image stream stopped for more than three seconds')
            if args.duration and time.monotonic()-ready>=args.duration:
                result['stop_reason']='bounded_check_complete';break
            if time.monotonic()-last_save>=1:save();last_save=time.monotonic()
        result.setdefault('stop_reason','user_signal')
    except StopIteration:result['stop_reason']='preview_closed'
    except InterruptedError:result['stop_reason']='user_signal' if result.get('ready') else 'user_signal_during_startup'
    except Exception as error:
        result['error']=str(error);print(str(error),flush=True)
    finally:
        integration_ok=bool(monitor and monitor.camera_ready() and monitor.armors and
            monitor.view_status and monitor.view_status.get('processed_images') and not result.get('error'))
        for name in ['view','detector','camera','bag']:
            try:finish(name)
            except Exception as error:result.setdefault('cleanup_errors',[]).append(name+': '+str(error))
        result['bag_complete']=(run/'bag/metadata.yaml').exists() and result.get('bag_exit')==0
        result['integration_check_passed']=bool(integration_ok and result['bag_complete'] and
            not result.get('cleanup_errors') and not result.get('forced_stops'))
        result['running']=False;save()
        if monitor is not None:monitor.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        for name,f in logs.items():
            if not readers[name].is_alive():f.close()
        pid_path.unlink(missing_ok=True);lock.close()
    return 0 if result.get('bag_complete') and not result.get('error') and not result.get('cleanup_errors') and not result.get('forced_stops') else 1


if __name__=='__main__':raise SystemExit(main())
