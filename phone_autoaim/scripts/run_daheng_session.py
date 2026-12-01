"""Record camera metadata and supervise acquisition; raw image recording is opt-in."""
import argparse
from datetime import datetime,timezone
import json
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

ROOT=Path(__file__).resolve().parents[1]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain',type=int,default=218)
    parser.add_argument('--probe',action='store_true')
    parser.add_argument('--record-images',action='store_true')
    parser.add_argument('launch_args',nargs='*',help='ROS launch overrides, e.g. serial_number:=YOUR_SERIAL')
    args=parser.parse_args()
    if not 0<=args.domain<=232:parser.error('domain must be 0..232')
    if any(':=' not in arg for arg in args.launch_args):parser.error('launch overrides use name:=value')
    os.environ.update(ROS_DOMAIN_ID=str(args.domain),ROS_LOCALHOST_ONLY='1')
    if args.probe:
        return subprocess.call(['ros2','run','sentry_daheng_camera','daheng_probe'])
    from sentry_daheng_camera.backend import load_sdk
    run=ROOT/'runs'/datetime.now(timezone.utc).strftime('daheng_%Y%m%dT%H%M%S_%fZ');run.mkdir(parents=True)
    os.environ['ROS_LOG_DIR']=str(run/'ros_logs')
    result=dict(hardware_acceptance_performed=False,domain=args.domain,raw_images_recorded=args.record_images,
                calibration_quality_assessed=False,launch_overrides=args.launch_args)
    print('Camera run directory:',run,flush=True)
    processes={};logs={};readers={};stopping=False
    def stop(_s,_f):
        nonlocal stopping
        stopping=True
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,stop)
    def start(name,command):
        logs[name]=(run/(name+'.log')).open('w')
        if name=='camera':
            p=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                               start_new_session=True,text=True,bufsize=1)
            processes[name]=p
            def relay():
                for line in p.stdout:
                    logs[name].write(line);logs[name].flush()
                    print(line,end='',flush=True)
            readers[name]=threading.Thread(target=relay,daemon=True);readers[name].start()
        else:
            processes[name]=subprocess.Popen(command,stdout=logs[name],stderr=subprocess.STDOUT,start_new_session=True)
    def finish(name):
        p=processes.get(name)
        if p is None:return
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                result.setdefault('forced_stops',[]).append(name)
                os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=10)
        if name in readers:readers[name].join(timeout=5)
        result[name+'_exit']=p.returncode
    try:
        load_sdk()  # No camera/SDK means an explicit diagnostic; no fabricated frames.
        namespace='red_standard_robot1'
        for arg in args.launch_args:
            if arg.startswith('namespace:='):namespace=arg.split(':=',1)[1].strip('/')
        prefix='/'+namespace+'/front_industrial_camera'
        topics=[prefix+'/camera_info',prefix+'/status',prefix+'/frame_metadata']
        if args.record_images:topics.append(prefix+'/image')
        start('metadata_bag',['ros2','bag','record','--max-bag-size','1073741824','-o',str(run/'bag'),*topics])
        start('camera',['ros2','launch','--noninteractive','sentry_daheng_camera','camera.launch.py',*args.launch_args])
        while not stopping:
            for name,p in processes.items():
                if p.poll() is not None:raise RuntimeError(f'{name} exited {p.returncode}; inspect {run}/{name}.log')
            time.sleep(.1)
        result['stopped_by_user']=True
    except Exception as error:
        result['error']=str(error);print(str(error),flush=True)
    finally:
        finish('camera');finish('metadata_bag')
        result['bag_complete']=(run/'bag/metadata.yaml').exists() and result.get('metadata_bag_exit')==0
        for f in logs.values():f.close()
        (run/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    return 0 if result.get('stopped_by_user') and not result.get('error') and not result.get('forced_stops') else 1


if __name__=='__main__':raise SystemExit(main())
