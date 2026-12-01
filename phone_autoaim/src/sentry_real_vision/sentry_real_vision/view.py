"""Read-only, stamp-matched armor boxes, labels and metric PnP range."""
from collections import OrderedDict
import json
import signal
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Image,CameraInfo,CompressedImage
from std_msgs.msg import String
from auto_aim_interfaces.msg import Armors
from .geometry import pose_geometry


def stamp(header):return header.stamp.sec*1000000000+header.stamp.nanosec


class ArmorView(Node):
    def __init__(self):
        super().__init__('real_armor_view')
        self.declare_parameter('display',True);self.declare_parameter('color','both')
        self.declare_parameter('display_width',1280)
        self.declare_parameter('profile','standard')
        self.declare_parameter('pnp.small_width_mm',135.)
        self.declare_parameter('pnp.small_height_mm',55.)
        self.profile=self.get_parameter('profile').value
        self.model_mm=[float(self.get_parameter(k).value) for k in ['pnp.small_width_mm','pnp.small_height_mm']]
        if not np.isfinite(self.model_mm).all() or min(self.model_mm)<=0:raise ValueError('Invalid PnP model dimensions')
        self.display=bool(self.get_parameter('display').value)
        self.color=self.get_parameter('color').value
        self.max_width=int(self.get_parameter('display_width').value)
        if not 320<=self.max_width<=2560:raise ValueError('display_width must be 320..2560')
        self.window='Daheng Armor Detection - Q/ESC to stop, B for binary'
        if self.profile=='phone':self.window=f'Phone Armor Image {self.model_mm[0]:g}x{self.model_mm[1]:g}mm - Q/ESC to stop, B for binary'
        self.binary_window='Daheng detector binary';self.show_binary=False;self.stopping=False
        self.images=OrderedDict();self.armors=OrderedDict();self.info=None;self.binary=None
        self.frames=0;self.positive_frames=0;self.targets=[];self.last_rendered=-1
        self.preview=None;self.last_received=0.;self.last_dimensions=None;self.source_header=None
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.subs=[self.create_subscription(Image,'detector/debug_img',self.on_image,qos),
            self.create_subscription(Armors,'detector/armors',self.on_armors,qos_profile_sensor_data),
            self.create_subscription(CameraInfo,'front_industrial_camera/camera_info',self.on_info,qos_profile_sensor_data),
            self.create_subscription(Image,'detector/binary_img',lambda m:setattr(self,'binary',m),qos)]
        self.image_pub=self.create_publisher(Image,'vision/image',qos)
        self.jpeg_pub=self.create_publisher(CompressedImage,'vision/image/compressed',qos)
        self.status_pub=self.create_publisher(String,'vision/status',10)
        self.timer=self.create_timer(.10,self.render)
        self.status_timer=self.create_timer(.5,self.status)
        if self.display:
            cv2.namedWindow(self.window,cv2.WINDOW_NORMAL);cv2.resizeWindow(self.window,1280,900)

    def on_info(self,msg):self.info=msg
    def on_image(self,msg):
        self.images[stamp(msg.header)]=(msg,time.monotonic());self.frames+=1
        while len(self.images)>3:self.images.popitem(last=False)
    def on_armors(self,msg):
        self.armors[stamp(msg.header)]=msg
        while len(self.armors)>10:self.armors.popitem(last=False)

    def render(self):
        matched=[k for k in self.images if k>self.last_rendered and k in self.armors]
        delayed=[k for k,(_,when) in self.images.items() if k>self.last_rendered and time.monotonic()-when>.3]
        key=max(matched) if matched else max(delayed) if delayed else None
        changed=False
        if key is not None:
            msg,received=self.images[key]
            if msg.encoding not in ['rgb8','bgr8'] or msg.step<msg.width*3:return
            pixels=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3]
            pixels=pixels.reshape(msg.height,msg.width,3)
            bgr=cv2.cvtColor(pixels,cv2.COLOR_RGB2BGR) if msg.encoding=='rgb8' else pixels.copy()
            scale=min(1.,self.max_width/msg.width)
            preview=cv2.resize(bgr,(round(msg.width*scale),round(msg.height*scale)))
            targets=[];result=self.armors.get(key)
            valid=self.info is not None and (self.info.width,self.info.height)==(msg.width,msg.height)
            if result is not None and result.header.frame_id==msg.header.frame_id and valid:
                for armor in result.armors:
                    try:points,detail=pose_geometry(armor,self.info,self.model_mm[0]/1000,self.model_mm[1]/1000)
                    except ValueError:continue
                    display_points=np.rint(points*scale).astype(np.int32)
                    cv2.polylines(preview,[display_points],True,(0,255,0),2,cv2.LINE_AA)
                    x,y=display_points.mean(axis=0).astype(int)
                    x=max(8,min(x,preview.shape[1]-380));y=max(100,min(y,preview.shape[0]-48))
                    label=f'ID {detail["number"]} {detail["type"]} | R {detail["range_m"]:.3f} m'
                    cv2.putText(preview,label,(x,y),cv2.FONT_HERSHEY_SIMPLEX,.62,(0,255,0),2,cv2.LINE_AA)
                    xyz=detail['xyz_m']
                    cv2.putText(preview,f'X {xyz[0]:+.3f}  Y {xyz[1]:+.3f}  Z {xyz[2]:.3f} m',
                                (x,y+24),cv2.FONT_HERSHEY_SIMPLEX,.55,(0,255,255),1,cv2.LINE_AA)
                    targets.append(detail)
            self.targets=targets;self.positive_frames+=bool(targets)
            self.preview=preview;self.last_received=received;self.last_dimensions=[msg.width,msg.height]
            self.source_header=msg.header;self.last_rendered=key;changed=True
        if self.preview is None:
            shown=np.zeros((540,960,3),np.uint8)
        else:shown=self.preview.copy()
        age=time.monotonic()-self.last_received if self.last_received else None
        fresh=age is not None and age<1.
        cv2.rectangle(shown,(0,0),(shown.shape[1],76),(25,25,25),-1)
        title=f'DAHENG / POLARBEAR | {self.color.upper()} | {self.last_dimensions} | armors {len(self.targets)}'
        if self.profile=='phone':title=f'PHONE IMAGE TEST | {self.model_mm[0]:g}x{self.model_mm[1]:g} mm | {self.color.upper()} | armors {len(self.targets)}'
        cv2.putText(shown,title,(10,27),cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),1,cv2.LINE_AA)
        if not fresh:label='WAITING / STALE IMAGE - check camera and detector'
        elif self.targets:label='R = camera-to-armor distance; XYZ in optical frame: right/down/forward'
        else:label='No accepted armor. Need powered light bars + readable number. B: binary view'
        if fresh and not self.targets and self.profile=='phone':
            label='Show full phone picture: upright bars, readable digit, fixed image zoom. B: binary'
        cv2.putText(shown,label,(10,58),cv2.FONT_HERSHEY_SIMPLEX,.55,
                    (100,255,100) if fresh else (0,80,255),1,cv2.LINE_AA)
        if changed:
            h,w=shown.shape[:2]
            self.image_pub.publish(Image(header=self.source_header,height=h,width=w,encoding='bgr8',
                is_bigendian=0,step=w*3,data=shown.tobytes()))
            if self.jpeg_pub.get_subscription_count():
                ok,jpeg=cv2.imencode('.jpg',shown,[cv2.IMWRITE_JPEG_QUALITY,85])
                if ok:self.jpeg_pub.publish(CompressedImage(header=self.source_header,format='jpeg',data=jpeg.tobytes()))
        if self.display:
            cv2.imshow(self.window,shown)
            if self.show_binary and self.binary is not None:
                m=self.binary
                raw=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width]
                cv2.imshow(self.binary_window,cv2.resize(raw,(960,round(m.height*960/m.width))))
            keypress=cv2.waitKey(1)&0xff
            if keypress==ord('b'):
                self.show_binary=not self.show_binary
                if not self.show_binary:
                    try:cv2.destroyWindow(self.binary_window)
                    except cv2.error:pass
                else:cv2.namedWindow(self.binary_window,cv2.WINDOW_NORMAL)
            try:
                visible=cv2.getWindowProperty(self.window,cv2.WND_PROP_VISIBLE)
                # GTK3 reports -1 for this unsupported property even while the
                # window is visible. Its image rectangle is supported instead.
                if visible<0:
                    rectangle=cv2.getWindowImageRect(self.window)
                    window_open=rectangle[2]>0 and rectangle[3]>0
                else:window_open=visible>=1
            except cv2.error:window_open=False
            if keypress in [27,ord('q')] or not window_open:
                self.stopping=True

    def status(self):
        self.status_pub.publish(String(data=json.dumps(dict(processed_images=self.frames,
            pose_frames_displayed=self.positive_frames,image_size=self.last_dimensions,
            image_age_wall_s=time.monotonic()-self.last_received if self.last_received else None,
            targets=self.targets,range_units='m',frame='camera optical: x right / y down / z forward',
            profile=self.profile,small_model_dimensions_mm=self.model_mm,
            physical_target_accuracy_verified=False))))


def main():
    stopping=False;node=None
    def stop(_s,_f):
        nonlocal stopping
        stopping=True
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,stop)
    try:
        node=ArmorView()
        while rclpy.ok() and not stopping and not node.stopping:rclpy.spin_once(node,timeout_sec=.05)
    finally:
        if node is not None:
            if node.display:cv2.destroyAllWindows()
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
