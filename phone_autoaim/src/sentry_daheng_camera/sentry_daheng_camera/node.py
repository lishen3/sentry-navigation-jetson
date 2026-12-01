"""Real Daheng image acquisition + SetCameraInfo. No motion or fire publishers."""
from copy import deepcopy
import json
from pathlib import Path
import re
import signal
import time
import traceback
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo,Image
from sensor_msgs.srv import SetCameraInfo
from std_msgs.msg import String
from .backend import GalaxyCamera
from . import calibration


def info_to_data(info,camera_name):
    def matrix(rows,cols,values):return dict(rows=rows,cols=cols,data=[float(x) for x in values])
    return dict(image_width=int(info.width),image_height=int(info.height),camera_name=camera_name,
                camera_matrix=matrix(3,3,info.k),distortion_model=info.distortion_model,
                distortion_coefficients=matrix(1,len(info.d),info.d),
                rectification_matrix=matrix(3,3,info.r),projection_matrix=matrix(3,4,info.p))


def data_to_info(data,header,width,height):
    msg=CameraInfo(header=deepcopy(header),width=width,height=height)
    if data is not None:
        msg.distortion_model=data['distortion_model'];msg.d=data['distortion_coefficients']['data']
        msg.k=data['camera_matrix']['data'];msg.r=data['rectification_matrix']['data'];msg.p=data['projection_matrix']['data']
    # K is calibrated directly in the delivered image coordinates. Keep ROS
    # binning/ROI neutral to avoid applying the physical ROI/binning a second time.
    return msg


class DahengCameraNode(Node):
    def __init__(self,camera_factory=GalaxyCamera,**kwargs):
        super().__init__('daheng_camera',**kwargs)
        self.camera=None;self.frames=0;self.empty=0;self.errors=0;self.calibrated=None
        defaults=dict(camera_name='front_industrial_camera',frame_id='front_industrial_camera_optical_frame',
            serial_number='',expected_model='',pixel_mode='auto',exposure_us=5000.,gain_db=0.,frame_rate=10.,
            width=0,height=0,trigger_mode='continuous',trigger_source='Line0',trigger_activation='RisingEdge',
            timeout_ms=100,camera_info_path='',calibration_save_path='',lens_id='',
            usb_transfer_size=1048576,usb_transfer_count=8)
        for name,value in defaults.items():self.declare_parameter(name,value)
        if self.get_parameter('use_sim_time').value:raise ValueError('Real camera requires use_sim_time=false')
        settings={key:self.get_parameter(key).value for key in defaults}
        if not 1<=settings['timeout_ms']<=1000:raise ValueError('timeout_ms must be 1..1000')
        if not settings['camera_name'] or settings['camera_name'].startswith('/'):
            raise ValueError('camera_name must be a nonempty relative topic name')
        try:
            self.camera=camera_factory(settings)
            self.geometry=self.camera.geometry
            self.width=int(self.geometry['Width']);self.height=int(self.geometry['Height'])
            self.camera_name=settings['camera_name'];self.frame_id=settings['frame_id'];self.timeout_ms=settings['timeout_ms']
            serial=re.sub(r'[^A-Za-z0-9_.-]','_',str(self.geometry['serial_number']))
            self.save_path=Path(settings['calibration_save_path'] or f'calibration/daheng_{serial}.yaml').expanduser()
            path=Path(settings['camera_info_path']).expanduser() if settings['camera_info_path'] else self.save_path
            if path.exists():
                self.calibrated=calibration.load(path,self.geometry)
                if 'daheng_geometry' not in self.calibrated:
                    self.get_logger().warning('Loaded YAML has no camera/ROI binding; verify lens and acquisition profile manually.')
            elif settings['camera_info_path']:raise FileNotFoundError(path)
            self.image_pub=self.create_publisher(Image,self.camera_name+'/image',qos_profile_sensor_data)
            self.info_pub=self.create_publisher(CameraInfo,self.camera_name+'/camera_info',qos_profile_sensor_data)
            self.meta_pub=self.create_publisher(String,self.camera_name+'/frame_metadata',10)
            self.health_pub=self.create_publisher(String,self.camera_name+'/status',10)
            self.service=self.create_service(SetCameraInfo,self.camera_name+'/set_camera_info',self.set_info)
            self.last_frame=time.monotonic()
            self.timer=self.create_timer(.001,self.acquire)
            self.health_timer=self.create_timer(1.,self.health)
            self.get_logger().info('Actual Daheng profile: '+json.dumps(self.geometry))
            self.get_logger().info('Actual acquisition settings: '+json.dumps(self.camera.settings_readback))
            self.get_logger().info(f'Calibration destination: {self.save_path.resolve()}')
            if not self.camera.is_color:
                self.get_logger().warning('Actual camera is MONO. Calibration is supported; red/blue armor discrimination requires color data.')
            if self.calibrated is None:self.get_logger().warning('UNCALIBRATED: CameraInfo K/D/R/P remain unset until real calibration is committed.')
        except Exception:
            self.close();self.destroy_node();raise

    def set_info(self,request,response):
        try:
            data=info_to_data(request.camera_info,self.camera_name)
            # State is changed only after a complete, durable write succeeds.
            saved=calibration.bind_and_save(self.save_path,data,self.geometry)
            self.calibrated=saved;response.success=True;response.status_message=str(self.save_path.resolve())
            self.get_logger().info('Saved actual camera calibration: '+response.status_message)
        except Exception as error:
            response.success=False;response.status_message=str(error)
        return response

    def acquire(self):
        try:
            frame=self.camera.read(self.timeout_ms)
            if frame is None:self.empty+=1;return
            pixels,encoding,metadata=frame
            if pixels.shape[:2]!=(self.height,self.width):raise ValueError('Frame dimensions do not match camera profile')
            height,width=pixels.shape[:2]
            image=Image(height=height,width=width,encoding=encoding,is_bigendian=0,
                        step=width*(3 if encoding=='rgb8' else 1),data=pixels.tobytes())
            image.header.frame_id=self.frame_id
            image.header.stamp=Time(nanoseconds=metadata['host_timestamp_ns']).to_msg()
            info=data_to_info(self.calibrated,image.header,width,height)
            self.image_pub.publish(image);self.info_pub.publish(info)
            metadata.update(timestamp_source='host_retrieval',hardware_clock_synchronized=False,
                            device_timestamp_units='SDK raw; not mapped to ROS/MCU time',
                            ros_stamp_ns=metadata['host_timestamp_ns'],encoding=encoding)
            self.meta_pub.publish(String(data=json.dumps(metadata)))
            self.frames+=1;self.errors=0;self.last_frame=time.monotonic()
        except Exception as error:
            self.errors+=1;self.get_logger().error(str(error))
            if self.errors>=3:raise RuntimeError('Repeated camera acquisition failures; stopping without fabricated frames') from error

    def health(self):
        age=time.monotonic()-self.last_frame
        self.health_pub.publish(String(data=json.dumps(dict(frames=self.frames,timeouts_or_invalid=self.empty,
            frame_age_wall_s=age,calibrated=self.calibrated is not None,is_color=self.camera.is_color,
            geometry=self.geometry,settings=self.camera.settings_readback,timestamp_source='host_retrieval',
            hardware_clock_synchronized=False))))

    def close(self):
        if self.camera is not None:self.camera.close();self.camera=None


def main(args=None):
    stopping=False;node=None
    def stop(_sig,_frame):
        nonlocal stopping
        stopping=True
    rclpy.init(args=args,signal_handler_options=SignalHandlerOptions.NO)
    for sig in [signal.SIGINT,signal.SIGTERM]:signal.signal(sig,stop)
    try:
        node=DahengCameraNode()
        while rclpy.ok() and not stopping:rclpy.spin_once(node,timeout_sec=.1)
        return 0
    except Exception:
        traceback.print_exc();return 1
    finally:
        if node is not None:node.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
