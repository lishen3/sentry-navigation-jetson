"""Galaxy SDK boundary. No SDK code or native libraries are bundled here."""
import importlib
import json
import math
import sys
import time
import cv2
import numpy as np


class CameraError(RuntimeError):
    pass


def load_sdk():
    try:
        return importlib.import_module('gxipy')
    except (ImportError,OSError) as error:
        raise CameraError('Galaxy SDK / gxipy unavailable. Install Daheng official Linux SDK and its '
                          'matching Python API for /usr/bin/python3; see docs/DAHENG_CAMERA.md. '
                          f'Original error: {error}') from error


def select_device(devices,serial):
    if serial:
        matches=[d for d in devices if str(d.get('sn',''))==serial]
        if len(matches)!=1:raise CameraError(f'Camera serial {serial!r} not uniquely found')
        return matches[0]
    if len(devices)!=1:
        raise CameraError(f'Found {len(devices)} cameras; connect one or set serial_number explicitly')
    return devices[0]


class Features:
    def __init__(self,device):
        self.device=device
        method=getattr(device,'get_remote_device_feature_control',None)
        self.remote=method() if callable(method) else None

    def feature(self,name,kind,required=True):
        result=getattr(self.device,name,None)
        modern=False
        if result is None and self.remote is not None:
            try:result=getattr(self.remote,f'get_{kind}_feature')(name);modern=True
            except Exception:
                if required:raise CameraError(f'Required camera feature unavailable: {name}')
        if result is not None and hasattr(result,'is_implemented') and not result.is_implemented():result=None
        if result is None and required:raise CameraError(f'Required camera feature unavailable: {name}')
        return result,modern

    def read(self,name,kind='int',required=False):
        f,_=self.feature(name,kind,required)
        if f is None:return None
        if hasattr(f,'is_readable') and not f.is_readable():
            if required:raise CameraError(f'Camera feature not readable: {name}')
            return None
        value=f.get()
        return value[1] if isinstance(value,tuple) else value

    def set(self,name,value,kind,required=True):
        f,modern=self.feature(name,kind,required)
        if f is None:return False
        if hasattr(f,'is_writable') and not f.is_writable():
            if required:raise CameraError(f'Camera feature not writable: {name}')
            return False
        if kind=='enum' and not modern:
            values=f.get_range()
            if value not in values:raise CameraError(f'{name}={value!r} unsupported; available: {list(values)}')
            f.set(values[value])
        else:f.set(value)
        actual=self.read(name,kind,required=True)
        equal=math.isclose(float(actual),float(value),rel_tol=.01,abs_tol=.001) if kind=='float' else actual==value
        if not equal:raise CameraError(f'{name} readback differs: requested {value!r}, got {actual!r}')
        return True


def decode_frame(array,pixel_format):
    """PFNC BayerRG8 is RGGB. Preserve mono; never fake color from grayscale."""
    array=np.asarray(array)
    if array.dtype!=np.uint8 or array.ndim!=2:raise CameraError('Expected an 8-bit mono/Bayer frame')
    if pixel_format=='Mono8':return np.ascontiguousarray(array).copy(),'mono8'
    if pixel_format=='BayerRG8':
        # Older OpenCV uses a two-letter alias with unintuitive naming. For an
        # RGGB mosaic, BayerBG2RGB is the correct RGB output (verified by tests).
        code=getattr(cv2,'COLOR_BayerRGGB2RGB',cv2.COLOR_BayerBG2RGB)
        return cv2.cvtColor(array,code),'rgb8'
    raise CameraError(f'Unsupported actual pixel format: {pixel_format}')


def configure_usb_stream(device,settings):
    """Keep USB URBs below the common Linux 16 MiB usbfs budget by default."""
    stream=device.data_stream[0]
    get_control=getattr(stream,'get_feature_control',None)
    control=get_control() if callable(get_control) else None
    readback={}
    for name,key,default in [('StreamTransferSize','usb_transfer_size',1048576),
                             ('StreamTransferNumberUrb','usb_transfer_count',8)]:
        value=int(settings.get(key,default))
        if value<=0:raise CameraError(key+' must be positive')
        feature=getattr(stream,name,None)
        if feature is None and control is not None:feature=control.get_int_feature(name)
        if feature is None:raise CameraError('USB stream feature unavailable: '+name)
        feature.set(value)
        actual=feature.get()
        if actual!=value:raise CameraError(f'{name} readback differs: requested {value}, got {actual}')
        readback[name]=actual
    return readback


class GalaxyCamera:
    def __init__(self,settings,sdk=None):
        self.device=None;self.streaming=False
        self.sdk=sdk if sdk is not None else load_sdk()
        self.manager=self.sdk.DeviceManager()
        try:
            _,devices=self.manager.update_device_list()
            self.identity=select_device(devices or [],settings.get('serial_number',''))
            self.device=self.manager.open_device_by_sn(self.identity['sn'])
            self.features=Features(self.device);f=self.features
            model=f.read('DeviceModelName','string') or self.identity.get('model_name','')
            if settings.get('expected_model') and settings['expected_model']!=model:
                raise CameraError(f'Actual model {model!r} differs from expected_model')
            color,_=f.feature('PixelColorFilter','enum',required=False)
            self.is_color=color is not None
            mode=settings.get('pixel_mode','auto')
            if mode not in ['auto','color','mono']:raise CameraError('pixel_mode must be auto, color or mono')
            if (mode=='color' and not self.is_color) or (mode=='mono' and self.is_color):
                raise CameraError(f'pixel_mode={mode} conflicts with actual camera color capability')
            self.pixel_format='BayerRG8' if self.is_color else 'Mono8'
            f.set('TriggerMode','Off','enum')
            f.set('AcquisitionMode','Continuous','enum',required=False)
            f.set('PixelFormat',self.pixel_format,'enum')
            pixel=f.feature('PixelFormat','enum')[0].get()
            self.pixel_code=pixel[0] if isinstance(pixel,tuple) else None
            for name,value in [('Width',settings.get('width',0)),('Height',settings.get('height',0))]:
                if value:
                    f.set('OffsetX' if name=='Width' else 'OffsetY',0,'int',required=False)
                    f.set(name,int(value),'int')
            f.set('ExposureAuto','Off','enum',required=False)
            f.set('GainAuto','Off','enum',required=False)
            f.set('ExposureTime',float(settings.get('exposure_us',5000.)),'float')
            f.set('Gain',float(settings.get('gain_db',0.)),'float')
            trigger=settings.get('trigger_mode','continuous')
            if trigger=='continuous':
                if settings.get('frame_rate',0)>0:
                    # SDK/camera generations expose one of these feature names.
                    if not f.set('AcquisitionFrameRateMode','On','enum',required=False):
                        f.set('AcquisitionFrameRateEnable',True,'bool',required=False)
                    f.set('AcquisitionFrameRate',float(settings.get('frame_rate',10.)),'float')
            elif trigger=='external':
                source=settings.get('trigger_source','Line0')
                if source not in ['Line0','Line1','Line2','Line3']:raise CameraError('External trigger_source must be a hardware Line')
                f.set('TriggerSelector','FrameStart','enum',required=False)
                f.set('TriggerSource',source,'enum')
                f.set('TriggerActivation',settings.get('trigger_activation','RisingEdge'),'enum')
                f.set('TriggerMode','On','enum')
            else:raise CameraError('trigger_mode must be continuous or external')
            self.geometry=dict(serial_number=self.identity['sn'],model=model,pixel_format=self.pixel_format,
                lens_id=settings.get('lens_id',''))
            for name in ['Width','Height','OffsetX','OffsetY','BinningHorizontal','BinningVertical',
                         'DecimationHorizontal','DecimationVertical','ReverseX','ReverseY']:
                self.geometry[name]=f.read(name,'bool' if name.startswith('Reverse') else 'int',required=name in ['Width','Height'])
            self.settings_readback=dict(exposure_us=f.read('ExposureTime','float',True),gain_db=f.read('Gain','float',True),
                frame_rate=f.read('AcquisitionFrameRate','float'),trigger_mode=f.read('TriggerMode','enum',True),
                trigger_source=f.read('TriggerSource','enum'),trigger_activation=f.read('TriggerActivation','enum'))
            if self.identity.get('device_class')==3:
                self.settings_readback['usb_stream']=configure_usb_stream(self.device,settings)
            self.device.stream_on();self.streaming=True
        except Exception:
            self.close();raise

    def read(self,timeout_ms=100):
        raw=self.device.data_stream[0].get_image(timeout=int(timeout_ms))
        host_timestamp_ns=time.time_ns()
        if raw is None:return None
        if raw.get_status()!=0:return None
        if self.pixel_code is not None and raw.get_pixel_format()!=self.pixel_code:
            raise CameraError('Pixel format changed during acquisition; restart the driver')
        array=raw.get_numpy_array()
        if array is None:return None
        if (raw.get_width(),raw.get_height())!=(self.geometry['Width'],self.geometry['Height']):
            raise CameraError('Acquisition geometry changed; restart and recalibrate for the actual geometry')
        data,encoding=decode_frame(array,self.pixel_format)
        return data,encoding,dict(frame_id=int(raw.get_frame_id()),device_timestamp=int(raw.get_timestamp()),
                                 host_timestamp_ns=host_timestamp_ns)

    def close(self):
        if self.device is not None:
            try:
                if self.streaming:self.device.stream_off()
            finally:self.device.close_device();self.device=None;self.streaming=False


def probe_main():
    try:
        sdk=load_sdk();manager=sdk.DeviceManager();count,devices=manager.update_device_list()
        print(json.dumps(dict(sdk='gxipy',sdk_path=getattr(sdk,'__file__',''),count=count,devices=devices),indent=2))
        return 0 if count else 1
    except Exception as error:
        print(str(error),file=sys.stderr);return 2


if __name__=='__main__':raise SystemExit(probe_main())
