"""Explicit synthetic SDK contracts for tests only, not a production backend."""
import time
import numpy as np

class Feature:
 def __init__(self,value,values=None,implemented=True,writable=True):
  self.value=value;self.values=values;self.implemented=implemented;self.writable=writable
 def is_implemented(self):return self.implemented
 def is_readable(self):return self.implemented
 def is_writable(self):return self.writable
 def get(self):return (self.values[self.value],self.value) if self.values else self.value
 def get_range(self):return self.values
 def set(self,value):
  if self.values:self.value={v:k for k,v in self.values.items()}[value]
  else:self.value=value

class Raw:
 def __init__(self,device):
  self.device=device;self.array=np.zeros((48,64),np.uint8);self.array[::2,::2]=255
 def get_status(self):return 0
 def get_pixel_format(self):return self.device.PixelFormat.get()[0]
 def get_numpy_array(self):return self.array
 def get_width(self):return 64
 def get_height(self):return 48
 def get_frame_id(self):return 12
 def get_timestamp(self):return 123456

class Device:
 def __init__(self,color=True):
  self.closed=False;self.stopped=False;self.started=False
  self.DeviceModelName=Feature('MER2-630-60U3C' if color else 'MER2-630-60U3M')
  self.PixelColorFilter=Feature('BayerRG',{'BayerRG':1},implemented=color)
  self.PixelFormat=Feature('BayerRG8' if color else 'Mono8',{'Mono8':1,'BayerRG8':9})
  self.TriggerMode=Feature('Off',{'Off':0,'On':1})
  self.TriggerSource=Feature('Line0',{'Line0':0,'Line2':2})
  self.TriggerActivation=Feature('RisingEdge',{'RisingEdge':1,'FallingEdge':2})
  self.AcquisitionMode=Feature('Continuous',{'Continuous':1})
  self.ExposureAuto=Feature('Off',{'Off':0,'Continuous':2})
  self.GainAuto=Feature('Off',{'Off':0,'Continuous':2})
  self.ExposureTime=Feature(5000.);self.Gain=Feature(0.);self.AcquisitionFrameRate=Feature(10.)
  self.AcquisitionFrameRateMode=Feature('On',{'Off':0,'On':1})
  self.StreamTransferSize=Feature(1048576);self.StreamTransferNumberUrb=Feature(200)
  for n,v in [('Width',64),('Height',48),('OffsetX',0),('OffsetY',0),('BinningHorizontal',1),
              ('BinningVertical',1),('DecimationHorizontal',1),('DecimationVertical',1),('ReverseX',False),('ReverseY',False)]:setattr(self,n,Feature(v))
  self.raw=Raw(self);self.data_stream=[self]
 def get_image(self,timeout=100):return self.raw
 def stream_on(self):self.started=True
 def stream_off(self):self.stopped=True
 def close_device(self):self.closed=True

class SDK:
 def __init__(self,color=True):
  self.device=Device(color);self.devices=[dict(sn='TEST_ONLY_1',model_name=self.device.DeviceModelName.get(),device_class=3)]
 def DeviceManager(self):return self
 def update_device_list(self):return len(self.devices),self.devices
 def open_device_by_sn(self,sn):return self.device

def geometry():
 return dict(serial_number='TEST_ONLY_1',model='SYNTHETIC_TEST_CAMERA',pixel_format='Mono8',Width=64,Height=48,
             OffsetX=0,OffsetY=0,BinningHorizontal=1,BinningVertical=1,lens_id='test')

class TestCamera:
 def __init__(self,settings):
  self.geometry=geometry();self.settings_readback={};self.is_color=False;self.closed=False
 def read(self,timeout):
  return np.zeros((48,64),np.uint8),'mono8',dict(host_timestamp_ns=time.time_ns(),frame_id=1,device_timestamp=17)
 def close(self):self.closed=True
