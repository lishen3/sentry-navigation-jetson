"""SDK-contract and calibration file checks; not hardware qualification."""
from copy import deepcopy
from pathlib import Path
import sys,tempfile,unittest
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/'src/sentry_daheng_camera'),str(ROOT/'scripts')]
from sentry_daheng_camera.backend import GalaxyCamera,CameraError,decode_frame,select_device
from sentry_daheng_camera import calibration
from daheng_fakes import SDK,geometry
from run_daheng_calibration import command


def data():
 return dict(image_width=64,image_height=48,camera_name='test',distortion_model='plumb_bob',
  camera_matrix=dict(rows=3,cols=3,data=[200.,0.,32.,0.,201.,24.,0.,0.,1.]),
  distortion_coefficients=dict(rows=1,cols=5,data=[0.,0.,0.,0.,0.]),
  rectification_matrix=dict(rows=3,cols=3,data=[1.,0.,0.,0.,1.,0.,0.,0.,1.]),
  projection_matrix=dict(rows=3,cols=4,data=[200.,0.,32.,0.,0.,201.,24.,0.,0.,0.,1.,0.]))

class Backend(unittest.TestCase):
 def test_serial_selection_rejects_ambiguous_or_missing(self):
  for devices,serial in [([],''),([dict(sn='1'),dict(sn='2')],''),([dict(sn='1')],'2')]:
   with self.assertRaises(CameraError):select_device(devices,serial)
  self.assertEqual(select_device([dict(sn='1'),dict(sn='2')],'2')['sn'],'2')
 def test_auto_color_and_mono_do_not_swap(self):
  for color,encoding in [(True,'rgb8'),(False,'mono8')]:
   sdk=SDK(color);camera=GalaxyCamera({},sdk=sdk)
   pixels,actual,meta=camera.read();self.assertEqual(actual,encoding);self.assertEqual(pixels.dtype,np.uint8)
   self.assertGreater(meta['host_timestamp_ns'],0)
   camera.close();self.assertTrue(sdk.device.closed and sdk.device.stopped)
 def test_rggb_red_blue_order_independent_fixture(self):
  raw=np.zeros((10,10),np.uint8);raw[::2,::2]=255;raw[::2,1::2]=64;raw[1::2,::2]=64
  rgb,encoding=decode_frame(raw,'BayerRG8')
  np.testing.assert_array_equal(rgb[4,4],[255,64,0]);self.assertEqual(encoding,'rgb8')
 def test_mode_and_model_mismatch_close_device(self):
  for settings in [dict(pixel_mode='color'),dict(expected_model='WRONG')]:
   sdk=SDK(False)
   with self.assertRaises(CameraError):GalaxyCamera(settings,sdk=sdk)
   self.assertTrue(sdk.device.closed)
 def test_unsupported_trigger_fails_and_does_not_stream(self):
  sdk=SDK()
  with self.assertRaises(CameraError):GalaxyCamera(dict(trigger_mode='external',trigger_source='Line3'),sdk=sdk)
  self.assertFalse(sdk.device.started);self.assertTrue(sdk.device.closed)
 def test_external_trigger_configuration(self):
  sdk=SDK();camera=GalaxyCamera(dict(trigger_mode='external',trigger_source='Line2'),sdk=sdk)
  self.assertEqual(sdk.device.TriggerMode.value,'On');self.assertEqual(sdk.device.TriggerSource.value,'Line2');camera.close()
 def test_timeout_or_invalid_frame_does_not_fabricate_image(self):
  sdk=SDK(False);camera=GalaxyCamera({},sdk=sdk)
  sdk.device.raw=None;self.assertIsNone(camera.read());camera.close()
 def test_native_buffer_is_not_reused_by_mono_message(self):
  sdk=SDK(False);camera=GalaxyCamera({},sdk=sdk);pixels,_,_=camera.read()
  sdk.device.raw.array[:]=123;self.assertFalse(np.all(pixels==123));camera.close()
 def test_pixel_format_change_is_rejected(self):
  sdk=SDK();camera=GalaxyCamera({},sdk=sdk);sdk.device.PixelFormat.value='Mono8'
  with self.assertRaises(CameraError):camera.read()
  camera.close()
 def test_usb_urb_budget_is_configured_before_acquisition(self):
  sdk=SDK();camera=GalaxyCamera({},sdk=sdk)
  usb=camera.settings_readback['usb_stream']
  self.assertEqual(usb['StreamTransferNumberUrb'],8)
  self.assertLess(usb['StreamTransferNumberUrb']*usb['StreamTransferSize'],16*1024*1024)
  camera.close()
 def test_usb_stream_modern_sdk_feature_control(self):
  sdk=SDK();device=sdk.device
  features={key:getattr(device,key) for key in ['StreamTransferSize','StreamTransferNumberUrb']}
  for key in features:delattr(device,key)
  class Control:
   def get_int_feature(self,name):return features[name]
  device.get_feature_control=lambda:Control()
  camera=GalaxyCamera({},sdk=sdk)
  self.assertEqual(features['StreamTransferNumberUrb'].value,8);camera.close()

class Calibration(unittest.TestCase):
 def test_atomic_roundtrip_binds_device_roi_and_lens(self):
  with tempfile.TemporaryDirectory() as d:
   path=Path(d)/'intrinsics.yaml';g=geometry();calibration.bind_and_save(path,data(),g)
   self.assertEqual(calibration.load(path,g)['camera_matrix']['data'][0],200.)
   for field,value in [('OffsetX',4),('lens_id','other'),('serial_number','other')]:
    changed=deepcopy(g);changed[field]=value
    with self.assertRaises(ValueError):calibration.load(path,changed)
 def test_bad_calibration_does_not_replace_previous_file(self):
  with tempfile.TemporaryDirectory() as d:
   p=Path(d)/'c.yaml';calibration.bind_and_save(p,data(),geometry());old=p.read_bytes()
   for field in ['image_width','camera_matrix','distortion_coefficients']:
    x=data()
    if field=='image_width':x[field]=63
    else:x[field]['data'][0]=float('nan')
    with self.assertRaises(ValueError):calibration.bind_and_save(p,x,geometry())
    self.assertEqual(p.read_bytes(),old)
 def test_circle_grid_uses_center_spacing_not_diameter(self):
  cmd=command('7x7',.040,'red_standard_robot1')
  self.assertEqual(cmd[cmd.index('--pattern')+1],'circles')
  self.assertEqual(cmd[cmd.index('--square')+1],'0.04')
  self.assertIn('camera/set_camera_info:=/red_standard_robot1/front_industrial_camera/set_camera_info',cmd)
 def test_bad_pattern_measurements_rejected(self):
  for args in [('2x7',.04),('7x7',40.),('wrong',.04),('7x7',float('nan'))]:
   with self.assertRaises(ValueError):command(*args,'red_standard_robot1')

if __name__=='__main__':unittest.main(verbosity=2)
