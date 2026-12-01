"""Optical range and distorted projections; no real target accuracy is implied."""
from pathlib import Path
import sys,unittest
from types import SimpleNamespace as NS
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src/sentry_real_vision'))
from sentry_real_vision.geometry import pose_geometry


def armor():
 return NS(type='small',number='4',pose=NS(position=NS(x=.3,y=-.4,z=2.),
  orientation=NS(x=.5,y=-.5,z=.5,w=.5)))

def info():
 return NS(k=[1800.,0.,1544.,0.,1805.,1032.,0.,0.,1.],
  d=[-.08,.15,.0002,-.0002,-.05],distortion_model='plumb_bob')

class Projection(unittest.TestCase):
 def test_range_is_euclidean_not_pixel_error_or_just_depth(self):
  points,detail=pose_geometry(armor(),info())
  self.assertAlmostEqual(detail['range_m'],np.sqrt(4.25));self.assertEqual(detail['depth_m'],2.)
  self.assertEqual(points.shape,(4,2));self.assertEqual(detail['number'],'4')
 def test_projects_all_four_corners_with_actual_distortion(self):
  a=armor();c=info();points,_=pose_geometry(a,c)
  rotation=np.array([[0.,-1.,0.],[0.,0.,-1.],[1.,0.,0.]])
  model=np.array([[0,.0675,-.0275],[0,.0675,.0275],[0,-.0675,.0275],[0,-.0675,-.0275]])
  expected=cv2.projectPoints(model,cv2.Rodrigues(rotation)[0],np.array([.3,-.4,2.]),np.array(c.k).reshape(3,3),np.array(c.d))[0].reshape(-1,2)
  np.testing.assert_allclose(points,expected,atol=1e-8)
 def test_invalid_pose_or_uncalibrated_info_is_rejected(self):
  a=armor();a.pose.position.z=-1
  with self.assertRaises(ValueError):pose_geometry(a,info())
  a=armor();a.pose.position.x=float('nan')
  with self.assertRaises(ValueError):pose_geometry(a,info())
  c=info();c.k[0]=0
  with self.assertRaises(ValueError):pose_geometry(armor(),c)
 def test_phone_dimensions_drive_the_same_distorted_projection(self):
  a=armor();c=info();points,detail=pose_geometry(a,c,.110,.060)
  rotation=np.array([[0.,-1.,0.],[0.,0.,-1.],[1.,0.,0.]])
  model=np.array([[0,.055,-.030],[0,.055,.030],[0,-.055,.030],[0,-.055,-.030]])
  expected=cv2.projectPoints(model,cv2.Rodrigues(rotation)[0],np.array([.3,-.4,2.]),np.array(c.k).reshape(3,3),np.array(c.d))[0].reshape(-1,2)
  np.testing.assert_allclose(points,expected,atol=1e-8)
  self.assertAlmostEqual(detail['range_m'],np.sqrt(4.25))
  standard_points,_=pose_geometry(a,c)
  self.assertGreater(np.linalg.norm(standard_points-points),1.)
 def test_phone_and_standard_profiles_are_separate(self):
  import yaml
  root=Path(__file__).resolve().parents[1]/'src/sentry_real_vision/config'
  for name,w,h in [('detector.yaml',135.,55.),('phone_detector.yaml',110.,60.)]:
   config=yaml.safe_load((root/name).read_text())['/**']['ros__parameters']
   self.assertEqual(config['pnp.small_width_mm'],w);self.assertEqual(config['pnp.small_height_mm'],h)

if __name__=='__main__':unittest.main(verbosity=2)
