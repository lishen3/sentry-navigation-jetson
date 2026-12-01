"""Regression: large, fully visible circles must yield original sensor coordinates."""
from pathlib import Path
import sys,unittest
import cv2,numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from daheng_circle_grid import find_circle_grid


class CircleGrid(unittest.TestCase):
 def test_large_dots_default_fails_adapted_returns_49_original_centers(self):
  image=np.full((2064,3088),210,np.uint8)
  expected=[]
  for row in range(7):
   for col in range(7):
    point=(704+col*280,192+row*280)
    cv2.circle(image,point,70,10,-1);expected.append(point)
  default,_=cv2.findCirclesGrid(image,(7,7),flags=cv2.CALIB_CB_SYMMETRIC_GRID)
  self.assertFalse(default)
  ok,points=find_circle_grid(image,(7,7));self.assertTrue(ok);self.assertEqual(len(points),49)
  # Ordering can reverse on a symmetric board. Check every measured center
  # against the original sensor coordinates, independently of that ordering.
  distances=np.linalg.norm(points.reshape(-1,1,2)-np.asarray(expected)[None,:,:],axis=2)
  self.assertLess(distances.min(axis=1).max(),.5)
 def test_partial_board_is_not_accepted_as_complete(self):
  image=np.full((900,1000),210,np.uint8)
  for row in range(6):
   for col in range(7):cv2.circle(image,(100+col*120,100+row*120),30,10,-1)
  ok,_=find_circle_grid(image,(7,7));self.assertFalse(ok)


if __name__=='__main__':unittest.main(verbosity=2)
