"""Circle-grid detection in original image coordinates for large sensor images."""
import cv2
import numpy as np


def find_circle_grid(image,size,asymmetric=False):
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY) if image.ndim==3 else image
    gray=np.ascontiguousarray(gray)
    parameters=cv2.SimpleBlobDetector_Params()
    # OpenCV defaults to maxArea=5000 px². On our 3088x2064 sensor,
    # ordinary close-up calibration dots exceed this and are discarded.
    parameters.maxArea=max(5000.,float(gray.size)*.03)
    detector=cv2.SimpleBlobDetector_create(parameters)
    flags=cv2.CALIB_CB_ASYMMETRIC_GRID if asymmetric else cv2.CALIB_CB_SYMMETRIC_GRID
    return cv2.findCirclesGrid(gray,tuple(size),flags=flags,blobDetector=detector)
