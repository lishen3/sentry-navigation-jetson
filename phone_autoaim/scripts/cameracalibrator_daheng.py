"""Run the official ROS calibrator with a resolution-aware circle blob limit."""
import time
from camera_calibration import calibrator
from camera_calibration.nodes.cameracalibrator import main
from daheng_circle_grid import find_circle_grid

last_report=0.


def circles(image,board,pattern):
    global last_report
    ok,points=find_circle_grid(image,(board.n_cols,board.n_rows),
                              asymmetric=pattern==calibrator.Patterns.ACircles)
    now=time.monotonic()
    if now-last_report>=5:
        count=len(points) if ok and points is not None else 0
        print(f'Circle grid: {count}/{board.n_cols*board.n_rows}; '
              'all dots and surrounding white margin must be visible.',flush=True)
        last_report=now
    return ok,points


if __name__=='__main__':
    calibrator._get_circles=circles
    print('Official ROS camera_calibration; adaptive circle area, original image coordinates.',flush=True)
    main()
