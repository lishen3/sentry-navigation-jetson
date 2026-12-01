#!/usr/bin/env python3
"""Display the Tongji node's stamped JPEG preview; no controls are published."""
import json,signal,time
import cv2,numpy as np,rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


def main():
    stopping=False
    def stop(_s,_f):
        nonlocal stopping
        stopping=True
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for s in [signal.SIGINT,signal.SIGTERM]:signal.signal(s,stop)
    node=rclpy.create_node('tongji_view');node.declare_parameter('display',True)
    display=node.get_parameter('display').value
    window='Tongji Auto Aim - Q/ESC to stop';last=[None,0.,0];decision=[None,0.]
    def frame(m):
        last[1]=time.monotonic();last[2]+=1
        if display:last[0]=cv2.imdecode(np.frombuffer(m.data,np.uint8),cv2.IMREAD_COLOR)
    sub=node.create_subscription(CompressedImage,'vision/image/compressed',frame,qos_profile_sensor_data)
    def state(m):
        try:decision[0]=json.loads(m.data);decision[1]=time.monotonic()
        except ValueError:decision[0]=None
    decision_sub=node.create_subscription(String,'decision/status',state,10)
    pub=node.create_publisher(String,'vision/window_status',10)
    if display:cv2.namedWindow(window,cv2.WINDOW_NORMAL);cv2.resizeWindow(window,1280,900)
    tick=0.
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node,timeout_sec=.03)
            if time.monotonic()-tick>.5:
                pub.publish(String(data=json.dumps(dict(received_frames=last[2],display=display,
                    image_age_wall_s=time.monotonic()-last[1] if last[1] else None))))
                tick=time.monotonic()
            if not display:continue
            image=last[0].copy() if last[0] is not None else np.zeros((540,960,3),np.uint8)
            if not last[1] or time.monotonic()-last[1]>1:
                cv2.rectangle(image,(0,0),(image.shape[1],70),(0,0,80),-1)
                cv2.putText(image,'WAITING / STALE TONGJI INPUT',(12,40),cv2.FONT_HERSHEY_SIMPLEX,.8,(255,255,255),2)
            if decision[0]:
                d=decision[0];h=image.shape[0]
                cv2.rectangle(image,(0,h-64),(image.shape[1],h),(40,20,40),-1)
                label='DECISION '+d.get('state','?')+' | '+d.get('reason','')
                if time.monotonic()-decision[1]>.5:label='DECISION INPUT EXPIRED'
                cv2.putText(image,label,(12,h-38),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,220,180),1)
                details='HP '+str(d.get('hp'))+' | ammo '+str(d.get('ammunition'))+' | heat '+str(d.get('heat'))+' | '+d.get('objective_name','')
                cv2.putText(image,details,(12,h-13),cv2.FONT_HERSHEY_SIMPLEX,.55,(220,240,220),1)
            cv2.imshow(window,image);key=cv2.waitKey(1)&255
            try:
                visible=cv2.getWindowProperty(window,cv2.WND_PROP_VISIBLE)
                opened=visible>=1 if visible>=0 else cv2.getWindowImageRect(window)[2]>0
            except cv2.error:opened=False
            if key in [27,ord('q')] or not opened:break
    finally:
        if display:cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
