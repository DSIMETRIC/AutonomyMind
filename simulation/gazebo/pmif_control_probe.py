"""Isolated simulator actuator characterization, not autonomous flight.
No RTA or DDS integration is claimed. Run only on a reviewed empty reference pad.
"""
import json
import math
import sys
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from autonomymind_runtime.physical_control import checked_twist
from autonomymind_runtime.vehicle_models import Control

def main():
    m=json.loads(Path(sys.argv[1]).read_text())
    if m["backend"]!="gazebo" or m["safety"]["simulation_only"] is not True or m["profile"]["model"]!="multirotor":raise ValueError("unsupported probe")
    rclpy.init();n=rclpy.create_node("pmif_control_probe")
    latest=None
    def receive(msg):
        nonlocal latest
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if latest is None or stamp>latest[2]:latest=(msg,time.monotonic(),stamp)
    sub=n.create_subscription(Odometry,m["interfaces"]["state"],receive,qos_profile_sensor_data)
    pub=n.create_publisher(Twist,m["interfaces"]["command"],10)
    def send(z):
        x,y,z,w=checked_twist(m["profile"],Control(vertical=z))
        cmd=Twist();cmd.linear.x=float(x);cmd.linear.y=float(y);cmd.linear.z=float(z);cmd.angular.z=float(w);pub.publish(cmd)
    def state():
        if latest is None or time.monotonic()-latest[1]>.6:raise RuntimeError("stale telemetry")
        msg=latest[0];p=msg.pose.pose.position;q=msg.pose.pose.orientation;v=msg.twist.twist.linear
        if msg.header.frame_id!="world_enu" or not all(math.isfinite(a) for a in (p.x,p.y,p.z,q.x,q.y,q.z,q.w,v.x,v.y,v.z)):raise RuntimeError("invalid telemetry")
        if abs(q.x)>.2 or abs(q.y)>.2 or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.01:raise RuntimeError("attitude outside reference envelope")
        return (p.x,p.y,p.z),math.hypot(v.x,v.y,v.z)
    samples=[];start=None;reason="not_started"
    try:
        until=time.monotonic()+30
        while time.monotonic()<until:
            rclpy.spin_once(n,timeout_sec=.05)
            if latest and pub.get_subscription_count():break
        else:raise RuntimeError("interfaces unavailable")
        start,speed=state()
        if not .04<=start[2]<=.15 or speed>.08:raise RuntimeError("stationary ground start required")
        # Characterize vertical response only, in isolated simulator.
        for phase,duration,z in (("rise",5.,.15),("hold",2.,0.),("descend",7.,-.12)):
            end=time.monotonic()+duration
            while time.monotonic()<end:
                rclpy.spin_once(n,timeout_sec=.05)
                p,speed=state()
                if math.hypot(p[0]-start[0],p[1]-start[1])>.35 or p[2]>1.4 or p[2]<-.02 or speed>.6:raise RuntimeError("reference envelope exceeded")
                samples.append({"phase":phase,"position":p,"speed":speed})
                if phase=="descend" and p[2]<=.10:break
                send(z);time.sleep(.03)
        reason="completed"
    except RuntimeError as exc:reason=str(exc)
    finally:
        for _ in range(10):send(0.);rclpy.spin_once(n,timeout_sec=.05)
        n.destroy_node();rclpy.shutdown()
    peak=max((s["position"][2] for s in samples),default=0.)
    hold=[s["position"][2] for s in samples if s["phase"]=="hold"]
    final=samples[-1]["position"] if samples else None
    passed=reason=="completed" and start is not None and peak-start[2]>.3 and len(hold)>10 and min(hold)>.25 and max(hold)-min(hold)<.2 and final[2]<=.12
    print(json.dumps({"reason":reason,"start":start,"peak_z":peak,"final":final,"hold_range_m":max(hold)-min(hold) if hold else None,"samples":len(samples),"actuator_characterization_passed":passed,"rta_integrated":False,"reservation_integrated":False,"physical_hardware":False,"autonomous_flight_validated":False},indent=2))
    if not passed:raise SystemExit(1)
if __name__=="__main__":main()
