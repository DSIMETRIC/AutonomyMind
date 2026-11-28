"""Gazebo-only stop/observe/replan reference; no physical hardware."""
import copy
import argparse
import json
import math
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data,QoSProfile,ReliabilityPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from autonomymind_interfaces.srv import AssessSimulationTrajectory as S
from autonomymind_runtime.dds_protocol import envelope,encode,decode,PeerDirectory,Receiver
from autonomymind_runtime.navigation import Pose2
from autonomymind_runtime.collaborative_navigation import propose
from autonomymind_runtime.sensor_status import scan_status

def main():
    parser=argparse.ArgumentParser();parser.add_argument("--scenario",default="/gazebo/dynamic_execution.json");parser.add_argument("--output",default="/gazebo/outbox/dynamic_execution.json");args=parser.parse_args()
    cfg=json.loads(Path(args.scenario).read_text())
    from autonomymind_runtime.obstacle_memory import StaticEvidenceMemory
    memory=StaticEvidenceMemory(cfg.get("memory_s",0))
    rclpy.init();n=rclpy.create_node("collaborative_dynamic_execution")
    latest={};replies={};directory=PeerDirectory();receiver=Receiver("dynamic_execution",{"world.snapshot","reservation.reply"})
    def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    def observe(k,m):
        if k not in latest or stamp(m)>stamp(latest[k][0]):latest[k]=(m,time.monotonic())
    subs=[n.create_subscription(Odometry,"/gazebo/"+k+"/odometry",lambda m,k=k:observe(k,m),qos_profile_sensor_data) for k in ("rover","drone")]
    scan=None
    def observe_scan(m):
        nonlocal scan
        if scan is None or stamp(m)>stamp(scan[0]):scan=(m,time.monotonic())
    subs.append(n.create_subscription(LaserScan,"/mobile/scan",observe_scan,qos_profile_sensor_data))
    cmd=n.create_publisher(Twist,"/evasion/approved_pulse",10)
    def send(v=0.,w=0.):
        m=Twist();m.linear.x=float(v);m.angular.z=float(w);cmd.publish(m)
    def scan_ok():
        if scan is None or time.monotonic()-scan[1]>.6:return False
        s=scan[0]
        vals=[min(r,s.range_max) for i,r in enumerate(s.ranges) if abs(s.angle_min+i*s.angle_increment)<.8 and (r==math.inf or math.isfinite(r) and s.range_min<=r<=s.range_max)]
        nonlocal scan_min
        if vals:scan_min=min(vals) if scan_min is None else min(scan_min,min(vals))
        return bool(vals) and min(vals)>1.4
    qos=QoSProfile(depth=128,reliability=ReliabilityPolicy.RELIABLE)
    pub=n.create_publisher(String,"/autonomymind_agents/events",qos)
    def receive(raw):
        try:m=decode(raw.data)
        except ValueError:return
        if m["kind"]=="heartbeat":directory.observe(m,time.time(),time.monotonic())
        elif receiver.check(m,time.time())=="accepted":replies[m["correlation"]]=m
    subs.append(n.create_subscription(String,"/autonomymind_agents/events",receive,qos))
    odom=n.create_publisher(Odometry,"/fleet/rover/simulation/odometry",qos_profile_sensor_data)
    client=n.create_client(S,"/fleet/rover/simulation/assess_trajectory")
    def wait(fn,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(n,timeout_sec=.02)
            if fn():return True
        return False
    def ask(peer,kind,payload):
        m=envelope("dynamic_execution",peer,kind,payload,time.time(),3)
        pub.publish(String(data=encode(m)))
        if not wait(lambda:m["correlation"] in replies,2):raise RuntimeError("DDS response missing")
        reply=replies.pop(m["correlation"])
        if reply["sender"]!=peer:raise RuntimeError("unexpected reply source")
        return reply["payload"]
    def pos(m):
        p=m.pose.pose.position;return (p.x,p.y,p.z)
    def ready():
        return len(latest)==2 and all(time.monotonic()-v[1]<.6 for v in latest.values()) and abs(stamp(latest["rover"][0])-stamp(latest["drone"][0]))<.35
    def capture():
        if not ready():raise RuntimeError("stale odometry")
        result={}
        for k,(m,_) in latest.items():
            q=m.pose.pose.orientation;v=m.twist.twist.linear;w=m.twist.twist.angular
            if m.header.frame_id!="world_enu" or not all(math.isfinite(x) for x in (*pos(m),q.x,q.y,q.z,q.w,v.x,v.y,v.z,w.x,w.y,w.z)) or abs(q.x)>.05 or abs(q.y)>.05 or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.001 or math.hypot(v.x,v.y,v.z)>.05 or math.hypot(w.x,w.y,w.z)>.05:raise RuntimeError("stationary level reference required")
            m=copy.deepcopy(m)
            if k=="rover" and -1e-4<=m.pose.pose.position.z<0:m.pose.pose.position.z=0.
            result[k]=m
        return result
    def fresh_rover(snap,now,since):
        if cfg.get("require_scan_status"):return bool(scan_status(snap,now,{"rover"},since))
        return any(r["sender"]=="rover" and since<=r["source_time"]<=now and now<r["expires"] for r in snap["observations"])
    trace=[];rejections=[];positions=[];reason="not_started";start=None;scan_min=None;planning_diagnostic=None
    try:
        if not wait(lambda:scan_ok() and cmd.get_subscription_count()>0 and ready() and directory.discover("shared_world",time.monotonic()) and "reservations" in directory.discover("trajectory_reservations",time.monotonic()) and client.service_is_ready() and odom.get_subscription_count()>0,90):raise RuntimeError("inputs unavailable")
        world=directory.discover("shared_world",time.monotonic())[0]
        start=pos(capture()["rover"])
        reason="cycle_limit"
        for cycle in range(cfg["max_cycles"]):
            send();wait(lambda:False,.6)
            if not wait(lambda:ready() and scan_ok() and all(math.hypot(m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.linear.z)<.05 and math.hypot(m.twist.twist.angular.x,m.twist.twist.angular.y,m.twist.twist.angular.z)<.05 for m,_ in latest.values()),3):
                reason="odometry_stale" if not ready() else "lidar_stop_or_stale" if not scan_ok() else "settle_timeout";break
            settled_wall=time.time()
            observed=pos(latest["rover"][0]);positions.append(observed)
            if cfg.get("stall_cycles") and len(positions)>cfg["stall_cycles"] and max(math.dist(observed,x) for x in positions[-cfg["stall_cycles"]:])<.08:
                reason="no_progress";break
            if math.dist(pos(latest["rover"][0])[:2],cfg["goal"])<=cfg["goal_tolerance_m"]:
                reason="target_reached";break
            try:
                deadline=time.monotonic()+5
                result=None
                while time.monotonic()<deadline:
                    initial=capture();ego=initial["rover"];p=pos(ego);q0=ego.pose.pose.orientation
                    pose=Pose2(p[0],p[1],math.atan2(2*(q0.w*q0.z+q0.x*q0.y),1-2*(q0.y*q0.y+q0.z*q0.z)))
                    snap=ask(world,"world.query",{});evaluated=time.time()
                    try:
                        evidence=memory.update(snap,evaluated) if cfg.get("memory_s") else snap
                        result=propose(evidence,evaluated,pose,cfg)
                    except ValueError as exc:
                        planning_diagnostic={"status":"invalid_or_missing_evidence","reason":str(exc)}
                        result=None
                        wait(lambda:False,.2);continue
                    planning_diagnostic={k:result[k] for k in ("planning_status","start_traversable","goal_traversable","effective_clearance_m","world_revision")}
                    planning_diagnostic.update(local_route_cells=len(result["local_route"]),shared_route_cells=len(result["shared_route"]),candidate_count=len(result["candidates"]),remote_additional_cells=result["remote_additional_cells"])
                    if result["candidates"] and fresh_rover(snap,time.time(),settled_wall):break
                    wait(lambda:False,.2)
                if not result or not result["candidates"] or not fresh_rover(snap,time.time(),settled_wall):raise RuntimeError("shared route or local candidate unavailable: "+json.dumps(planning_diagnostic,sort_keys=True))
                candidates=[c for c in result.pop("candidates") if c.velocity>0 or abs(c.yaw_rate)>0]
                accepted=False
                for candidate in candidates[:cfg.get("max_candidate_attempts",1)]:
                    points=[[float(t),float(x),float(y),float(p[2])] for t,x,y,_ in candidate.points]
                    drone=pos(initial["drone"]);duration=points[-1][0]
                    rows=[{**r,"points":points if r["member"]=="rover" else [[0.,*drone],[duration,*drone]]} for r in cfg["requests"]]
                    state=ask("reservations","reservation.query",{})
                    plan=ask("reservations","reservation.submit",{"frame_id":"world_enu","expected_revision":state["revision"],"requests":rows})
                    if plan.get("status")=="unscheduled" and plan.get("motion_authorized") is False:
                        rejections.append({"cycle":cycle,"stage":"reservation","reply":plan});continue
                    if plan.get("status")!="scheduled" or plan.get("motion_authorized") is not False:raise RuntimeError("reservation rejected: "+json.dumps(plan,sort_keys=True))
                    reserved={r["member"]:r for r in plan["reservations"]}
                    if set(reserved)!={r["member"] for r in rows} or any(reserved[r["member"]]["delay_s"]!=0 or any(reserved[r["member"]][k]!=v for k,v in r.items()) for r in rows):raise RuntimeError("reservation mismatch")
                    current=capture()
                    if any(math.dist(pos(current[k]),pos(initial[k]))>.025 for k in initial):raise RuntimeError("scene changed")
                    if time.time()-evaluated>=2:raise RuntimeError("evidence too old")
                    # Assess the exact sampled candidate relative to its original odometry.
                    q=S.Request();q.vehicle_id="sim-rover";q.frame_id="world_enu";q.sequence=time.time_ns()
                    q.odom_stamp_sec=ego.header.stamp.sec;q.odom_stamp_nanosec=ego.header.stamp.nanosec
                    q.sample_dt_s=float(points[1][0]-points[0][0])
                    q.x_m=[float(v[1]-p[0]) for v in points];q.y_m=[float(v[2]-p[1]) for v in points];q.z_m=[0.]*len(points)
                    q.peak_speed_mps=float(candidate.velocity);q.peak_yaw_rate_dps=math.degrees(abs(candidate.yaw_rate))
                    q.peak_accel_mps2=float(candidate.velocity/q.sample_dt_s);q.peak_jerk_mps3=q.peak_accel_mps2/q.sample_dt_s
                    q.environment_valid=True;q.communication_valid=True
                    threats=[(c["center"][0],c["center"][1],p[2]) for c in result["occupied_cells"]]+[drone]
                    if len(threats)>100:raise RuntimeError("RTA threat capacity exceeded")
                    for point in threats:
                        q.threat_position_m.extend([float(b-a) for a,b in zip(p,point)]);q.threat_velocity_mps.extend([0.,0.,0.])
                    odom.publish(ego);wait(lambda:False,.06)
                    f=client.call_async(q)
                    if not wait(f.done,2) or f.result() is None:raise RuntimeError("RTA timeout")
                    a=f.result()
                    final=ask("reservations","reservation.query",{})
                    if not final["active"] or final["revision"]!=plan["revision"] or final["plan"]["expires_at"]<time.time()+.5:raise RuntimeError("reservation expired or superseded")
                    if a.sequence!=q.sequence or a.profile_id!="reference-rover-v1":raise RuntimeError("RTA identity mismatch")
                    if not a.recorded or a.reason!="reference_checks_passed":
                        rejections.append({"cycle":cycle,"stage":"rta","reason":a.reason,"velocity":candidate.velocity,"yaw_rate":candidate.yaw_rate});continue
                    accepted=True;break
                if not accepted:reason="no_accepted_candidate";break
                if not ready() or not scan_ok() or time.time()-evaluated>=2 or math.dist(pos(latest["rover"][0]),p)>.025:
                    reason="state_or_evidence_changed";break
                if cfg.get("require_scan_status") and set(scan_status(snap,time.time(),{"rover","drone"}))!={"rover","drone"}:raise RuntimeError("scan status expired before pulse")
                pulse=min(.2,q.sample_dt_s)
                trace.append({"cycle":cycle,"position":p,"world_revision":snap["revision"],"reservation_revision":plan["revision"],"rta_sequence":q.sequence,"remote_additional_cells":result["remote_additional_cells"],"route":result["shared_route"],"local_route":result["local_route"],"yaw_rad":pose.yaw,"local_route_differs":result["local_route"]!=result["shared_route"],"velocity":candidate.velocity,"yaw_rate":candidate.yaw_rate,"pulse_s":pulse,"rta_reason":a.reason})
                send(candidate.velocity,candidate.yaw_rate)
                wait(lambda:not scan_ok() or not ready(),pulse)
                send()
            except (RuntimeError,ValueError) as exc:
                reason=str(exc);break
        send();wait(lambda:False,1.)
        final_pos=pos(latest["rover"][0]);v=latest["rover"][0].twist.twist.linear;w=latest["rover"][0].twist.twist.angular
        result={"source":"gazebo_stop_observe_replan_reference","stop_reason":reason,"start":start,"final":final_pos,"goal":cfg["goal"],"distance_to_goal_m":math.dist(final_pos[:2],cfg["goal"]),"displacement_m":math.dist(start,final_pos),"cycles":len(trace),"stationary_final":ready() and math.hypot(v.x,v.y,v.z)<.05 and math.hypot(w.x,w.y,w.z)<.05,"physical_hardware":False,"coverage_complete":False,"trace":trace}
        positions.append(final_pos)
        result.update(planning_diagnostic=planning_diagnostic,sampled_path_length_m=sum(math.dist(a,b) for a,b in zip(positions,positions[1:])),min_forward_scan_m=scan_min,rejections=rejections,observed_positions=positions,cycles_with_remote_evidence=sum(t["remote_additional_cells"]>0 for t in trace),route_comparison_cycles=sum(t.get("local_route_differs",False) for t in trace))
        out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")
        print(json.dumps({k:v for k,v in result.items() if k not in ("trace","observed_positions","rejections")},indent=2))
        if reason!="target_reached" or not result["stationary_final"] or len(trace)<2 or result["displacement_m"]<.1:raise RuntimeError("dynamic execution acceptance failed")
        print("PASS: Gazebo stop-observe-replan with shared evidence, reservations and RTA")
    finally:
        for _ in range(5):send();wait(lambda:False,.05)
        n.destroy_node();rclpy.shutdown()
if __name__=="__main__":main()
