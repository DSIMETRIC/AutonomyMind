"""Fresh stationary scan status is not occupied or free-space evidence."""
from .shared_world import number

def scan_status(snapshot,now,sources,since=None):
    found={}
    for r in snapshot.get("members",[]):
        p=r["payload"];sender=r["sender"]
        if sender not in sources or p.get("member_id")!="lidar:"+sender or p.get("sensor_kind")!="stationary_lidar_scan" or p.get("available") is not True or p.get("frame_id")!="world_enu":continue
        if not number(r.get("source_time")) or not number(r.get("expires")) or not 0<=now-r["source_time"]<2 or now>=r["expires"]:continue
        if since is not None and r["source_time"]<since:continue
        valid=p.get("valid_beams");count=p.get("beam_count")
        if not number(valid) or not number(count) or not 0<count or not .9*count<=valid<=count:continue
        found[sender]=r
    return found
