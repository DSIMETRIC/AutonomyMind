"""Bounded occupied-only memory for explicitly static simulator scenes.

Retained records are tagged with original observation time and never represented
as new sensor measurements. The planning-only copy extends their validity;
the shared world itself is not modified.
"""
import copy
import math

class StaticEvidenceMemory:
    def __init__(self,ttl_s,capacity=256):
        if not math.isfinite(ttl_s) or not 0<=ttl_s<=120 or not 1<=capacity<=256:raise ValueError("invalid memory bounds")
        self.ttl=ttl_s;self.capacity=capacity;self.records={}
    def update(self,snapshot,now):
        if snapshot.get("frame_id")!="world_enu" or not math.isfinite(now):raise ValueError("invalid memory frame or clock")
        for r in snapshot["observations"]:
            p=r["payload"]
            if p.get("label")!="lidar_surface_return" or p.get("frame_id")!="world_enu":continue
            if not 0<=now-r["source_time"]<2 or now>=r["expires"]:continue
            key=(r["sender"],p["observation_id"])
            if key not in self.records or r["source_time"]>=self.records[key]["source_time"]:self.records[key]=copy.deepcopy(r)
        self.records={k:r for k,r in self.records.items() if 0<=now-r["source_time"]<self.ttl}
        if len(self.records)>self.capacity:raise ValueError("static memory capacity exceeded")
        result=copy.deepcopy(snapshot)
        result["observations"]=[]
        for r in self.records.values():
            item=copy.deepcopy(r)
            item["retained_source_time"]=r["source_time"]
            item["retained_until"]=r["source_time"]+self.ttl
            result["observations"].append(item)
        return result
