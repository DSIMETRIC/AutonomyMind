"""Declarative, read-only physical model integration registry. Never authorizes motion."""
import hashlib
import json
import re
from pathlib import Path
from typing import Protocol
from dataclasses import dataclass
import math
from .vehicle_models import Profile, ModelRegistry, State, Control

ID=re.compile(r"[a-z0-9][a-z0-9_-]{0,63}")
BACKENDS={"gazebo","px4_sitl","isaac","carla","mujoco"}
FORMATS={"sdf","urdf","usd","mjcf","native"}

@dataclass(frozen=True)
class Telemetry:
    state: State
    timestamp_s: float
    frame: str
    healthy: bool

class VehicleAdapter(Protocol):
    """Read-only boundary; actuator transport requires a separate execution gate."""
    def read_state(self) -> Telemetry: ...

def load_json(path):
    if path.stat().st_size>65536:raise ValueError("manifest too large")
    return json.loads(path.read_text(encoding="utf-8"))

def validate(m,root):
    required={"schema_version","id","version","backend","asset","profile","interfaces","capabilities","safety"}
    if not isinstance(m,dict) or set(m)!=required or m["schema_version"]!="1.0":raise ValueError("invalid manifest fields/version")
    if not isinstance(m["id"],str) or not ID.fullmatch(m["id"]):raise ValueError("invalid id")
    if not isinstance(m["version"],str) or not m["version"] or len(m["version"])>64:raise ValueError("invalid version")
    if m["backend"] not in BACKENDS:raise ValueError("unsupported backend")
    a=m["asset"]
    if set(a)!={"format","path","sha256","license","source"} or a["format"] not in FORMATS:raise ValueError("invalid asset")
    if not all(isinstance(a[k],str) and a[k] for k in ("path","license","source","sha256")):raise ValueError("missing provenance")
    if not re.fullmatch(r"[a-f0-9]{64}",a["sha256"]):raise ValueError("invalid digest")
    rel=Path(a["path"])
    root=Path(root).resolve();path=(root/rel).resolve()
    if rel.is_absolute() or not path.is_relative_to(root) or not path.is_file():raise ValueError("asset outside root or missing")
    if path.stat().st_size>100_000_000:raise ValueError("asset exceeds size limit")
    with path.open("rb") as f:digest=hashlib.file_digest(f,"sha256").hexdigest()
    if digest!=a["sha256"]:raise ValueError("asset digest mismatch")
    p=Profile(**m["profile"])
    if p.model not in ModelRegistry().models:raise ValueError("unknown kinematics")
    if any(isinstance(v,bool) for v in m["profile"].values()):raise ValueError("boolean limit")
    i=m["interfaces"]
    if set(i)!={"state","command","frame","command_frame","sensors"} or i["frame"]!="world_enu" or i["command_frame"]!="body_flu":raise ValueError("invalid frames/interfaces")
    if not isinstance(i["sensors"],dict):raise ValueError("invalid sensors")
    topics=[i["state"],i["command"],*i["sensors"].values()]
    if not all(isinstance(t,str) and re.fullmatch(r"/[A-Za-z0-9_/]+",t) for t in topics) or len(set(topics))!=len(topics):raise ValueError("invalid or duplicate topics")
    c=m["capabilities"]
    if not isinstance(c,list) or not c or not all(isinstance(x,str) and ID.fullmatch(x) for x in c) or len(set(c))!=len(c):raise ValueError("invalid capabilities")
    s=m["safety"]
    if set(s)!={"profile_id","validation_required","simulation_only"} or s["validation_required"] is not True or s["simulation_only"] is not True or not isinstance(s["profile_id"],str) or not s["profile_id"]:raise ValueError("unsafe manifest")
    return {"id":m["id"],"backend":m["backend"],"asset_sha256":digest,"manifest_valid":True,"physics_validated":False,"adapter_connected":False,"motion_authorized":False}

class PhysicalRegistry:
    def __init__(self,directory,root):
        self.root=Path(root);self.models={}
        for path in sorted(Path(directory).glob("*.json")):
            m=load_json(path);validate(m,self.root)
            if m["id"] in self.models:raise ValueError("duplicate model id")
            self.models[m["id"]]=m
    def list(self):
        return [validate(m,self.root) for m in self.models.values()]
    def inspect(self,id):
        return self.models[id]
    def validate(self,id):
        return validate(self.inspect(id),self.root)

def import_manifest(source,directory,root):
    m=load_json(Path(source));validate(m,root)
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    target=directory/(m["id"]+".json")
    with target.open("x",encoding="utf-8") as f:json.dump(m,f,indent=2);f.write("\n")
    return validate(m,root)

def draft_reference(root,output):
    """Generate an unsigned, simulation-only manifest from the bundled asset."""
    root=Path(root)
    asset="simulation/gazebo/worlds/multirotor_reference.sdf"
    with (root/asset).open("rb") as f:digest=hashlib.file_digest(f,"sha256").hexdigest()
    m={"schema_version":"1.0","id":"gazebo-multirotor-reference","version":"0.1","backend":"gazebo",
       "asset":{"format":"sdf","path":asset,"sha256":digest,"license":"Apache-2.0 (repository code; provenance review required)","source":"bundled experimental reference"},
       "profile":{"model":"multirotor","radius_m":0.4,"max_speed_mps":0.2,"max_turn_rad":0.5,"max_vertical_mps":0.2},
       "interfaces":{"state":"/gazebo/drone/odometry","command":"/gazebo_only/drone/cmd_vel","frame":"world_enu","command_frame":"body_flu","sensors":{}},
       "capabilities":["aerial_navigation"],"safety":{"profile_id":"reference-multirotor-v1","validation_required":True,"simulation_only":True}}
    validate(m,root)
    with Path(output).open("x",encoding="utf-8") as f:json.dump(m,f,indent=2);f.write("\n")
    return validate(m,root)
