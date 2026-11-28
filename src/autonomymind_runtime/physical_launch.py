"""Manifest-driven, read-only Gazebo launch bundle. Does not execute arbitrary plugins."""
import json
from pathlib import Path
from .physical_models import validate
from .physical_assets import inspect_asset

ALLOWED={"gz-sim-physics-system","gz-sim-user-commands-system","gz-sim-scene-broadcaster-system","gz-sim-odometry-publisher-system","gz-sim-multicopter-motor-model-system","gz-sim-multicopter-control-system","gz-sim-sensors-system","gz-sim-imu-system"}

def prepare(m,root,output,model_name,domain=84,control_probe=False):
    import xml.etree.ElementTree as ET
    validate(m,root)
    if m["backend"]!="gazebo" or m["asset"]["format"]!="sdf":raise ValueError("launch supports Gazebo SDF worlds only")
    if not isinstance(domain,int) or not 0<=domain<=101:raise ValueError("invalid ROS domain")
    asset=Path(root)/m["asset"]["path"]
    inv=inspect_asset(asset)
    if len(inv["worlds"])!=1 or inv["includes"] or inv["external_references"]:raise ValueError("self-contained single SDF world required")
    xml=ET.parse(asset).getroot()
    if any(p.get("filename") not in ALLOWED for p in xml.iter("plugin")):raise ValueError("unapproved simulator plugin")
    matches=[x for x in inv["models"] if x["name"]==model_name]
    if len(matches)!=1 or matches[0]["static"] or len(matches[0]["odometry_topics"])!=1:raise ValueError("unique dynamic model with explicit odometry required")
    topic=matches[0]["odometry_topics"][0]
    if not topic or not topic.startswith("/") or any(c not in "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_/" for c in topic):raise ValueError("invalid Gazebo topic")
    mapping=None
    if control_probe:
        from .physical_control import control_mapping
        models=[x for x in xml.findall("world/model") if x.get("name")==model_name]
        if len(models)!=1:raise ValueError("control probe requires explicit model")
        mapping=control_mapping(models[0],m)
    output=Path(output).resolve();output.mkdir(parents=True,exist_ok=False)
    (output/"world.sdf").write_bytes(asset.read_bytes())
    # JSON is a valid YAML subset for ROS bridge and Compose.
    bridge=[{"ros_topic_name":m["interfaces"]["state"],"gz_topic_name":topic,"ros_type_name":"nav_msgs/msg/Odometry","gz_type_name":"gz.msgs.Odometry","direction":"GZ_TO_ROS"}]
    if mapping:bridge.append(mapping)
    (output/"bridge.yaml").write_text(json.dumps(bridge,indent=2))
    env={"ROS_DOMAIN_ID":str(domain),"GZ_PARTITION":"pmif_"+m["id"]}
    common={"image":"autonomymind/gazebo:dev","environment":env,"volumes":["./:/pmif:ro"]}
    services={"gazebo":{**common,"command":["bash","-lc","source /opt/ros/jazzy/setup.bash && python3 -m autonomymind_runtime.physics_dependencies /pmif/world.sdf && gz sim -s -r /pmif/world.sdf"]},
              "bridge":{**common,"command":["bash","-lc","source /opt/ros/jazzy/setup.bash && ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=/pmif/bridge.yaml"],"depends_on":["gazebo"]}}
    if mapping:
        (output/"manifest.json").write_text(json.dumps(m,indent=2))
        services["control-probe"]={**common,"profiles":["control-probe"],"command":["bash","-lc","source /opt/ros/jazzy/setup.bash && python3 /gazebo/pmif_control_probe.py /pmif/manifest.json"],"depends_on":["bridge"]}
    (output/"compose.json").write_text(json.dumps({"services":services},indent=2))
    result={"model_id":m["id"],"model_name":model_name,"state_topic":m["interfaces"]["state"],"ros_domain":domain,"asset_sha256":m["asset"]["sha256"],"launch_bundle_prepared":True,"dependency_preflight_required":True,"adapter_connected":False,"physics_validated":False,"motion_authorized":False,"experimental_control_bridge":bool(mapping)}
    (output/"report.json").write_text(json.dumps(result,indent=2))
    return result
