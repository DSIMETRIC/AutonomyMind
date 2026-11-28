"""Simulator-only bounded velocity contract; not an RTA or flight authority."""
import math
from .vehicle_models import Profile, Control

def checked_twist(profile,control):
    p=Profile(**profile)
    c=control
    if p.model not in ("multirotor","differential","omnidirectional"):raise ValueError("unsupported velocity transport")
    if not all(math.isfinite(v) for v in (c.forward,c.lateral,c.vertical,c.turn)):raise ValueError("nonfinite control")
    if math.hypot(c.forward,c.lateral)>p.max_speed_mps or abs(c.vertical)>p.max_vertical_mps or abs(c.turn)>p.max_turn_rad:raise ValueError("control outside profile")
    if p.model!="multirotor" and c.vertical or p.model=="differential" and c.lateral:raise ValueError("unsupported control axis")
    return (c.forward,c.lateral,c.vertical,c.turn)

def control_mapping(model,manifest):
    """Discover explicit Gazebo velocity interface, never infer actuator topics."""
    import re
    plugins=[p for p in model.findall("plugin") if p.get("name")=="gz::sim::systems::MulticopterVelocityControl"]
    if manifest["profile"]["model"]!="multirotor" or len(plugins)!=1:raise ValueError("unsupported controller")
    p=plugins[0]
    ns=p.findtext("robotNamespace","");sub=p.findtext("commandSubTopic","")
    if not all(re.fullmatch(r"[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*",v) for v in (ns,sub)):raise ValueError("explicit controller namespace and topic required")
    return {"ros_topic_name":manifest["interfaces"]["command"],"gz_topic_name":"/"+ns+"/"+sub,"ros_type_name":"geometry_msgs/msg/Twist","gz_type_name":"gz.msgs.Twist","direction":"ROS_TO_GZ"}
