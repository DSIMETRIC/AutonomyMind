"""Bounded XML inventory; no external resource resolution or plugin execution."""
from pathlib import Path
import xml.etree.ElementTree as ET

def inspect_asset(path):
    path=Path(path)
    if path.stat().st_size>4_000_000:raise ValueError("XML asset too large")
    raw=path.read_bytes()
    if b"\x00" in raw or b"<!DOCTYPE" in raw.upper() or b"<!ENTITY" in raw.upper():raise ValueError("unsupported XML encoding or declaration")
    root=ET.fromstring(raw)
    if root.tag=="sdf":
        models=root.findall("model")+root.findall("world/model")
    elif root.tag=="robot":models=[root]
    else:raise ValueError("expected SDF or URDF")
    rows=[]
    for m in models:
        rows.append({"name":m.get("name"),"static":m.findtext("static","false").strip().lower()=="true",
                     "links":[x.get("name") for x in m.findall("link")],
                     "joints":[{"name":x.get("name"),"type":x.get("type")} for x in m.findall("joint")],
                     "sensors":[{"name":x.get("name"),"type":x.get("type")} for x in m.iter("sensor")],
                     "masses":[x.text or x.get("value") for x in m.iter("mass")],
                     "plugins":[{"name":x.get("name"),"filename":x.get("filename")} for x in m.iter("plugin")],
                     "odometry_topics":[x.text for x in m.iter("odom_topic")]})
    return {"format":"sdf" if root.tag=="sdf" else "urdf","worlds":[x.get("name") for x in root.findall("world")],"models":rows,
            "external_references":[x.text for x in root.iter("uri")]+[x.get("filename") for x in root.iter("mesh") if x.get("filename")],
            "includes":len(list(root.iter("include"))),"physics_validated":False,"motion_authorized":False}
