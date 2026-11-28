"""Gazebo Harmonic library preflight inside the actual simulator container.
Checks installed shared objects and loader dependencies, not plugin initialization.
"""
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from .physical_launch import ALLOWED
from .physical_assets import inspect_asset

def required_plugins(world):
    inspect_asset(world)
    names={p.get("filename") for p in ET.parse(world).iter("plugin")}
    if not names or not names<=ALLOWED:raise ValueError("unapproved or absent plugins")
    return sorted(names)

def library_candidates(name,roots):
    suffix=name.removeprefix("gz-sim-")
    pattern=re.compile(r"libgz-sim(?:8)?-"+re.escape(suffix)+r"\.so(?:\.\d+)*$")
    return sorted({p.resolve() for root in roots if root.is_dir() for p in root.rglob("libgz-sim*"+suffix+".so*") if pattern.fullmatch(p.name) and p.is_file()})

def preflight(world,roots=None,check=None):
    if roots is None:
        roots=[Path("/usr/lib"),Path("/usr/local/lib"),Path("/opt/ros/jazzy/lib")]
    if check is None:
        def check(path):
            result=subprocess.run(["ldd",str(path)],capture_output=True,text=True,timeout=15)
            return result.returncode==0 and "not found" not in result.stdout+result.stderr
    rows=[]
    for name in required_plugins(world):
        candidates=library_candidates(name,roots)
        good=[str(p) for p in candidates if check(p)]
        rows.append({"plugin":name,"libraries":good,"available":bool(good)})
    return {"dependencies_available":all(r["available"] for r in rows),"plugins":rows,"plugin_initialization_validated":False,"physics_validated":False,"motion_authorized":False}

def main():
    if len(sys.argv)!=2:raise SystemExit("usage: physics_dependencies WORLD.sdf")
    report=preflight(sys.argv[1])
    print(json.dumps(report,indent=2),flush=True)
    if not report["dependencies_available"]:raise SystemExit("PMIF: missing or unresolved physics dependency; launch blocked")
if __name__=="__main__":main()
