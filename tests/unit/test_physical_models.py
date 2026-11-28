import hashlib
import tempfile
import unittest
from pathlib import Path
from autonomymind_runtime.physical_models import validate,PhysicalRegistry,import_manifest
import json

class PhysicalModelTests(unittest.TestCase):
    def test_digest_registry_and_no_authority(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);asset=root/"test.sdf";asset.write_text("<sdf/>")
            m={"schema_version":"1.0","id":"test","version":"1","backend":"gazebo","asset":{"format":"sdf","path":"test.sdf","sha256":hashlib.sha256(asset.read_bytes()).hexdigest(),"license":"test","source":"fixture"},"profile":{"model":"differential","radius_m":.5,"max_speed_mps":.2,"max_turn_rad":.5},"interfaces":{"state":"/odom","command":"/cmd","frame":"world_enu","command_frame":"body_flu","sensors":{}},"capabilities":["navigation"],"safety":{"profile_id":"test","validation_required":True,"simulation_only":True}}
            source=root/"manifest.json";source.write_text(json.dumps(m))
            reg=root/"registry"
            self.assertFalse(import_manifest(source,reg,root)["motion_authorized"])
            self.assertEqual(len(PhysicalRegistry(reg,root).list()),1)
            with self.assertRaises(FileExistsError):import_manifest(source,reg,root)
            asset.write_text("changed")
            with self.assertRaises(ValueError):validate(m,root)
            m["asset"]["path"]="../outside.sdf"
            with self.assertRaises(ValueError):validate(m,root)
