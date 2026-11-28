import json
import tempfile
import unittest
from pathlib import Path
from autonomymind_runtime.physical_models import draft_reference,load_json
from autonomymind_runtime.physical_launch import prepare
from autonomymind_runtime.physical_assets import inspect_asset

class PhysicalLaunchTests(unittest.TestCase):
    def test_reference_bundle_read_only(self):
        root=Path(__file__).resolve().parents[2]
        with tempfile.TemporaryDirectory() as d:
            p=Path(d);draft_reference(root,p/"manifest.json")
            m=load_json(p/"manifest.json")
            result=prepare(m,root,p/"launch","drone")
            self.assertFalse(result["motion_authorized"])
            self.assertTrue(result["dependency_preflight_required"])
            compose=json.loads((p/"launch/compose.json").read_text())
            self.assertIn("physics_dependencies",compose["services"]["gazebo"]["command"][-1])
            bridge=json.loads((p/"launch/bridge.yaml").read_text())
            self.assertEqual(len(bridge),1)
            self.assertEqual(bridge[0]["direction"],"GZ_TO_ROS")
            self.assertEqual(bridge[0]["gz_topic_name"],"/model/drone/odometry")
            self.assertEqual((p/"launch/world.sdf").read_bytes(),(root/m["asset"]["path"]).read_bytes())
            with self.assertRaises(ValueError):prepare(m,root,p/"bad","rover")
    def test_reject_xml_entities(self):
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/"bad.sdf";p.write_text("<!DOCTYPE sdf [<!ENTITY x 'bad'>]><sdf/>")
            with self.assertRaises(ValueError):inspect_asset(p)
