import tempfile
import unittest
from pathlib import Path
from autonomymind_runtime.physics_dependencies import preflight

class DependencyTests(unittest.TestCase):
    def test_missing_and_unresolved_block(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);world=root/"world.sdf"
            world.write_text('<sdf><world name="w"><plugin filename="gz-sim-multicopter-control-system"/></world></sdf>')
            self.assertFalse(preflight(world,[root],lambda p:True)["dependencies_available"])
            (root/"libgz-sim8-multicopter-control-system.so").touch()
            self.assertFalse(preflight(world,[root],lambda p:False)["dependencies_available"])
            result=preflight(world,[root],lambda p:True)
            self.assertTrue(result["dependencies_available"])
            self.assertFalse(result["physics_validated"])
            self.assertFalse(result["motion_authorized"])

    def test_vendor_prefix_discovery(self):
        import os
        from unittest.mock import patch
        from autonomymind_runtime.physics_dependencies import discovery_roots
        with tempfile.TemporaryDirectory() as d:
            prefix=Path(d)/"ros"
            lib=prefix/"opt/gz_sim_vendor/lib"
            lib.mkdir(parents=True)
            world=Path(d)/"world.sdf"
            world.write_text('<sdf><world name="w"><plugin filename="gz-sim-multicopter-control-system"/></world></sdf>')
            (lib/"libgz-sim8-multicopter-control-system.so.8.15.0").touch()
            with patch.dict(os.environ,{"AMENT_PREFIX_PATH":str(prefix),"GZ_SIM_SYSTEM_PLUGIN_PATH":"","LD_LIBRARY_PATH":""}):
                self.assertIn(lib.resolve(),discovery_roots())
                result=preflight(world,check=lambda p:True)
                self.assertTrue(result["dependencies_available"])
                self.assertEqual(result["plugins"][0]["status"],"available")
                result=preflight(world,check=lambda p:False)
                self.assertEqual(result["plugins"][0]["status"],"unresolved_dependencies")
