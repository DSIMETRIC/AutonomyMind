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
