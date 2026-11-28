import unittest
from autonomymind_runtime.physical_control import checked_twist
from autonomymind_runtime.vehicle_models import Control

class ControlTests(unittest.TestCase):
    def test_bounds(self):
        p={"model":"multirotor","radius_m":.4,"max_speed_mps":.2,"max_turn_rad":.5,"max_vertical_mps":.2}
        self.assertEqual(checked_twist(p,Control(vertical=.15)),(0.,0.,.15,0.))
        with self.assertRaises(ValueError):checked_twist(p,Control(vertical=.3))
        with self.assertRaises(ValueError):checked_twist(p,Control(forward=float("nan")))
