import unittest
from autonomymind_runtime.sensor_status import scan_status

class ScanStatusTests(unittest.TestCase):
    def test_empty_scan_is_live_not_obstacle_evidence(self):
        r={"sender":"rover","source_time":10,"expires":12,"payload":{"member_id":"lidar:rover","sensor_kind":"stationary_lidar_scan","available":True,"frame_id":"world_enu","valid_beams":180,"beam_count":180,"hit_cells":0}}
        snap={"members":[r],"observations":[]}
        self.assertIn("rover",scan_status(snap,11,{"rover"}))
        self.assertEqual(scan_status(snap,12,{"rover"}),{})
        self.assertEqual(scan_status(snap,11,{"rover"},10.5),{})
        r["payload"]["valid_beams"]=0
        self.assertEqual(scan_status(snap,11,{"rover"}),{})
