import unittest
from autonomymind_runtime.obstacle_memory import StaticEvidenceMemory

class MemoryTests(unittest.TestCase):
    def test_retention_and_expiry(self):
        m=StaticEvidenceMemory(5)
        r={"sender":"rover","source_time":10,"expires":12,"payload":{"label":"lidar_surface_return","frame_id":"world_enu","observation_id":"a"}}
        snap={"frame_id":"world_enu","observations":[r]}
        self.assertEqual(len(m.update(snap,11)["observations"]),1)
        empty={"frame_id":"world_enu","observations":[]}
        kept=m.update(empty,14)["observations"]
        self.assertEqual(kept[0]["source_time"],10)
        self.assertEqual(kept[0]["retained_until"],15)
        self.assertEqual(m.update(empty,15)["observations"],[])
        self.assertNotIn("retained_until",r)
