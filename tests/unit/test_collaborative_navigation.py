import unittest
from autonomymind_runtime.collaborative_navigation import propose
from autonomymind_runtime.navigation import Pose2

class NavigationTests(unittest.TestCase):
    def test_shared_proposals_and_expiry(self):
        def record(sender,x,y):
            return {"sender":sender,"source_time":10,"expires":12,"payload":{"label":"lidar_surface_return","frame_id":"world_enu","position_m":[x,y,0]}}
        snap={"frame_id":"world_enu","revision":1,"observations":[record("rover",3,7),record("drone",4,2)]}
        cfg={"map":{"width":12,"height":12,"resolution":1,"origin":[0,0]},"goal":[8.5,2.5],"local_source":"rover","remote_sources":["drone"],"map_prior":"synthetic_free_reference","profile":{"radius_m":.1,"margin_m":.1,"speed_mps":.2,"max_yaw_rate_rad_s":.5,"horizon_s":1,"dt_s":.25,"velocity_samples":3,"yaw_samples":5}}
        r=propose(snap,11,Pose2(2.5,2.5,0),cfg)
        self.assertNotEqual(r["local_route"],r["shared_route"])
        self.assertTrue(r["candidates"])
        self.assertFalse(r["motion_authorized"])
        with self.assertRaises(ValueError):propose(snap,12,Pose2(2.5,2.5,0),cfg)

    def test_planning_envelope_never_reduces_clearance(self):
        def record(sender,x,y):
            return {"sender":sender,"source_time":10,"expires":12,"payload":{"label":"lidar_surface_return","frame_id":"world_enu","position_m":[x,y,0]}}
        snap={"frame_id":"world_enu","revision":1,"observations":[record("rover",6,4),record("drone",6,6)]}
        cfg={"map":{"width":48,"height":48,"resolution":.25,"origin":[0,0]},"goal":[9,4],"local_source":"rover","remote_sources":["drone"],"map_prior":"synthetic_free_reference","profile":{"radius_m":.5,"margin_m":.15,"speed_mps":.2,"max_yaw_rate_rad_s":.5,"horizon_s":1,"dt_s":.25,"velocity_samples":3,"yaw_samples":5}}
        pose=Pose2(3,4,0)
        base=propose(snap,11,pose,cfg)
        cfg["planning_clearance_m"]=.1
        self.assertEqual(base["shared_route"],propose(snap,11,pose,cfg)["shared_route"])
        cfg["planning_clearance_m"]=2.1
        wide=propose(snap,11,pose,cfg)
        self.assertTrue(wide["shared_route"])
        self.assertNotEqual(base["shared_route"],wide["shared_route"])

    def test_blocked_goal_diagnostic(self):
        def record(sender,x,y):
            return {"sender":sender,"source_time":10,"expires":12,"payload":{"label":"lidar_surface_return","frame_id":"world_enu","position_m":[x,y,0]}}
        snap={"frame_id":"world_enu","revision":1,"observations":[record("rover",4.125,.125),record("drone",4.125,-2.875)]}
        cfg={"map":{"width":80,"height":80,"resolution":.25,"origin":[-10,-10]},"goal":[6,0],"local_source":"rover","remote_sources":["drone"],"map_prior":"synthetic_free_reference","planning_clearance_m":2.1,"profile":{"radius_m":.5,"margin_m":.15,"speed_mps":.2,"max_yaw_rate_rad_s":.5,"horizon_s":1,"dt_s":.25,"velocity_samples":3,"yaw_samples":5}}
        blocked=propose(snap,11,Pose2(0,0,0),cfg)
        self.assertEqual(blocked["planning_status"],"goal_blocked")
        self.assertFalse(blocked["goal_traversable"])
        cfg["goal"]=[7,0]
        feasible=propose(snap,11,Pose2(0,0,0),cfg)
        self.assertTrue(feasible["goal_traversable"])
        self.assertTrue(feasible["shared_route"])
        self.assertFalse(feasible["motion_authorized"])
