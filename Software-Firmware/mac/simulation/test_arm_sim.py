import json
import math
import tempfile
import unittest
from pathlib import Path

from arm_sim import (JOINTS, ROOT, SlewLimiter, TargetStream, build_mjcf,
                     forward_kinematics, load_config, load_replay)


class ArmTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(ROOT/"arm.example.json")

    def test_neutral_forward_and_lateral_direction(self):
        c = self.config
        neutral = forward_kinematics([0, 0, 0], c)[2]
        self.assertAlmostEqual(neutral[2], c["shoulder_height_m"]-c["upper_length_m"]-c["forearm_length_m"])
        self.assertGreater(forward_kinematics([0.5, 0, 0], c)[2][0], 0)
        self.assertLess(forward_kinematics([0, 0.5, 0], c)[2][1], 0)
        self.assertGreater(forward_kinematics([0, 0, 0.5], c)[2][0], 0)

    def test_length_invariant_across_joint_combinations(self):
        for q in ([0,0,0], [0.8,0.4,1.2], [-0.2,1.1,2.0]):
            points = forward_kinematics(q, self.config)
            for a,b,length in zip(points, points[1:], [self.config["upper_length_m"],self.config["forearm_length_m"]]):
                self.assertAlmostEqual(math.sqrt(sum((x-y)**2 for x,y in zip(a,b))), length)

    def test_slew_limits_reversals_and_occlusion(self):
        c = self.config
        limiter = SlewLimiter(c)
        old_q, old_v = limiter.q[:], limiter.v[:]
        dt = c["timestep_s"]
        for i in range(4000):
            target = [1, .8, 1.6] if i < 1000 else [-.4, -.2, .1]
            q = limiter.step(target, dt, valid=i < 2000)
            for j in range(3):
                self.assertLessEqual(abs(q[j]-old_q[j]), c["target_speed_rad_s"]*dt+1e-10)
                self.assertLessEqual(abs(limiter.v[j]-old_v[j]), c["target_acceleration_rad_s2"]*dt+1e-10)
            old_q,old_v=q,limiter.v[:]
        self.assertLess(max(map(abs,limiter.v)), .05)

    def test_stale_source_holds_and_reacquires(self):
        s = TargetStream([(0,[.2,.3,.4]),(.5,None),(1,[.5,.6,.7])])
        self.assertEqual(s.sample(0), ([.2,.3,.4], True))
        self.assertEqual(s.sample(.4), ([.2,.3,.4], False))
        self.assertEqual(s.sample(.5), ([.2,.3,.4], False))
        self.assertEqual(s.sample(1), ([.5,.6,.7], True))

    def test_replay_rejects_mixed_clock_nonfinite_and_reverse_time(self):
        base = {"schema":"human_arm_pose.v1","captured_monotonic_ns":100,
                "clock_domain":"pi","side":"right","valid":True,
                "angles_rad":dict(zip(JOINTS,[.2,.3,.4]))}
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)/"pose.jsonl"
            for mutation in ({"clock_domain":"mac","captured_monotonic_ns":200},
                             {"captured_monotonic_ns":99},
                             {"captured_monotonic_ns":200,"angles_rad":dict(zip(JOINTS,[float('nan'),0,0]))}):
                p.write_text(json.dumps(base)+"\n"+json.dumps(dict(base,**mutation))+"\n")
                with self.assertRaises(ValueError):
                    load_replay(p)

    def test_mujoco_fk_matches_independent_geometry(self):
        try:
            import mujoco
        except ImportError:
            self.skipTest("optional MuJoCo environment not installed")
        model = mujoco.MjModel.from_xml_string(build_mjcf(self.config))
        data = mujoco.MjData(model)
        self.assertEqual((model.nq,model.nv,model.nu),(3,3,3))
        for q in ([0,0,0],[.5,.8,1.2],[-.2,.3,2.0]):
            data.qpos[:] = q
            mujoco.mj_forward(model,data)
            for a,b in zip(data.site("wrist").xpos,forward_kinematics(q,self.config)[2]):
                self.assertAlmostEqual(float(a),b,places=9)


if __name__ == "__main__":
    unittest.main()
