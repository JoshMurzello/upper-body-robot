"""Exercise the actual HTTP handlers and offline tools. Never contact a real controller."""
import contextlib
import io
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
PI = ROOT / "pi/arm_jog"
SAMPLE = ROOT / "sample_data/trials/red_screwdriver/20261224-020006"
sys.path[:0] = [str(PI), str(ROOT / "mac/simulation/twin"), str(ROOT / "mac/vision")]
for key in ("ARM_URL", "ARM_CONFIG", "ARM_REGISTRATION"):
    os.environ.pop(key, None)
import app
import hardware
import replay_trial as replay
import smooth_trial as smooth


class Release(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        shutil.copy(PI / "config.example.json", self.folder)
        base = patch.object(hardware, "BASE_DIR", self.folder)
        base.start()
        self.addCleanup(base.stop)
        app.arm = hardware.ArmController()
        self.addCleanup(app.arm.shutdown)
        self.web = app.app.test_client()

    def state(self):
        return self.web.get("/api/state").get_json()

    def test_default_and_origin(self):
        self.assertTrue(self.state()["sim"])
        self.assertEqual(self.web.get("/").status_code, 200)
        url = "/api/rs02/enable_all"
        self.assertEqual(self.web.post(url).status_code, 415)
        for h in ({"Host":"external.example"}, {"Origin":"https://external.example"}):
            self.assertEqual(self.web.post(url, headers=h, json={}).status_code, 403)
        self.assertFalse(any(j["enabled"] for j in self.state()["rs02"]))

    def test_hardware_needs_review_before_connect(self):
        path = self.folder / "config.example.json"
        with patch.object(hardware,"CONFIG_PATH",path), patch.object(hardware.ArmController, "reconnect_hardware") as connect:
            with self.assertRaises(ValueError):
                hardware.ArmController(sim=False)
            connect.assert_not_called()

    def test_disable_scope_and_limits(self):
        url = f"/api/rs02/{replay.RS_IDS[0]}/target"
        self.assertEqual(self.web.post(url,json={"deg":0}).status_code, 400)
        self.web.post("/api/rs02/enable_all",json={})
        self.assertEqual(self.web.post(url,json={"deg":"nan"}).status_code, 400)
        grip = f"/api/servo/{replay.GRIPPER_ID}/target"
        self.assertEqual(self.web.post(grip,json={"deg":"inf"}).status_code, 400)
        self.web.post(grip,json={"deg":999})
        self.assertTrue(self.web.post("/api/rs02/disable_all",json={}).get_json()["ok"])
        self.assertFalse(any(j["enabled"] for j in self.state()["rs02"]))
        last = self.state()["servos"][-1]
        self.assertEqual(last["angle_deg"],replay.GRIPPER_MAX_DEG)
        self.assertFalse(last["released"])
        self.web.post("/api/servos/release",json={})
        self.assertTrue(self.state()["servos"][-1]["released"])

    def test_local_pose_files(self):
        self.web.post("/api/poses",json={"name":"desk pose"})
        self.assertIn("desk pose",self.state()["poses"])
        self.web.delete("/api/poses/desk%20pose",json={})
        self.assertEqual(self.state()["poses"],{})
        self.assertTrue((self.folder / "poses.sim.json").is_file())
        self.assertFalse((self.folder / "poses.json").exists())

    def test_transport(self):
        client = replay.PiClient("http://localhost:8000")
        with patch.object(client,"_connect",side_effect=TimeoutError), patch.object(replay.time,"sleep") as sleep:
            with self.assertRaises(RuntimeError):
                client.get_state()
            self.assertEqual([c.args for c in sleep.call_args_list],[(0.15,),(0.3,)])
            sleep.reset_mock()
            with self.assertRaises(RuntimeError):
                client.set_servo_target("dummy",0)
            sleep.assert_not_called()
            self.assertEqual(client._connect.call_count,4)
        with self.assertRaisesRegex(SystemExit,"fell behind"):
            replay.check_deadline(-1)

    def exercise(self, *args):
        out = io.StringIO()
        with patch.object(sys, "argv", ["replay_trial.py", *map(str,args)]), contextlib.redirect_stdout(out):
            replay.main()
        return out.getvalue()

    def test_sample_offline_and_threshold(self):
        with patch.object(replay,"PiClient") as cls:
            self.assertIn("s0>=28.27", self.exercise(SAMPLE))
            with self.assertRaisesRegex(SystemExit,"below"):
                self.exercise(SAMPLE,"--min-clearance-mm",30)
            cls.assert_not_called()

    def test_check_start(self):
        with patch.object(replay,"PiClient") as cls:
            client = cls.return_value
            state = self.state()
            client.get_state.return_value = state
            self.assertIn("State read only",self.exercise(SAMPLE,"--check-start"))
            state["rs02"][1]["can_id"] = -1
            with self.assertRaisesRegex(SystemExit,"profile mismatch"):
                self.exercise(SAMPLE,"--check-start")
            client.set_servo_target.assert_not_called()
            client.set_rs02_target.assert_not_called()

    def test_bundled_sample_cannot_run_live(self):
        state = self.state()
        state.update(sim=False,can_state="UP")
        for j in state["rs02"]:
            j["enabled"] = True
        for s in state["servos"]:
            s["released"] = False
        with patch.object(replay,"PiClient") as cls, patch.object(replay,"PATH",self.folder/"config.json"), \
             patch.dict(replay.PROFILE,calibration_reviewed=True), patch.dict(replay.twin_mod.CONFIG,registration_reviewed=True):
            cls.return_value.get_state.return_value = state
            with self.assertRaisesRegex(SystemExit,"examples"):
                self.exercise(SAMPLE,"--execute")
            cls.return_value.set_rs02_target.assert_not_called()
            cls.return_value.set_servo_target.assert_not_called()

    def test_smooth_and_detect_bad_time(self):
        rows = []
        for i in range(6):
            rows.append(dict(connected=True,rs02_ids=replay.RS_IDS,t_s=i / 3,
                             rs02_actual_deg=[i,0,0],event="grasp" if i==2 else None,
                             servos_deg={s:135 for s in replay.SERVO_IDS}))
        (self.folder / "states.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
        with patch.object(sys,"argv",["smooth_trial.py", str(self.folder)]), contextlib.redirect_stdout(io.StringIO()):
            smooth.main()
        p = self.folder / "trajectory_smooth.json"
        data = json.loads(p.read_text())
        self.assertIn("grasp_hold",[r["event"] for r in data["waypoints"]])
        self.assertEqual(data["params"]["trial_dir"],self.folder.name)
        data["frames"][1]["t_s"] = 0
        p.write_text(json.dumps(data))
        with self.assertRaisesRegex(SystemExit,"non-increasing"):
            self.exercise(p)

    def test_all_assets(self):
        for v in ("v2", "v3"):
            for scene in (ROOT / "mac/simulation" / v).rglob("*.xml"):
                replay.twin_mod.mj.MjModel.from_xml_path(str(scene))


if __name__ == "__main__":
    unittest.main()
