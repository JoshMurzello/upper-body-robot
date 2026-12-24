"""Read the same reference profile as the Pi. No hardware imports."""
import json
import os
from pathlib import Path

DEFAULT_PI_URL = os.getenv("ARM_URL", "http://127.0.0.1:8000")
EXAMPLE = Path(__file__).resolve().parents[1] / "pi/arm_jog/config.example.json"
PATH = Path(os.getenv("ARM_CONFIG", EXAMPLE)).expanduser()
PROFILE = json.loads(PATH.read_text())
RS_IDS = [j["id"] for j in PROFILE["rs02_joints"]]
SERVO_IDS = [s["id"] for s in PROFILE["servos"]]
GRIPPER_ID = PROFILE["gripper_id"]
GRIPPER_MAX_DEG = PROFILE["servos"][SERVO_IDS.index(GRIPPER_ID)]["max_deg"]
if len(set(RS_IDS)) != 3 or len(RS_IDS) != 3 or len(set(SERVO_IDS)) != 4 or len(SERVO_IDS) != 4:
    raise ValueError("Expected three unique joints and four unique servos")
