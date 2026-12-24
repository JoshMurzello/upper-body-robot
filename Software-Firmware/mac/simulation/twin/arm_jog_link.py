"""Live bridge from Pi ~/arm_jog/app.py (:8000) to the MuJoCo digital twin."""
import argparse
import json
import time
import urllib.error
import urllib.request
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from profile_config import (DEFAULT_PI_URL, GRIPPER_ID, GRIPPER_MAX_DEG,
                            PROFILE, RS_IDS, SERVO_IDS, PATH, EXAMPLE)


HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from twin import Twin  # noqa: E402



def fetch_state(base_url: str, timeout: float = 0.8) -> dict:
    url = base_url.rstrip("/") + "/api/state"
    req = urllib.request.Request(url, headers={"Cache-Control": "no-store"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def extract_rs02_deg(state: dict) -> list[float]:
    rs = state.get("rs02", [])
    if [j["id"] for j in rs] != RS_IDS or any(j.get("error") for j in rs):
        raise ValueError(f"Expected 3 RS02 joints, got {len(rs)}")
    return [float(j["actual_deg"]) for j in rs]


def extract_servos(state: dict) -> dict[str, float]:
    out = {}
    for s in state.get("servos", []):
        out[s["id"]] = float(s["angle_deg"])
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="Poll arm_jog (:8000) and update MuJoCo Twin.")
    parser.add_argument("--url", default=DEFAULT_PI_URL, help="Pi arm_jog base URL")
    parser.add_argument("--hz", type=float, default=5.0, help="Polling rate (Hz)")
    parser.add_argument("--once", action="store_true", help="Fetch and evaluate one sample, then exit")
    args = parser.parse_args()

    twin = Twin()
    period = 1.0 / max(args.hz, 0.2)
    last_status = None

    print(f"Twin ready. Polling {args.url}/api/state at {args.hz:.1f} Hz (Ctrl+C to stop).")
    while True:
        t0 = time.monotonic()
        try:
            state = fetch_state(args.url)
            connected = bool(state.get("connected", False))
            can_state = state.get("can_state", "UNKNOWN")
            if not connected:
                msg = state.get("connection_message") or "Hardware disconnected."
                status = f"DISCONNECTED | CAN {can_state} | {msg}"
                if status != last_status:
                    print(status, flush=True)
                    last_status = status
            else:
                ang = extract_rs02_deg(state)
                servos = extract_servos(state)
                twin.set_pose(ang)
                grip = servos.get(GRIPPER_ID)
                grip_txt = f"{grip:.1f}°/{GRIPPER_MAX_DEG}°" if grip is not None else "n/a"
                status = "ONLINE"
                last_status = status
                print(
                    f"J1={ang[0]:6.2f}°  J2={ang[1]:6.2f}°  J3={ang[2]:6.2f}°  "
                    f"S4={grip_txt}  CAN={can_state}",
                    flush=True,
                )
        except (urllib.error.URLError, TimeoutError, OSError) as exc:
            status = f"OFFLINE ({exc})"
            if status != last_status:
                print(status, flush=True)
                last_status = status
        except Exception as exc:
            print(f"WARN: {exc}", flush=True)

        if args.once:
            break
        dt = time.monotonic() - t0
        if dt < period:
            time.sleep(period - dt)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped.")
