from __future__ import annotations

"""Record manual-jog demonstration trials: Pi arm state + Kinect RGB-D + Logitech cam."""
import argparse
import datetime as dt
import json
import time
import urllib.error
import urllib.request
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from profile_config import (DEFAULT_PI_URL, GRIPPER_ID, GRIPPER_MAX_DEG,
                            PROFILE, RS_IDS, SERVO_IDS, PATH, EXAMPLE)


import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "vision"))



def fetch_state(base_url: str, timeout: float = 0.45) -> dict:
    url = base_url.rstrip("/") + "/api/state"
    req = urllib.request.Request(url, headers={"Cache-Control": "no-store"})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def parse_arm_state(state: dict) -> dict:
    connected = bool(state.get("connected", False))
    rs = state.get("rs02", [])
    servos = state.get("servos", [])
    return {
        "connected": connected,
        "can_state": state.get("can_state", "UNKNOWN"),
        "connection_message": state.get("connection_message"),
        "rs02_ids": [j.get("id", i) for i, j in enumerate(rs)],
        "rs02_actual_deg": [float(j["actual_deg"]) for j in rs],
        "rs02_target_deg": [float(j.get("target_deg", j["actual_deg"])) for j in rs],
        "servos_deg": {s["id"]: float(s["angle_deg"]) for s in servos},
    }


def resize_to_height(img: np.ndarray, height: int = 360) -> np.ndarray:
    h, w = img.shape[:2]
    if h == height:
        return img
    new_w = max(1, int(round(w * (height / float(h)))))
    return cv2.resize(img, (new_w, height), interpolation=cv2.INTER_AREA)


def open_kinect():
    try:
        from arm_vision.kinect import KinectSource
        return KinectSource(index=0)
    except Exception as exc:
        print(f"WARN: Kinect unavailable ({exc}). Continuing without Kinect.", flush=True)
        return None


def main() -> None:
    parser = argparse.ArgumentParser(description="Record a manual-jog trial episode.")
    parser.add_argument("--object", required=True, help="Object label (e.g. cube, tool)")
    parser.add_argument("--target", default="blue_tape_roll", help="Placement target label")
    parser.add_argument("--url", default=DEFAULT_PI_URL, help="Pi arm_jog base URL")
    parser.add_argument("--hz", type=float, default=10.0, help="Recording rate (Hz)")
    parser.add_argument("--logitech-index", type=int, default=0, help="OpenCV index for Logitech (-1 to disable)")
    parser.add_argument("--no-kinect", action="store_true", help="Disable Kinect capture")
    parser.add_argument("--out-dir", default="trials", help="Root folder for recorded trials")
    args = parser.parse_args()

    if not args.object or Path(args.object).name != args.object or args.object in (".", ".."):
        parser.error("Use a single folder name as the object label")
    cap = None
    if args.logitech_index >= 0:
        cap = cv2.VideoCapture(args.logitech_index)
        if not cap.isOpened():
            print(f"WARN: Logitech index {args.logitech_index} failed to open. Continuing without it.")
            cap = None
        else:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

    kinect = None if args.no_kinect else open_kinect()
    kinect_seq = 0

    win = "Trial Recorder | SPACE=Start  C=Checkpoint  G=Grasp  R=Release  S=Success  F=Fail  Q=Quit"
    cv2.namedWindow(win)

    recording = False
    trial_dir: Path | None = None
    states_fp = None
    meta: dict = {}
    sample_seq = 0
    t_start = 0.0
    period = 1.0 / max(args.hz, 1.0)
    next_sample = 0.0
    pending_event: str | None = None
    last_arm: dict | None = None
    last_err = ""

    def start_trial() -> None:
        nonlocal recording, trial_dir, states_fp, meta, sample_seq, t_start, next_sample
        stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
        trial_dir = Path(args.out_dir) / args.object / stamp
        (trial_dir / "logitech").mkdir(parents=True, exist_ok=False)
        (trial_dir / "kinect_rgb").mkdir(parents=True, exist_ok=True)
        (trial_dir / "kinect_depth").mkdir(parents=True, exist_ok=True)
        states_fp = open(trial_dir / "states.jsonl", "a", encoding="utf-8")
        t_start = time.monotonic()
        next_sample = t_start
        sample_seq = 0
        meta = {
            "object": args.object,
            "target": args.target,
            "pi_url": args.url,
            "target_hz": args.hz,
            "gripper_id": GRIPPER_ID, "gripper_max_deg": GRIPPER_MAX_DEG,
            "cameras": {"logitech_index": args.logitech_index if cap else None, "kinect": kinect is not None},
            "started_iso": dt.datetime.now(dt.timezone.utc).isoformat(),
            "outcome": "in_progress",
        }
        (trial_dir / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
        recording = True
        print(f"\n[REC START] {trial_dir}", flush=True)

    def finish_trial(outcome: str) -> None:
        nonlocal recording, states_fp, pending_event
        if not recording or trial_dir is None:
            return
        if states_fp is not None:
            states_fp.flush()
            states_fp.close()
            states_fp = None
        meta["outcome"] = outcome
        meta["ended_iso"] = dt.datetime.now(dt.timezone.utc).isoformat()
        meta["samples"] = sample_seq
        meta["duration_s"] = round(time.monotonic() - t_start, 3)
        (trial_dir / "meta.json").write_text(json.dumps(meta, indent=2), encoding="utf-8")
        recording = False
        pending_event = None
        print(f"[REC SAVED: {outcome.upper()}] {sample_seq} samples -> {trial_dir}", flush=True)

    print("Preview ready. Press SPACE to start recording; C/G/R to mark checkpoints; S/F to save.")
    try:
        while True:
            now = time.monotonic()
            logi_bgr = None
            if cap is not None:
                ok, frm = cap.read()
                if ok and frm is not None:
                    logi_bgr = frm

            k_rgb = None
            k_depth = None
            if kinect is not None:
                try:
                    kinect_seq += 1
                    kf = kinect.read(kinect_seq)
                    if kf is not None and kf.rgb is not None:
                        k_rgb = cv2.cvtColor(kf.rgb, cv2.COLOR_RGB2BGR)
                        k_depth = kf.depth_mm
                except Exception as exc:
                    print(f"WARN: Kinect frame error ({exc}); continuing.", flush=True)

            # Poll Pi + write sample on schedule (or immediately if hotkey event fired while recording)
            if (now >= next_sample) or (recording and pending_event is not None):
                next_sample = now + period
                try:
                    raw = fetch_state(args.url)
                    last_arm = parse_arm_state(raw)
                    if (last_arm["rs02_ids"] != RS_IDS or set(last_arm["servos_deg"]) != set(SERVO_IDS)
                            or any(j.get("error") for j in raw["rs02"] + raw["servos"])):
                        raise ValueError("Device mismatch or controller error")
                    last_err = ""
                except (urllib.error.URLError, TimeoutError, OSError, KeyError, ValueError) as exc:
                    last_arm = None
                    last_err = str(exc)

                if recording and states_fp is not None and last_arm is not None and last_arm["connected"] and trial_dir is not None:
                    sample_seq += 1
                    row = {
                        "seq": sample_seq,
                        "t_s": round(now - t_start, 4),
                        "wall_iso": dt.datetime.now(dt.timezone.utc).isoformat(),
                        "event": pending_event,
                        **last_arm,
                        "logitech_frame": None,
                        "kinect_frame": None,
                        "kinect_depth": None,
                    }
                    fname = f"{sample_seq:06d}"
                    if logi_bgr is not None:
                        rel = f"logitech/{fname}.jpg"
                        cv2.imwrite(str(trial_dir / rel), logi_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
                        row["logitech_frame"] = rel
                    if k_rgb is not None:
                        rel_rgb = f"kinect_rgb/{fname}.jpg"
                        cv2.imwrite(str(trial_dir / rel_rgb), k_rgb, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
                        row["kinect_frame"] = rel_rgb
                    if k_depth is not None:
                        rel_d = f"kinect_depth/{fname}.png"
                        cv2.imwrite(str(trial_dir / rel_d), np.asarray(k_depth, dtype=np.uint16))
                        row["kinect_depth"] = rel_d

                    states_fp.write(json.dumps(row) + "\n")
                    states_fp.flush()
                    if pending_event:
                        print(f"  [MARK: {pending_event}] seq={sample_seq} t={row['t_s']:.2f}s rs02={[round(x,2) for x in row['rs02_actual_deg']]}", flush=True)
                        pending_event = None

            # Build preview canvas
            panels = []
            if k_rgb is not None:
                p = resize_to_height(k_rgb, 360)
                cv2.putText(p, "Kinect RGB", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                panels.append(p)
            if logi_bgr is not None:
                p = resize_to_height(logi_bgr, 360)
                cv2.putText(p, "Logitech 3rd-Person", (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 0), 2)
                panels.append(p)
            canvas = np.hstack(panels) if panels else np.zeros((220, 760, 3), dtype=np.uint8)

            # Top status bar
            status = f"REC {sample_seq} ({now - t_start:.1f}s)" if recording else "STANDBY (SPACE to start)"
            color = (0, 0, 255) if recording else (0, 255, 0)
            cv2.rectangle(canvas, (0, canvas.shape[0] - 58), (canvas.shape[1], canvas.shape[0]), (20, 20, 20), -1)
            cv2.putText(canvas, f"{status} | obj={args.object} -> {args.target}",
                        (10, canvas.shape[0] - 34), cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
            if last_arm and last_arm["connected"]:
                rs = last_arm["rs02_actual_deg"]
                s4 = last_arm["servos_deg"].get(GRIPPER_ID)
                s4_txt = f"{s4:.1f}" if s4 is not None else "n/a"
                info = f"J={[round(x,1) for x in rs]}  S4={s4_txt}/{GRIPPER_MAX_DEG}  CAN={last_arm['can_state']}"
            elif last_arm:
                info = f"DISCONNECTED | CAN={last_arm['can_state']} | {last_arm.get('connection_message') or ''}"
            else:
                info = f"PI WARN: {last_err}"
            cv2.putText(canvas, info, (10, canvas.shape[0] - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (235, 235, 235), 1)

            cv2.imshow(win, canvas)
            key = cv2.waitKey(1) & 0xFF
            if ord('A') <= key <= ord('Z'):
                key += 32
            if key == ord("q"):
                finish_trial("aborted")
                break
            elif key == ord(" ") and not recording:
                start_trial()
            elif recording and key == ord("c"):
                pending_event = "checkpoint"
            elif recording and key == ord("g"):
                pending_event = "grasp"
            elif recording and key == ord("r"):
                pending_event = "release"
            elif recording and key == ord("s"):
                finish_trial("success")
            elif recording and key == ord("f"):
                finish_trial("fail")
    finally:
        if recording:
            finish_trial("aborted")
        if cap is not None:
            cap.release()
        if kinect is not None:
            kinect.close()
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
