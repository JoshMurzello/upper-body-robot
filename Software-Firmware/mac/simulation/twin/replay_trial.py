from __future__ import annotations

"""Pre-flight check (MuJoCo Twin) and smoothly replay trajectory_smooth.json on Pi :8000."""
import argparse
import http.client
import json
import math
import time
import urllib.parse
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from profile_config import (DEFAULT_PI_URL, GRIPPER_ID, GRIPPER_MAX_DEG,
                            PROFILE, RS_IDS, SERVO_IDS, PATH, EXAMPLE)


import numpy as np

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import twin as twin_mod  # noqa: E402



class PiClient:
    """Keep-alive HTTP client for ~/arm_jog/app.py (:8000)."""

    def __init__(self, base_url: str, timeout: float = 2.5) -> None:
        parsed = urllib.parse.urlparse(base_url)
        if parsed.scheme not in ("http", "https") or not parsed.hostname:
            raise ValueError(f"Invalid Pi URL: {base_url}")
        self.scheme = parsed.scheme
        self.host = parsed.hostname
        self.port = parsed.port or (443 if parsed.scheme == "https" else 80)
        self.timeout = timeout
        self.conn: http.client.HTTPConnection | None = None

    def _connect(self) -> http.client.HTTPConnection:
        if self.conn is None:
            cls = http.client.HTTPSConnection if self.scheme == "https" else http.client.HTTPConnection
            self.conn = cls(self.host, self.port, timeout=self.timeout)
        return self.conn

    def close(self) -> None:
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass
            self.conn = None

    def _request(self, method: str, path: str, body: dict | None = None) -> dict:
        payload = json.dumps(body).encode("utf-8") if body is not None else None
        headers = {"Cache-Control": "no-store", "Connection": "keep-alive"}
        if payload is not None:
            headers["Content-Type"] = "application/json"
            headers["Content-Length"] = str(len(payload))
        last_exc: Exception | None = None
        attempts = 3 if method == "GET" else 1
        for attempt in range(attempts):
            try:
                conn = self._connect()
                conn.request(method, path, body=payload, headers=headers)
                resp = conn.getresponse()
                raw = resp.read().decode("utf-8", "ignore")
                data = json.loads(raw)
                if (not isinstance(data, dict) or not 200 <= resp.status < 300
                        or data.get("ok") is False or (method != "GET" and data.get("ok") is not True)):
                    raise RuntimeError(f"{method} {path} failed ({resp.status}): {data}")
                return data
            except (OSError, http.client.HTTPException) as exc:
                last_exc = exc
                self.close()
                if attempt + 1 < attempts:
                    time.sleep(0.15 * 2**attempt)
        raise RuntimeError(f"{method} {path} connection failed: {last_exc}")

    def get_state(self) -> dict:
        return self._request("GET", "/api/state")

    def set_rs02_target(self, jid: str | int, deg: float) -> None:
        enc = urllib.parse.quote(str(jid), safe="")
        self._request("POST", f"/api/rs02/{enc}/target", {"deg": round(float(deg), 2)})

    def set_servo_target(self, sid: str, deg: float) -> None:
        enc = urllib.parse.quote(str(sid), safe="")
        self._request("POST", f"/api/servo/{enc}/target", {"deg": round(float(deg), 2)})


def clamp_servo(sid: str, deg: float) -> float:
    return max(0.0, min(GRIPPER_MAX_DEG, deg)) if sid == GRIPPER_ID else deg


def check_clearance(tw: twin_mod.Twin, rs_seq: np.ndarray, t_seq: np.ndarray, label: str) -> tuple[float, float]:
    """Return worst (s0_min_mm, s1_min_mm) across all Twin registration BIASES."""
    biases = getattr(twin_mod, "BIASES", [0])
    nom_s0, nom_s1 = float("inf"), float("inf")
    worst_s0 = (float("inf"), 0.0, 0, [])
    worst_s1 = (float("inf"), 0.0, 0, [])
    for idx in range(len(rs_seq)):
        a = [float(x) for x in rs_seq[idx]]
        t_cur = float(t_seq[idx])
        for bi, bias in enumerate(biases):
            if bi == 0:
                tw.set_pose(a)
            else:
                tw.set_pose(a, bias)
            if tw.domain():
                raise SystemExit(f"ABORT: model outside joint range at {t_cur:.3f}s, bias {bi}")
            g0 = float(tw.nearest(tw.pairs[0])[0])
            g1 = float(tw.nearest(tw.pairs[1])[0])
            if not math.isfinite(g0) or not math.isfinite(g1):
                raise SystemExit("ABORT: invalid shelf distance")
            if bi == 0:
                nom_s0 = min(nom_s0, g0)
                nom_s1 = min(nom_s1, g1)
            if g0 < worst_s0[0]:
                worst_s0 = (g0, t_cur, bi, [round(x, 1) for x in a])
            if g1 < worst_s1[0]:
                worst_s1 = (g1, t_cur, bi, [round(x, 1) for x in a])
    print(f"[Twin {label}] nominal(b#0): s0>={nom_s0:.2f} mm, s1>={nom_s1:.2f} mm")
    print(
        f"[Twin {label}] worst(all BIASES): "
        f"s0>={worst_s0[0]:.2f} mm @t={worst_s0[1]:.1f}s (b#{worst_s0[2]} {worst_s0[3]}), "
        f"s1>={worst_s1[0]:.2f} mm @t={worst_s1[1]:.1f}s (b#{worst_s1[2]} {worst_s1[3]})"
    )
    return worst_s0[0], worst_s1[0]


def check_deadline(deadline: float) -> None:
    if time.monotonic() >= deadline:
        raise SystemExit("ABORT: command stream fell behind. Check hardware state.")


def send_pose(
    client: PiClient,
    rs_ids: list,
    rs_vals: np.ndarray,
    sv_ids: list[str],
    sv_vals: np.ndarray,
    last_rs: np.ndarray | None,
    last_sv: np.ndarray | None,
    deadband: float,
    deadline: float,
) -> tuple[np.ndarray, np.ndarray]:
    sent_rs = rs_vals.copy() if last_rs is None else last_rs.copy()
    sent_sv = sv_vals.copy() if last_sv is None else last_sv.copy()
    for i, jid in enumerate(rs_ids):
        if last_rs is None or abs(float(rs_vals[i]) - float(last_rs[i])) >= deadband:
            check_deadline(deadline)
            client.set_rs02_target(jid, float(rs_vals[i]))
            sent_rs[i] = float(rs_vals[i])
    for j, sid in enumerate(sv_ids):
        val = clamp_servo(sid, float(sv_vals[j]))
        if last_sv is None or abs(val - float(last_sv[j])) >= deadband:
            check_deadline(deadline)
            client.set_servo_target(sid, val)
            sent_sv[j] = val
    check_deadline(deadline)
    return sent_rs, sent_sv


def main() -> None:
    parser = argparse.ArgumentParser(description="Screen shelf distances or explicitly stream a reviewed local trial.")
    parser.add_argument("trajectory", help="Path to trajectory_smooth.json (or trial directory)")
    parser.add_argument("--url", default=DEFAULT_PI_URL, help="Pi arm_jog base URL")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--execute", action="store_true", help="Stream to an already enabled controller")
    mode.add_argument("--dry-run", action="store_true", help="Offline checks only (default)")
    parser.add_argument("--check-start", action="store_true", help="Also read state and check the ramp")
    parser.add_argument("--timeout", type=float, default=2.5, help="HTTP socket timeout, seconds")
    parser.add_argument("--speed", type=float, default=1.0, help="Playback speed multiplier (e.g. 0.75 slower, 1.5 faster)")
    parser.add_argument("--hz", type=float, default=12.0, help="Command streaming rate (Hz)")
    parser.add_argument("--ramp-s", type=float, default=3.0, help="Soft start ramp duration to frame 0 (s)")
    parser.add_argument("--deadband-deg", type=float, default=0.05, help="Skip POSTs smaller than this delta (deg)")
    parser.add_argument("--min-clearance-mm", type=float, default=15.0, help="Abort if worst Twin shelf gap falls below this")
    parser.add_argument("--max-lag-s", type=float, default=0.4, help="Stop sending new targets if playback falls behind (s)")
    args = parser.parse_args()

    for value in (args.speed,args.ramp_s,args.hz,args.timeout,args.min_clearance_mm,args.max_lag_s):
        if not math.isfinite(value) or value <= 0:
            parser.error("Times, rates and clearance must be finite and positive")
    if not math.isfinite(args.deadband_deg) or args.deadband_deg < 0:
        parser.error("Invalid deadband")

    path = Path(args.trajectory)
    if path.is_dir():
        path = path / "trajectory_smooth.json"
    if not path.exists():
        raise SystemExit(f"Trajectory not found: {path}")

    data = json.loads(path.read_text(encoding="utf-8"))
    frames = data["frames"]
    if len(frames) < 2:
        raise SystemExit("Trajectory needs at least 2 frames.")

    t_arr = np.array([float(f["t_s"]) for f in frames], dtype=float)
    t_arr -= t_arr[0]
    rs_arr = np.array([f["rs02_deg"] for f in frames], dtype=float)
    traj_rs_ids = data["rs02_ids"]
    traj_sv_ids = data["servo_ids"]
    if traj_rs_ids != RS_IDS or traj_sv_ids != SERVO_IDS:
        raise SystemExit("ABORT: trajectory IDs or order mismatch")
    if any(set(row["servos_deg"]) != set(SERVO_IDS) for row in frames):
        raise SystemExit("ABORT: missing or extra servo values")
    sv_arr = np.array([[f["servos_deg"][sid] for sid in SERVO_IDS] for f in frames], dtype=float)
    if not np.isfinite(t_arr).all() or not np.all(np.diff(t_arr)>0) or rs_arr.shape != (len(frames),3):
        raise SystemExit("ABORT: malformed trajectory or non-increasing time")
    for col, device in zip(np.column_stack((rs_arr,sv_arr)).T, PROFILE["rs02_joints"] + PROFILE["servos"]):
        if not np.isfinite(col).all() or col.min()<device["min_deg"] or col.max()>device["max_deg"]:
            raise SystemExit(f'ABORT: invalid or out-of-profile angles for {device["id"]}')

    play_dur = float(t_arr[-1]) / args.speed
    print(f"Loaded {path} | {len(frames)} frames | base={t_arr[-1]:.2f}s | @{args.speed:.2f}x -> {play_dur:.2f}s")
    if GRIPPER_ID in traj_sv_ids:
        gc = traj_sv_ids.index(GRIPPER_ID)
        print(f"Gripper {GRIPPER_ID}: [{sv_arr[:, gc].min():.1f}, {sv_arr[:, gc].max():.1f}] deg (ceiling {GRIPPER_MAX_DEG})")

    # 1. Full-resolution MuJoCo shelf-clearance check across all frames
    tw = twin_mod.Twin()
    s0_min, s1_min = check_clearance(tw, rs_arr, t_arr, f"trajectory ({len(frames)} frames)")
    if min(s0_min, s1_min) < args.min_clearance_mm:
        raise SystemExit(
            f"ABORT: Worst shelf clearance {min(s0_min, s1_min):.2f} mm is below "
            f"--min-clearance-mm {args.min_clearance_mm:.2f} mm."
        )

    if not (args.execute or args.check_start):
        print("DRY-RUN PASSED for sampled shelves only. No network or start ramp.")
        return

    client = PiClient(args.url, args.timeout)
    try:
        state = client.get_state()
        if (state.get("connected") is not True or
                (state.get("sim") is True and state.get("can_state") != "SIM") or
                (state.get("sim") is not True and
                 (state.get("sim") is not False or state.get("can_state") not in ("UP","ERROR-ACTIVE")))):
            raise SystemExit("ABORT: controller unavailable or CAN fault")
        rs_live, sv_live = state["rs02"], state["servos"]
        live_rs_ids = [j["id"] for j in rs_live]
        use_sv_ids = [s["id"] for s in sv_live]
        if live_rs_ids != RS_IDS or use_sv_ids != SERVO_IDS:
            raise SystemExit("ABORT: controller ID order differs")
        for expected, live in zip(PROFILE["rs02_joints"]+PROFILE["servos"], rs_live+sv_live):
            if live.get("error") or any(live.get(k) != v for k,v in expected.items() if k!="label"):
                raise SystemExit(f'ABORT: controller profile mismatch or fault for {expected["id"]}')
        live_rs_pos = np.array([j["actual_deg"] for j in rs_live], dtype=float)
        live_sv_pos = np.array([s["angle_deg"] for s in sv_live], dtype=float)
        use_sv_arr = sv_arr
        for x,d in zip(np.r_[live_rs_pos,live_sv_pos],rs_live+sv_live):
            if not d["min_deg"] <= x <= d["max_deg"]:
                raise SystemExit("ABORT: invalid reported pose")
        u = np.linspace(0,1,21)[:,None]
        ramp_rs = live_rs_pos + u*(rs_arr[0]-live_rs_pos)
        gaps = check_clearance(tw,ramp_rs,np.linspace(0,args.ramp_s,21),"start ramp")
        if min(gaps)<args.min_clearance_mm:
            raise SystemExit("ABORT: start ramp failed clearance")
        if not args.execute:
            print("DRY-RUN PASSED with start ramp. State read only.")
            return
        if state.get("sim") is not True:
            if (PATH.resolve()==EXAMPLE.resolve() or PROFILE.get("calibration_reviewed") is not True
                    or twin_mod.CONFIG.get("registration_reviewed") is not True
                    or [j["can_id"] for j in rs_live] != twin_mod.CONFIG["can_ids"]):
                raise SystemExit("ABORT: live replay needs reviewed local configuration and registration")
            if "sample_data" in path.resolve().parts or data.get("example_only"):
                raise SystemExit("ABORT: bundled examples are for offline study only")
            if any(s.get("released",True) for s in sv_live):
                raise SystemExit("ABORT: released servo position unknown")
        if not all(j.get("enabled") is True for j in rs_live):
            raise SystemExit("ABORT: disabled joints. Replay never auto-enables.")

        print("Starting in 3 seconds. Interrupt stops new targets only.")
        for n in (3,2,1):
            print(n,flush=True)
            time.sleep(1)
        verify = client.get_state()
        if (not verify.get("connected") or verify.get("sim") != state.get("sim")
                or verify.get("can_state") != state["can_state"]
                or [j["id"] for j in verify["rs02"]] != RS_IDS
                or any(j.get("error") or j.get("enabled") is not True
                       or any(j.get(k) != v for k,v in expected.items() if k != "label")
                       for j,expected in zip(verify["rs02"], PROFILE["rs02_joints"]))
                or verify["servos"] != sv_live):
            raise SystemExit("ABORT: state changed during countdown")
        live_rs_pos = np.array([j["actual_deg"] for j in verify["rs02"]],dtype=float)
        for x, device in zip(live_rs_pos, PROFILE["rs02_joints"]):
            if not device["min_deg"] <= x <= device["max_deg"]:
                raise SystemExit("ABORT: invalid final pose")
        if min(check_clearance(tw,live_rs_pos + u*(rs_arr[0]-live_rs_pos),
                               np.linspace(0,args.ramp_s,21),"final ramp")) < args.min_clearance_mm:
            raise SystemExit("ABORT: final ramp failed clearance")

        period = 1.0 / args.hz
        last_rs: np.ndarray | None = None
        last_sv: np.ndarray | None = None

        # Soft ramp to frame 0
        print(f"Ramping to start pose over {args.ramp_s:.1f}s...", flush=True)
        t_ramp0 = prev_ramp = time.monotonic()
        while True:
            now = time.monotonic()
            if now - prev_ramp > args.max_lag_s:
                raise SystemExit("ABORT: ramp fell behind. Check hardware state.")
            prev_ramp = now
            elapsed = now - t_ramp0
            alpha = min(1.0, elapsed / max(args.ramp_s, 0.2))
            # Smoothstep easing
            s = alpha * alpha * (3.0 - 2.0 * alpha)
            cur_rs = live_rs_pos + s * (rs_arr[0] - live_rs_pos)
            cur_sv = live_sv_pos + s * (use_sv_arr[0] - live_sv_pos)
            last_rs, last_sv = send_pose(client, live_rs_ids, cur_rs, use_sv_ids, cur_sv, last_rs, last_sv, args.deadband_deg, now + args.max_lag_s)
            if alpha >= 1.0:
                break
            rem = period - ((time.monotonic() - t_ramp0) % period)
            time.sleep(max(0.005, min(period, rem)))

        # Main trajectory stream (rate-limited virtual clock prevents jumps after Wi-Fi hiccups)
        print(f"Playing trajectory ({play_dur:.2f}s @ {args.speed:.2f}x)...", flush=True)
        t_prev = time.monotonic()
        t_virt = 0.0
        total_base = float(t_arr[-1])
        next_log = 5.0
        while t_virt < total_base:
            t_now = time.monotonic()
            if t_now - t_prev > args.max_lag_s:
                raise SystemExit("ABORT: playback fell behind. Check hardware state.")
            dt = t_now - t_prev
            t_prev = t_now
            t_virt = min(total_base, t_virt + dt * args.speed)

            cur_rs = np.array([np.interp(t_virt, t_arr, rs_arr[:, d]) for d in range(3)], dtype=float)
            cur_sv = np.array([np.interp(t_virt, t_arr, use_sv_arr[:, j]) for j in range(len(use_sv_ids))], dtype=float)
            last_rs, last_sv = send_pose(client, live_rs_ids, cur_rs, use_sv_ids, cur_sv, last_rs, last_sv, args.deadband_deg, t_now + args.max_lag_s)

            if t_virt >= next_log or t_virt >= total_base:
                pct = 100.0 * t_virt / max(total_base, 1e-6)
                grip = f" S4={cur_sv[use_sv_ids.index(GRIPPER_ID)]:.1f}°" if GRIPPER_ID in use_sv_ids else ""
                print(f"  {pct:5.1f}%  t={t_virt:5.1f}/{total_base:.1f}s  J={[round(float(x), 1) for x in cur_rs]}{grip}", flush=True)
                next_log += 5.0

            sleep_s = period - (time.monotonic() - t_now)
            if sleep_s > 0.002:
                time.sleep(sleep_s)

        print("Target stream complete. Check actual position and power independently.")
    except KeyboardInterrupt:
        print("\nInterrupted — stopped sending targets (outputs may remain powered). Verify the arm independently. Space requests RS02 disable only.")
    finally:
        client.close()


if __name__ == "__main__":
    main()
