from __future__ import annotations

"""Smooth a recorded manual-jog trial using RDP + checkpoint-locked Fritsch-Carlson PCHIP."""
import argparse
import json
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from profile_config import (DEFAULT_PI_URL, GRIPPER_ID, GRIPPER_MAX_DEG,
                            PROFILE, RS_IDS, SERVO_IDS, PATH, EXAMPLE)


import numpy as np



def rdp_indices(pts: np.ndarray, eps: float) -> list[int]:
    """Return sorted indices kept by iterative N-D Ramer-Douglas-Peucker simplification."""
    n = len(pts)
    if n <= 2:
        return list(range(n))
    keep = np.zeros(n, dtype=bool)
    keep[0] = keep[-1] = True
    stack = [(0, n - 1)]
    while stack:
        a, b = stack.pop()
        if b - a <= 1:
            continue
        seg = pts[b] - pts[a]
        seg_len_sq = float(np.dot(seg, seg))
        mid = pts[a + 1:b] - pts[a]
        if seg_len_sq == 0.0:
            dists = np.linalg.norm(mid, axis=1)
        else:
            t = np.clip(np.sum(mid * seg, axis=1) / seg_len_sq, 0.0, 1.0)
            dists = np.linalg.norm(mid - np.outer(t, seg), axis=1)
        rel = int(np.argmax(dists))
        if dists[rel] > eps:
            split = a + 1 + rel
            keep[split] = True
            stack.append((a, split))
            stack.append((split, b))
    return np.flatnonzero(keep).tolist()


def pchip_slopes(t: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Clamped Fritsch-Carlson monotone cubic Hermite derivatives (zero overshoot)."""
    k = len(t)
    m = np.zeros(k, dtype=float)
    if k <= 2:
        return m
    h = np.diff(t)
    delta = np.diff(y) / h
    for i in range(1, k - 1):
        d0, d1 = delta[i - 1], delta[i]
        if d0 * d1 <= 0.0:
            m[i] = 0.0
        else:
            w1 = 2.0 * h[i] + h[i - 1]
            w2 = h[i] + 2.0 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d0 + w2 / d1)
    return m


def eval_pchip_chain(t_pts: np.ndarray, Y: np.ndarray, t_eval: np.ndarray) -> np.ndarray:
    """Evaluate N-D clamped PCHIP spline at strictly bounded times t_eval."""
    k, dims = Y.shape
    if k == 1:
        return np.repeat(Y[:1], len(t_eval), axis=0)
    slopes = np.column_stack([pchip_slopes(t_pts, Y[:, d]) for d in range(dims)])
    out = np.empty((len(t_eval), dims), dtype=float)
    idx = np.clip(np.searchsorted(t_pts, t_eval, side="right") - 1, 0, k - 2)
    h = t_pts[idx + 1] - t_pts[idx]
    u = np.clip((t_eval - t_pts[idx]) / h, 0.0, 1.0)
    u2 = u * u
    u3 = u2 * u
    h00 = (2.0 * u3 - 3.0 * u2 + 1.0)[:, None]
    h10 = (u3 - 2.0 * u2 + u)[:, None]
    h01 = (-2.0 * u3 + 3.0 * u2)[:, None]
    h11 = (u3 - u2)[:, None]
    out[:] = (
        h00 * Y[idx]
        + h10 * h[:, None] * slopes[idx]
        + h01 * Y[idx + 1]
        + h11 * h[:, None] * slopes[idx + 1]
    )
    return out


def detect_gripper_bounds(g: np.ndarray, step_thresh: float = 0.8, min_total: float = 3.0) -> list[int]:
    """Find start/end indices of real gripper open/close intervals."""
    if len(g) < 2:
        return []
    active = np.abs(np.diff(g)) >= step_thresh
    # Bridge tiny <= 3-sample pauses inside a continuous squeeze/open
    idxs = np.flatnonzero(active)
    if len(idxs) == 0:
        return []
    bounds = []
    start = int(idxs[0])
    end = int(idxs[0]) + 1
    for i in idxs[1:]:
        i = int(i)
        if i <= end + 3:
            end = i + 1
        else:
            if abs(g[end] - g[start]) >= min_total:
                bounds.extend([start, end])
            start = i
            end = i + 1
    if abs(g[end] - g[start]) >= min_total:
        bounds.extend([start, end])
    return bounds


def count_reversals(arr: np.ndarray, deadband: float = 0.2) -> int:
    """Count direction flips (proxy for manual jog choppiness)."""
    diffs = np.diff(arr, axis=0)
    total = 0
    for d in range(diffs.shape[1]):
        col = diffs[:, d]
        nz = col[np.abs(col) > deadband]
        if len(nz) >= 2:
            total += int(np.sum(np.sign(nz[1:]) != np.sign(nz[:-1])))
    return total


def max_poly_deviation(raw: np.ndarray, kept: np.ndarray) -> float:
    """Max Euclidean distance in RS02 deg from any raw sample to the kept polyline."""
    worst = 0.0
    # Vectorized exact distance to polyline segments
    segs = kept[1:] - kept[:-1]
    lens_sq = np.sum(segs * segs, axis=1)
    for p in raw:
        best = float("inf")
        for i in range(len(segs)):
            if lens_sq[i] == 0.0:
                dist = float(np.linalg.norm(p - kept[i]))
            else:
                t = float(np.clip(np.dot(p - kept[i], segs[i]) / lens_sq[i], 0.0, 1.0))
                dist = float(np.linalg.norm(p - (kept[i] + t * segs[i])))
            if dist < best:
                best = dist
        if best > worst:
            worst = best
    return worst


def main() -> None:
    parser = argparse.ArgumentParser(description="Smooth a recorded trial into trajectory_smooth.json")
    parser.add_argument("trial_dir", help="Path to recorded trial directory")
    parser.add_argument("--epsilon-deg", type=float, default=2.0, help="RDP tolerance for RS02 joints (deg)")
    parser.add_argument("--servo-eps-deg", type=float, default=4.0, help="RDP tolerance for non-gripper servos (deg)")
    parser.add_argument("--max-speed-deg-s", type=float, default=25.0, help="Target peak RS02 speed (deg/s)")
    parser.add_argument("--max-gripper-deg-s", type=float, default=60.0, help="Target peak gripper speed (deg/s)")
    parser.add_argument("--dwell-s", type=float, default=0.4, help="Hold time at grasp/release checkpoints (s)")
    parser.add_argument("--sample-hz", type=float, default=20.0, help="Resampled output frequency (Hz)")
    parser.add_argument("--min-segment-s", type=float, default=0.15, help="Minimum duration per waypoint step (s)")
    args = parser.parse_args()

    if not np.isfinite(args.dwell_s) or args.dwell_s < 0:
        raise SystemExit("Dwell must be finite and nonnegative")
    tdir = Path(args.trial_dir)
    rows = [json.loads(line) for line in (tdir / "states.jsonl").read_text(encoding="utf-8").splitlines() if line.strip()]
    rows = [r for r in rows if r.get("connected") and len(r.get("rs02_actual_deg", [])) == 3]
    if len(rows) < 3:
        raise SystemExit(f"Need at least 3 valid connected samples, found {len(rows)}.")

    if any(r.get("rs02_ids") != RS_IDS or set(r.get("servos_deg", {})) != set(SERVO_IDS) for r in rows):
        raise SystemExit("Changed or missing joint IDs in recorded states")
    if any(not np.isfinite(x) or x <= 0 for x in (args.sample_hz, args.max_speed_deg_s,
            args.max_gripper_deg_s, args.min_segment_s, args.epsilon_deg, args.servo_eps_deg)):
        raise SystemExit("Rates, tolerances and segment duration must be finite and positive")
    t_raw = np.array([float(r["t_s"]) for r in rows], dtype=float)
    t_raw -= t_raw[0]
    rs02 = np.array([r["rs02_actual_deg"] for r in rows], dtype=float)
    servo_ids = SERVO_IDS
    servos = np.array([[float(r.get("servos_deg", {}).get(sid, 0.0)) for sid in servo_ids] for r in rows], dtype=float)
    if not np.isfinite(t_raw).all() or not (np.diff(t_raw)>0).all() or not np.isfinite(rs02).all() or not np.isfinite(servos).all():
        raise SystemExit("Invalid times or positions")
    grip_col = servo_ids.index(GRIPPER_ID) if GRIPPER_ID in servo_ids else None
    non_grip_cols = [i for i in range(len(servo_ids)) if i != grip_col]

    # Identify mandatory anchors and full-stop anchors
    n = len(rows)
    anchors = {0, n - 1}
    stop_indices = {0, n - 1}
    dwell_indices: set[int] = set()
    event_map: dict[int, str] = {}

    for i, r in enumerate(rows):
        ev = r.get("event")
        if ev in ("checkpoint", "grasp", "release"):
            anchors.add(i)
            event_map[i] = ev
            if ev in ("grasp", "release"):
                stop_indices.add(i)
                dwell_indices.add(i)

    if grip_col is not None:
        for bi in detect_gripper_bounds(servos[:, grip_col]):
            anchors.add(bi)
            stop_indices.add(bi)

    # Simplify each span between mandatory anchors via RDP (keeps clearance arcs tight)
    anchor_list = sorted(anchors)
    kept_indices: list[int] = []
    for a, b in zip(anchor_list[:-1], anchor_list[1:]):
        span_rs = rs02[a:b + 1]
        if non_grip_cols:
            scaled_servos = servos[a:b + 1, non_grip_cols] * (args.epsilon_deg / max(args.servo_eps_deg, 1e-3))
            span_pts = np.hstack([span_rs, scaled_servos])
        else:
            span_pts = span_rs
        local_keep = rdp_indices(span_pts, args.epsilon_deg)
        for lk in local_keep:
            gi = a + lk
            if not kept_indices or kept_indices[-1] != gi:
                kept_indices.append(gi)

    # Build timed waypoint table (1.5x factor keeps PCHIP peak velocity near --max-speed-deg-s)
    Y_full = np.hstack([rs02, servos]) if len(servo_ids) else rs02
    wp_times: list[float] = [0.0]
    wp_vals: list[np.ndarray] = [Y_full[kept_indices[0]].copy()]
    wp_events: list[str | None] = [event_map.get(kept_indices[0])]
    wp_is_stop: list[bool] = [True]

    for prev_idx, cur_idx in zip(kept_indices[:-1], kept_indices[1:]):
        rs_delta = float(np.max(np.abs(rs02[cur_idx] - rs02[prev_idx])))
        other_delta = float(np.max(np.abs(servos[cur_idx, non_grip_cols] - servos[prev_idx, non_grip_cols]))) if non_grip_cols else 0.0
        grip_delta = float(abs(servos[cur_idx, grip_col] - servos[prev_idx, grip_col])) if grip_col is not None else 0.0
        dt_step = max(
            args.min_segment_s,
            1.5 * rs_delta / max(args.max_speed_deg_s, 1.0),
            1.5 * other_delta / max(args.max_speed_deg_s * 1.5, 1.0),
            1.5 * grip_delta / max(args.max_gripper_deg_s, 1.0),
        )
        t_cur = wp_times[-1] + dt_step
        wp_times.append(t_cur)
        wp_vals.append(Y_full[cur_idx].copy())
        wp_events.append(event_map.get(cur_idx))
        wp_is_stop.append(cur_idx in stop_indices)

        if cur_idx in dwell_indices and args.dwell_s > 0.0:
            wp_times.append(t_cur + args.dwell_s)
            wp_vals.append(Y_full[cur_idx].copy())
            wp_events.append(f"{event_map.get(cur_idx)}_hold")
            wp_is_stop.append(True)

    # Evaluate clamped PCHIP independently across sub-chains split at stop anchors
    dt_out = 1.0 / max(args.sample_hz, 2.0)
    t_out_list: list[np.ndarray] = []
    Y_out_list: list[np.ndarray] = []

    stop_pos = [i for i, flag in enumerate(wp_is_stop) if flag]
    for si, sj in zip(stop_pos[:-1], stop_pos[1:]):
        t_sub = np.array(wp_times[si:sj + 1], dtype=float)
        Y_sub = np.vstack(wp_vals[si:sj + 1])
        t0, t1 = float(t_sub[0]), float(t_sub[-1])
        n_steps = max(2, int(np.ceil((t1 - t0) / dt_out)) + 1)
        t_eval = np.linspace(t0, t1, n_steps)
        Y_eval = eval_pchip_chain(t_sub, Y_sub, t_eval)
        if t_out_list:
            t_eval = t_eval[1:]
            Y_eval = Y_eval[1:]
        t_out_list.append(t_eval)
        Y_out_list.append(Y_eval)

    t_out = np.concatenate(t_out_list)
    Y_out = np.vstack(Y_out_list)
    rs_out = Y_out[:, :3]
    sv_out = Y_out[:, 3:] if len(servo_ids) else np.zeros((len(t_out), 0))
    if grip_col is not None:
        sv_out[:, grip_col] = np.clip(sv_out[:, grip_col], 0.0, GRIPPER_MAX_DEG)

    # Diagnostics
    raw_dur = float(t_raw[-1])
    sm_dur = float(t_out[-1])
    raw_vel = np.diff(rs02, axis=0) / np.maximum(np.diff(t_raw)[:, None], 1e-4)
    sm_vel = np.diff(rs_out, axis=0) / np.maximum(np.diff(t_out)[:, None], 1e-4)
    dev_deg = max_poly_deviation(rs02, rs02[kept_indices])

    args.trial_dir = tdir.name
    out = {
        "source_trial": tdir.name,
        "rs02_ids": rows[0].get("rs02_ids", [0, 1, 2]),
        "servo_ids": servo_ids,
        "params": vars(args),
        "stats": {
            "raw_samples": n,
            "kept_waypoints": len(wp_times),
            "smooth_frames": len(t_out),
            "raw_duration_s": round(raw_dur, 2),
            "smooth_duration_s": round(sm_dur, 2),
            "max_rs02_deviation_deg": round(dev_deg, 2),
            "raw_peak_speed_deg_s": round(float(np.max(np.abs(raw_vel))), 1),
            "smooth_peak_speed_deg_s": round(float(np.max(np.abs(sm_vel))), 1),
            "raw_reversals": count_reversals(rs02),
            "smooth_reversals": count_reversals(rs_out),
        },
        "waypoints": [
            {
                "t_s": round(float(t), 4),
                "rs02_deg": [round(float(x), 3) for x in y[:3]],
                "servos_deg": {sid: round(float(y[3 + j]), 3) for j, sid in enumerate(servo_ids)},
                "event": ev,
                "stop": bool(st),
            }
            for t, y, ev, st in zip(wp_times, wp_vals, wp_events, wp_is_stop)
        ],
        "frames": [
            {
                "t_s": round(float(t), 4),
                "rs02_deg": [round(float(x), 3) for x in rs_out[i]],
                "servos_deg": {sid: round(float(sv_out[i, j]), 3) for j, sid in enumerate(servo_ids)},
            }
            for i, t in enumerate(t_out)
        ],
    }

    out_path = tdir / "trajectory_smooth.json"
    out_path.write_text(json.dumps(out, indent=2), encoding="utf-8")

    st = out["stats"]
    print(f"Saved {out_path}")
    print(f"  Samples: {st['raw_samples']} raw -> {st['kept_waypoints']} waypoints -> {st['smooth_frames']} smooth frames")
    print(f"  Duration: {st['raw_duration_s']}s raw -> {st['smooth_duration_s']}s smooth")
    print(f"  Max RS02 deviation from jog path: {st['max_rs02_deviation_deg']} deg")
    print(f"  Peak RS02 speed: {st['raw_peak_speed_deg_s']} -> {st['smooth_peak_speed_deg_s']} deg/s")
    print(f"  Direction reversals: {st['raw_reversals']} -> {st['smooth_reversals']}")


if __name__ == "__main__":
    main()
