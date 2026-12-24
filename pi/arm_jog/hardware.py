import json
import math
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

BASE_DIR = Path(__file__).resolve().parent
CONFIG_PATH = BASE_DIR / "config.json"
POSES_PATH = BASE_DIR / "poses.json"


def load_json(path: Path, default: Any) -> Any:
    if not path.exists():
        return default
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def save_json(path: Path, data: Any) -> None:
    tmp = path.with_suffix(".tmp")
    with tmp.open("w", encoding="utf-8") as f:
        json.dump(data, f, indent=2)
    tmp.replace(path)


def clamp(val: float, lo: float, hi: float) -> float:
    if not math.isfinite(float(val)):
        raise ValueError("Non-finite target")
    return max(lo, min(hi, float(val)))


def _comm_int(val: Any) -> int:
    return int(val.value) if hasattr(val, "value") else int(val)


class ArmController:
    """Thread-safe controller for 3x RobStride RS02 + 4x PWM servos (real or --sim)."""

    CAN_REPLY_TIMEOUT_S = 0.15

    def __init__(self, sim: bool = True) -> None:
        self.sim = sim
        self.config_path = BASE_DIR / "config.sim.json" if sim else CONFIG_PATH
        self.poses_path = BASE_DIR / "poses.sim.json" if sim else POSES_PATH
        self.cfg = self._load_config()
        self.poses: Dict[str, Any] = load_json(self.poses_path, {})
        self._lock = threading.RLock()
        self._stop_evt = threading.Event()

        self.rs_cfg: Dict[str, Dict[str, Any]] = {
            j["id"]: j for j in self.cfg["rs02_joints"]
        }
        self.sv_cfg: Dict[str, Dict[str, Any]] = {
            s["id"]: s for s in self.cfg["servos"]
        }

        self.rs_state: Dict[str, Dict[str, Any]] = {
            jid: {
                "enabled": False,
                "actual_deg": j["home_deg"],
                "actual_raw_rad": j["zero_offset_rad"],
                "target_deg": j["home_deg"],
                "error": None,
                "last_seen": None,
            }
            for jid, j in self.rs_cfg.items()
        }
        self.sv_state: Dict[str, Dict[str, Any]] = {
            sid: {
                "angle_deg": s["home_deg"],
                "released": True,
                "error": None,
            }
            for sid, s in self.sv_cfg.items()
        }

        self._bus = None
        self._param_type = None
        self._comm_read: Optional[int] = None
        self._comm_status: Tuple[int, ...] = ()
        self._rx_expect: Optional[Tuple[set, Optional[int], float]] = None
        self._servo_kit = None
        self._gpio_servos: Dict[str, Any] = {}

        self.connected: bool = False
        self.connection_message: str = "Initializing..."
        self._can_state: str = "SIM" if self.sim else "UNKNOWN"
        self._last_can_check: float = 0.0

        if self.sim:
            self.connected = True
            self.connection_message = "Simulation active."
        else:
            res = self.reconnect_hardware()
            if not res.get("ok"):
                print(f"STARTUP WARNING: {res.get('error', self.connection_message)}")

        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    # ---------- CAN helpers ----------

    def _query_can_state(self) -> str:
        ch = self.cfg.get("can_channel", "can0")
        try:
            proc = subprocess.run(
                ["ip", "-details", "link", "show", ch],
                capture_output=True,
                text=True,
                timeout=1.5,
            )
            out = (proc.stdout or "") + (proc.stderr or "")
            if proc.returncode != 0:
                return "MISSING"
            for tok in ("BUS-OFF", "ERROR-PASSIVE", "ERROR-WARNING", "ERROR-ACTIVE", "STOPPED"):
                if tok in out:
                    return tok
            if "state UP" in out or "<NOARP,UP" in out:
                return "UP"
            if "state DOWN" in out:
                return "DOWN"
            return "UNKNOWN"
        except Exception:
            return "UNKNOWN"

    def _check_can(self) -> str:
        state = self._query_can_state()
        self._can_state = state
        self._last_can_check = time.monotonic()
        return state

    def _drain_rx_locked(self, max_frames: int = 256) -> int:
        if self._bus is None:
            return 0
        ch = getattr(self._bus, "channel_handler", None)
        if ch is None:
            return 0
        drained = 0
        while drained < max_frames:
            try:
                msg = ch.recv(timeout=0.0)
            except Exception:
                break
            if msg is None:
                break
            drained += 1
        return drained

    def _install_filtered_receive(self, bus: Any, comm_type_cls: Any) -> None:
        self._comm_read = _comm_int(comm_type_cls.READ_PARAMETER)
        self._comm_status = (
            _comm_int(comm_type_cls.OPERATION_STATUS),
            _comm_int(comm_type_cls.FAULT_REPORT),
        )
        orig_receive = bus.receive

        def _filtered_receive(timeout: Optional[float] = None):
            expect = self._rx_expect
            if expect is None:
                return orig_receive(timeout=timeout)
            allowed_comms, expected_dev_id, default_timeout = expect
            wait_s = default_timeout if timeout is None else float(timeout)
            deadline = time.monotonic() + wait_s
            skipped: List[str] = []
            ch = bus.channel_handler
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                frame = ch.recv(timeout=remaining)
                if frame is None:
                    break
                if not getattr(frame, "is_extended_id", False):
                    continue
                comm = (frame.arbitration_id >> 24) & 0x1F
                extra_data = (frame.arbitration_id >> 8) & 0xFFFF
                host_id = frame.arbitration_id & 0xFF
                src_dev_id = extra_data & 0xFF
                if comm in allowed_comms and (
                    expected_dev_id is None or src_dev_id == expected_dev_id
                ):
                    return comm, extra_data, host_id, frame.data
                if len(skipped) < 5:
                    skipped.append(f"comm={comm}/dev={src_dev_id}/host={host_id}")
            detail = f" (skipped: {', '.join(skipped)})" if skipped else ""
            raise TimeoutError(
                f"No matching CAN reply for dev {expected_dev_id} "
                f"(want comm {sorted(allowed_comms)}){detail}"
            )

        bus.receive = _filtered_receive

    def _call_bus_locked(
        self,
        jid: str,
        allowed_comms: Sequence[int],
        fn,
        timeout_s: Optional[float] = None,
    ):
        if self._bus is None:
            raise RuntimeError("CAN bus is disconnected. Turn on DC power and click Reconnect.")
        can_id = int(self.rs_cfg[jid]["can_id"])
        self._drain_rx_locked()
        self._rx_expect = (
            set(allowed_comms),
            can_id,
            self.CAN_REPLY_TIMEOUT_S if timeout_s is None else float(timeout_s),
        )
        try:
            return fn()
        finally:
            self._rx_expect = None

    def _close_bus_locked(self, disable_torque: bool = False) -> None:
        if self._bus is None:
            return
        bus = self._bus
        ch = getattr(bus, "channel_handler", None)
        if disable_torque:
            for jid in self.rs_cfg:
                try:
                    self._call_bus_locked(jid, self._comm_status, lambda j=jid: bus.disable(j))
                except Exception:
                    pass
        self._rx_expect = None
        self._bus = None
        try:
            bus.disconnect(disable_torque=False)
        except Exception:
            pass
        if ch is not None:
            try:
                ch.shutdown()
            except Exception:
                pass

    def _require_connected_locked(self) -> None:
        if not self.sim and (not self.connected or self._bus is None):
            raise RuntimeError(
                "Hardware disconnected — turn on the verified supply and click Reconnect."
            )

    def _load_config(self):
        path = self.config_path
        if self.sim and not path.exists():
            path = BASE_DIR / "config.example.json"
        cfg = load_json(path, {})
        if not self.sim and cfg.get("calibration_reviewed") is not True:
            raise ValueError("Local calibration review required")
        for key, field, count in (("rs02_joints", "can_id", 3), ("servos", "channel", 4)):
            devices = cfg[key]
            if len(devices) != count or len({x["id"] for x in devices}) != count or len({int(x[field]) for x in devices}) != count:
                raise ValueError("Incorrect count or duplicate device mapping")
            for x in devices:
                if not x["min_deg"] <= x["home_deg"] <= x["max_deg"]:
                    raise ValueError("Home outside limits")
        return cfg

    def _reload_config_locked(self) -> None:
        cfg = self._load_config()
        self.cfg = cfg
        self.poses = load_json(self.poses_path, self.poses)
        self.rs_cfg = {j["id"]: j for j in self.cfg["rs02_joints"]}
        self.sv_cfg = {s["id"]: s for s in self.cfg["servos"]}
        for jid, j in self.rs_cfg.items():
            if jid not in self.rs_state:
                self.rs_state[jid] = {
                    "enabled": False,
                    "actual_deg": j["home_deg"],
                    "actual_raw_rad": j["zero_offset_rad"],
                    "target_deg": j["home_deg"],
                    "error": None,
                    "last_seen": None,
                }
        for sid, s in self.sv_cfg.items():
            if sid not in self.sv_state:
                self.sv_state[sid] = {
                    "angle_deg": s["home_deg"],
                    "released": True,
                    "error": None,
                }

    # ---------- Init / Disconnect / Reconnect ----------

    def _init_can_locked(self) -> Tuple[int, List[str]]:
        from robstride_dynamics import Motor, ParameterType, RobstrideBus
        from robstride_dynamics.bus import CommunicationType

        self._param_type = ParameterType
        motors = {
            jid: Motor(id=int(j["can_id"]), model=j.get("model", "rs-02"))
            for jid, j in self.rs_cfg.items()
        }
        bus = RobstrideBus(
            channel=self.cfg.get("can_channel", "can0"),
            motors=motors,
            bitrate=int(self.cfg.get("can_bitrate", 1_000_000)),
        )
        bus.connect()
        self._install_filtered_receive(bus, CommunicationType)
        self._bus = bus

        responding = 0
        warnings: List[str] = []
        for jid in self.rs_cfg:
            st = self.rs_state[jid]
            st["enabled"] = False
            try:
                try:
                    self._call_bus_locked(jid, self._comm_status, lambda j=jid: self._bus.disable(j))
                except Exception:
                    pass
                self._read_rs02_locked(jid, retries=1)
                st["target_deg"] = st["actual_deg"]
                responding += 1
            except Exception as exc:
                st["error"] = str(exc)
                warnings.append(f"{jid} (CAN {self.rs_cfg[jid]['can_id']}): {exc}")
        return responding, warnings

    def _init_servos_locked(self) -> None:
        driver = self.cfg.get("servo_driver", "pca9685").lower()
        if driver == "pca9685":
            if self._servo_kit is None:
                from adafruit_servokit import ServoKit

                addr = int(self.cfg.get("pca9685_address", 0x40))
                self._servo_kit = ServoKit(channels=16, address=addr)
            for sid, s in self.sv_cfg.items():
                try:
                    ch = self._servo_kit.servo[int(s["channel"])]
                    ch.actuation_range = float(s.get("actuation_range", 270))
                    ch.set_pulse_width_range(
                        int(s.get("min_pulse_us", 500)),
                        int(s.get("max_pulse_us", 2500)),
                    )
                    ch.angle = None
                    self.sv_state[sid]["released"] = True
                    self.sv_state[sid]["error"] = None
                except Exception as exc:
                    self.sv_state[sid]["error"] = str(exc)
        elif driver == "gpio":
            from gpiozero import AngularServo

            for sid, s in self.sv_cfg.items():
                if sid in self._gpio_servos:
                    continue
                try:
                    srv = AngularServo(
                        int(s["gpio_pin"]),
                        initial_angle=None,
                        min_angle=0,
                        max_angle=float(s.get("actuation_range", 270)),
                        min_pulse_width=float(s.get("min_pulse_us", 500)) / 1e6,
                        max_pulse_width=float(s.get("max_pulse_us", 2500)) / 1e6,
                    )
                    self._gpio_servos[sid] = srv
                    self.sv_state[sid]["released"] = True
                    self.sv_state[sid]["error"] = None
                except Exception as exc:
                    self.sv_state[sid]["error"] = str(exc)
        else:
            raise ValueError(f"Unknown servo_driver: {driver!r}")

    def disconnect_hardware(self) -> Dict[str, Any]:
        """Stop polling, disable RS02 torque, release servos, and close can0 before independent verification."""
        self.connected = False
        with self._lock:
            for st in self.rs_state.values():
                st["enabled"] = False
            self.release_servos()
            if not self.sim:
                self._close_bus_locked(disable_torque=True)
                self._can_state = self._query_can_state()
                self._last_can_check = time.monotonic()
            self.connection_message = "Disconnect requested. Verify hardware state independently."
            return {
                "ok": True,
                "connected": False,
                "can_state": self._can_state,
                "message": self.connection_message,
            }

    def reconnect_hardware(self) -> Dict[str, Any]:
        """Reload config/poses, reopen CAN & servos, and verify RS02 responses."""
        if self.sim:
            with self._lock:
                self._reload_config_locked()
                self.connected = True
                self.connection_message = "Simulation active."
                return {
                    "ok": True,
                    "connected": True,
                    "can_state": "SIM",
                    "message": self.connection_message,
                }

        self.connected = False
        with self._lock:
            self._close_bus_locked(disable_torque=False)
            self._reload_config_locked()

            can_state = self._check_can()
            ch = self.cfg.get("can_channel", "can0")
            if can_state not in ("UP", "ERROR-ACTIVE"):
                msg = (
                    f"{ch} is {can_state}. Run: "
                    f"sudo ip link set {ch} down && sudo ip link set {ch} type can bitrate 1000000 && sudo ip link set {ch} up"
                )
                self.connection_message = msg
                return {
                    "ok": False,
                    "connected": False,
                    "can_state": can_state,
                    "error": msg,
                }

            try:
                responding, warnings = self._init_can_locked()
            except Exception as exc:
                self._close_bus_locked(disable_torque=False)
                msg = f"Failed to open {ch}: {exc}"
                self.connection_message = msg
                return {
                    "ok": False,
                    "connected": False,
                    "can_state": self._query_can_state(),
                    "error": msg,
                }

            try:
                self._init_servos_locked()
            except Exception as exc:
                warnings.append(f"Servos: {exc}")

            self._can_state = self._query_can_state()
            self._last_can_check = time.monotonic()

            if responding != len(self.rs_cfg):
                self._close_bus_locked(disable_torque=False)
                msg = (
                    "Incomplete RS02 response. Turn on the verified supply "
                    "and check wiring/terminator, then click Reconnect."
                )
                self.connection_message = msg
                return {
                    "ok": False,
                    "connected": False,
                    "responding": 0,
                    "total": len(self.rs_cfg),
                    "warnings": warnings,
                    "can_state": self._can_state,
                    "error": msg,
                }

            self.connected = True
            total = len(self.rs_cfg)
            self.connection_message = (
                f"Connected ({responding}/{total} RS02 online)"
                if responding < total
                else f"Connected ({total}/{total} RS02 online)"
            )
            return {
                "ok": True,
                "connected": True,
                "responding": responding,
                "total": total,
                "warnings": warnings,
                "can_state": self._can_state,
                "message": self.connection_message,
            }

    # ---------- Coordinate conversion ----------

    def _raw_to_user_deg(self, jid: str, raw_rad: float) -> float:
        j = self.rs_cfg[jid]
        user_rad = (raw_rad - float(j["zero_offset_rad"])) * float(j["direction"])
        return math.degrees(user_rad)

    def _user_deg_to_raw(self, jid: str, user_deg: float) -> float:
        j = self.rs_cfg[jid]
        return math.radians(user_deg) * float(j["direction"]) + float(j["zero_offset_rad"])

    # ---------- Polling ----------

    def _read_rs02_locked(self, jid: str, retries: int = 0) -> float:
        last_exc: Optional[Exception] = None
        for _ in range(retries + 1):
            try:
                raw = self._call_bus_locked(
                    jid,
                    (self._comm_read,),
                    lambda j=jid: self._bus.read(j, self._param_type.MECHANICAL_POSITION),
                )
                if raw is None:
                    raise RuntimeError(
                        f"No CAN response from {jid} (CAN ID {self.rs_cfg[jid]['can_id']}). "
                        "Check power, wiring, ID, and 120 Ω terminator."
                    )
                st = self.rs_state[jid]
                st["actual_raw_rad"] = float(raw)
                st["actual_deg"] = self._raw_to_user_deg(jid, float(raw))
                st["error"] = None
                st["last_seen"] = time.time()
                return float(raw)
            except Exception as exc:
                last_exc = exc
        raise last_exc if last_exc is not None else RuntimeError(f"Failed to read {jid}")

    def _poll_loop(self) -> None:
        while not self._stop_evt.is_set():
            period = 1.0 / max(1.0, float(self.cfg.get("poll_hz", 5.0)))
            t0 = time.monotonic()
            if not self.sim and not self.connected:
                self._stop_evt.wait(0.25)
                continue

            for jid in list(self.rs_cfg.keys()):
                if self._stop_evt.is_set() or (not self.sim and not self.connected):
                    break
                with self._lock:
                    st = self.rs_state.get(jid)
                    if st is None:
                        continue
                    if self.sim:
                        if st["enabled"]:
                            diff = st["target_deg"] - st["actual_deg"]
                            step = max(-4.0, min(4.0, diff))
                            st["actual_deg"] += step
                            st["actual_raw_rad"] = self._user_deg_to_raw(jid, st["actual_deg"])
                        st["last_seen"] = time.time()
                    else:
                        if not self.connected or self._bus is None:
                            continue
                        try:
                            self._read_rs02_locked(jid, retries=0)
                        except Exception as exc:
                            st["error"] = str(exc)

            if not self.sim and time.monotonic() - self._last_can_check > 3.0:
                self._can_state = self._query_can_state()
                self._last_can_check = time.monotonic()

            elapsed = time.monotonic() - t0
            self._stop_evt.wait(max(0.02, period - elapsed))

    # ---------- RS02 actions ----------

    def enable_rs02(self, jid: str) -> Dict[str, Any]:
        if jid not in self.rs_cfg:
            raise KeyError(f"Unknown RS02 joint: {jid}")
        with self._lock:
            self._require_connected_locked()
            j = self.rs_cfg[jid]
            st = self.rs_state[jid]
            if self.sim:
                st["enabled"] = True
                st["target_deg"] = st["actual_deg"]
                st["error"] = None
                return dict(st)

            try:
                pt = self._param_type
                self._call_bus_locked(jid, self._comm_status, lambda: self._bus.disable(jid))
                raw = self._read_rs02_locked(jid, retries=1)
                current_deg = self._raw_to_user_deg(jid, raw)
                self._call_bus_locked(jid, self._comm_status, lambda: self._bus.write(jid, pt.MODE, 1))
                self._call_bus_locked(
                    jid, self._comm_status, lambda: self._bus.write(jid, pt.PP_VELOCITY_MAX, float(j["vel_max_rad_s"]))
                )
                self._call_bus_locked(
                    jid, self._comm_status, lambda: self._bus.write(jid, pt.PP_ACCELERATION_TARGET, float(j["acc_rad_s2"]))
                )
                self._call_bus_locked(
                    jid, self._comm_status, lambda: self._bus.write(jid, pt.POSITION_TARGET, float(raw))
                )
                self._call_bus_locked(jid, self._comm_status, lambda: self._bus.enable(jid))
                self._call_bus_locked(
                    jid, self._comm_status, lambda: self._bus.write(jid, pt.POSITION_TARGET, float(raw))
                )
                st["enabled"] = True
                st["target_deg"] = current_deg
                st["error"] = None
                return dict(st)
            except Exception as exc:
                try:
                    self._call_bus_locked(jid, self._comm_status, lambda: self._bus.disable(jid))
                except Exception:
                    pass
                st["enabled"] = False
                st["error"] = str(exc)
                raise

    def disable_rs02(self, jid: str) -> Dict[str, Any]:
        if jid not in self.rs_cfg:
            raise KeyError(f"Unknown RS02 joint: {jid}")
        with self._lock:
            st = self.rs_state[jid]
            st["enabled"] = False
            st["error"] = None
            if not self.sim and self._bus is None:
                st["error"] = "Cannot confirm disable with bus offline"
            if not self.sim and self._bus is not None:
                try:
                    self._call_bus_locked(jid, self._comm_status, lambda: self._bus.disable(jid))
                except Exception as exc:
                    st["error"] = str(exc)
            return dict(st)

    def enable_all_rs02(self) -> List[str]:
        errors = []
        for jid in self.rs_cfg:
            try:
                self.enable_rs02(jid)
            except Exception as exc:
                errors.append(f"{jid}: {exc}")
        return errors

    def disable_all_rs02(self) -> List[str]:
        with self._lock:
            errors = []
            for jid in self.rs_cfg:
                err = self.disable_rs02(jid)["error"]
                if err:
                    errors.append(f"{jid}: {err}")
            return errors

    def jog_rs02_to(self, jid: str, deg: float) -> Dict[str, Any]:
        if jid not in self.rs_cfg:
            raise KeyError(f"Unknown RS02 joint: {jid}")
        with self._lock:
            self._require_connected_locked()
            j = self.rs_cfg[jid]
            st = self.rs_state[jid]
            if not st["enabled"]:
                raise RuntimeError(f"{j['label']} is disabled. Enable it first.")
            target = clamp(deg, j["min_deg"], j["max_deg"])
            raw = self._user_deg_to_raw(jid, target)
            if not self.sim:
                self._call_bus_locked(
                    jid,
                    self._comm_status,
                    lambda: self._bus.write(jid, self._param_type.POSITION_TARGET, float(raw)),
                )
            st["target_deg"] = target
            st["error"] = None
            return dict(st)

    def zero_rs02(self, jid: str) -> Dict[str, Any]:
        if jid not in self.rs_cfg:
            raise KeyError(f"Unknown RS02 joint: {jid}")
        with self._lock:
            self._require_connected_locked()
            j = self.rs_cfg[jid]
            st = self.rs_state[jid]
            if st["enabled"]:
                raise RuntimeError("Disable the joint before changing zero")
            raw = st["actual_raw_rad"] if self.sim else self._read_rs02_locked(jid, retries=1)
            j["zero_offset_rad"] = round(raw, 6)
            save_json(self.config_path, self.cfg)
            st["actual_deg"] = 0.0
            st["target_deg"] = 0.0
            return dict(st)

    # ---------- Servo actions ----------

    def set_servo(self, sid: str, deg: float) -> Dict[str, Any]:
        if sid not in self.sv_cfg:
            raise KeyError(f"Unknown servo: {sid}")
        with self._lock:
            self._require_connected_locked()
            s = self.sv_cfg[sid]
            st = self.sv_state[sid]
            target = clamp(deg, s["min_deg"], s["max_deg"])
            hw_max = float(s.get("actuation_range", 270))
            hw_angle = clamp(target, 0.0, hw_max)
            if not self.sim:
                if self._servo_kit is not None:
                    self._servo_kit.servo[int(s["channel"])].angle = hw_angle
                elif sid in self._gpio_servos:
                    self._gpio_servos[sid].angle = hw_angle
                else:
                    raise RuntimeError("Servo driver unavailable")
            st["angle_deg"] = target
            st["released"] = False
            st["error"] = None
            return dict(st)

    def release_servos(self) -> None:
        with self._lock:
            for sid, s in self.sv_cfg.items():
                if not self.sim:
                    try:
                        if self._servo_kit is not None:
                            self._servo_kit.servo[int(s["channel"])].angle = None
                        elif sid in self._gpio_servos:
                            self._gpio_servos[sid].detach()
                    except Exception as exc:
                        self.sv_state[sid]["error"] = str(exc)
                self.sv_state[sid]["released"] = True

    # ---------- Home & Poses ----------

    def _move_servos_smooth(self, targets: Dict[str, float], step_deg: float = 2.0, dt: float = 0.02) -> None:
        starts = {sid: self.sv_state[sid]["angle_deg"] for sid in targets}
        was_released = {sid: self.sv_state[sid]["released"] for sid in targets}
        max_delta = max((abs(targets[sid] - starts[sid]) for sid in targets), default=0.0)
        steps = max(1, int(math.ceil(max_delta / step_deg)))
        for k in range(1, steps + 1):
            frac = k / steps
            for sid, end in targets.items():
                val = end if was_released[sid] else (starts[sid] + (end - starts[sid]) * frac)
                self.set_servo(sid, val)
            if k < steps:
                time.sleep(dt)

    def home_all(self) -> List[str]:
        with self._lock:
            self._require_connected_locked()
        warnings = []
        for jid, j in self.rs_cfg.items():
            if self.rs_state[jid]["enabled"]:
                self.jog_rs02_to(jid, j["home_deg"])
            else:
                warnings.append(f"{j['label']} skipped (disabled)")
        self._move_servos_smooth({sid: s["home_deg"] for sid, s in self.sv_cfg.items()})
        return warnings

    def save_pose(self, name: str) -> Dict[str, Any]:
        clean = name.strip()
        if not clean:
            raise ValueError("Pose name cannot be empty.")
        with self._lock:
            pose = {
                "rs02": {jid: round(st["actual_deg"], 2) for jid, st in self.rs_state.items()},
                "servos": {sid: round(st["angle_deg"], 2) for sid, st in self.sv_state.items()},
            }
            self.poses[clean] = pose
            save_json(self.poses_path, self.poses)
            return pose

    def delete_pose(self, name: str) -> None:
        with self._lock:
            if name in self.poses:
                del self.poses[name]
                save_json(self.poses_path, self.poses)

    def go_pose(self, name: str) -> List[str]:
        if name not in self.poses:
            raise KeyError(f"Unknown pose: {name}")
        with self._lock:
            self._require_connected_locked()
        pose = self.poses[name]
        warnings = []
        for jid, deg in pose.get("rs02", {}).items():
            if jid in self.rs_cfg:
                if self.rs_state[jid]["enabled"]:
                    self.jog_rs02_to(jid, deg)
                else:
                    warnings.append(f"{self.rs_cfg[jid]['label']} skipped (disabled)")
        sv_targets = {sid: deg for sid, deg in pose.get("servos", {}).items() if sid in self.sv_cfg}
        if sv_targets:
            self._move_servos_smooth(sv_targets)
        return warnings

    # ---------- State & Shutdown ----------

    def get_state(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "sim": self.sim,
                "connected": self.connected,
                "connection_message": self.connection_message,
                "can_state": self._can_state,
                "rs02": [
                    {**self.rs_cfg[jid], **self.rs_state[jid]}
                    for jid in self.rs_cfg
                ],
                "servos": [
                    {**self.sv_cfg[sid], **self.sv_state[sid]}
                    for sid in self.sv_cfg
                ],
                "poses": self.poses,
            }

    def shutdown(self) -> None:
        self.connected = False
        self._stop_evt.set()
        if self._poll_thread.is_alive():
            self._poll_thread.join(timeout=1.0)
        with self._lock:
            self.release_servos()
            if not self.sim:
                self._close_bus_locked(disable_torque=True)
