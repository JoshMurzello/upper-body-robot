# Jog panel HTTP contract

[Pi setup](pi.md) · [Safety](safety.md) · [Handlers](../../Software-Firmware/pi/arm_jog/app.py) · [Controller](../../Software-Firmware/pi/arm_jog/hardware.py)

The default origin is `http://127.0.0.1:8000`. Keep the service on loopback. The server checks Host and browser Origin. These checks do not authenticate users. Every POST and DELETE uses `Content-Type: application/json`. Send `{}` when no fields are needed. URL-encode IDs and names as individual path components. Use names without slashes.

| Method | Path | Body or effect |
|---|---|---|
| GET | `/` | Browser controls |
| GET | `/api/state` | Snapshot of simulation flag, connection, bus, devices and poses |
| POST | `/api/hardware/disconnect` | Attempts output release and bus close |
| POST | `/api/hardware/reconnect` | Reloads configuration and checks devices |
| POST | `/api/rs02/enable_all` or `/api/rs02/disable_all` | Requests each drive in turn. Inspect partial failures. |
| POST | `/api/rs02/<id>/enable` or `/api/rs02/<id>/disable` | Changes one drive's torque request |
| POST | `/api/rs02/<id>/target` | `{"deg": 1.0}` for an enabled joint |
| POST | `/api/rs02/<id>/zero` | Persists a new offset for a disabled joint. Invalidates dependent calibration. |
| POST | `/api/servo/<id>/target` | `{"deg": 135.0}` can activate a released servo |
| POST | `/api/servos/release` | Requests PWM release on all four channels |
| POST | `/api/home` | Requests configured Home, including servos |
| POST | `/api/poses` | `{"name": "practice"}` saves current RS02 readings and commanded servo positions |
| POST | `/api/poses/<name>/go` | Requests the saved pose. Disabled joints can be skipped. |
| DELETE | `/api/poses/<name>` | Removes a saved pose |

Inspect the simulator from a terminal with `curl -fsS http://127.0.0.1:8000/api/state`. The snapshot includes `sim`, `connected`, `connection_message`, `can_state`, `rs02`, `servos` and `poses`. The logical `id` is the path parameter. The numeric CAN address is separate. RS02 entries include configuration, reported `actual_deg`, `target_deg`, `enabled`, `error` and `last_seen`. Servo entries include `channel`, `home_deg`, `angle_deg`, `released` and `error`. Servo angle is a command estimate without position feedback.

Handle non-2xx responses and inspect `ok`, `error`, `errors`, `warnings` and individual device errors even on HTTP 200. Finite manual targets are clamped to the profile. The replay client rejects out-of-profile frames before streaming. A successful response is no proof of physical motion, disable or power isolation.
