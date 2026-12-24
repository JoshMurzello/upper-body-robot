import argparse
import atexit
import signal
import sys
from flask import Flask, jsonify, render_template, request

from hardware import ArmController, load_json, CONFIG_PATH

app = Flask(__name__)
arm: ArmController = None


@app.before_request
def local_requests_only():
    # Run behind loopback or an SSH tunnel. No public server or CORS.
    from urllib.parse import urlsplit
    origin = request.headers.get("Origin")
    if request.host.split(":")[0] not in ("localhost", "127.0.0.1"):
        return jsonify(ok=False, error="Loopback host required"), 403
    if origin and urlsplit(origin).netloc != request.host:
        return jsonify(ok=False, error="Cross-origin request"), 403
    if request.method in ("POST", "DELETE") and not request.is_json:
        return jsonify(ok=False, error="Send JSON"), 415


@app.route("/")
def index():
    return render_template("index.html")


@app.route("/api/state")
def api_state():
    return jsonify(arm.get_state())


@app.route("/api/hardware/disconnect", methods=["POST"])
def api_hardware_disconnect():
    return jsonify(arm.disconnect_hardware())


@app.route("/api/hardware/reconnect", methods=["POST"])
def api_hardware_reconnect():
    res = arm.reconnect_hardware()
    return jsonify(res), (200 if res.get("ok") else 503)


@app.route("/api/rs02/<jid>/enable", methods=["POST"])
def api_rs02_enable(jid):
    try:
        return jsonify({"ok": True, "joint": arm.enable_rs02(jid)})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/rs02/<jid>/disable", methods=["POST"])
def api_rs02_disable(jid):
    try:
        return jsonify({"ok": True, "joint": arm.disable_rs02(jid)})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/rs02/enable_all", methods=["POST"])
def api_rs02_enable_all():
    errors = arm.enable_all_rs02()
    return jsonify({"ok": len(errors) == 0, "errors": errors})


@app.route("/api/rs02/disable_all", methods=["POST"])
def api_rs02_disable_all():
    errors = arm.disable_all_rs02()
    return jsonify(ok=not errors, errors=errors), (503 if errors else 200)


@app.route("/api/rs02/<jid>/target", methods=["POST"])
def api_rs02_target(jid):
    data = request.get_json(force=True, silent=True) or {}
    try:
        return jsonify({"ok": True, "joint": arm.jog_rs02_to(jid, float(data["deg"]))})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/rs02/<jid>/zero", methods=["POST"])
def api_rs02_zero(jid):
    try:
        return jsonify({"ok": True, "joint": arm.zero_rs02(jid)})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/servo/<sid>/target", methods=["POST"])
def api_servo_target(sid):
    data = request.get_json(force=True, silent=True) or {}
    try:
        return jsonify({"ok": True, "servo": arm.set_servo(sid, float(data["deg"]))})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/servos/release", methods=["POST"])
def api_servos_release():
    arm.release_servos()
    return jsonify({"ok": True})


@app.route("/api/home", methods=["POST"])
def api_home():
    try:
        warnings = arm.home_all()
        return jsonify({"ok": True, "warnings": warnings})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/poses", methods=["POST"])
def api_save_pose():
    data = request.get_json(force=True, silent=True) or {}
    try:
        pose = arm.save_pose(str(data.get("name", "")))
        return jsonify({"ok": True, "pose": pose})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/poses/<name>/go", methods=["POST"])
def api_go_pose(name):
    try:
        warnings = arm.go_pose(name)
        return jsonify({"ok": True, "warnings": warnings})
    except Exception as exc:
        return jsonify({"ok": False, "error": str(exc)}), 400


@app.route("/api/poses/<name>", methods=["DELETE"])
def api_delete_pose(name):
    arm.delete_pose(name)
    return jsonify({"ok": True})


def main():
    global arm
    parser = argparse.ArgumentParser(description="6-DOF Right Arm Manual Jog Tool")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--sim", action="store_true", help="Simulation (default)")
    mode.add_argument("--hardware", action="store_true", help="Connect to locally calibrated hardware")
    mode.add_argument("--scan", action="store_true", help="Scan CAN bus for RS02 IDs and exit")
    parser.add_argument("--host", default="127.0.0.1", choices=["127.0.0.1", "localhost"])
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()

    if (args.scan or args.hardware) and load_json(CONFIG_PATH, {}).get("calibration_reviewed") is not True:
        parser.error("Live access requires a reviewed config.json. See General/Guides/safety.md.")
    if args.scan:
        from robstride_dynamics import RobstrideBus
        cfg = load_json(CONFIG_PATH, {})
        ch = cfg.get("can_channel", "can0")
        print(f"Scanning {ch} at 1 Mbps...")
        print(RobstrideBus.scan_channel(ch))
        return

    arm = ArmController(sim=not args.hardware)
    atexit.register(arm.shutdown)

    def _sig_handler(signum, frame):
        arm.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, _sig_handler)
    signal.signal(signal.SIGTERM, _sig_handler)

    mode = "SIMULATION" if not args.hardware else "LIVE HARDWARE"
    print(f"Starting arm jog UI ({mode}) on http://{args.host}:{args.port} [{arm.connection_message}]")
    app.run(host=args.host, port=args.port, debug=False, use_reloader=False, threaded=True)


if __name__ == "__main__":
    main()
