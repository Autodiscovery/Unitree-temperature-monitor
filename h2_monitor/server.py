"""Flask + optional Socket.IO + SSE web server for the Unitree H2 Console."""
from __future__ import annotations

import argparse
import logging
import os
import secrets
import signal
import sys
import time
from threading import Thread
from typing import Any

from flask import Flask, Response, jsonify, render_template, request, send_from_directory

try:
    from flask_socketio import SocketIO
except ImportError:  # pragma: no cover
    SocketIO = None

from config_h2 import (
    DEFAULT_HOST as H2_HOST,
    DEFAULT_INTERFACE as H2_IFACE,
    DEFAULT_PORT as H2_PORT,
    MOTOR_GROUPS as H2_GROUPS,
    MOTOR_NAMES as H2_NAMES,
    MOTOR_TO_MESH as H2_MESH,
    NUM_MOTORS as H2_NUM,
    URDF_FILENAME as H2_URDF,
    URDF_PATH as H2_URDF_PATH,
)
from .controller import H2DashboardController
from .safety import SafetyConfig
from .transports.base import BaseTransport
from .transports.ros2_transport import Ros2Transport
from .transports.sdk2_transport import Sdk2Transport
from .transports.sim_transport import SimTransport

ROOT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def build_transport(mode: str, interface: str, domain_id: int) -> BaseTransport:
    """Select concrete transport from mode ('auto', 'sim', 'ros2', 'sdk2')."""
    m = (mode or "auto").lower()
    if m == "sim":
        return SimTransport()
    if m == "ros2":
        return Ros2Transport(domain_id=domain_id)
    if m == "sdk2":
        return Sdk2Transport(interface=interface, domain_id=domain_id)
    # Auto: prefer sdk2 if unitree_sdk2py available, else ros2 if rclpy available, else sim
    try:
        __import__("unitree_sdk2py")
        return Sdk2Transport(interface=interface, domain_id=domain_id)
    except ImportError:
        pass
    try:
        __import__("rclpy")
        return Ros2Transport(domain_id=domain_id)
    except ImportError:
        pass
    return SimTransport()


def create_app(
    robot_type: str = "h2",
    transport_mode: str = "sim",
    interface: str = H2_IFACE,
    domain_id: int = 0,
    port: int = H2_PORT,
    start_threads: bool = True,
    transport_override: BaseTransport | None = None,
    dry_run: bool = False,
) -> tuple[Flask, Any, H2DashboardController]:
    """Create Flask app, optional SocketIO instance, and H2DashboardController."""
    rtype = robot_type.upper()
    if rtype == "G1":
        from config_g1 import MOTOR_NAMES, MOTOR_TO_MESH, URDF_FILENAME, URDF_PATH
        motor_names, motor_mesh, motor_groups, num_motors = MOTOR_NAMES, MOTOR_TO_MESH, [], 29
        urdf_file, urdf_dir = URDF_FILENAME, URDF_PATH
        template_name = "index_g1.html"
    elif rtype == "H1":
        from config_h1 import MOTOR_NAMES, MOTOR_TO_MESH, URDF_FILENAME, URDF_PATH
        motor_names, motor_mesh, motor_groups, num_motors = MOTOR_NAMES, MOTOR_TO_MESH, [], len(MOTOR_NAMES)
        urdf_file, urdf_dir = URDF_FILENAME, URDF_PATH
        template_name = "index_h1.html"
    else:
        rtype = "H2"
        motor_names, motor_mesh, motor_groups, num_motors = H2_NAMES, H2_MESH, H2_GROUPS, H2_NUM
        urdf_file, urdf_dir = H2_URDF, H2_URDF_PATH
        template_name = "index_h2.html"

    app = Flask(
        __name__,
        template_folder=os.path.join(ROOT_DIR, "templates"),
        static_folder=None,
    )
    app.config["SECRET_KEY"] = os.getenv("FLASK_SECRET_KEY", secrets.token_hex(16))
    app.config["TEMPLATES_AUTO_RELOAD"] = True
    logging.getLogger("werkzeug").setLevel(logging.ERROR)

    socketio = None
    if SocketIO is not None:
        socketio = SocketIO(app, cors_allowed_origins="*", async_mode="threading", logger=False, engineio_logger=False)

    transport = transport_override or build_transport(transport_mode, interface=interface, domain_id=domain_id)

    def _broadcast(event_name: str, payload: dict[str, Any]) -> None:
        if socketio is not None:
            socketio.emit(event_name, payload)

    ctrl = H2DashboardController(
        transport=transport,
        interface=interface,
        safety_config=SafetyConfig(),
        broadcast_cb=_broadcast,
        dry_run=dry_run,
    )
    ctrl.start(start_threads=start_threads)
    app.extensions["h2_controller"] = ctrl

    # ------------------------------------------------------------------ Static & Legacy Routes
    @app.route("/")
    def index():
        return render_template(template_name)

    @app.route("/health")
    def health():
        st = ctrl.get_status_payload()["status"]
        return jsonify({
            "status": "ok",
            "robot": rtype,
            "port": port,
            "interface": interface,
            "transport": st["transport"],
            "simulate": st["simulate"],
            "dry_run": st["dry_run"],
            "dds_connected": st["dds_connected"],
            "dds_hz": st["dds_hz"],
            "motors_reporting": len(ctrl.get_status_payload()["temperatures"]),
            "estop": st["safety"]["estop"],
            "fsm_id": st["safety"]["fsm_id"],
        })

    @app.route("/api/config")
    def api_config():
        return jsonify({
            "robot_type": rtype,
            "transport": ctrl.transport.name,
            "dry_run": ctrl.dry_run,
            "socketio_enabled": socketio is not None,
            "sse_url": "/api/stream",
            "limits": ctrl.safety.status_dict()["limits"],
        })

    @app.route("/api/catalog")
    def api_catalog():
        return jsonify(ctrl.get_catalog_payload())

    @app.route("/api/motors")
    def get_motors():
        p = ctrl.get_status_payload()
        return jsonify({"temperatures": p["temperatures"], "positions": p["positions"], "timestamp": p["timestamp"]})

    @app.route("/api/status")
    def get_status():
        return jsonify(ctrl.get_status_payload())

    @app.route("/api/events")
    def get_events():
        limit = request.args.get("limit", 100, type=int)
        return jsonify({"events": ctrl.events.recent(limit)})

    @app.route("/api/topics")
    def get_topics():
        active = request.args.get("active", "0") == "1"
        return jsonify(ctrl.transport.get_topics(touch_active=active))

    @app.route("/api/stream")
    def sse_stream():
        q = ctrl.subscribe_sse()

        def _gen():
            try:
                import json
                yield "data: " + json.dumps(ctrl.get_status_payload(), separators=(",", ":")) + "\n\n"
                while True:
                    try:
                        chunk = q.get(timeout=5.0)
                        yield chunk
                    except Exception:
                        yield ": keepalive\n\n"
            finally:
                ctrl.unsubscribe_sse(q)

        return Response(_gen(), mimetype="text/event-stream", headers={
            "Cache-Control": "no-cache",
            "X-Accel-Buffering": "no",
        })

    @app.route("/api/motor_mapping")
    def get_motor_mapping():
        return jsonify({
            "robot_type": rtype,
            "num_motors": num_motors,
            "motor_names": motor_names,
            "motor_to_mesh": motor_mesh,
            "motor_groups": motor_groups,
        })

    @app.route("/api/urdf")
    def get_urdf():
        urdf_path = os.path.join(ROOT_DIR, urdf_dir, urdf_file)
        try:
            with open(urdf_path, "r") as f:
                return f.read(), 200, {"Content-Type": "application/xml"}
        except Exception as exc:
            return jsonify({"error": str(exc)}), 404

    @app.route("/assets/<path:filename>")
    def serve_assets(filename):
        return send_from_directory(os.path.join(ROOT_DIR, "assets"), filename)

    @app.route("/assets/js/<path:filename>")
    def serve_js(filename):
        return send_from_directory(os.path.join(ROOT_DIR, "assets", "js"), filename)

    # ------------------------------------------------------------------ Camera Routes
    @app.route("/api/camera/stream")
    def camera_stream():
        if ctrl.transport.name == "sim":
            return jsonify({"error": "Camera feed unavailable in simulation mode"}), 503
        try:
            fps = float(request.args.get("fps", 15))
        except (TypeError, ValueError):
            fps = 15.0
        return Response(
            ctrl.transport.stream_camera(target_fps=fps),
            mimetype="multipart/x-mixed-replace; boundary=frame",
            headers={"Cache-Control": "no-store, no-cache, must-revalidate, max-age=0", "Pragma": "no-cache", "X-Accel-Buffering": "no"},
        )

    @app.route("/api/camera/snapshot")
    def camera_snapshot():
        if ctrl.transport.name == "sim":
            return jsonify({"error": "Camera feed unavailable in simulation mode"}), 503
        frame = ctrl.transport.get_camera_frame(max_age=0.05)
        if frame is None:
            return jsonify({"error": ctrl.transport.get_camera_info().get("error") or "No camera frame available"}), 503
        headers = {"Cache-Control": "no-store, no-cache, must-revalidate, max-age=0"}
        if request.args.get("download") == "1":
            headers["Content-Disposition"] = f'attachment; filename="h2_camera_{time.strftime("%Y%m%d_%H%M%S")}.jpg"'
        return Response(frame, mimetype="image/jpeg", headers=headers)

    @app.route("/api/camera/info")
    def camera_info():
        return jsonify(ctrl.transport.get_camera_info())

    # ------------------------------------------------------------------ H2 API Endpoints
    def _json_body() -> tuple[dict[str, Any] | None, Any]:
        if request.content_length and request.content_length > 65536:
            return None, (jsonify({"ok": False, "error": "Payload too large"}), 400)
        body = request.get_json(silent=True)
        if body is None:
            # Allow empty body for zero-arg endpoints like estop/cancel
            if not request.data:
                return {}, None
            return None, (jsonify({"ok": False, "error": "Malformed JSON body"}), 400)
        if not isinstance(body, dict):
            return None, (jsonify({"ok": False, "error": "JSON body must be an object"}), 400)
        return body, None

    @app.route("/api/h2/fsm", methods=["POST"])
    def h2_fsm():
        body, err = _json_body()
        if err:
            return err
        if "fsm_id" not in body:
            return jsonify({"ok": False, "error": "Missing 'fsm_id'"}), 400
        res = ctrl.cmd_set_fsm(body.get("fsm_id"), confirmed=bool(body.get("confirmed", False)))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/velocity", methods=["POST"])
    def h2_velocity():
        body, err = _json_body()
        if err:
            return err
        if body.get("stop"):
            res = ctrl.cmd_stop_move()
        else:
            res = ctrl.cmd_set_velocity(body.get("vx", 0.0), body.get("vy", 0.0), body.get("omega", 0.0), body.get("duration", 0.6))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/balance", methods=["POST"])
    def h2_balance():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_set_balance_mode(body.get("mode", 0))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/height", methods=["POST"])
    def h2_height():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_set_height(str(body.get("kind", "stand")), body.get("value", 0.0))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/speed_mode", methods=["POST"])
    def h2_speed_mode():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_set_speed_mode(body.get("mode", 1))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/arm_task", methods=["POST"])
    def h2_arm_task():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_arm_task(body.get("task_id", 0))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/arm_sdk", methods=["POST"])
    def h2_arm_sdk():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_arm_sdk(body.get("enabled"))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/punch", methods=["POST"])
    def h2_punch():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_punch(body.get("params"))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/arm_action", methods=["POST"])
    def h2_arm_action():
        body, err = _json_body()
        if err:
            return err
        if "action_id" not in body:
            return jsonify({"ok": False, "error": "Missing 'action_id'"}), 400
        res = ctrl.cmd_arm_action(body.get("action_id"))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/vui/tts", methods=["POST"])
    def h2_vui_tts():
        body, err = _json_body()
        if err:
            return err
        if body.get("stop"):
            res = ctrl.cmd_vui_stop_play()
        else:
            res = ctrl.cmd_vui_tts(body.get("text", ""), body.get("speaker_id", 1))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/vui/volume", methods=["POST"])
    def h2_vui_volume():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_vui_volume(body.get("volume", 70))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/vui/led", methods=["POST"])
    def h2_vui_led():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_vui_led(body.get("r", 0), body.get("g", 0), body.get("b", 0))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/motion_switcher", methods=["POST"])
    def h2_motion_switcher():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_motion_switcher(body.get("action"), body.get("name", ""), confirmed=bool(body.get("confirmed", False)))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/service", methods=["POST"])
    def h2_service():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_service_switch(body.get("name"), body.get("switch"), confirmed=bool(body.get("confirmed", False)))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/raw_api", methods=["POST"])
    def h2_raw_api():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_raw_api(body.get("service"), body.get("api_id"), body.get("parameter", ""), noreply=bool(body.get("noreply", False)))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/h2/estop", methods=["POST"])
    def h2_estop():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_estop(reason=str(body.get("reason", "Operator E-Stop")))
        return jsonify(res), 200

    @app.route("/api/h2/release_estop", methods=["POST"])
    def h2_release_estop():
        res = ctrl.cmd_release_estop()
        return jsonify(res), 200

    @app.route("/api/sim/fault", methods=["POST"])
    def sim_fault():
        body, err = _json_body()
        if err:
            return err
        kind = str(body.get("kind", ""))
        kwargs = {k: v for k, v in body.items() if k != "kind"}
        res = ctrl.transport.inject_fault(kind, **kwargs)
        if res.get("ok"):
            ctrl.events.add(res.get("message", f"Sim fault: {kind}"), "warn", "sim")
        return jsonify(res), (200 if res.get("ok") else 400)

    # ------------------------------------------------------------------ Legacy RC & Hands Routes
    @app.route("/api/remote/status")
    def remote_status():
        st = ctrl.get_status_payload()["status"]
        cat = ctrl.get_catalog_payload()
        return jsonify({
            "remote": st["remote"],
            "hands": st["hands"],
            "commands": cat["rc_commands"],
            "hand_presets": cat["hand_presets"],
            "finger_names": cat["finger_names"],
        })

    @app.route("/api/remote/command", methods=["POST"])
    def remote_command():
        body, err = _json_body()
        if err:
            return err
        cmd_id = body.get("command")
        if not cmd_id:
            return jsonify({"ok": False, "error": "Missing 'command' field"}), 400
        res = ctrl.cmd_rc(cmd_id, transport=str(body.get("transport", "rc")).lower(), confirmed=bool(body.get("confirmed", False)))
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/remote/estop", methods=["POST"])
    def remote_estop():
        return jsonify(ctrl.cmd_estop("RC E-Stop")), 200

    @app.route("/api/remote/cancel", methods=["POST"])
    def remote_cancel():
        ctrl.cmd_rc_cancel()
        ctrl.set_rc_raw_keys([])
        return jsonify({"ok": True})

    @app.route("/api/remote/sticks", methods=["POST"])
    def remote_sticks():
        body, err = _json_body()
        if err:
            return err
        sticks = ctrl.set_rc_sticks(body.get("lx", 0.0), body.get("ly", 0.0), body.get("rx", 0.0), body.get("ry", 0.0))
        return jsonify({"ok": True, "sticks": sticks})

    @app.route("/api/remote/raw", methods=["POST"])
    def remote_raw():
        body, err = _json_body()
        if err:
            return err
        cleaned, mask = ctrl.set_rc_raw_keys(body.get("keys", []))
        return jsonify({"ok": True, "keys": cleaned, "mask": mask})

    @app.route("/api/hands/command", methods=["POST"])
    def hands_command():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_hand(
            side=body.get("side", "both"),
            preset=body.get("preset"),
            positions=body.get("positions"),
            speed=body.get("speed", 1.0),
        )
        return jsonify(res), (200 if res.get("ok") else 400)

    @app.route("/api/hands/service", methods=["POST"])
    def hands_service():
        body, err = _json_body()
        if err:
            return err
        res = ctrl.cmd_hand_service(body.get("action"))
        return jsonify(res), (200 if res.get("ok") else 400)

    # ------------------------------------------------------------------ Socket.IO Events (optional)
    if socketio is not None:
        @socketio.on("rc_sticks")
        def ws_rc_sticks(data):
            if isinstance(data, dict):
                ctrl.set_rc_sticks(data.get("lx", 0.0), data.get("ly", 0.0), data.get("rx", 0.0), data.get("ry", 0.0))

        @socketio.on("rc_raw")
        def ws_rc_raw(data):
            if isinstance(data, dict):
                ctrl.set_rc_raw_keys(data.get("keys", []))

        @socketio.on("h2_velocity")
        def ws_h2_velocity(data):
            if isinstance(data, dict):
                ctrl.cmd_set_velocity(data.get("vx", 0.0), data.get("vy", 0.0), data.get("omega", 0.0), data.get("duration", 0.5))

        @socketio.on("disconnect")
        def ws_disconnect():
            ctrl.set_rc_sticks(0.0, 0.0, 0.0, 0.0)
            ctrl.set_rc_raw_keys([])
            ctrl.cmd_stop_move("Client WebSocket disconnected")

    return app, socketio, ctrl


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description="Unitree H2/G1/H1 3D Web Status & Command Console")
    parser.add_argument("--robot", "-r", type=str, choices=["h2", "g1", "h1"], default="h2", help="Robot type (default: h2)")
    parser.add_argument("--interface", "-i", type=str, default=H2_IFACE, help="DDS network interface (default: eth0)")
    parser.add_argument("--host", type=str, default=H2_HOST, help="Bind host address (default: 0.0.0.0)")
    parser.add_argument("--port", "-p", type=int, default=H2_PORT, help="HTTP/WebSocket port (default: 8084)")
    parser.add_argument("--simulate", action="store_true", help="Shortcut for --transport sim")
    parser.add_argument("--dry-run", action="store_true",
                        help="Live read-only telemetry; intercept and log all motion/RPC/RC/hand writes without transmitting to hardware")
    parser.add_argument("--transport", "-t", type=str, choices=["auto", "sim", "ros2", "sdk2"], default="auto",
                        help="Backend transport (default: auto)")
    parser.add_argument("--domain", type=int, default=0, help="DDS / ROS_DOMAIN_ID (default: 0)")
    args = parser.parse_args(argv)

    t_mode = "sim" if args.simulate else args.transport
    app, socketio, ctrl = create_app(
        robot_type=args.robot,
        transport_mode=t_mode,
        interface=args.interface,
        domain_id=args.domain,
        port=args.port,
        start_threads=True,
        dry_run=args.dry_run,
    )

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)

    print("\n" + "=" * 62)
    print(f"  Unitree {args.robot.upper()} 3D Web Status & Command Console")
    print("=" * 62)
    print(f"  Local URL   : http://localhost:{args.port}")
    print(f"  PC2 URL     : http://192.168.123.162:{args.port}")
    print(f"  Transport   : {ctrl.transport.name.upper()} (iface={args.interface}, domain={args.domain})")
    if ctrl.dry_run:
        print("  Mode        : DRY-RUN (Read-Only Telemetry, NO hardware writes transmitted)")
    print(f"  Realtime    : {'Socket.IO + SSE' if socketio is not None else 'SSE + HTTP'}")
    print("=" * 62 + "\n")

    try:
        if socketio is not None:
            socketio.run(app, host=args.host, port=args.port, debug=False, allow_unsafe_werkzeug=True)
        else:
            app.run(host=args.host, port=args.port, debug=False, threaded=True)
    except KeyboardInterrupt:
        print("\nShutting down Unitree Status Console...")
    finally:
        ctrl.shutdown()
