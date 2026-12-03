"""Standalone ROS 2 Mock Unitree H2 Robot Node for pre-hardware simulation.

Publishes simulated H2 telemetry and responds to unitree_api requests across all
5 H2 services (/api/{sport,arm,voice,motion_switcher,robot_state}/{request,response})
as well as JSON fallback topics (/h2_sim/api/*) when unitree_api is not built.

Usage:
    python3 -m h2_monitor.mock_ros2_robot --domain 0 --rate 30
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import time

from .api_catalog import SERVICES
from .gazebo_bridge import MOTOR_JOINT_NAMES, GazeboH2Bridge
from .sim_camera import render_sim_camera_frame
from .simulator import H2Simulator
from .transports.ros2_transport import sanitize_cyclonedds_uri


def main() -> None:
    ap = argparse.ArgumentParser(description="Standalone ROS 2 Mock Unitree H2 Robot")
    ap.add_argument("--domain", type=int, default=0, help="ROS_DOMAIN_ID (default: 0)")
    ap.add_argument("--rate", type=float, default=30.0, help="Telemetry publish rate Hz (default: 30)")
    ap.add_argument("--gazebo", action="store_true", help="Bridge 31-DoF state and base pose into Gazebo Harmonic")
    ap.add_argument("--gz-world", default="h2_world", help="Gazebo world name (default: h2_world)")
    ap.add_argument("--gz-model", default="H2", help="Gazebo model name (default: H2)")
    args = ap.parse_args()

    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import CompressedImage, Image as RosImage, JointState
        from std_msgs.msg import String as RosString
    except ImportError as exc:
        sys.exit(f"ROS 2 (rclpy) not found: {exc}")

    try:
        from unitree_api.msg import Request as UnitreeRequest, Response as UnitreeResponse
    except ImportError:
        UnitreeRequest = UnitreeResponse = None

    warn = sanitize_cyclonedds_uri()
    if warn:
        print(f"[h2_mock_robot] WARN: {warn}", file=sys.stderr, flush=True)

    rclpy.init(domain_id=args.domain, signal_handler_options=SignalHandlerOptions.NO)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, signal.default_int_handler)

    node = rclpy.create_node("h2_mock_robot")
    sim = H2Simulator()
    gz_bridge = GazeboH2Bridge(world_name=args.gz_world, model_name=args.gz_model) if args.gazebo else None

    tel_pub = node.create_publisher(RosString, "/h2_sim/telemetry", 10)
    joint_pub = node.create_publisher(JointState, "/joint_states", 10)
    cam_raw_pub = node.create_publisher(RosImage, "/camera/image_raw", qos_profile_sensor_data)
    cam_comp_pub = node.create_publisher(CompressedImage, "/camera/image_raw/compressed", qos_profile_sensor_data)
    resp_pubs = {}
    json_resp_pubs = {}

    for svc, meta in SERVICES.items():
        if UnitreeRequest is not None and UnitreeResponse is not None:
            resp_pubs[svc] = node.create_publisher(UnitreeResponse, meta["ros_resp"], 20)

            def _make_api_cb(s=svc):
                def _cb(req):
                    code, data = sim.handle_api_request(s, int(req.header.identity.api_id), str(req.parameter))
                    if not req.header.policy.noreply:
                        resp = UnitreeResponse()
                        resp.header.identity.id = int(req.header.identity.id)
                        resp.header.identity.api_id = int(req.header.identity.api_id)
                        resp.header.status.code = int(code)
                        resp.data = data
                        resp_pubs[s].publish(resp)
                return _cb

            node.create_subscription(UnitreeRequest, meta["ros_req"], _make_api_cb(), 20)

        json_resp_pubs[svc] = node.create_publisher(RosString, f"/h2_sim{meta['ros_resp']}", 20)

        def _make_json_cb(s=svc):
            def _cb(msg):
                try:
                    d = json.loads(msg.data)
                except Exception:
                    return
                if "rc_cmd" in d:
                    sim.trigger_rc_command(str(d["rc_cmd"]))
                    return
                if "rc_frame" in d:
                    rc = d["rc_frame"]
                    if sim.fsm_id in (601, 701, 703):
                        sim.handle_api_request("sport", 7105, json.dumps({
                            "velocity": [rc.get("ly", 0) * 0.6, -rc.get("lx", 0) * 0.35, -rc.get("rx", 0) * 0.7],
                            "duration": 0.25,
                        }))
                    return
                code, data = sim.handle_api_request(s, int(d["api_id"]), str(d.get("parameter", "")))
                if not d.get("noreply", False):
                    json_resp_pubs[s].publish(RosString(data=json.dumps({
                        "id": int(d["id"]),
                        "api_id": int(d["api_id"]),
                        "code": int(code),
                        "data": data,
                    })))
            return _cb

        node.create_subscription(RosString, f"/h2_sim{meta['ros_req']}", _make_json_cb(), 20)

    period = 1.0 / max(1.0, float(args.rate))
    cam_stride = max(1, int(round(float(args.rate) / 10.0)))
    tick_idx = [0]

    def _tick():
        snap = sim.step()
        tel_pub.publish(RosString(data=json.dumps(snap, separators=(",", ":"))))

        now_msg = node.get_clock().now().to_msg()
        js = JointState()
        js.header.stamp = now_msg
        js.name = list(MOTOR_JOINT_NAMES)
        js.position = [float(p.get("position", 0.0)) for p in snap.get("positions", [])]
        joint_pub.publish(js)

        if gz_bridge is not None:
            gz_bridge.publish_state(snap)

        tick_idx[0] += 1
        if tick_idx[0] % cam_stride == 0:
            gz_cam = gz_bridge.get_latest_camera_frame() if gz_bridge is not None else None
            if gz_cam is not None:
                cw, ch, rgb_bytes, jpeg_bytes, _ = gz_cam
            else:
                cw, ch = 640, 480
                jpeg_bytes, rgb_bytes = render_sim_camera_frame(snap, width=cw, height=ch)

            cmsg = CompressedImage()
            cmsg.header.stamp = now_msg
            cmsg.header.frame_id = "camera"
            cmsg.format = "jpeg"
            cmsg.data.frombytes(jpeg_bytes)
            cam_comp_pub.publish(cmsg)

            rmsg = RosImage()
            rmsg.header.stamp = now_msg
            rmsg.header.frame_id = "camera"
            rmsg.height = ch
            rmsg.width = cw
            rmsg.encoding = "rgb8"
            rmsg.is_bigendian = False
            rmsg.step = cw * 3
            rmsg.data.frombytes(rgb_bytes)
            cam_raw_pub.publish(rmsg)

    node.create_timer(period, _tick)
    gz_note = f" + Gazebo({args.gz_world}/{args.gz_model})" if gz_bridge is not None else ""
    node.get_logger().info(f"H2 Mock ROS 2 Robot running on domain {args.domain} @ {args.rate:.0f} Hz{gz_note}")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if gz_bridge is not None:
            gz_bridge.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
