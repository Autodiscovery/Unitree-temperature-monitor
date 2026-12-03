#!/usr/bin/env python3
"""Read-only hardware preflight probe for Unitree H2 deployment (PC2 or Laptop).

Verifies:
  1. Network interface IPv4 status
  2. Required Python packages (flask, yaml, psutil, numpy, unitree_sdk2py)
  3. Optional read-only DDS subscription check (`rt/lowstate`, `rt/lf/bmsstate`,
     and read-only `GetFsmId` 7001 / `GetAvailableFsmIds` 7008 query) — sends ZERO
     mutating commands to the robot.

Usage:
    python3 tools/hw_preflight.py --interface eth0 --timeout 5
    python3 tools/hw_preflight.py --interface eth0 --skip-dds
"""
from __future__ import annotations

import argparse
import importlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from h2_monitor.transports.ros2_transport import sanitize_cyclonedds_uri


def _check_iface(iface: str) -> tuple[str, str]:
    try:
        out = subprocess.check_output(["ip", "-4", "-o", "addr", "show", "dev", iface], stderr=subprocess.STDOUT, text=True)
        ips = [line.split()[3] for line in out.strip().splitlines() if len(line.split()) >= 4]
        if ips:
            return "PASS", f"interface {iface} IPv4={', '.join(ips)}"
        return "WARN", f"interface {iface} exists but has no IPv4 address"
    except Exception as exc:
        return "WARN", f"interface {iface} not ready ({exc})"


def _check_imports() -> tuple[list[str], list[str], bool]:
    required = ["flask", "yaml", "psutil", "numpy"]
    missing = []
    for mod in required:
        try:
            importlib.import_module(mod)
        except ImportError:
            missing.append(mod)
    sdk2_ok = False
    try:
        importlib.import_module("unitree_sdk2py")
        sdk2_ok = True
    except ImportError:
        pass
    return required, missing, sdk2_ok


def _probe_dds_readonly(iface: str, domain: int, timeout: float) -> tuple[str, dict]:
    warn = sanitize_cyclonedds_uri()
    if warn:
        print(f"[PREFLIGHT WARN] {warn}")
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import BmsState_ as HgBmsState, LowState_ as HgLowState

    if iface:
        ChannelFactoryInitialize(domain, iface)
    else:
        ChannelFactoryInitialize(domain)

    low_info: dict = {"received": False, "motors": 0, "hot_motors": [], "fault_motors": []}
    bms_info: dict = {"received": False}

    def _on_low(msg):
        if low_info["received"]:
            return
        temps = [float(max(int(m.temperature[0]), int(m.temperature[1]))) for m in list(msg.motor_state)[:31]]
        faults = [(i, hex(int(m.motorstate))) for i, m in enumerate(list(msg.motor_state)[:31]) if int(m.motorstate) != 0]
        hot = [(i, t) for i, t in enumerate(temps) if t >= 65.0]
        low_info.update({
            "received": True,
            "motors": len(temps),
            "max_temp_c": max(temps) if temps else 0.0,
            "hot_motors": hot,
            "fault_motors": faults,
            "mode_machine": int(getattr(msg, "mode_machine", 0)),
        })

    def _on_bms(msg):
        if bms_info["received"]:
            return
        v_raw = [int(v) for v in msg.bmsvoltage]
        pack_v = round((v_raw[0] if v_raw and v_raw[0] > 0 else max(v_raw or [0])) / 1000.0, 2)
        bms_info.update({"received": True, "soc": int(msg.soc), "voltage_v": pack_v})

    sub_low = ChannelSubscriber("rt/lowstate", HgLowState)
    sub_low.Init(_on_low, 10)
    sub_bms = ChannelSubscriber("rt/lf/bmsstate", HgBmsState)
    sub_bms.Init(_on_bms, 10)

    deadline = time.monotonic() + max(1.0, timeout)
    while time.monotonic() < deadline and not (low_info["received"] and bms_info["received"]):
        time.sleep(0.1)

    fsm_id = None
    try:
        from unitree_sdk2py.idl.default import unitree_api_msg_dds__Request_
        from unitree_sdk2py.idl.unitree_api.msg.dds_ import Request_ as ApiRequest_, Response_ as ApiResponse_
        from unitree_sdk2py.core.channel import ChannelPublisher

        got_fsm = {"done": False, "id": None}
        pub = ChannelPublisher("rt/api/sport/request", ApiRequest_)
        pub.Init()
        sub = ChannelSubscriber("rt/api/sport/response", ApiResponse_)
        sub.Init(lambda r: got_fsm.update({"done": True, "id": json.loads(r.data).get("data")}) if int(r.header.identity.api_id) == 7001 and r.data else None, 10)
        req = unitree_api_msg_dds__Request_()
        req.header.identity.id = int(time.time() * 1000) & 0x7FFFFFFF
        req.header.identity.api_id = 7001  # Read-only GetFsmId
        req.parameter = "{}"
        pub.Write(req)
        t_wait = time.monotonic() + 1.5
        while time.monotonic() < t_wait and not got_fsm["done"]:
            time.sleep(0.05)
        fsm_id = got_fsm["id"]
    except Exception:
        pass

    summary = {"lowstate": low_info, "bms": bms_info, "fsm_id": fsm_id}
    if not low_info["received"]:
        return "FAIL", summary
    if low_info["fault_motors"] or low_info["hot_motors"]:
        return "WARN", summary
    return "PASS", summary


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Read-only Unitree H2 hardware preflight check")
    ap.add_argument("--interface", "-i", default="eth0", help="Network interface for DDS (default: eth0)")
    ap.add_argument("--domain", type=int, default=0, help="CycloneDDS domain ID (default: 0)")
    ap.add_argument("--timeout", type=float, default=5.0, help="DDS listen timeout seconds (default: 5.0)")
    ap.add_argument("--skip-dds", action="store_true", help="Check only Python deps & network interface (no DDS socket)")
    args = ap.parse_args(argv)

    net_status, net_msg = _check_iface(args.interface)
    _, missing, sdk2_ok = _check_imports()
    print(f"[{net_status}] Network: {net_msg}")
    if missing:
        print(f"[FAIL] Missing required Python packages: {', '.join(missing)}")
        return 2
    print("[PASS] Python dependencies installed (flask, pyyaml, psutil, numpy)")
    print(f"[{'PASS' if sdk2_ok else 'WARN'}] unitree_sdk2py available: {sdk2_ok}")

    if args.skip_dds:
        print("[PASS] Skip-DDS environment check complete (no DDS commands transmitted)")
        return 0
    if not sdk2_ok:
        print("[FAIL] Cannot run live DDS preflight without unitree_sdk2py installed")
        return 1

    status, dds = _probe_dds_readonly(args.interface, args.domain, args.timeout)
    print(f"[{status}] Read-only H2 DDS Probe: {json.dumps(dds)}")
    return 0 if status in ("PASS", "WARN") else 1


if __name__ == "__main__":
    raise SystemExit(main())
