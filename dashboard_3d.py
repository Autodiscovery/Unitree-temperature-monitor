#!/usr/bin/env python3
"""Unitree H2 EDU (and G1/H1) Web-Based 3D Status & Command Console.

Thin launcher delegating to h2_monitor.server so CLI invocations,
start_h2_monitor.sh, and systemd h2-status-monitor.service work identically.
"""

from h2_monitor.server import create_app, main

__all__ = ["create_app", "main"]

if __name__ == "__main__":
    main()
