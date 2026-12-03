"""Shared pytest fixtures and requirement traceability JUnit XML hooks."""
from __future__ import annotations

import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)


def pytest_configure(config):
    config.addinivalue_line("markers", "req(*ids): requirement IDs verified by this test")
    config.addinivalue_line("markers", "ros: requires ROS 2 Python packages (rclpy)")


def pytest_collection_modifyitems(config, items):
    try:
        import rclpy  # noqa: F401
        have_ros = True
    except ImportError:
        have_ros = False

    for item in items:
        for m in item.iter_markers("req"):
            for rid in m.args:
                item.user_properties.append(("req", rid))
        doc = (getattr(item.function, "__doc__", None) or "").strip()
        if doc:
            item.user_properties.append(("doc", " ".join(doc.split())))
        if not have_ros and item.get_closest_marker("ros"):
            item.add_marker(pytest.mark.skip(reason="rclpy not available"))
