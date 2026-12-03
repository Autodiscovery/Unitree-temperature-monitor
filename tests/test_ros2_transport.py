"""ROS 2 transport and on-demand ActiveTopicScanner tests."""
from __future__ import annotations

import types
import pytest

from h2_monitor.transports import ros2_transport as r2t


class _FakeNode:
    def __init__(self, graph):
        self.graph = graph
        self.subs = []

    def get_topic_names_and_types(self):
        return [(t, [ty]) for t, ty, _ in self.graph]

    def count_publishers(self, t):
        return next(n for tt, _, n in self.graph if tt == t)

    def create_subscription(self, cls, topic, cb, qos, raw=False):
        assert raw is True
        s = types.SimpleNamespace(topic=topic, cb=cb)
        self.subs.append(s)
        return s

    def destroy_subscription(self, s):
        self.subs.remove(s)


@pytest.mark.req("REQ-014", "REQ-012")
def test_active_topic_scanner_drops_subscriptions_after_6s_idle(monkeypatch):
    """ActiveTopicScanner subscribes only while watched and drops all subs within 6 s of idle."""
    monkeypatch.setattr(r2t, "get_message", lambda ty: object())
    node = _FakeNode([
        ("/api/sport/request", "unitree_api/msg/Request", 1),
        ("/rosout", "rcl_interfaces/msg/Log", 2),
        ("/dead_topic", "std_msgs/msg/String", 0),
    ])
    sc = r2t.ActiveTopicScanner(node)
    assert sc.tick(now=100.0) is None and node.subs == []

    sc.touch(now=100.0)
    rows = sc.tick(now=101.0)
    assert [r["topic"] for r in rows] == ["/api/sport/request"]
    assert len(node.subs) == 1
    node.subs[0].cb(b"abcd" * 25)
    rows2 = sc.tick(now=102.0)
    assert rows2[0]["hz"] == 1.0 and rows2[0]["kbps"] > 0

    # After > 6 s idle, subscriptions are destroyed
    assert sc.tick(now=106.5) is None and node.subs == []


@pytest.mark.ros
@pytest.mark.req("REQ-012")
def test_ros2_transport_and_mock_imports():
    """ROS 2 rclpy environment imports Ros2Transport and mock_ros2_robot cleanly."""
    import rclpy  # noqa: F401
    from h2_monitor.mock_ros2_robot import main as mock_main  # noqa: F401

    tr = r2t.Ros2Transport(domain_id=42)
    assert tr.name == "ros2" and tr.domain_id == 42
