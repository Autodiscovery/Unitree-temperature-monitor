"""ROS 2 transport and on-demand ActiveTopicScanner tests."""
from __future__ import annotations

import os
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


@pytest.mark.req("REQ-012")
def test_sanitize_cyclonedds_uri_clears_missing_file_and_keeps_valid(monkeypatch, tmp_path):
    """Missing file:// CYCLONEDDS_URI is cleared with warning; valid file:// and inline XML are kept."""
    missing = tmp_path / "missing_cyclonedds.xml"
    monkeypatch.setenv("CYCLONEDDS_URI", f"file://{missing}")
    warn = r2t.sanitize_cyclonedds_uri()
    assert warn is not None and "missing_cyclonedds.xml" in warn
    assert "CYCLONEDDS_URI" not in os.environ

    inline_xml = "<CycloneDDS><Domain><General/></Domain></CycloneDDS>"
    monkeypatch.setenv("CYCLONEDDS_URI", inline_xml)
    assert r2t.sanitize_cyclonedds_uri() is None
    assert os.environ.get("CYCLONEDDS_URI") == inline_xml

    valid_xml = tmp_path / "cyclonedds.xml"
    valid_xml.write_text("<CycloneDDS/>", encoding="utf-8")
    monkeypatch.setenv("CYCLONEDDS_URI", f"file://{valid_xml}")
    assert r2t.sanitize_cyclonedds_uri() is None
    assert os.environ.get("CYCLONEDDS_URI") == f"file://{valid_xml}"


@pytest.mark.req("REQ-012")
def test_gazebo_sdf_builder_has_31_joints_and_valid_xml(tmp_path):
    """Gazebo SDF world builder converts H2.urdf with 31 joint controllers and unique frames."""
    import xml.etree.ElementTree as ET
    from h2_monitor.gazebo_sdf import build_h2_world_sdf

    sdf_path = build_h2_world_sdf(out_path=tmp_path / "h2_world.sdf")
    assert sdf_path.is_file()
    root = ET.parse(sdf_path).getroot()
    world = root.find("world")
    assert world is not None and world.attrib.get("name") == "h2_world"
    model = world.find("model[@name='H2']")
    assert model is not None

    jp_plugins = [
        p for p in model.findall("plugin")
        if p.attrib.get("filename") == "gz-sim-joint-position-controller-system"
    ]
    assert len(jp_plugins) == 31

    frame_names = [f.attrib.get("name") for f in model.findall("frame")]
    assert len(frame_names) == len(set(frame_names))
