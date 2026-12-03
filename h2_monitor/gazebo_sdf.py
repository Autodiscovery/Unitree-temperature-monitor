"""Gazebo Harmonic SDF world builder for the 31-DoF Unitree H2 humanoid.

Converts `assets/h2/H2.urdf` into a standalone Gazebo Harmonic (`gz sim`) world
with:
  - Photo-matched PBR materials (metallic silver-grey titanium shells, porcelain
    bionic head, and deep matte obsidian joints/hands/waist/neck)
  - Absolute `file://` mesh URIs so Gazebo resolves STLs regardless of cwd
  - Gravity compensation on links so the full 31-DoF kinematic & FSM state tracks
    cleanly without requiring an external low-level RL balancer
  - `gz-sim-joint-position-controller-system` attached to every revolute joint
  - `gz-sim-joint-state-publisher-system` for Gazebo joint telemetry
  - Studio lighting and light ground plane
"""
from __future__ import annotations

import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_URDF_PATH = REPO_ROOT / "assets" / "h2" / "H2.urdf"
DEFAULT_SDF_OUT = REPO_ROOT / "sim" / "gazebo" / "h2_world.sdf"

_LINK_MAT_PBR: dict[str, dict[str, str]] = {
    "dark": {
        "rgba": "0.14 0.16 0.19 1",
        "specular": "0.22 0.25 0.30 1",
        "metalness": "0.18",
        "roughness": "0.60",
    },
    "face_pearl": {
        "rgba": "0.86 0.88 0.91 1",
        "specular": "0.32 0.35 0.40 1",
        "metalness": "0.10",
        "roughness": "0.38",
    },
    "white": {
        "rgba": "0.72 0.75 0.79 1",
        "specular": "0.48 0.52 0.58 1",
        "metalness": "0.22",
        "roughness": "0.42",
    },
}


def _find_gz_binary() -> str:
    gz_bin = shutil.which("gz") or "/opt/ros/jazzy/opt/gz_tools_vendor/bin/gz"
    if not Path(gz_bin).exists():
        raise RuntimeError("Gazebo CLI (`gz`) not found on PATH; source ROS 2 / gz-sim.")
    return gz_bin


def _urdf_link_materials(urdf_path: Path) -> dict[str, str]:
    root = ET.parse(urdf_path).getroot()
    mapping: dict[str, str] = {}
    for link in root.findall("link"):
        name = link.attrib.get("name", "")
        vis = link.find("visual")
        if vis is not None:
            mat = vis.find("material")
            if mat is not None and mat.attrib.get("name"):
                mapping[name] = mat.attrib["name"]
    return mapping


def _apply_pbr_material(material_el: ET.Element, spec: dict[str, str]) -> None:
    material_el.clear()
    amb = ET.SubElement(material_el, "ambient")
    amb.text = spec["rgba"]
    diff = ET.SubElement(material_el, "diffuse")
    diff.text = spec["rgba"]
    sp = ET.SubElement(material_el, "specular")
    sp.text = spec["specular"]
    pbr = ET.SubElement(material_el, "pbr")
    metal = ET.SubElement(pbr, "metal")
    m = ET.SubElement(metal, "metalness")
    m.text = spec["metalness"]
    r = ET.SubElement(metal, "roughness")
    r.text = spec["roughness"]


def _add_plugin(parent: ET.Element, filename: str, name: str, children: list[tuple[str, str]] | None = None) -> ET.Element:
    plug = ET.SubElement(parent, "plugin", {"filename": filename, "name": name})
    for tag, text in children or []:
        el = ET.SubElement(plug, tag)
        el.text = text
    return plug


def build_h2_world_sdf(urdf_path: Path | None = None, out_path: Path | None = None) -> Path:
    """Convert H2.urdf via `gz sdf -p`, add PBR materials + 31 joint controllers, and write world SDF."""
    urdf = Path(urdf_path) if urdf_path else DEFAULT_URDF_PATH
    out = Path(out_path) if out_path else DEFAULT_SDF_OUT
    out.parent.mkdir(parents=True, exist_ok=True)

    gz_bin = _find_gz_binary()
    proc = subprocess.run([gz_bin, "sdf", "-p", str(urdf)], check=False, capture_output=True, text=True)
    raw = proc.stdout
    idx = raw.find("<sdf")
    if idx < 0 or "</sdf>" not in raw:
        raise RuntimeError(f"`gz sdf -p` failed (rc={proc.returncode}): {proc.stderr[:400]}")
    converted_root = ET.fromstring(raw[idx:])
    model = converted_root.find("model")
    if model is None:
        raise RuntimeError("Converted SDF contains no <model> element")

    link_mats = _urdf_link_materials(urdf)
    meshes_dir = (urdf.parent / "meshes").resolve()

    # Initial standing height & clean orientation
    pose = model.find("pose")
    if pose is None:
        pose = ET.Element("pose")
        model.insert(0, pose)
    pose.text = "0 0 1.04 0 0 0"

    # Deduplicate repeated <frame name="..."/> entries (e.g. duplicate camera frame)
    seen_frames: set[str] = set()
    for child in list(model):
        if child.tag == "frame":
            fname = child.attrib.get("name", "")
            if fname in seen_frames or child.attrib.get("attached_to") == fname:
                model.remove(child)
                continue
            seen_frames.add(fname)

    # Resolve STL URIs, stabilize floating base against torque kickback, remove self-collisions, and apply PBR materials
    for link in model.findall("link"):
        lname = link.attrib.get("name", "")
        grav = link.find("gravity")
        if grav is None:
            grav = ET.SubElement(link, "gravity")
        grav.text = "0"

        if lname == "pelvis":
            kin = link.find("kinematic")
            if kin is None:
                kin = ET.SubElement(link, "kinematic")
            kin.text = "true"

        for col in list(link.findall("collision")):
            link.remove(col)

        for uri_el in link.findall(".//mesh/uri"):
            rel = (uri_el.text or "").strip()
            if rel.startswith("meshes/"):
                rel = rel[len("meshes/"):]
            uri_el.text = (meshes_dir / rel).as_uri()

        mat_key = link_mats.get(lname, "white")
        spec = _LINK_MAT_PBR.get(mat_key, _LINK_MAT_PBR["white"])
        for vis in link.findall("visual"):
            mat_el = vis.find("material")
            if mat_el is None:
                mat_el = ET.SubElement(vis, "material")
            _apply_pbr_material(mat_el, spec)

        if lname == "head_yaw_link":
            sensor = ET.SubElement(link, "sensor", {"name": "head_camera", "type": "camera"})
            ET.SubElement(sensor, "pose").text = "0.0867 0.030 0.010 0 0 0"
            ET.SubElement(sensor, "always_on").text = "1"
            ET.SubElement(sensor, "update_rate").text = "10"
            ET.SubElement(sensor, "visualize").text = "true"
            ET.SubElement(sensor, "topic").text = "/camera/image_raw"
            cam = ET.SubElement(sensor, "camera")
            ET.SubElement(cam, "horizontal_fov").text = "1.396"
            img_el = ET.SubElement(cam, "image")
            ET.SubElement(img_el, "width").text = "640"
            ET.SubElement(img_el, "height").text = "480"
            ET.SubElement(img_el, "format").text = "R8G8B8"
            clip = ET.SubElement(cam, "clip")
            ET.SubElement(clip, "near").text = "0.1"
            ET.SubElement(clip, "far").text = "50.0"

    # Attach velocity-servo JointPositionController plugins + viscous damping for jitter-free motion
    model_name = model.attrib.get("name", "H2")
    for joint in model.findall("joint"):
        jtype = joint.attrib.get("type", "fixed")
        jname = joint.attrib.get("name", "")
        if jtype in ("revolute", "continuous") and jname:
            axis_el = joint.find("axis")
            if axis_el is not None:
                dyn_el = axis_el.find("dynamics")
                if dyn_el is None:
                    dyn_el = ET.SubElement(axis_el, "dynamics")
                damp_el = dyn_el.find("damping")
                if damp_el is None:
                    damp_el = ET.SubElement(dyn_el, "damping")
                damp_el.text = "1.5"
            _add_plugin(
                model,
                "gz-sim-joint-position-controller-system",
                "gz::sim::systems::JointPositionController",
                [
                    ("joint_name", jname),
                    ("topic", f"/model/{model_name}/joint/{jname}/cmd_pos"),
                    ("use_velocity_commands", "true"),
                    ("p_gain", "12.0"),
                    ("cmd_max", "6.0"),
                    ("initial_position", "0.0"),
                ],
            )

    _add_plugin(
        model,
        "gz-sim-joint-state-publisher-system",
        "gz::sim::systems::JointStatePublisher",
        [("topic", f"/model/{model_name}/joint_state")],
    )

    # Build studio world SDF wrapping the configured H2 model
    sdf_root = ET.Element("sdf", {"version": converted_root.attrib.get("version", "1.11")})
    world = ET.SubElement(sdf_root, "world", {"name": "h2_world"})

    physics = ET.SubElement(world, "physics", {"name": "1ms", "type": "ignored"})
    ET.SubElement(physics, "max_step_size").text = "0.004"
    ET.SubElement(physics, "real_time_factor").text = "1.0"

    _add_plugin(world, "gz-sim-physics-system", "gz::sim::systems::Physics")
    _add_plugin(world, "gz-sim-user-commands-system", "gz::sim::systems::UserCommands")
    _add_plugin(world, "gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster")
    _add_plugin(
        world,
        "gz-sim-sensors-system",
        "gz::sim::systems::Sensors",
        [("render_engine", "ogre2")],
    )

    scene = ET.SubElement(world, "scene")
    ET.SubElement(scene, "ambient").text = "0.75 0.78 0.84 1"
    ET.SubElement(scene, "background").text = "0.72 0.77 0.83 1"
    ET.SubElement(scene, "shadows").text = "true"
    ET.SubElement(scene, "grid").text = "true"

    sun = ET.SubElement(world, "light", {"type": "directional", "name": "studio_sun"})
    ET.SubElement(sun, "cast_shadows").text = "true"
    ET.SubElement(sun, "pose").text = "2.5 3.5 6.0 0 0 0"
    ET.SubElement(sun, "diffuse").text = "1.0 0.99 0.98 1"
    ET.SubElement(sun, "specular").text = "0.6 0.6 0.6 1"
    ET.SubElement(sun, "direction").text = "-0.4 -0.5 -0.8"

    fill = ET.SubElement(world, "light", {"type": "directional", "name": "studio_fill"})
    ET.SubElement(fill, "cast_shadows").text = "false"
    ET.SubElement(fill, "pose").text = "-3.0 -2.0 3.0 0 0 0"
    ET.SubElement(fill, "diffuse").text = "0.65 0.72 0.82 1"
    ET.SubElement(fill, "specular").text = "0.2 0.2 0.2 1"
    ET.SubElement(fill, "direction").text = "0.6 0.4 -0.4"

    ground = ET.SubElement(world, "model", {"name": "studio_ground"})
    ET.SubElement(ground, "static").text = "true"
    glink = ET.SubElement(ground, "link", {"name": "ground_link"})
    gcol = ET.SubElement(glink, "collision", {"name": "collision"})
    gplane = ET.SubElement(ET.SubElement(gcol, "geometry"), "plane")
    ET.SubElement(gplane, "normal").text = "0 0 1"
    ET.SubElement(gplane, "size").text = "40 40"
    gvis = ET.SubElement(glink, "visual", {"name": "visual"})
    vplane = ET.SubElement(ET.SubElement(gvis, "geometry"), "plane")
    ET.SubElement(vplane, "normal").text = "0 0 1"
    ET.SubElement(vplane, "size").text = "40 40"
    gmat = ET.SubElement(gvis, "material")
    ET.SubElement(gmat, "ambient").text = "0.48 0.53 0.60 1"
    ET.SubElement(gmat, "diffuse").text = "0.48 0.53 0.60 1"
    ET.SubElement(gmat, "specular").text = "0.08 0.08 0.08 1"

    for pname, ppose, prgba in (
        ("landmark_ne", "3.5 1.2 0.75 0 0 0", "0.06 0.65 0.91 1"),
        ("landmark_se", "3.5 -1.2 0.75 0 0 0", "0.96 0.62 0.04 1"),
        ("landmark_n", "0.0 3.8 0.75 0 0 0", "0.06 0.73 0.51 1"),
        ("landmark_s", "0.0 -3.8 0.75 0 0 0", "0.94 0.27 0.27 1"),
        ("landmark_w", "-3.5 0.0 0.75 0 0 0", "0.55 0.36 0.96 1"),
    ):
        pm = ET.SubElement(world, "model", {"name": pname})
        ET.SubElement(pm, "static").text = "true"
        ET.SubElement(pm, "pose").text = ppose
        pl = ET.SubElement(pm, "link", {"name": "link"})
        pvis = ET.SubElement(pl, "visual", {"name": "visual"})
        pbox = ET.SubElement(ET.SubElement(pvis, "geometry"), "box")
        ET.SubElement(pbox, "size").text = "0.35 0.35 1.5"
        pmat = ET.SubElement(pvis, "material")
        ET.SubElement(pmat, "ambient").text = prgba
        ET.SubElement(pmat, "diffuse").text = prgba

    for sname, spose, ssize, srgba in (
        ("ground_strip_x", "0 0 0.002 0 0 0", "14.0 0.08 0.004", "0.28 0.36 0.48 1"),
        ("ground_strip_y", "0 0 0.002 0 0 0", "0.08 14.0 0.004", "0.36 0.42 0.52 1"),
    ):
        sm = ET.SubElement(world, "model", {"name": sname})
        ET.SubElement(sm, "static").text = "true"
        ET.SubElement(sm, "pose").text = spose
        sl = ET.SubElement(sm, "link", {"name": "link"})
        svis = ET.SubElement(sl, "visual", {"name": "visual"})
        sbox = ET.SubElement(ET.SubElement(svis, "geometry"), "box")
        ET.SubElement(sbox, "size").text = ssize
        smat = ET.SubElement(svis, "material")
        ET.SubElement(smat, "ambient").text = srgba
        ET.SubElement(smat, "diffuse").text = srgba

    world.append(model)

    ET.indent(sdf_root, space="  ")
    xml_bytes = ET.tostring(sdf_root, encoding="utf-8", xml_declaration=True)
    out.write_bytes(xml_bytes + b"\n")
    return out


def main() -> None:
    path = build_h2_world_sdf()
    print(f"Generated Gazebo Harmonic H2 world: {path}")


if __name__ == "__main__":
    main()
