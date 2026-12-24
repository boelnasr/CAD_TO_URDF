from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest

from cad2urdf.core.config.loader import origin_from_xyz_rpy
from cad2urdf.core.kinematic.model import (
    InertialOverride,
    Joint,
    Link,
    Robot,
)
from cad2urdf.core.urdf.emit import emit_urdf


def _two_link_robot() -> Robot:
    base = Link(
        name="base",
        visual_mesh_path=Path("meshes/visual/base.stl"),
        collision_mesh_path=Path("meshes/collision/base.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    tip = Link(
        name="tip",
        visual_mesh_path=Path("meshes/visual/tip.stl"),
        collision_mesh_path=Path("meshes/collision/tip.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    j = Joint(
        name="j1",
        type="revolute",
        parent="base",
        child="tip",
        axis=np.array([0.0, 0.0, 1.0]),
        origin=np.eye(4),
        limit_lower=-3.14,
        limit_upper=3.14,
        effort=10.0,
        velocity=2.0,
    )
    return Robot(
        name="my_arm", base_link="base", links={"base": base, "tip": tip}, joints={"j1": j}
    )


def test_emit_urdf_writes_root_element_with_robot_name(tmp_path: Path) -> None:
    out = tmp_path / "robot.urdf"
    emit_urdf(_two_link_robot(), out, package_name="my_pkg")
    tree = ET.parse(out)
    root = tree.getroot()
    assert root.tag == "robot"
    assert root.attrib["name"] == "my_arm"


def test_emit_urdf_emits_two_links_one_joint(tmp_path: Path) -> None:
    out = tmp_path / "robot.urdf"
    emit_urdf(_two_link_robot(), out, package_name="my_pkg")
    tree = ET.parse(out)
    root = tree.getroot()
    assert len(root.findall("link")) == 2
    assert len(root.findall("joint")) == 1
    j = root.find("joint")
    assert j is not None
    assert j.attrib["type"] == "revolute"
    limit = j.find("limit")
    assert limit is not None
    assert limit.attrib["lower"] == "-3.14"


def test_emit_urdf_uses_package_uri_for_meshes(tmp_path: Path) -> None:
    out = tmp_path / "robot.urdf"
    emit_urdf(_two_link_robot(), out, package_name="my_pkg")
    text = out.read_text()
    assert "package://my_pkg/meshes/visual/base.stl" in text
    assert "package://my_pkg/meshes/collision/tip.stl" in text


def test_emit_urdf_is_deterministic(tmp_path: Path) -> None:
    out_a = tmp_path / "a.urdf"
    out_b = tmp_path / "b.urdf"
    emit_urdf(_two_link_robot(), out_a, package_name="p")
    emit_urdf(_two_link_robot(), out_b, package_name="p")
    assert out_a.read_bytes() == out_b.read_bytes()


def test_emit_urdf_skips_axis_for_fixed_joints(tmp_path: Path) -> None:
    base = Link(
        name="base",
        visual_mesh_path=Path("meshes/visual/base.stl"),
        collision_mesh_path=Path("meshes/collision/base.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    tip = Link(
        name="tip",
        visual_mesh_path=Path("meshes/visual/tip.stl"),
        collision_mesh_path=Path("meshes/collision/tip.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    j = Joint(
        name="weld",
        type="fixed",
        parent="base",
        child="tip",
        axis=np.array([1.0, 0.0, 0.0]),
        origin=np.eye(4),
    )
    robot = Robot(
        name="welded", base_link="base", links={"base": base, "tip": tip}, joints={"weld": j}
    )
    out = tmp_path / "r.urdf"
    emit_urdf(robot, out, package_name="p")
    tree = ET.parse(out)
    joint_el = tree.getroot().find("joint")
    assert joint_el is not None
    # fixed joints don't need axis or limits
    assert joint_el.find("axis") is None
    assert joint_el.find("limit") is None


# ---------------------------------------------------------------------------
# New tests for Codex code-review findings
# ---------------------------------------------------------------------------


def _simple_two_link_robot(joint: Joint) -> Robot:
    """Helper: build a minimal Robot around the given joint."""
    base = Link(
        name="base",
        visual_mesh_path=Path("meshes/visual/base.stl"),
        collision_mesh_path=Path("meshes/collision/base.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    tip = Link(
        name="tip",
        visual_mesh_path=Path("meshes/visual/tip.stl"),
        collision_mesh_path=Path("meshes/collision/tip.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    return Robot(
        name="test_arm",
        base_link="base",
        links={"base": base, "tip": tip},
        joints={joint.name: joint},
    )


def test_emit_urdf_rejects_revolute_without_limits(tmp_path: Path) -> None:
    """P1: revolute joint with any None limit fields must raise ValueError."""
    j = Joint(
        name="j_no_limits",
        type="revolute",
        parent="base",
        child="tip",
        axis=np.array([0.0, 0.0, 1.0]),
        origin=np.eye(4),
        # All limit fields default to None
    )
    out = tmp_path / "robot.urdf"
    with pytest.raises(ValueError, match="revolute/prismatic joints require"):
        emit_urdf(_simple_two_link_robot(j), out, package_name="p")


def test_emit_urdf_rejects_absolute_mesh_path(tmp_path: Path) -> None:
    """P2: absolute visual_mesh_path must raise ValueError before creating a broken URI."""
    base = Link(
        name="base",
        visual_mesh_path=Path("/tmp/abs.stl"),  # absolute — forbidden
        collision_mesh_path=Path("meshes/collision/base.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    tip = Link(
        name="tip",
        visual_mesh_path=Path("meshes/visual/tip.stl"),
        collision_mesh_path=Path("meshes/collision/tip.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    j = Joint(
        name="j1",
        type="revolute",
        parent="base",
        child="tip",
        axis=np.array([0.0, 0.0, 1.0]),
        origin=np.eye(4),
        limit_lower=-3.14,
        limit_upper=3.14,
        effort=10.0,
        velocity=2.0,
    )
    robot = Robot(
        name="bad_mesh_arm",
        base_link="base",
        links={"base": base, "tip": tip},
        joints={"j1": j},
    )
    out = tmp_path / "robot.urdf"
    with pytest.raises(ValueError, match="mesh path must be relative"):
        emit_urdf(robot, out, package_name="p")


def test_emit_urdf_skips_axis_for_floating_joints(tmp_path: Path) -> None:
    """P2: floating joints must NOT emit an <axis> element."""
    j = Joint(
        name="j_float",
        type="floating",
        parent="base",
        child="tip",
        axis=np.array([1.0, 0.0, 0.0]),  # field required by dataclass; must not appear in XML
        origin=np.eye(4),
    )
    out = tmp_path / "robot.urdf"
    emit_urdf(_simple_two_link_robot(j), out, package_name="p")
    tree = ET.parse(out)
    joint_el = tree.getroot().find("joint")
    assert joint_el is not None
    assert joint_el.attrib["type"] == "floating"
    assert joint_el.find("axis") is None


def test_emit_urdf_includes_color_for_known_material(tmp_path: Path) -> None:
    """P3: robot-level <material> must contain a <color rgba=...> for known materials."""
    out = tmp_path / "robot.urdf"
    emit_urdf(_two_link_robot(), out, package_name="p")
    tree = ET.parse(out)
    root = tree.getroot()
    # There should be exactly one top-level material declaration (both links share aluminum_6061)
    mat_els = root.findall("material")
    assert len(mat_els) == 1
    color_el = mat_els[0].find("color")
    assert color_el is not None, "<color> element missing inside <material>"
    rgba = color_el.attrib["rgba"]
    # aluminum_6061: [0.85, 0.85, 0.88, 1.0] → "0.85 0.85 0.88 1"
    parts = rgba.split()
    assert len(parts) == 4
    assert abs(float(parts[0]) - 0.85) < 1e-6
    assert abs(float(parts[2]) - 0.88) < 1e-6


def test_emit_urdf_pitch_is_finite_for_numerical_drift(tmp_path: Path) -> None:
    """P3: |R[2,0]| slightly above 1 must not produce NaN."""
    # Construct a joint whose rotation has R[2,0] = -1.0000001 (outside [-1, 1])
    origin = np.eye(4)
    origin[2, 0] = 1.0000001  # so -R[2,0] = -1.0000001
    j = Joint(
        name="j_drift",
        type="revolute",
        parent="base",
        child="tip",
        axis=np.array([0.0, 0.0, 1.0]),
        origin=origin,
        limit_lower=-3.14,
        limit_upper=3.14,
        effort=10.0,
        velocity=2.0,
    )
    out = tmp_path / "robot.urdf"
    emit_urdf(_simple_two_link_robot(j), out, package_name="p")
    # Parse and verify the rpy attribute is finite (no "nan")
    tree = ET.parse(out)
    joint_el = tree.getroot().find("joint")
    assert joint_el is not None
    origin_el = joint_el.find("origin")
    assert origin_el is not None
    rpy_str = origin_el.attrib["rpy"]
    rpy_vals = [float(v) for v in rpy_str.split()]
    assert all(np.isfinite(rpy_vals)), f"Non-finite RPY values: {rpy_vals}"


def test_emit_urdf_rejects_mesh_path_with_dotdot(tmp_path: Path) -> None:
    """P2: mesh path with '..' segments must raise ValueError to prevent package traversal."""
    base = Link(
        name="base",
        visual_mesh_path=Path("../escape/evil.stl"),  # traversal path — forbidden
        collision_mesh_path=Path("meshes/collision/base.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    tip = Link(
        name="tip",
        visual_mesh_path=Path("meshes/visual/tip.stl"),
        collision_mesh_path=Path("meshes/collision/tip.stl"),
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )
    j = Joint(
        name="j1",
        type="revolute",
        parent="base",
        child="tip",
        axis=np.array([0.0, 0.0, 1.0]),
        origin=np.eye(4),
        limit_lower=-3.14,
        limit_upper=3.14,
        effort=10.0,
        velocity=2.0,
    )
    robot = Robot(
        name="traversal_arm",
        base_link="base",
        links={"base": base, "tip": tip},
        joints={"j1": j},
    )
    out = tmp_path / "robot.urdf"
    with pytest.raises(ValueError, match=r"must not contain '\.\.' segments"):
        emit_urdf(robot, out, package_name="p")


def test_emit_urdf_inertial_round_trips_thin_plate_issue23(tmp_path: Path) -> None:
    """A 0.3 mm steel sheet has Ixx + Iyy only ~3e-9 kg*m^2 above Izz, so
    rounding each diagonal term to 6 significant digits flips the triangle
    inequality and simulators reject the tensor. Inertial values must round-trip."""
    import trimesh

    from cad2urdf.core.inertia.compute import compute_inertial

    plate = trimesh.creation.box(extents=[0.25, 0.31, 0.0003])  # metres
    mass, com, inertia = compute_inertial(plate, 7850.0, InertialOverride())
    link = Link(
        name="plate",
        visual_mesh_path=Path("meshes/visual/plate.stl"),
        collision_mesh_path=Path("meshes/collision/plate.stl"),
        material_density=7850.0,
        material_name="steel_1018",
        inertial_override=InertialOverride(mass=mass, com=com, inertia=inertia),
        origin=np.eye(4),
    )
    out = tmp_path / "plate.urdf"
    emit_urdf(Robot("r", "plate", {"plate": link}, {}), out, package_name="pkg")

    inertial = ET.parse(out).getroot().find("link/inertial")
    assert inertial is not None
    i_el = inertial.find("inertia")
    m_el = inertial.find("mass")
    o_el = inertial.find("origin")
    assert i_el is not None and m_el is not None and o_el is not None
    ixx, iyy, izz = (float(i_el.attrib[k]) for k in ("ixx", "iyy", "izz"))
    assert ixx + iyy - izz >= 0.0
    emitted = {
        "ixx": ixx,
        "ixy": float(i_el.attrib["ixy"]),
        "ixz": float(i_el.attrib["ixz"]),
        "iyy": iyy,
        "iyz": float(i_el.attrib["iyz"]),
        "izz": izz,
    }
    expected = {
        "ixx": inertia[0, 0],
        "ixy": inertia[0, 1],
        "ixz": inertia[0, 2],
        "iyy": inertia[1, 1],
        "iyz": inertia[1, 2],
        "izz": inertia[2, 2],
    }
    for key, value in expected.items():
        assert emitted[key] == pytest.approx(value, rel=1e-12, abs=0.0), key
    assert float(m_el.attrib["value"]) == pytest.approx(mass, rel=1e-12, abs=0.0)
    emitted_com = [float(v) for v in o_el.attrib["xyz"].split()]
    assert emitted_com == pytest.approx(list(com), rel=1e-12, abs=0.0)


def _emit_joint_element(joint: Joint, tmp_path: Path) -> ET.Element:
    out = tmp_path / "robot.urdf"
    emit_urdf(_simple_two_link_robot(joint), out, package_name="p")
    el = ET.parse(out).getroot().find("joint")
    assert el is not None
    return el


def _emitted_origin(origin: np.ndarray, tmp_path: Path) -> tuple[str, str]:
    joint = Joint("j", "fixed", "base", "tip", np.array([1.0, 0.0, 0.0]), origin=origin)
    el = _emit_joint_element(joint, tmp_path).find("origin")
    assert el is not None
    return el.attrib["xyz"], el.attrib["rpy"]


def _rebuild(xyz: str, rpy: str) -> np.ndarray:
    return origin_from_xyz_rpy([float(v) for v in xyz.split()], [float(v) for v in rpy.split()])


def test_joint_limits_round_trip_exactly(tmp_path: Path) -> None:
    joint = Joint(
        "j",
        "revolute",
        "base",
        "tip",
        np.array([0.0, 0.0, 1.0]),
        limit_lower=-4.71238898,
        limit_upper=1.23456789012345,
        effort=1234567.5,
        velocity=2.26892803,
    )
    limit = _emit_joint_element(joint, tmp_path).find("limit")
    assert limit is not None
    assert limit.attrib == {
        "lower": "-4.71238898",
        "upper": "1.23456789012345",
        "effort": "1234567.5",
        "velocity": "2.26892803",
    }


@pytest.mark.parametrize(
    ("rpy", "expected"),
    [
        ([1.5707963, 0.0, 0.0], "1.5707963 0 0"),
        ([0.0, 1.5707963, 0.0], "0 1.5707963 0"),
        ([0.0, 0.0, 1.5707963], "0 0 1.5707963"),
        ([0.0, -1.5707963, 0.0], "0 -1.5707963 0"),
        ([-0.0, -0.0, -0.0], "0 0 0"),
    ],
)
def test_user_rpy_is_emitted_without_float_noise(
    rpy: list[float], expected: str, tmp_path: Path
) -> None:
    xyz_text, rpy_text = _emitted_origin(
        origin_from_xyz_rpy([0.123456789, -1e-17, -0.0], rpy), tmp_path
    )
    assert rpy_text == expected
    assert xyz_text == "0.123456789 0 0"


def test_axis_is_emitted_with_12_digits_and_no_negative_zero(tmp_path: Path) -> None:
    axis = np.array([1.0, -1e-17, 1.0]) / np.sqrt(2.0)
    el = _emit_joint_element(Joint("j", "continuous", "base", "tip", axis), tmp_path).find("axis")
    assert el is not None
    assert el.attrib["xyz"] == "0.707106781187 0 0.707106781187"


# 12 significant digits leave up to 5e-12 rad per angle.
_ROTATION_ATOL = 2e-11


def test_emitted_rpy_rebuilds_random_rotations(tmp_path: Path) -> None:
    rng = np.random.default_rng(0)
    for _ in range(200):
        q, _r = np.linalg.qr(rng.normal(size=(3, 3)))
        origin = np.eye(4)
        origin[:3, :3] = q * np.sign(np.linalg.det(q))
        origin[:3, 3] = rng.uniform(-1.0, 1.0, size=3)
        rebuilt = _rebuild(*_emitted_origin(origin, tmp_path))
        assert np.allclose(rebuilt, origin, rtol=0.0, atol=_ROTATION_ATOL)


@pytest.mark.parametrize("sign", [1.0, -1.0])
@pytest.mark.parametrize("offset", [0.0, 1e-14, 1e-11, 1e-9, 2.7e-8, 9e-7, 1.1e-6, 1e-4])
def test_emitted_rpy_rebuilds_rotation_near_gimbal_lock(
    offset: float, sign: float, tmp_path: Path
) -> None:
    pitch = sign * (np.pi / 2 - offset)
    exact = origin_from_xyz_rpy([0.0, 0.0, 0.0], [0.3, pitch, -1.1])
    # The same pose as a product, i.e. with the roundoff a CAD transform chain has.
    turn = origin_from_xyz_rpy([0.0, 0.0, 0.0], [0.7, 0.2, 0.4])
    composed = turn @ (turn.T @ exact)
    for origin in (exact, composed):
        rebuilt = _rebuild(*_emitted_origin(origin, tmp_path))
        assert np.allclose(rebuilt, origin, rtol=0.0, atol=_ROTATION_ATOL)


def test_exact_gimbal_lock_puts_the_free_angle_in_roll(tmp_path: Path) -> None:
    origin = origin_from_xyz_rpy([0.0, 0.0, 0.0], [0.3, np.pi / 2, 0.1])
    _, rpy = _emitted_origin(origin, tmp_path)
    roll, pitch, yaw = (float(v) for v in rpy.split())
    assert (roll, pitch) == pytest.approx((0.2, np.pi / 2), abs=1e-11)
    assert yaw == 0.0


def test_emit_urdf_warning_names_the_link(tmp_path: Path, caplog) -> None:
    """An absolute mesh is integrated in the emitter; its URI is then rejected."""
    import trimesh

    cube = trimesh.creation.box(extents=(1.0, 1.0, 1.0))
    stl = tmp_path / "mesh_file.stl"
    trimesh.Trimesh(cube.vertices, cube.faces[1:], process=False).export(str(stl))
    link = Link("upper_arm", stl, stl, 2700.0, "aluminum_6061", InertialOverride())
    with pytest.raises(ValueError, match="mesh path must be relative"):
        emit_urdf(
            Robot("r", "upper_arm", {"upper_arm": link}, {}),
            tmp_path / "r.urdf",
            package_name="p",
        )
    assert "mesh upper_arm is non-watertight" in caplog.text
