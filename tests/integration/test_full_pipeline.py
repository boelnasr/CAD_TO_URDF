"""End-to-end CLI pipeline test: STL inputs → ROS URDF package."""

from __future__ import annotations

from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pytest
import trimesh

from cad2urdf.cli.main import main


def _write_cube_stl(path: Path) -> None:
    cube = trimesh.creation.box(extents=(1.0, 1.0, 1.0))
    cube.export(str(path), file_type="stl")


def test_full_pipeline_two_stl_cubes(tmp_path: Path, fixtures_dir: Path) -> None:
    # Build a small fixture: two STL cubes
    stl_dir = tmp_path / "inputs"
    stl_dir.mkdir()
    cube_a = stl_dir / "cube_a.stl"
    cube_b = stl_dir / "cube_b.stl"
    _write_cube_stl(cube_a)
    _write_cube_stl(cube_b)

    out_pkg = tmp_path / "two_cubes_description"

    rc = main(
        [
            str(cube_a),
            str(cube_b),
            "--joints",
            str(fixtures_dir / "joints" / "two_cubes_stl.yaml"),
            "-o",
            str(out_pkg),
            "--package-name",
            "two_cubes_description",
            "--no-validate",
        ]
    )
    assert rc == 0
    assert (out_pkg / "urdf" / "two_cubes.urdf").is_file()
    assert (out_pkg / "package.xml").is_file()
    assert (out_pkg / "CMakeLists.txt").is_file()
    assert (out_pkg / "launch" / "display.launch.py").is_file()
    assert (out_pkg / "rviz" / "display.rviz").is_file()
    assert (out_pkg / "meshes" / "visual" / "cube_a.stl").is_file()
    assert (out_pkg / "meshes" / "visual" / "cube_b.stl").is_file()
    assert (out_pkg / "meshes" / "collision" / "cube_a.stl").is_file()
    assert (out_pkg / "meshes" / "collision" / "cube_b.stl").is_file()

    urdf_text = (out_pkg / "urdf" / "two_cubes.urdf").read_text()
    # Single-pass emit + pre-computed inertia means the final URDF has <inertial> blocks.
    assert urdf_text.count("<inertial>") == 2  # one per link
    assert "<mass value=" in urdf_text
    assert "<inertia ixx=" in urdf_text


def test_partial_write_rolled_back_on_invalid_joints_yaml(tmp_path: Path) -> None:
    """If yaml is invalid AFTER mesh writes start, the partial output is cleaned up."""
    stl_dir = tmp_path / "inputs"
    stl_dir.mkdir()
    cube = stl_dir / "cube.stl"
    _write_cube_stl(cube)

    bad_yaml = tmp_path / "bad.yaml"
    bad_yaml.write_text("not_a_mapping_just_a_string\n")

    out_pkg = tmp_path / "rollback_test_pkg"
    rc = main([str(cube), "--joints", str(bad_yaml), "-o", str(out_pkg), "--no-validate"])
    assert rc == 2
    # Output directory should NOT exist (rolled back since we created it).
    assert not out_pkg.exists(), f"expected rollback but {out_pkg} still exists"


def test_partial_write_rolled_back_on_post_write_failure(tmp_path: Path) -> None:
    """If the pipeline fails AFTER mesh writes have started, the partial output
    is cleaned up (when we created the out dir).

    Triggers the post-write failure by referencing a link in the joints YAML
    that doesn't exist among the input meshes — _build_robot raises during
    Phase 2 (joint building), AFTER Phase 1 wrote meshes.
    """
    stl_dir = tmp_path / "inputs"
    stl_dir.mkdir()
    cube_a = stl_dir / "cube_a.stl"
    cube_b = stl_dir / "cube_b.stl"
    trimesh.creation.box(extents=(1, 1, 1)).export(str(cube_a), file_type="stl")
    trimesh.creation.box(extents=(1, 1, 1)).export(str(cube_b), file_type="stl")

    # joints YAML references "ghost_link" which is NOT in the input meshes —
    # Robot.__post_init__ will raise during Phase 2.
    bad_joints = tmp_path / "bad_joints.yaml"
    bad_joints.write_text(
        """
robot_name: bad
base_link: cube_a
joints:
  - name: bad_joint
    type: fixed
    parent: cube_a
    child: ghost_link
    axis: [1, 0, 0]
"""
    )

    out_pkg = tmp_path / "out_pkg_post_write_rollback"
    rc = main(
        [
            str(cube_a),
            str(cube_b),
            "--joints",
            str(bad_joints),
            "-o",
            str(out_pkg),
            "--no-validate",
        ]
    )
    assert rc == 2  # error exit
    # Output dir should be cleaned up since we created it.
    assert not out_pkg.exists(), f"expected rollback to remove {out_pkg}, but it still exists"


def test_partial_write_NOT_rolled_back_when_out_dir_pre_existed(tmp_path: Path) -> None:
    """If --out already existed before we ran, we do NOT delete it on error
    (don't nuke the user's stuff)."""
    stl_dir = tmp_path / "inputs"
    stl_dir.mkdir()
    cube = stl_dir / "cube_a.stl"
    trimesh.creation.box(extents=(1, 1, 1)).export(str(cube), file_type="stl")

    bad_joints = tmp_path / "bad.yaml"
    bad_joints.write_text(
        """
robot_name: bad
base_link: cube_a
joints:
  - name: bad
    type: fixed
    parent: cube_a
    child: ghost
    axis: [1, 0, 0]
"""
    )

    # Pre-create the output dir with a sentinel file.
    out_pkg = tmp_path / "preexisting_pkg"
    out_pkg.mkdir()
    sentinel = out_pkg / "user_file.txt"
    sentinel.write_text("important user content")

    rc = main([str(cube), "--joints", str(bad_joints), "-o", str(out_pkg), "--no-validate"])
    assert rc == 2
    # Output dir survives (we didn't create it).
    assert out_pkg.exists()
    assert sentinel.exists(), "user content was destroyed by rollback"


def test_step_input_returns_clear_error(tmp_path: Path, fixtures_dir: Path) -> None:
    # Empty .step file — content doesn't matter, the CLI should reject by extension
    fake_step = tmp_path / "anything.step"
    fake_step.write_text("ISO-10303-21;")
    out_pkg = tmp_path / "out"
    rc = main(
        [
            str(fake_step),
            "--joints",
            str(fixtures_dir / "joints" / "two_cubes_stl.yaml"),
            "-o",
            str(out_pkg),
            "--no-validate",
        ]
    )
    assert rc == 2  # error exit code


@pytest.mark.parametrize(
    ("first", "second"),
    [
        ("a/link.stl", "b/link.stl"),
        ("a/link.stl", "a/link.obj"),
        # Distinct on ext4, but the same file on NTFS / APFS (and /mnt/c under WSL).
        ("a/Link.stl", "b/link.stl"),
    ],
)
def test_inputs_sharing_a_link_name_are_rejected_before_writing_issue12(
    tmp_path: Path, capsys: pytest.CaptureFixture[str], first: str, second: str
) -> None:
    """Each STL/OBJ input becomes a link named after its stem, so two inputs with
    the same (case-insensitive) stem would silently overwrite one mesh and drop a
    link. That must be an error before anything is written."""
    paths = []
    for rel, size in ((first, 0.1), (second, 0.5)):
        path = tmp_path / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        trimesh.creation.box(extents=(size, size, size)).export(
            str(path), file_type=path.suffix[1:]
        )
        paths.append(path)
    joints = tmp_path / "joints.yaml"
    joints.write_text("robot_name: r\nbase_link: link\njoints: []\n")
    out_pkg = tmp_path / "pkg"

    rc = main([*map(str, paths), "--joints", str(joints), "-o", str(out_pkg), "--no-validate"])

    assert rc == 2
    err = capsys.readouterr().err
    assert str(paths[0]) in err and str(paths[1]) in err
    assert "link name" in err
    assert not out_pkg.exists()


def _run_two_boxes(
    tmp_path: Path, extra_yaml: str, *cli_args: str, open_b: bool = False
) -> tuple[int, Path]:
    """Convert link_a (base) + link_b, two 0.1 m cubes joined by a revolute joint."""
    a = tmp_path / "link_a.stl"
    b = tmp_path / "link_b.stl"
    box = trimesh.creation.box(extents=(0.1, 0.1, 0.1))
    box.export(str(a), file_type="stl")
    if open_b:
        box.update_faces(np.arange(len(box.faces)) > 0)
    box.export(str(b), file_type="stl")
    joints = tmp_path / "joints.yaml"
    joints.write_text(
        f"""
robot_name: arm
base_link: link_a
joints:
  - name: j3
    type: revolute
    parent: link_a
    child: link_b
    axis: [0, 0, 1]
    limits: {{lower: -4.71238898, upper: 1.5, effort: 10, velocity: 2}}
{extra_yaml}
"""
    )
    out_pkg = tmp_path / "arm_description"
    rc = main(
        [str(a), str(b), "--joints", str(joints), "-o", str(out_pkg), "--no-validate", *cli_args]
    )
    return rc, out_pkg


def _urdf_link(out_pkg: Path, name: str, robot_name: str = "arm") -> ET.Element:
    root = ET.parse(out_pkg / "urdf" / f"{robot_name}.urdf").getroot()
    link = root.find(f"link[@name='{name}']")
    assert link is not None
    return link


def _inertial_values(link: ET.Element) -> tuple[float, list[float], dict[str, float]]:
    mass, origin, inertia = (
        link.find(f"inertial/{tag}") for tag in ("mass", "origin", "inertia")
    )
    assert mass is not None and origin is not None and inertia is not None
    return (
        float(mass.attrib["value"]),
        [float(x) for x in origin.attrib["xyz"].split()],
        {k: float(v) for k, v in inertia.attrib.items()},
    )


# --robot-name rebuilds the config, which must not lose the links section.
@pytest.mark.parametrize(
    ("cli_args", "robot_name"), [((), "arm"), (("--robot-name", "renamed"), "renamed")]
)
def test_links_mass_override_scales_inertia(
    tmp_path: Path, cli_args: tuple[str, ...], robot_name: str
) -> None:
    rc, out_pkg = _run_two_boxes(tmp_path, "links: {link_b: {mass: 11.5}}", *cli_args)

    assert rc == 0
    mass, com, inertia = _inertial_values(_urdf_link(out_pkg, "link_b", robot_name))
    assert mass == 11.5
    assert com == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    # Solid cube: I = m * s^2 / 6 about each axis.
    expected = 11.5 * 0.1**2 / 6
    assert [inertia[k] for k in ("ixx", "iyy", "izz")] == pytest.approx([expected] * 3, rel=1e-5)
    # The other link keeps its computed mass (aluminium, 2700 kg/m^3).
    assert _inertial_values(_urdf_link(out_pkg, "link_a", robot_name))[0] == pytest.approx(
        2.7, rel=1e-3
    )


def test_links_full_override_is_written_verbatim(tmp_path: Path) -> None:
    rc, out_pkg = _run_two_boxes(
        tmp_path,
        """
links:
  link_b:
    mass: 11.5
    com: [0.01, -0.02, 0.123456789]
    inertia: {ixx: 0.1, iyy: 0.12, izz: 0.05, ixy: 0.001, ixz: -0.002, iyz: 0.003}
""",
    )

    assert rc == 0
    assert _inertial_values(_urdf_link(out_pkg, "link_b")) == (
        11.5,
        [0.01, -0.02, 0.123456789],
        {"ixx": 0.1, "iyy": 0.12, "izz": 0.05, "ixy": 0.001, "ixz": -0.002, "iyz": 0.003},
    )


def test_links_visual_only_is_drawn_but_has_no_collision_or_inertial(tmp_path: Path) -> None:
    rc, out_pkg = _run_two_boxes(
        tmp_path, "materials: {link_b: steel_1018}\nlinks: {link_b: {visual_only: true}}"
    )

    assert rc == 0
    link = _urdf_link(out_pkg, "link_b")
    assert [child.tag for child in link] == ["visual"]
    mesh = link.find("visual/geometry/mesh")
    assert mesh is not None
    assert mesh.attrib["filename"] == "package://arm_description/meshes/visual/link_b.stl"
    material = link.find("visual/material")
    assert material is not None and material.attrib["name"] == "steel_1018"
    assert (out_pkg / "meshes" / "visual" / "link_b.stl").is_file()
    assert [p.name for p in (out_pkg / "meshes" / "collision").iterdir()] == ["link_a.stl"]
    assert {c.tag for c in _urdf_link(out_pkg, "link_a")} == {"inertial", "visual", "collision"}


def test_links_unknown_name_is_rejected_before_writing(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    rc, out_pkg = _run_two_boxes(tmp_path, "links: {link_a: {mass: 1}, Link_b: {mass: 2}}")

    assert rc == 2
    err = capsys.readouterr().err
    assert str(tmp_path / "joints.yaml") in err
    assert "'Link_b'" in err
    assert not out_pkg.exists()


def test_joint_limit_is_not_rounded(tmp_path: Path) -> None:
    rc, out_pkg = _run_two_boxes(tmp_path, "")

    assert rc == 0
    limit = ET.parse(out_pkg / "urdf" / "arm.urdf").find("joint/limit")
    assert limit is not None
    assert limit.attrib["lower"] == "-4.71238898"


def test_open_mesh_warning_names_the_link(
    tmp_path: Path, caplog: pytest.LogCaptureFixture
) -> None:
    rc, _ = _run_two_boxes(tmp_path, "", open_b=True)

    assert rc == 0
    warnings = [r.getMessage() for r in caplog.records if "convex hull" in r.getMessage()]
    assert len(warnings) == 1
    assert "link_b" in warnings[0]
