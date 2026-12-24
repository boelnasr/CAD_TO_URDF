from __future__ import annotations

from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
import trimesh

from cad2urdf.core.kinematic.model import InertialOverride, Link, Robot
from cad2urdf.gui.workers.export_package import build_export_job

pytestmark = pytest.mark.gui


def _frame(name: str) -> Link:
    return Link(name, None, None, None, None, InertialOverride())


def test_export_job_handles_frame_link_without_mesh(tmp_path: Path) -> None:
    """A STEP-imported robot whose base is a meshless frame link must export
    without crashing on Link.visual_mesh_path being None."""
    robot = Robot(
        name="r",
        base_link="root",
        links={"root": _frame("root")},
        joints={},
    )
    job = build_export_job(
        robot=robot,
        out_dir=tmp_path / "r_description",
        package_name="r_description",
        maintainer="m",
        maintainer_email="m@example.com",
        run_manipulapy=False,
    )
    report = job(lambda c, t, m: None)
    assert report.urdf_path.is_file()
    assert '<link name="root"' in report.urdf_path.read_text()


@pytest.mark.parametrize("unsafe", ["../../../escaped", "ABS"])
def test_export_rejects_link_name_that_escapes_package_issue9(
    tmp_path: Path, base_stl: Path, unsafe: str
) -> None:
    """Link names become mesh filenames; one must never place a file outside out_dir."""
    if unsafe == "ABS":
        # Absolute name inside tmp_path so the escape is observable without root.
        unsafe = str(tmp_path / "abs" / "x")
    out_dir = tmp_path / "ws" / "pkg"
    link = Link(unsafe, base_stl, base_stl, 2700.0, "aluminum_6061", InertialOverride())
    robot = Robot(name="r", base_link=unsafe, links={unsafe: link}, joints={})
    job = build_export_job(
        robot=robot,
        out_dir=out_dir,
        package_name="pkg",
        maintainer="m",
        maintainer_email="m@example.com",
        run_manipulapy=False,
    )
    with pytest.raises(ValueError, match="link name"):
        job(lambda c, t, m: None)
    escaped = [p for p in tmp_path.rglob("*.stl") if not p.is_relative_to(out_dir)]
    assert escaped == []


def _export(link: Link, out_dir: Path) -> ET.Element:
    job = build_export_job(
        robot=Robot(name="r", base_link=link.name, links={link.name: link}, joints={}),
        out_dir=out_dir,
        package_name="pkg",
        maintainer="m",
        maintainer_email="m@example.com",
        run_manipulapy=False,
    )
    el = ET.parse(job(lambda c, t, m: None).urdf_path).getroot().find("link")
    assert el is not None
    return el


def test_export_visual_only_link_writes_no_collision(tmp_path: Path, base_stl: Path) -> None:
    link = Link("camera_fov", base_stl, None, None, "aluminum_6061", InertialOverride())
    el = _export(link, tmp_path / "pkg")
    assert [child.tag for child in el] == ["visual"]
    assert (tmp_path / "pkg/meshes/visual/camera_fov.stl").is_file()
    assert list((tmp_path / "pkg/meshes/collision").iterdir()) == []


def test_export_scales_inertia_once_for_mass_override(tmp_path: Path, base_stl: Path) -> None:
    link = Link("base", base_stl, base_stl, 2700.0, "aluminum_6061", InertialOverride(mass=6.0))
    el = _export(link, tmp_path / "pkg").find("inertial/inertia")
    assert el is not None
    # Unit cube: m * a^2 / 6 = 1 kg*m^2.
    for key in ("ixx", "iyy", "izz"):
        assert float(el.attrib[key]) == pytest.approx(1.0, rel=1e-6)


def test_export_warning_names_the_link(tmp_path: Path, caplog: pytest.LogCaptureFixture) -> None:
    cube = trimesh.creation.box(extents=(1.0, 1.0, 1.0))
    stl = tmp_path / "mesh_file.stl"
    trimesh.Trimesh(cube.vertices, cube.faces[1:], process=False).export(str(stl))
    _export(
        Link("upper_arm", stl, stl, 2700.0, "aluminum_6061", InertialOverride()),
        tmp_path / "pkg",
    )
    assert "mesh upper_arm is non-watertight" in caplog.text
