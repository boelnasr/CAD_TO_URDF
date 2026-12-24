"""InertiaEditorDock: material/density plus auto-computed inertia values."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import trimesh

from cad2urdf.core.kinematic.model import InertialOverride, Link, Robot

pytestmark = pytest.mark.gui


def _mk_link_with_real_mesh(name: str, stl: Path) -> Link:
    return Link(
        name=name,
        visual_mesh_path=stl,
        collision_mesh_path=stl,
        material_density=2700.0,
        material_name="aluminum_6061",
        inertial_override=InertialOverride(),
        origin=np.eye(4),
    )


def _robot_with_real_mesh(stl: Path) -> Robot:
    return Robot(
        name="r",
        base_link="base",
        links={"base": _mk_link_with_real_mesh("base", stl)},
        joints={},
    )


def test_editor_lists_materials(qtbot) -> None:
    from cad2urdf.gui.panels.inertia_editor import InertiaEditorDock
    from cad2urdf.gui.state.controller import RobotController

    c = RobotController()
    dock = InertiaEditorDock(c)
    qtbot.addWidget(dock)
    items = [dock.material_combo.itemText(i) for i in range(dock.material_combo.count())]
    assert "aluminum_6061" in items


def test_editor_populates_density_from_link(qtbot, base_stl) -> None:
    from cad2urdf.gui.panels.inertia_editor import InertiaEditorDock
    from cad2urdf.gui.state.controller import RobotController

    c = RobotController()
    c.replace(_robot_with_real_mesh(base_stl))
    dock = InertiaEditorDock(c)
    qtbot.addWidget(dock)
    dock.show_link("base")
    assert dock.material_combo.currentText() == "aluminum_6061"
    assert dock.density_spin.value() == pytest.approx(2700.0)


def test_recompute_updates_auto_mass_label(qtbot, base_stl) -> None:
    from cad2urdf.gui.panels.inertia_editor import InertiaEditorDock
    from cad2urdf.gui.state.controller import RobotController

    c = RobotController()
    c.replace(_robot_with_real_mesh(base_stl))
    dock = InertiaEditorDock(c)
    qtbot.addWidget(dock)
    dock.show_link("base")

    with qtbot.waitSignal(dock.recomputed, timeout=5000):
        dock.recompute_button.click()

    assert "2700" in dock.auto_mass_label.text()


def test_changing_material_pushes_link_update(qtbot, base_stl) -> None:
    from cad2urdf.gui.panels.inertia_editor import InertiaEditorDock
    from cad2urdf.gui.state.controller import RobotController

    c = RobotController()
    c.replace(_robot_with_real_mesh(base_stl))
    dock = InertiaEditorDock(c)
    qtbot.addWidget(dock)
    dock.show_link("base")

    dock.material_combo.setCurrentText("steel_1018")
    dock.apply_material_button.click()
    link = c.current().links["base"]
    assert link.material_name == "steel_1018"
    assert link.material_density == pytest.approx(7850.0)


def _robot_with_frame_root(stl: Path) -> Robot:
    """The shape every STEP/IGES import produces: a meshless assembly root."""
    from cad2urdf.core.kinematic.model import Joint

    return Robot(
        name="r",
        base_link="asm",
        links={
            "asm": Link("asm", None, None, None, None, InertialOverride()),
            "arm": _mk_link_with_real_mesh("arm", stl),
        },
        joints={
            "j": Joint("j", "fixed", "asm", "arm", np.array([1.0, 0.0, 0.0])),
        },
    )


def test_show_frame_link_disables_editor_issue5(qtbot, base_stl) -> None:
    """A raise here happens inside a Qt slot, where PyQt6 aborts the whole GUI."""
    from cad2urdf.gui.panels.inertia_editor import InertiaEditorDock
    from cad2urdf.gui.state.controller import RobotController

    c = RobotController()
    c.replace(_robot_with_frame_root(base_stl))
    dock = InertiaEditorDock(c)
    qtbot.addWidget(dock)
    dock.show_link("arm")
    assert dock.widget().isEnabled()

    dock.show_link("asm")

    assert not dock.widget().isEnabled()
    assert dock.auto_mass_label.text() == "-"


def test_recompute_on_frame_link_does_not_raise_issue5(qtbot, base_stl) -> None:
    from cad2urdf.gui.panels.inertia_editor import InertiaEditorDock
    from cad2urdf.gui.state.controller import RobotController

    c = RobotController()
    c.replace(_robot_with_frame_root(base_stl))
    dock = InertiaEditorDock(c)
    qtbot.addWidget(dock)
    # Reach the slot with a frame link selected, as a stale selection would.
    dock._link_name = "asm"

    dock._on_recompute()

    assert dock._worker is None


def _open_cube_stl(path: Path) -> Path:
    cube = trimesh.creation.box(extents=(1.0, 1.0, 1.0))
    trimesh.Trimesh(cube.vertices, cube.faces[1:], process=False).export(str(path))
    return path


def test_recompute_job_warning_falls_back_to_mesh_stem(tmp_path, caplog) -> None:
    from cad2urdf.gui.workers.recompute_inertia import build_recompute_job

    stl = _open_cube_stl(tmp_path / "mesh_file.stl")
    build_recompute_job(mesh_path=stl, density=1000.0, override=InertialOverride())(
        lambda c, t, m: None
    )
    assert "mesh mesh_file is non-watertight" in caplog.text


def test_recompute_names_link_and_scales_inertia(qtbot, tmp_path, caplog) -> None:
    from cad2urdf.gui.panels.inertia_editor import InertiaEditorDock
    from cad2urdf.gui.state.controller import RobotController

    robot = _robot_with_real_mesh(_open_cube_stl(tmp_path / "mesh_file.stl"))
    robot.links["base"].inertial_override = InertialOverride(mass=6.0)
    c = RobotController()
    c.replace(robot)
    dock = InertiaEditorDock(c)
    qtbot.addWidget(dock)
    dock.show_link("base")

    with qtbot.waitSignal(dock.recomputed, timeout=5000):
        dock.recompute_button.click()

    assert "mesh base is non-watertight" in caplog.text
    # Unit cube: m * a^2 / 6 = 1 kg*m^2.
    diag = [float(v) for v in dock.auto_inertia_label.text().strip("[]").split()]
    assert diag == pytest.approx([1.0, 1.0, 1.0], rel=1e-6)
