"""Robot AST → URDF 1.0 XML. Stdlib only; deterministic ordering."""

from __future__ import annotations

from collections.abc import Iterable
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

import numpy as np
import trimesh
from numpy.typing import NDArray

from cad2urdf.core.inertia.compute import compute_inertial
from cad2urdf.core.inertia.materials import lookup
from cad2urdf.core.kinematic.model import Joint, Link, Robot


def _format_derived(values: Iterable[float]) -> str:
    """Space-joined values with 12 significant digits, for joint origins and axes.

    They pass through trig or normalisation, so the last few of a double's
    digits are noise: 12 digits give the user's 1.5707963 back, and residues
    such as 6e-17 (or -0.0) become a plain 0.
    """
    return " ".join("0" if abs(x) < 1e-12 else f"{x:.12g}" for x in values)


def _num(x: float) -> str:
    """Shortest string that parses back to exactly `x`.

    Inertial terms need full precision: for thin plates Ixx + Iyy exceeds Izz
    only around the 7th significant digit, so `%g` rounding can flip the
    triangle inequality, which simulators reject. Joint limits must not move
    past the real limit. Origins/axes are derived values: see `_format_derived`.
    """
    r = repr(float(x))
    return r[:-2] if r.endswith(".0") else r


def _origin_xyz_rpy(m: NDArray[Any]) -> tuple[str, str]:
    """Decompose a 4x4 homogeneous transform into URDF xyz [m] + roll-pitch-yaw [rad] strings."""
    xyz = m[:3, 3]
    rot = m[:3, :3]
    # arctan2, not arcsin: arcsin loses half the digits near +-90 deg.
    cos_pitch = float(np.hypot(rot[0, 0], rot[1, 0]))
    pitch = float(np.arctan2(-rot[2, 0], cos_pitch))
    # In gimbal lock only roll -+ yaw is defined, so yaw is free: choose 0. The
    # bound is roundoff-sized because the choice costs up to cos_pitch in accuracy.
    yaw = float(np.arctan2(rot[1, 0], rot[0, 0])) if cos_pitch > 1e-12 else 0.0
    # Roll from Rz(-yaw) * R, so it absorbs the error of an ill-conditioned yaw.
    sy, cy = np.sin(yaw), np.cos(yaw)
    roll = float(np.arctan2(sy * rot[0, 2] - cy * rot[1, 2], cy * rot[1, 1] - sy * rot[0, 1]))
    return _format_derived(xyz.tolist()), _format_derived((roll, pitch, yaw))


def _emit_inertial(parent: ET.Element, link: Link) -> None:
    """Emit <inertial> block.

    Auto-computes from mesh if path is absolute and loadable; otherwise emits
    override-only (or skips if no override at all).
    """
    visual = link.visual_mesh_path
    if visual is None:
        return  # frame link: no geometry, no inertial
    if visual.is_absolute() and visual.is_file() and link.material_density is not None:
        mesh = trimesh.load(str(visual), file_type="stl", force="mesh")
        if not isinstance(mesh, trimesh.Trimesh):
            return
        mass, com, inertia = compute_inertial(
            mesh,
            density=link.material_density,
            override=link.inertial_override,
            name=link.name,
        )
    else:
        ov = link.inertial_override
        if ov.mass is None or ov.com is None or ov.inertia is None:
            return  # nothing to emit; URDF treats missing inertial as a default unit mass
        mass, com, inertia = ov.mass, ov.com, ov.inertia

    el = ET.SubElement(parent, "inertial")
    com_xyz = " ".join(_num(x) for x in com.tolist())
    ET.SubElement(el, "origin", attrib={"xyz": com_xyz, "rpy": "0 0 0"})
    ET.SubElement(el, "mass", attrib={"value": _num(mass)})
    ET.SubElement(
        el,
        "inertia",
        attrib={
            "ixx": _num(inertia[0, 0]),
            "ixy": _num(inertia[0, 1]),
            "ixz": _num(inertia[0, 2]),
            "iyy": _num(inertia[1, 1]),
            "iyz": _num(inertia[1, 2]),
            "izz": _num(inertia[2, 2]),
        },
    )


def _mesh_uri(package_name: str, rel: Path) -> str:
    if rel.is_absolute():
        raise ValueError(f"mesh path must be relative for package:// URI; got absolute path {rel}")
    if ".." in rel.parts:
        raise ValueError(
            f"mesh path must not contain '..' segments (would escape package); got {rel}"
        )
    return f"package://{package_name}/{rel.as_posix()}"


def _emit_link(parent: ET.Element, link: Link, package_name: str) -> None:
    el = ET.SubElement(parent, "link", attrib={"name": link.name})
    _emit_inertial(el, link)

    if link.visual_mesh_path is None:
        return  # frame link: bare <link/>

    visual = ET.SubElement(el, "visual")
    ET.SubElement(visual, "origin", attrib={"xyz": "0 0 0", "rpy": "0 0 0"})
    geom = ET.SubElement(visual, "geometry")
    ET.SubElement(
        geom,
        "mesh",
        attrib={"filename": _mesh_uri(package_name, link.visual_mesh_path)},
    )
    if link.material_name is not None:
        ET.SubElement(visual, "material", attrib={"name": link.material_name})

    if link.collision_mesh_path is None:
        return  # visual-only link: drawn, but no contact geometry

    collision = ET.SubElement(el, "collision")
    ET.SubElement(collision, "origin", attrib={"xyz": "0 0 0", "rpy": "0 0 0"})
    cgeom = ET.SubElement(collision, "geometry")
    ET.SubElement(
        cgeom,
        "mesh",
        attrib={"filename": _mesh_uri(package_name, link.collision_mesh_path)},
    )


def _emit_joint(parent: ET.Element, joint: Joint) -> None:
    el = ET.SubElement(parent, "joint", attrib={"name": joint.name, "type": joint.type})
    xyz, rpy = _origin_xyz_rpy(joint.origin)
    ET.SubElement(el, "origin", attrib={"xyz": xyz, "rpy": rpy})
    ET.SubElement(el, "parent", attrib={"link": joint.parent})
    ET.SubElement(el, "child", attrib={"link": joint.child})
    if joint.type in {"revolute", "prismatic", "continuous", "planar"}:
        ET.SubElement(el, "axis", attrib={"xyz": _format_derived(joint.axis.tolist())})
    if joint.type in {"revolute", "prismatic"}:
        if (
            joint.limit_lower is None
            or joint.limit_upper is None
            or joint.effort is None
            or joint.velocity is None
        ):
            raise ValueError(
                f"joint {joint.name!r}: revolute/prismatic joints require"
                " limit_lower, limit_upper, effort, velocity (got None)"
            )
        ET.SubElement(
            el,
            "limit",
            attrib={
                "lower": _num(joint.limit_lower),
                "upper": _num(joint.limit_upper),
                "effort": _num(joint.effort),
                "velocity": _num(joint.velocity),
            },
        )


def emit_urdf(robot: Robot, out_path: Path, *, package_name: str) -> None:
    """Write `robot` as URDF 1.0 to `out_path`. Deterministic by sorted link/joint name."""
    root = ET.Element("robot", attrib={"name": robot.name})

    # one <material> per unique material_name (URDF requires materials be declared
    # at the robot level)
    seen: set[str] = set()
    for link in robot.links.values():
        if link.material_name is None or link.material_name in seen:
            continue  # frame links have no material to declare
        seen.add(link.material_name)
        try:
            mat = lookup(link.material_name)
            color_str = " ".join(f"{c:g}" for c in mat.color_rgba)
            mat_el = ET.SubElement(root, "material", attrib={"name": link.material_name})
            ET.SubElement(mat_el, "color", attrib={"rgba": color_str})
        except KeyError:
            ET.SubElement(root, "material", attrib={"name": link.material_name})

    for name in sorted(robot.links):
        _emit_link(root, robot.links[name], package_name)
    for name in sorted(robot.joints):
        _emit_joint(root, robot.joints[name])

    ET.indent(root, space="  ")
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ET.ElementTree(root).write(out_path, encoding="utf-8", xml_declaration=True)
