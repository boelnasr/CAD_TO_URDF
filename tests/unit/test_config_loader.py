"""Unit tests for src/cad2urdf/core/config/loader.py schema validation."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from cad2urdf.core.config.loader import JointsConfig, LinkSpec, load_joints_config


def test_load_valid_yaml(tmp_path: Path) -> None:
    p = tmp_path / "ok.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints:
  - name: j1
    type: fixed
    parent: a
    child: b
""")
    cfg = load_joints_config(p)
    assert cfg.robot_name == "r"
    assert cfg.base_link == "a"
    assert len(cfg.joints) == 1
    assert cfg.joints[0].name == "j1"


def test_load_missing_file_raises(tmp_path: Path) -> None:
    with pytest.raises(FileNotFoundError, match="joints config not found"):
        load_joints_config(tmp_path / "nope.yaml")


def test_load_empty_yaml_raises(tmp_path: Path) -> None:
    p = tmp_path / "empty.yaml"
    p.write_text("")
    with pytest.raises(ValueError, match="must be a YAML mapping"):
        load_joints_config(p)


def test_load_missing_robot_name_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("base_link: a\njoints: []\n")
    with pytest.raises(ValueError, match="missing required field 'robot_name'"):
        load_joints_config(p)


def test_load_wrong_type_for_robot_name_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("robot_name: 42\nbase_link: a\njoints: []\n")
    with pytest.raises(ValueError, match="must be str"):
        load_joints_config(p)


def test_load_joint_missing_name_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints:
  - type: fixed
    parent: a
    child: b
""")
    with pytest.raises(ValueError, match="missing required field 'name'"):
        load_joints_config(p)


def test_load_joint_axis_wrong_length_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints:
  - name: j1
    type: fixed
    parent: a
    child: b
    axis: [1, 0]
""")
    with pytest.raises(ValueError, match="must be a 3-element list"):
        load_joints_config(p)


def test_load_materials_wrong_type_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("""
robot_name: r
base_link: a
materials: notamap
""")
    with pytest.raises(ValueError, match="'materials' must be a mapping"):
        load_joints_config(p)


def test_load_joints_not_a_list_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("robot_name: r\nbase_link: a\njoints: not_a_list\n")
    with pytest.raises(ValueError, match="'joints' must be a list"):
        load_joints_config(p)


def test_load_joint_origin_xyz_wrong_length_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints:
  - name: j1
    type: revolute
    parent: a
    child: b
    origin:
      xyz: [0, 0]
""")
    with pytest.raises(ValueError, match=r"origin\.xyz.*must be a 3-element list"):
        load_joints_config(p)


def test_load_valid_materials(tmp_path: Path) -> None:
    p = tmp_path / "mats.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints: []
materials:
  link_a: steel
  link_b: aluminum_6061
""")
    cfg = load_joints_config(p)
    assert cfg.materials == {"link_a": "steel", "link_b": "aluminum_6061"}


def test_load_empty_joints_list_is_valid(tmp_path: Path) -> None:
    p = tmp_path / "empty_joints.yaml"
    p.write_text("robot_name: my_robot\nbase_link: base\n")
    cfg = load_joints_config(p)
    assert cfg.joints == []
    assert cfg.robot_name == "my_robot"


def test_load_axis_with_nan_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints:
  - name: j1
    type: fixed
    parent: a
    child: b
    axis: [.nan, 0, 0]
""")
    with pytest.raises(ValueError, match="must be finite"):
        load_joints_config(p)


def test_load_axis_with_inf_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints:
  - name: j1
    type: fixed
    parent: a
    child: b
    axis: [.inf, 0, 0]
""")
    with pytest.raises(ValueError, match="must be finite"):
        load_joints_config(p)


def test_load_origin_xyz_with_nan_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints:
  - name: j1
    type: fixed
    parent: a
    child: b
    origin:
      xyz: [.nan, 0, 0]
""")
    with pytest.raises(ValueError, match="must be finite"):
        load_joints_config(p)


def test_load_limit_lower_with_inf_raises(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("""
robot_name: r
base_link: a
joints:
  - name: j1
    type: revolute
    parent: a
    child: b
    limits:
      lower: .inf
""")
    with pytest.raises(ValueError, match="must be finite"):
        load_joints_config(p)


def _load_links(tmp_path: Path, links_yaml: str) -> JointsConfig:
    p = tmp_path / "links.yaml"
    p.write_text(f"robot_name: r\nbase_link: a\nlinks:{links_yaml}\n")
    return load_joints_config(p)


def test_load_without_links_gives_empty_mapping(tmp_path: Path) -> None:
    p = tmp_path / "x.yaml"
    p.write_text("robot_name: r\nbase_link: a\n")
    assert load_joints_config(p).links == {}


def test_load_links_full_entry(tmp_path: Path) -> None:
    cfg = _load_links(
        tmp_path,
        """
  upper_arm:
    mass: 11.5
    com: [0, 0.0, 0.1]
    inertia: {ixx: 0.1, iyy: 0.2, izz: 0.15, ixy: 0.01, ixz: -0.02, iyz: 0.03}
  camera_fov:
    visual_only: true
""",
    )
    assert cfg.links == {
        "upper_arm": LinkSpec(
            mass=11.5,
            com=[0.0, 0.0, 0.1],
            inertia=[[0.1, 0.01, -0.02], [0.01, 0.2, 0.03], [-0.02, 0.03, 0.15]],
        ),
        "camera_fov": LinkSpec(visual_only=True),
    }


def test_load_links_inertia_products_default_to_zero(tmp_path: Path) -> None:
    cfg = _load_links(tmp_path, " {a: {inertia: {ixx: 1, iyy: 2, izz: 2.5}}}")
    assert cfg.links["a"] == LinkSpec(
        inertia=[[1.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 2.5]]
    )


def test_load_links_visual_only_false_allows_mass(tmp_path: Path) -> None:
    cfg = _load_links(tmp_path, " {a: {visual_only: false, mass: 2}}")
    assert cfg.links["a"] == LinkSpec(mass=2.0)


@pytest.mark.parametrize(
    ("entry", "key", "reason"),
    [
        ("{mass: 0}", "mass", "> 0"),
        ("{mass: -1.0}", "mass", "> 0"),
        ("{mass: .nan}", "mass", "finite"),
        ("{mass: .inf}", "mass", "finite"),
        ("{mass: true}", "mass", "number"),
        ("{mass: heavy}", "mass", "number"),
        ("{mass: null}", "mass", "number"),
        # PyYAML follows YAML 1.1, where an exponent without a dot is a string.
        ("{mass: 1e-3}", "mass", "1.0e-3"),
        ("{com: [0, 0]}", "com", "3-element list"),
        ("{com: 0.1}", "com", "3-element list"),
        ("{com: [0, .nan, 0]}", "com[1]", "finite"),
        ("{com: [0, 0, false]}", "com[2]", "number"),
        ("{inertia: 0.1}", "inertia", "mapping"),
        ("{inertia: {ixx: 1, iyy: 1}}", "izz", "missing"),
        ("{inertia: {ixx: 1, iyy: 1, izz: true}}", "inertia.izz", "number"),
        ("{inertia: {ixx: 1, iyy: 1, izz: .inf}}", "inertia.izz", "finite"),
        ("{inertia: {ixx: 1, iyy: 1, izz: 1, iyx: 0}}", "iyx", "unknown"),
        ("{inertia: {ixx: 1, iyy: 1, izz: 0}}", "inertia", "positive definite"),
        ("{inertia: {ixx: 1, iyy: 1, izz: 1, ixy: 2}}", "inertia", "positive definite"),
        ("{masss: 1}", "masss", "unknown"),
        ("{visual_only: 1}", "visual_only", "bool"),
        ("{visual_only: 'yes'}", "visual_only", "bool"),
        ("{visual_only: true, mass: 1}", "mass", "visual_only"),
        ("{visual_only: true, com: [0, 0, 0]}", "com", "visual_only"),
        (
            "{visual_only: true, inertia: {ixx: 1, iyy: 1, izz: 1}}",
            "inertia",
            "visual_only",
        ),
    ],
)
def test_load_links_bad_entry_names_file_link_and_key(
    tmp_path: Path, entry: str, key: str, reason: str
) -> None:
    with pytest.raises(ValueError) as exc:
        _load_links(tmp_path, f" {{upper_arm: {entry}}}")
    msg = str(exc.value)
    assert str(tmp_path / "links.yaml") in msg
    assert "upper_arm" in msg
    assert key in msg
    assert reason in msg


@pytest.mark.parametrize("value", ["1e-3", "1.0e3", "-2E5"])
def test_load_links_exponent_read_as_text_gets_a_hint(tmp_path: Path, value: str) -> None:
    with pytest.raises(ValueError, match=r"1\.0e-3, 1\.0e\+3"):
        _load_links(tmp_path, f" {{a: {{mass: {value}}}}}")


@pytest.mark.parametrize("value", ['"11.5"', "heavy", "null"])
def test_load_links_other_bad_numbers_get_no_exponent_hint(tmp_path: Path, value: str) -> None:
    with pytest.raises(ValueError, match="'mass' must be a number") as exc:
        _load_links(tmp_path, f" {{a: {{mass: {value}}}}}")
    assert "exponent" not in str(exc.value)


def test_load_links_singular_inertia_is_rejected_despite_roundoff(tmp_path: Path) -> None:
    """The zero eigenvalues of v*v^T come out as roundoff of either sign."""
    rng = np.random.default_rng(0)
    for v in rng.uniform(0.1, 1.0, size=(50, 3)):
        t = np.outer(v, v).tolist()
        entry = {
            "ixx": t[0][0], "iyy": t[1][1], "izz": t[2][2],
            "ixy": t[0][1], "ixz": t[0][2], "iyz": t[1][2],
        }  # fmt: skip
        with pytest.raises(ValueError, match="positive definite"):
            _load_links(tmp_path, f" {{a: {{inertia: {entry}}}}}")


def test_load_links_tiny_inertia_is_accepted(tmp_path: Path) -> None:
    cfg = _load_links(tmp_path, " {a: {inertia: {ixx: 1.0e-15, iyy: 2.0e-15, izz: 2.0e-15}}}")
    assert cfg.links["a"].inertia is not None


def test_load_links_huge_integer_is_not_finite(tmp_path: Path) -> None:
    """float() raises OverflowError here, which the CLI would not report as a config error."""
    with pytest.raises(ValueError, match="'mass' must be finite"):
        _load_links(tmp_path, f" {{a: {{mass: 1{'0' * 400}}}}}")


@pytest.mark.parametrize("links_yaml", [" [a]", " a", ""])
def test_load_links_not_a_mapping_raises(tmp_path: Path, links_yaml: str) -> None:
    with pytest.raises(ValueError, match="'links' must be a mapping"):
        _load_links(tmp_path, links_yaml)


@pytest.mark.parametrize("links_yaml", [" {a: null}", " {a: 3}", " {a: [mass]}"])
def test_load_links_entry_not_a_mapping_raises(tmp_path: Path, links_yaml: str) -> None:
    with pytest.raises(ValueError, match=r"links\['a'\] must be a mapping"):
        _load_links(tmp_path, links_yaml)


def test_load_links_non_string_name_raises(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="'links' keys must be str, got 1"):
        _load_links(tmp_path, " {1: {mass: 1}}")
