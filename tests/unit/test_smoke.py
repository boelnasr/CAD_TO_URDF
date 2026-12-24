import re
from pathlib import Path


def test_package_version_matches_pyproject() -> None:
    """Compares with the file: installed metadata goes stale in an editable install."""
    import cad2urdf

    pyproject = Path(__file__).parents[2] / "pyproject.toml"
    # Python 3.10 has no tomllib.
    match = re.search(r'^version = "(.+)"$', pyproject.read_text(encoding="utf-8"), re.MULTILINE)
    assert match is not None
    assert cad2urdf.__version__ == match.group(1)
