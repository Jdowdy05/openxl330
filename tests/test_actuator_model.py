"""The actuator model folder is copy-only: openxl330 never imports it. These tests check that its standard-library
reference still meets its own test vectors, that its README states the validated scope, and that the package itself
stays free of MuJoCo and numpy."""
from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
MODEL = ROOT / "actuator-model"
REFERENCE = MODEL / "reference"
GROUPS = ("tick", "kernel", "dcmotor", "physics_step")


@pytest.fixture
def check(monkeypatch):
    """check.py loaded by path. It puts its own folder on sys.path and imports xl330_tick: undo both afterwards."""
    monkeypatch.setattr(sys, "path", list(sys.path))
    monkeypatch.delitem(sys.modules, "xl330_tick", raising=False)
    spec = importlib.util.spec_from_file_location("xl330_actuator_check", REFERENCE / "check.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    yield module
    sys.modules.pop("xl330_tick", None)                  # monkeypatch then puts an earlier import back


def _vectors() -> dict:
    return json.loads((REFERENCE / "vectors.json").read_text(encoding="utf-8"))


def test_reference_matches_its_vectors(check, capsys):
    vec = _vectors()
    assert set(vec["tolerance"]) >= {"abs", "rel"}
    for group in GROUPS:
        assert vec[group], f"vectors.json group {group!r} is empty"
        assert all(scenario["records"] for scenario in vec[group]), group
    records = sum(len(s["records"]) for g in GROUPS for s in vec[g])
    assert records == 795
    assert {s["step_s"] for s in vec["physics_step"]} == {0.002, 0.0025, 0.003, 0.004, 0.005}
    assert check.main() == 0
    assert f"{records} records" in capsys.readouterr().out


@pytest.mark.parametrize("group", ["tick", "physics_step"])
def test_a_wrong_expected_value_is_caught(check, monkeypatch, capsys, group):
    vec = _vectors()
    vec[group][0]["records"][0]["expect"]["q"] += 1e-3
    real_open = open

    def fake_open(path, *args, **kwargs):
        if Path(path).name == "vectors.json":
            import io
            return io.StringIO(json.dumps(vec))
        return real_open(path, *args, **kwargs)

    monkeypatch.setattr(check, "open", fake_open, raising=False)
    assert check.main() == 1
    assert "FAIL" in capsys.readouterr().out


def test_readme_states_the_validated_scope():
    text = (MODEL / "README.md").read_text(encoding="utf-8")
    for phrase in ("200-500 Hz", "models of legged robots", "Walking was not tested", "XL330-M288", "M077 is not fitted",
                   "brake", "0.1008"):
        assert phrase in text, phrase


def test_the_changelog_gives_the_model_s_limits_for_coarser_steps():
    model = " ".join((MODEL / "MODEL.md").read_text(encoding="utf-8").split())
    assert "Hands holding an object did not pass" in model and "Keep a 0.5 ms physics step" in model
    assert "Walking, landing impacts and closed linkages are untested" in model
    changes = (ROOT / "CHANGELOG.md").read_text(encoding="utf-8").split("\n## 0.3.0", 1)[0]
    assert "walking, landing impacts and closed linkages were not tested" in changes
    assert ("A hand holding an object was not accurate enough at any of these rates, so use the 0.5 ms step there."
            in changes)


def test_package_never_imports_mujoco():
    sources = list((ROOT / "src" / "openxl330").rglob("*.py"))
    assert sources
    for path in sources:
        text = path.read_text(encoding="utf-8")
        for forbidden in ("import mujoco", "from mujoco", "import numpy"):
            assert forbidden not in text, f"{path.name}: {forbidden}"
    pyproject = (ROOT / "pyproject.toml").read_text(encoding="utf-8").lower()
    metadata = pyproject.split("[tool.", 1)[0]  # [project], its dependencies and extras; build include lists follow
    assert "[project]" in metadata and "dependencies" in metadata
    assert "mujoco" not in metadata and "numpy" not in metadata
