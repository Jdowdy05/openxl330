"""Run the documented quickstart and examples on the simulator."""
from __future__ import annotations

import ast
import os
import re
import runpy
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

from openxl330 import errors, images
from openxl330 import bus as bus_module

ROOT = Path(__file__).resolve().parents[1]
EXAMPLES = ("scan.py", "install_one.py", "arm_six.py", "read_torque.py", "calibrate.py", "first_run.py",
            "gripper.py", "gravity_teach.py")


@pytest.fixture
def offline(monkeypatch, tmp_path):
    def open_serial(*args, **kwargs):
        pytest.fail("a simulator example attempted to open a serial port")

    monkeypatch.setattr(bus_module, "_open_serial", open_serial)
    monkeypatch.setenv("OPENXL330_HOME", str(tmp_path / "state"))
    monkeypatch.chdir(tmp_path)


EXAMPLE_ARGS = {"install_one.py": ["--stock-id", "4"]}


@pytest.mark.parametrize("name", EXAMPLES)
def test_examples_run_on_sim(name, offline, monkeypatch):
    example = ROOT / "examples" / name
    assert example.is_file()
    monkeypatch.syspath_prepend(str(example.parent))
    monkeypatch.setattr(sys, "argv", [str(example), "--sim", "6", *EXAMPLE_ARGS.get(name, [])])
    try:
        runpy.run_path(str(example), run_name="__main__")
    except SystemExit as result:
        assert result.code == 0


def test_install_example_needs_the_stock_id(offline, monkeypatch, capsys):
    """Like the CLI, the install example has no default ID."""
    example = ROOT / "examples" / "install_one.py"
    monkeypatch.syspath_prepend(str(example.parent))
    monkeypatch.setattr(sys, "argv", [str(example), "--sim", "6"])
    with pytest.raises(SystemExit) as result:
        runpy.run_path(str(example), run_name="__main__")
    assert result.value.code == 2 and "--stock-id" in capsys.readouterr().err
    text = example.read_text(encoding="utf-8")
    assert "default=1" not in text and "required=True" in text


def test_readme_quickstart_runs_on_sim(offline):
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    match = re.search(r"(?ms)^```python[ \t]*\n(.*?)^```[ \t]*$", readme)
    assert match, "README needs a fenced Python quickstart"
    snippet = match.group(1)
    assert len(snippet.splitlines()) == 10
    connection = 'Bus("/dev/ttyUSB0")'
    assert snippet.count(connection) == 1
    simulated = snippet.replace(connection, "Bus.simulated(3)")
    exec(compile(simulated, "README.md quickstart", "exec"), {})
    assert images.DEFAULT_RELEASE in readme


def test_generated_register_reference_is_current():
    generator = ROOT / "docs" / "generate_registers.py"
    result = subprocess.run([sys.executable, str(generator), "--check"], cwd=ROOT, capture_output=True, text=True)
    assert result.returncode == 0, result.stdout + result.stderr


def test_the_register_reference_is_in_address_order():
    rows = re.findall(r"^\| (\d+) \|", (ROOT / "docs" / "registers.md").read_text(encoding="utf-8"), re.M)
    addresses = [int(address) for address in rows]
    assert len(addresses) > 30 and addresses == sorted(addresses)


def test_no_private_paths():
    # Split these literals so the checks also scan this file.
    fragments = (
        ("/Use", "rs/"),
    )
    markers = ["".join(parts).lower().encode() for parts in fragments]
    offenders = []
    for path in _publishable_files():
        relative = path.relative_to(ROOT)
        published_name = relative.as_posix().lower().encode()
        content = path.read_bytes().lower()
        if any(marker in published_name or marker in content for marker in markers):
            offenders.append(relative)
    assert not offenders, f"Private identifiers found in {offenders}"


def _publishable_files():
    """Every file a commit could publish: in a git checkout, the tracked and the untracked-but-not-ignored files (so a
    worktree's .git file and ignored local folders are not scanned); elsewhere (an unpacked sdist), every file outside
    the generated folders."""
    try:
        listed = subprocess.run(["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"], cwd=ROOT,
                                capture_output=True, check=True).stdout
    except (OSError, subprocess.CalledProcessError):
        listed = None
    if listed:
        return [ROOT / name.decode() for name in listed.split(b"\0") if name and (ROOT / name.decode()).is_file()]
    generated = {".venv", ".git", ".pytest_cache", "__pycache__", "build", "dist"}
    files = []
    for directory, subdirectories, filenames in os.walk(ROOT):
        subdirectories[:] = [name for name in subdirectories if name not in generated]
        files += [Path(directory) / name for name in filenames]
    return files


def test_troubleshooting_covers_every_error():
    guide = (ROOT / "docs" / "troubleshooting.md").read_text(encoding="utf-8")
    error_names = {
        name for name, cls in vars(errors).items() if isinstance(cls, type) and issubclass(cls, errors.Error)
    }
    missing = {name for name in error_names if not re.search(rf"\b{re.escape(name)}\b", guide)}
    assert not missing


ID_ADVICE = ("Installing keeps the ID the servo has on its stock firmware, so set a unique ID in Dynamixel Wizard "
                "first; afterwards change it over the bus with `openxl330 set-id` (Dynamixel Wizard cannot change the "
                "ID of a servo running openxl330).")


def _text(relative):
    return " ".join((ROOT / relative).read_text(encoding="utf-8").split())


def test_docs_say_how_to_set_the_id():
    for relative in ("README.md", "docs/install.md"):
        assert ID_ADVICE in _text(relative), relative


def test_docs_state_the_hardware_status_and_windows_latency():
    for relative in ("README.md", "docs/adapters.md"):
        text = _text(relative)
        assert "expected to work, not yet hardware-tested; reports welcome" in text, relative
        assert "16 ms" in text and "1 ms" in text and "Device Manager" in text and "Advanced" in text, relative


def test_readme_installs_from_pypi_first():
    readme = (ROOT / "README.md").read_text(encoding="utf-8")
    section = readme.split("## Install the Python package", 1)[1].split("\n## ", 1)[0]
    first_block = re.search(r"(?ms)^```sh[ \t]*\n(.*?)^```", section).group(1)
    assert first_block.strip() == "pip install openxl330"


def test_protection_defaults_are_documented_and_the_snippet_runs(offline, capsys):
    readme = _text("README.md")
    assert "3.5–8.0 V" in readme and "65 °C" in readme and "1.0 A RMS" in readme
    guide = (ROOT / "docs" / "api.md").read_text(encoding="utf-8")
    section = guide.split("## Protections", 1)[1].split("\n## ", 1)[0]
    assert "3.5 V" in section and "8.0 V" in section and "65 °C" in section and "1.0 A" in section
    snippet = re.search(r"(?ms)^```python[ \t]*\n(.*?)^```", section).group(1)
    exec(compile(snippet, "docs/api.md protections", "exec"), {})
    assert capsys.readouterr().out.strip() == "1.0 A RMS, 65 °C, 8.0 V, now 0.0 A RMS"


def test_binary_images_are_marked_binary_for_git():
    rules = (ROOT / ".gitattributes").read_text(encoding="utf-8").split("\n")
    assert "*.bin binary" in rules and "*.enc binary" in rules


def test_models_doc_lists_every_model():
    from openxl330 import models
    text = _text("docs/models.md")
    for m in models.MODELS.values():
        assert m.name in text and str(m.number) in text, m.name
        assert ("beta" in text.lower()) if m.beta else True
    assert "77.5" in text and "288.4" in text and "--beta" in text


def test_docs_describe_set_id():
    api, install_doc = _text("docs/api.md"), _text("docs/install.md")
    assert "servo.set_id(" in api and "allow_beta" in api
    assert "openxl330 set-id" in install_doc and "--beta" in install_doc


# Torques, gains and the torque constant in the units before 0.4.0, as 0.3.0's documentation and examples gave them.
OLD_UNIT_NUMBERS = re.compile("|".join((
    r"Kp 3\.5|Kd 0\.10\b|Kp 4 / Kd 0\.10|kp 1\.0 N|default 0\.10\)|0 <= kp <= 50|0 <= kd <= 2\b",     # gains, bounds
    r"\b1\.71\b|(?<!back-EMF:\*\* about )\b0\.043\b",      # without compensation (the back-EMF loss in docs/api.md is
                                                           # 0.043 in the new units)
    r"0\.0135|Kp 0\.253|Kd 0\.0072|Kp 0\.123|Kd 0\.0031",     # the XL330-M077's
    r"(?i:\bkp) ?= ?(?:3\.50?|0\.253|0\.123)\b|(?i:\bkd) ?= ?(?:0\.10|0\.0072|0\.0031)\b",    # as Python arguments
    r"0\.0504|Q24",                                          # the torque constant, the register scale
    r"--scales[ =][\d.,]*\b0\.(?:69|44|40?|5)\b",            # gravity scales of examples/gravity_teach.py,
    r"\b0\.40 ?[-–] ?0\.69\b",                               # their range on our arm
    r"(?i:\b(?:default|scale)s?\b[^.,;|()\n]{0,20}\b0\.5\b)|\[0\.5\] \*",      # and their default
)))
# An old number may stay where the text itself names it as old: in a parenthesis with the label, in a sentence that
# starts with it, or in the one phrase of docs/torque.md. Only that span is exempt, not the rest of its line.
LABELLED = re.compile(r"\([^()]*(?:before 0\.4\.0|0\.3\.x)[^()]*\)"
                      r"|In the units before 0\.4\.0.*?\.(?=\s|$)"
                      r"|0\.0504 of earlier versions", re.S)


def old_units_in(text):
    """(line number, line) of every line with an old-unit number outside the labelled spans."""
    lines = text.splitlines()
    unlabelled = LABELLED.sub(lambda m: "\n" * m[0].count("\n"), text).splitlines()
    return [(n, lines[n - 1].strip()) for n, rest in enumerate(unlabelled, 1) if OLD_UNIT_NUMBERS.search(rest)]


def old_unit_lines(root):
    files = [root / "README.md", *sorted((root / "docs").glob("*.md")), *sorted((root / "examples").glob("*.py")),
             *sorted((root / "firmware").glob("*.md")), *sorted((root / "firmware" / "docs").glob("*.md"))]
    return [f"{path.relative_to(root)}:{number}: {line[:100]}" for path in files
            for number, line in old_units_in(path.read_text(encoding="utf-8"))]


@pytest.mark.parametrize("old", [
    "Use Kp 3.5 for a stiff joint.", "| Torque constant | 0.0504 |",
    "| Default gains without compensation (Kp, Kd) | 1.71, 0.043 |", "Kp 1.71 N·m/rad", "with Kd 0.043 N·m·s/rad",
    "gravity_teach.py --scales 0,0.69,0.44,0.40,0.40 teach", "--scales 0.5,0.5", "--scales=1.38,0.4",
    "the real torque was 0.40-0.69 of the URDF's", "our arm needed 0.40–0.69 of it",
    "gravity scale per ID (default 0.5 each)", "The default gravity scale is 0.5.", "scales = [0.5] * len(ids)",
    # a label excuses its own number, not the others on the line
    "Kp 3.5 holds the joint (1.75 in the units before 0.4.0).", "Before 0.4.0 the units were different: use Kp 1.71.",
    "It was 0.0504 of earlier versions, and Kd 0.043 is the default.",
    "servo.configure(kp=3.5)", "servo.set_gains(kd=0.10)", "KP = 3.5", "KD = 0.10", "configure(kp = 0.253)",
])
def test_the_old_unit_check_catches_every_old_number(old):
    assert old_units_in("A line.\n" + old + "\nAnother line.") == [(2, old)]


@pytest.mark.parametrize("fine", [
    "0.80–1.38 of the model's torque (0.40–0.69 in the units before 0.4.0).",
    "0.80-1.38 of the URDF's (0.40-0.69 in the\ntorque units before 0.4.0)",                    # a wrapped label
    "(the same as 0.3.x's Kp 1.71 / Kd 0.043, the default gains)",
    "In the units before 0.4.0 the gains read Kp 1.71 and\nKd 0.043. The new ones are twice as large.",
    "twice the 0.0504 of earlier versions", "- **viscous loss and back-EMF:** about 0.043 N·m·s/rad",
    "--scales 0,1.38,0.88,0.80,0.80", "gravity scale per ID (default 1.0 each)", "SAMPLE_S = 0.5", "duration=0.5",
    "the defaults moved from 3.5 / 0.10 to 7.0 / 0.20", "servo.configure(kp=7.0, kd=0.20)", "KD = 0.06", "kp=35.0",
])
def test_the_old_unit_check_leaves_labelled_and_new_numbers_alone(fine):
    assert old_units_in(fine) == []


def test_docs_and_examples_use_the_040_torque_units():
    """K is 0.1008 N*m/V since 0.4.0: an old-unit number may stay only where the text says it is the old unit."""
    assert old_unit_lines(ROOT) == []


def test_the_m077_derivation_gives_the_numbers_the_library_uses():
    """firmware/docs/M077_BETA.md is what docs/models.md links to: the same K and gains as models.M077, and the word
    the host writes for K."""
    from openxl330 import registers
    from openxl330.models import M077
    path = ROOT / "firmware" / "docs" / "M077_BETA.md"
    if not path.is_file():
        pytest.skip("the source archive has no firmware/ folder")
    text, models_doc = _text("firmware/docs/M077_BETA.md"), _text("docs/models.md")
    for value in (M077.k_nm_per_v, M077.kp_comp, M077.kd_comp, M077.kp_plain, M077.kd_plain):
        number = f"{value:.4f}" if value < 0.1 else f"{value:.3f}"
        assert number in text and number in models_doc, number
    assert str(round(M077.k_nm_per_v * registers.TORQUE_Q)) in text


def test_docs_state_the_040_defaults_and_bounds():
    assert "0 <= kp <= 100" in _text("docs/api.md") and "0 <= kd <= 4" in _text("docs/api.md")
    assert "| 0.1008, checked on two servos |" in _text("docs/models.md")
    assert "| 7.0, 0.20, tuned |" in _text("docs/models.md")
    assert "Q23" in _text("docs/registers.md") and "Q15" in _text("docs/registers.md")


def _upgrade_notes():
    def raw(name):
        return (ROOT / name).read_text(encoding="utf-8")
    section = raw("CHANGELOG.md").split("## 0.4.0", 1)[1].split("\n## 0.3.0", 1)[0]
    note = raw("README.md").split("## Upgrading from 0.3", 1)[1].split("\n## ", 1)[0]
    return (("CHANGELOG 0.4.0 section", section), ("README upgrade note", note))


@pytest.mark.parametrize("name,text", _upgrade_notes())
def test_upgrade_note_says_to_double_the_torque_numbers(name, text):
    """A 0.3.0 script with hard-coded gains runs on 0.4.0 at half the stiffness, silently: the note gives the rule."""
    from openxl330.models import M288
    head, rest = re.split(r"(?i)\bdouble these numbers:?", text, maxsplit=1)
    assert "keep the same behaviour" in head, name
    _, bullets, after = rest.split("\n\n", 2)
    for code in ("configure", "set_gains", "set_torque", "friction", "damping", "inertia_ff", "inertia_fb", "boost",
                 "k_nm_per_v", "kp_comp", "kd_comp", "kp_plain", "kd_plain"):
        assert f"`{code}`" in bullets, f"{name}: the doubling list lacks `{code}`"
    for code in ("friction_load", "friction_speed", "boost_s"):
        assert f"`{code}`" not in bullets, f"{name}: the doubling list names `{code}`"
    unchanged = re.search(r"[^.]*(?:do not change|These do not change)[^.]*\.", after).group(0)
    assert "`friction_load`" in unchanged and "`friction_speed`" in unchanged, name
    assert "configure(3.5, 0.10)" in text and "half the stiffness" in " ".join(text.split()), name
    flat = " ".join(text.split())
    assert "`configure()` with no gains needs no change" in flat, name
    assert f"{M288.k_nm_per_v:g}" in text, name
    assert f"{M288.kp_comp:.1f} / {M288.kd_comp:.2f}" in text, name
    assert "compat layer" in flat and "stock-unit" in flat, name
    assert "half" in text and "halve" not in text, name
    for option in ("configure --kp", "gravity_teach.py --scales"):
        assert f"{option}`" in bullets or f"{option}` " in bullets, f"{name}: the doubling list lacks {option}"


@pytest.mark.parametrize("name,text", _upgrade_notes())
def test_upgrade_note_says_the_compat_layer_needs_updated_servos(name, text):
    """compat serves only the bundled releases: after the package upgrade, a script on a fast18 servo stops."""
    from openxl330.compat import dynamixel_table
    assert not any("fast18" in release for release in dynamixel_table.bundled_releases())
    flat = " ".join(text.split())
    for word in ("LeRobot", "Reachy Mini", "`StockTable`", "`NotSupported`", "`openxl330 update`", "fast18", "fast19",
                 "stay on openxl330 0.3.0"):
        assert word in flat, f"{name}: {word}"


# Every place that says what fast19, the bundled firmware, has not run on yet: the six-servo arm, and openxl330's own
# commands (it ran on two other servos with bench tools). They must all say the same.
NOT_RUN_YET = (
    ("README.md", "fast19 has not yet run on the six-servo arm or through openxl330's own commands."),
    ("README.md", "It has not yet run on the six-servo arm, and not yet through openxl330's own commands."),
    ("README.md", "Not yet tested on hardware: fast19 on the six-servo arm and through openxl330's own commands,"),
    ("README.md", "`openxl330 recover` with release 18 or 19, the logging image (`update --variant logging` and the "
                  "DAQ drain),"),
    ("CHANGELOG.md", "the message names the command. fast19 has not yet run on the six-servo arm or through "
                     "openxl330's own commands."),
    ("CHANGELOG.md", "on fast18 and fast19 alike. fast19 has not yet run on the six-servo arm or through openxl330's "
                     "own commands."),
    ("CHANGELOG.md", "one six-servo arm with releases 16 to 18, not yet release 19."),
    ("docs/install.md", "has not yet run on the six-servo arm or through openxl330's own commands"),
    ("docs/limitations.md", "It has not yet run on the six-servo arm or through openxl330's own commands."),
    ("docs/limitations.md", "and not yet on the six-servo arm or through openxl330's own commands."),
    ("docs/experimental.md", "Neither direction has run yet with release 19"),
    ("firmware/README.md", "Not yet run on hardware: > - fast19 on the six-servo arm;"),
    ("src/openxl330/cli.py", "not yet with release 19; see docs/experimental.md"),        # EXPERIMENTAL_NOTE
    ("src/openxl330/cli.py", "not yet with release 19 (see docs/experimental.md)"),       # `experimental --help`
    ("src/openxl330/experimental.py", "and not with release 19"),
)
# The same statement in other words: a "not" in one sentence with the arm, the commands or the release, or shortly after
# it ("fast19 is untested").
NOT_RUN = r"\b(?:not (?:yet|with|been|run|ran|tested|tried)|has not|have not|hasn't|neither|never|untested)\b"
WHERE = r"(?:(?:six-servo|the|our|an) arm\b|openxl330's own commands|fast19|releases? (?:18 (?:or|and) )?19\b)"
SAYS_NOT_RUN = re.compile(rf"(?i){NOT_RUN}(?:(?!\. )[^|])*?{WHERE}|{WHERE}(?:(?!\. )[^|]){{0,40}}?{NOT_RUN}")


@pytest.mark.parametrize("says", [
    "fast19 has not been tried on the six-servo arm.", "Release 19 is untested on the arm.",
    "It is untested on our arm.", "fast19 is untested.", "Release 19 has not been tried.", "The arm has never seen it.",
    "never run with release 19",
    "It has not yet run through openxl330's own commands.", "`recover` was not tested with release 18 or 19.",
])
def test_the_not_run_check_catches_other_words(says):
    assert SAYS_NOT_RUN.search(says)


@pytest.mark.parametrize("fine", [
    "fast19 was qualified on two servos. Linux is not yet tested.", "Release 18 ran on the six-servo arm.",
    "The stock version is not proven, unless you pass `--allow-untested`.", "Walking was not tested.",
])
def test_the_not_run_check_leaves_other_sentences_alone(fine):
    assert not SAYS_NOT_RUN.search(fine)


def _status_text(name):
    """The text of a file with its white space collapsed, and a full stop between paragraphs: the 0.4.0 section of the
    changelog, the strings of a Python file (in the source a message is split over several lines), else the whole
    file."""
    text = (ROOT / name).read_text(encoding="utf-8")
    if name == "CHANGELOG.md":
        text = text.split("## 0.4.0", 1)[1].split("\n## ", 1)[0]
    if name.endswith(".py"):
        text = "\n\n".join(n.value for n in ast.walk(ast.parse(text))
                           if isinstance(n, ast.Constant) and isinstance(n.value, str))
    return " ".join(re.sub(r"\n\s*\n", " . ", text).split())


def _in_the_source_archive(name):
    """The source archive has no firmware/ folder."""
    return (ROOT / "firmware").is_dir() or not name.startswith("firmware/")


def test_every_place_says_the_same_about_what_fast19_has_not_run_on():
    says = {f"{name}: {words}": words in _status_text(name) for name, words in NOT_RUN_YET
            if _in_the_source_archive(name)}
    missing = [place for place, said in says.items() if not said]
    assert missing in ([], list(says)), "some places say it and these do not: " + "; ".join(missing)


def test_the_list_names_every_place_that_says_what_fast19_has_not_run_on():
    files = ["README.md", "CHANGELOG.md", "firmware/README.md",
             *(path.relative_to(ROOT).as_posix() for folder, pattern in (("docs", "*.md"), ("firmware/docs", "*.md"),
                                                                          ("actuator-model", "**/*.md"),
                                                                          ("examples", "*.py"),
                                                                          ("src/openxl330", "**/*.py"))
               for path in sorted((ROOT / folder).glob(pattern)))]
    unlisted = []
    for name in filter(_in_the_source_archive, files):
        text = _status_text(name)
        for listed, words in NOT_RUN_YET:
            if listed == name:
                text = text.replace(words, "")
        unlisted += [f"{name}: ...{text[max(0, m.start() - 60):m.end() + 20]}..." for m in SAYS_NOT_RUN.finditer(text)]
    assert unlisted == []


def test_every_place_says_the_same_about_the_graphical_tool():
    """True before and after openxl-studio is on PyPI: the README cannot be edited once it is the PyPI page."""
    readme, changes = _text("README.md"), _text("CHANGELOG.md").split("## 0.3.0", 1)[0]
    for name, text in (("README", readme), ("CHANGELOG", changes), ("limitations", _text("docs/limitations.md"))):
        assert "separate package, openxl-studio" in text, name
        assert 'Once it is on PyPI, `pip install "openxl330[studio]"` installs it together with openxl330' in text, name
        assert not re.search(r"(?i)no graphical tool|v1\.1|not on PyPI yet", text), name


def test_the_driver_fault_is_named_wherever_the_other_faults_are():
    from openxl330.compat import StockTable
    for name in ("README.md", "docs/api.md"):
        others = _text(name).split("other faults are integrity checks", 1)[1][:600]
        assert "`sensor`" in others and "`timing`" in others and "`driver`" in others, name
    latched = SimpleNamespace(faults=("driver",), warnings=())
    assert StockTable._hw_error(None, latched) == 1 << 4 and "driver → bit 4" in _text("docs/compat.md")


def test_changelog_and_readme_lead_with_the_040_summary():
    readme = _text("README.md")
    assert "What's new in 0.4.0" in readme and "What's new in 0.3.0" not in readme
    assert "Upgrading from 0.3" in readme
