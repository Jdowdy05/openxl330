"""Progress hooks for a GUI: install.*(on_phase=callable(servo_id, phase)) reports each phase as the install enters it,
and experimental.flash_all(should_stop=callable()) can stop a fleet install between servos, never mid-install."""
from __future__ import annotations

import pytest

from openxl330 import experimental as X
from openxl330 import install
from openxl330.errors import InvalidArgument
from openxl330.sim import SimServo
from openxl330.wire import LOADER_BAUD

from test_experimental import YES, f9_frames, stock


@pytest.fixture
def records(tmp_path):
    return tmp_path / "records"


def test_from_stock_reports_each_phase_in_order(sim_bus, records):
    wire, _ = sim_bus([SimServo(4, mode="stock", seed=20)], LOADER_BAUD)
    seen = []
    r = install.from_stock(wire, stock_id=4, records=records, on_phase=lambda i, phase: seen.append((i, phase)))
    assert r["completed"]
    phases = [p for _, p in seen]
    assert {i for i, _ in seen} == {4}
    for earlier, later in (("precheck", "census"), ("census", "enter_loader"), ("enter_loader", "upload"),
                           ("upload", "launch"), ("launch", "verify"), ("verify", "done")):
        assert phases.index(earlier) < phases.index(later), (earlier, later, phases)
    assert phases[0] == "precheck" and phases[-1] == "done"


def test_update_reports_phases_ending_in_done(sim_bus, records):
    s = SimServo(2, mode="stock", seed=3)
    wire, _ = sim_bus([s], LOADER_BAUD)
    install.from_stock(wire, stock_id=2, records=records)
    seen = []
    install.update(wire, servo_id=2, records=records, on_phase=lambda i, phase: seen.append(phase))
    assert "upload" in seen and "verify" in seen and seen[-1] == "done"


def test_a_failing_callback_never_stops_an_install(sim_bus, records):
    """An exception from on_phase is recorded in the receipt's warnings: the install goes on (stopping between the
    loader entry and the launch would leave the servo in the loader)."""
    s = SimServo(4, mode="stock", seed=20)
    wire, _ = sim_bus([s], LOADER_BAUD)

    def boom(servo_id, phase):
        if phase == "upload":
            raise RuntimeError("GUI went away")
    r = install.from_stock(wire, stock_id=4, records=records, on_phase=boom)
    assert r["completed"] and s.mode == "app"
    assert any("on_phase" in w and "GUI went away" in w for w in r["warnings"])


def test_on_phase_must_be_callable(sim_bus, records):
    wire, port = sim_bus([SimServo(4, mode="stock", seed=20)], LOADER_BAUD)
    with pytest.raises(InvalidArgument, match="on_phase"):
        install.from_stock(wire, stock_id=4, records=records, on_phase="print")
    assert not f9_frames(port)


def test_flash_all_passes_on_phase_per_servo(sim_bus, records):
    wire, _ = sim_bus([stock(2, seed=2), stock(3, seed=3)], LOADER_BAUD)
    seen = []
    X.flash_all(wire, confirm=YES, records=records, on_phase=lambda i, phase: seen.append((i, phase)))
    done = [i for i, phase in seen if phase == "done"]
    assert done == [2, 3]
    assert max(k for k, (i, _) in enumerate(seen) if i == 2) < min(k for k, (i, _) in enumerate(seen) if i == 3)


def test_flash_all_stops_between_servos_when_asked(sim_bus, records):
    a, b, c = stock(2, seed=2), stock(3, seed=3), stock(5, seed=5)
    wire, port = sim_bus([a, b, c], LOADER_BAUD)
    stop = []
    result = X.flash_all(wire, confirm=YES, records=records,
                         on_phase=lambda i, phase: stop.append(1) if phase == "done" else None,
                         should_stop=lambda: bool(stop))
    assert [r["id"] for r in result["installed"]] == [2] and result["not_started"] == [3, 5]
    assert result["cancelled"] and (a.mode, b.mode, c.mode) == ("app", "stock", "stock")
    assert len(f9_frames(port)) == 1 and result["final"] is not None


def test_flash_all_checks_should_stop_before_the_first_servo(sim_bus, records):
    wire, port = sim_bus([stock(2, seed=2)], LOADER_BAUD)
    result = X.flash_all(wire, confirm=YES, records=records, should_stop=lambda: True)
    assert result["cancelled"] and result["installed"] == [] and result["not_started"] == [2]
    assert not f9_frames(port)


def test_flash_all_without_a_stop_reports_nothing_left(sim_bus, records):
    wire, _ = sim_bus([stock(2, seed=2)], LOADER_BAUD)
    result = X.flash_all(wire, confirm=YES, records=records)
    assert result["not_started"] == [] and not result["cancelled"]


def test_should_stop_must_be_callable(sim_bus, records):
    wire, port = sim_bus([stock(2, seed=2)], LOADER_BAUD)
    with pytest.raises(InvalidArgument, match="should_stop"):
        X.flash_all(wire, confirm=YES, records=records, should_stop=True)
    assert not f9_frames(port)
