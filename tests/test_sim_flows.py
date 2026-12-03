"""Simulator features for GUI flows: stock servos on Bus.simulated (install and flash-all), and fault injection on a
simulated servo (supply voltage, temperature, and a current the I2t protection integrates)."""
from __future__ import annotations

import pytest

from openxl330 import Bus, Calibration
from openxl330 import experimental as X
from openxl330 import install
from openxl330.errors import InvalidArgument, Rejected
from openxl330.sim import SimPort, SimServo
from openxl330.wire import APP_BAUD, LOADER_BAUD

from test_api import release_servos


@pytest.fixture
def records(tmp_path):
    return tmp_path / "records"


# ------------------------------------------------------------------------------------------- 6a: stock servos
def test_simulated_stock_servos_answer_at_the_factory_baud_only():
    with Bus.simulated(3, stock=[3]) as bus:
        assert [i.id for i in bus.scan()] == [1, 2]
        found = {i.id: i for i in bus.scan(all_bauds=True)}
        assert found[3].firmware.startswith("stock") and found[3].baud == LOADER_BAUD and not found[3].supported
        assert found[3].model == "XL330-M288" and found[1].supported


def test_simulated_stock_servo_installs_with_from_stock(records):
    with Bus.simulated(2, stock=[2]) as bus:
        r = install.from_stock(bus.wire, stock_id=2, records=records)
        assert r["completed"] and r["servo_id"] == 2
        bus.wire.port.baudrate = APP_BAUD
        assert bus.servo(2).info.supported


def test_simulated_stock_servos_flash_all(records):
    with Bus.simulated(3, stock=[2, 3]) as bus:
        result = X.flash_all(bus.wire, confirm=lambda plan: True, records=records)
        assert [r["id"] for r in result["installed"]] == [2, 3]
        assert [s["id"] for s in result["skipped"]] == [1]


@pytest.mark.parametrize("bad", [[0], [4], [2, 2], ["2"], [True], 2])
def test_simulated_stock_ids_must_be_among_the_servos(bad):
    with pytest.raises(InvalidArgument):
        Bus.simulated(3, stock=bad)


# ------------------------------------------------------------------------------------------- 6c: fault injection
def fake_clock_bus(n=1):
    """A Bus whose clock advances only through bus.wire.sleep (no real waiting)."""
    return Bus(SimPort(release_servos(n)), calibration=Calibration())


def armed(bus, servo_id=1):
    s = bus.servo(servo_id)
    s.configure()
    s.enable()
    return s


def test_port_servo_returns_the_simulated_servo():
    with Bus.simulated(2) as bus:
        assert isinstance(bus.port.servo(2), SimServo) and bus.port.servo(2).effective_id() == 2
        with pytest.raises(InvalidArgument):
            bus.port.servo(7)


def test_injected_supply_above_the_limit_trips_voltage():
    with fake_clock_bus() as bus:
        s = armed(bus)
        bus.port.servo(1).inject(voltage=8.4)
        bus.wire.sleep(0.01)
        st = s.status()
        assert st.voltage == pytest.approx(8.4) and not st.enabled and st.faults == ["voltage"]


def test_injected_temperature_trips_and_recovers():
    with fake_clock_bus() as bus:
        s = armed(bus)
        sim = bus.port.servo(1)
        sim.inject(temperature=70)
        bus.wire.sleep(0.01)
        assert s.status().faults == ["temperature"] and not s.status().enabled
        sim.inject(temperature=None)                       # back to the simulator's resting temperature
        bus.wire.sleep(0.01)
        s.clear_faults()
        assert s.status().faults == [] and s.status().temperature < 65


def test_injected_current_trips_after_the_i2t_delay():
    """1.5 A against the 1.0 A limit: I^2 filtered with tau 2.05 s crosses 1 A^2 at -2.05 ln(1 - 1/2.25) = 1.2 s."""
    with fake_clock_bus() as bus:
        s = armed(bus)
        bus.port.servo(1).inject(current=1.5)
        bus.wire.sleep(1.1)
        assert s.status().enabled and 0.9 < s.protections().current_rms_a < 1.0
        assert s.state().current == pytest.approx(1.5, abs=0.01)
        bus.wire.sleep(0.2)
        st = s.status()
        assert not st.enabled and st.faults == ["current"]


def test_injected_current_does_not_trip_with_the_protection_off():
    with fake_clock_bus() as bus:
        s = bus.servo(1)
        s.set_protections(current_a=None)
        s.configure()
        s.enable()
        bus.port.servo(1).inject(current=3.0)
        bus.wire.sleep(5.0)
        assert s.status().enabled and 2.8 < s.protections().current_rms_a < 3.0     # sqrt(9 (1 - e^(-5/2.048)))


def test_clear_is_refused_until_the_rms_current_decays_below_the_limit():
    """Like the firmware (app.c: the I2t check runs every tick, and 126 answers 7 while the sensors are unhealthy): the
    current fault re-latches while the filtered RMS is above the limit. It decays while OFF; a clear does not reset it."""
    with fake_clock_bus() as bus:
        s = armed(bus)
        bus.port.servo(1).inject(current=1.5)
        bus.wire.sleep(1.5)
        assert s.status().faults == ["current"]
        with pytest.raises(Rejected) as e:
            s.clear_faults()
        assert e.value.error == 7
        bus.wire.sleep(1.0)
        s.clear_faults()
        assert s.status().faults == [] and 0.5 < s.protections().current_rms_a < 1.0


@pytest.mark.parametrize("kw", [dict(voltage=-1), dict(voltage="5"), dict(temperature=float("nan")),
                                dict(current=-0.5), dict(current=True), dict(pressure=3)])
def test_inject_refuses_bad_values(kw):
    with Bus.simulated(1) as bus:
        with pytest.raises((InvalidArgument, TypeError)):
            bus.port.servo(1).inject(**kw)
