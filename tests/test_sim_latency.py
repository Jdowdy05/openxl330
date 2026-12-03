"""Bus.simulated(latency=...): a per-exchange adapter delay plus wire time, in real (wall-clock) time."""
import time

import pytest

from openxl330 import Bus, sim
from openxl330.errors import InvalidArgument


def one_read_seconds(bus):
    bus.read(1, 640, 64)                                    # warm up (first exchange may identify the servo)
    t0 = time.perf_counter()
    bus.read(1, 640, 64)
    return time.perf_counter() - t0


def test_adapter_delay_is_latency_plus_wire_time_at_ten_bits_per_byte():
    assert sim.adapter_delay('u2d2', 1_000_000, 100) == pytest.approx(0.016 + 0.001)
    assert sim.adapter_delay('buslinker', 1_000_000, 100) == pytest.approx(0.0015 + 0.001)
    assert sim.adapter_delay(0.004, 57600, 72) == pytest.approx(0.004 + 0.0125)


def test_u2d2_latency_makes_a_read_take_about_16_ms_of_wall_time():
    with Bus.simulated(1, latency='u2d2') as bus:
        assert 0.016 <= one_read_seconds(bus) < 0.06


def test_numeric_latency_is_seconds_per_exchange():
    with Bus.simulated(1, latency=0.005) as bus:
        assert 0.005 <= one_read_seconds(bus) < 0.04


def test_default_simulated_bus_stays_instant():
    with Bus.simulated(1) as bus:
        assert one_read_seconds(bus) < 0.004


def test_sync_write_without_replies_costs_only_its_wire_time():
    with Bus.simulated(2, latency='u2d2') as bus:
        group = bus.group([1, 2])
        group.configure()
        t0 = time.perf_counter()
        group.set_gains({1: (3.5, 0.1), 2: (3.5, 0.1)}, verify=False)
        assert time.perf_counter() - t0 < 0.008


@pytest.mark.parametrize('bad', ['usb', -0.001, float('nan'), True, object()])
def test_bad_latency_is_refused(bad):
    with pytest.raises(InvalidArgument):
        Bus.simulated(1, latency=bad)
