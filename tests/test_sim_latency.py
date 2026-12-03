"""Bus.simulated(latency=...): a per-exchange adapter delay plus wire time, in real (wall-clock) time.

The delays are checked on the sleeps the simulated port asks for, not on wall-clock upper bounds: shared CI runners
can oversleep a 17 ms sleep by tens of milliseconds, and Windows on Python 3.10 rounds a short sleep up to a ~15.6 ms
timer tick. One wall-clock test checks that the delay is real time, with a lower bound only."""
import time

import pytest

from openxl330 import Bus, sim
from openxl330.errors import InvalidArgument

READ_640_64_BYTES = 14 + 75                                 # read request, then a 64 B status reply


@pytest.fixture
def sleeps(monkeypatch):
    """Records the sleeps requested while active, without sleeping."""
    calls = []
    monkeypatch.setattr(time, 'sleep', calls.append)
    return calls


def test_adapter_delay_is_latency_plus_wire_time_at_ten_bits_per_byte():
    assert sim.adapter_delay('u2d2', 1_000_000, 100) == pytest.approx(0.016 + 0.001)
    assert sim.adapter_delay('buslinker', 1_000_000, 100) == pytest.approx(0.0015 + 0.001)
    assert sim.adapter_delay(0.004, 57600, 72) == pytest.approx(0.004 + 0.0125)


def test_u2d2_latency_makes_a_read_take_at_least_16_ms_of_wall_time():
    with Bus.simulated(1, latency='u2d2') as bus:
        bus.read(1, 640, 64)                                # warm up (first exchange may identify the servo)
        t0 = time.perf_counter()
        bus.read(1, 640, 64)
        assert time.perf_counter() - t0 >= 0.016


def test_u2d2_read_sleeps_the_adapter_latency_plus_its_wire_time(monkeypatch):
    with Bus.simulated(1, latency='u2d2') as bus:
        bus.read(1, 640, 64)
        calls = []
        monkeypatch.setattr(time, 'sleep', calls.append)
        bus.read(1, 640, 64)
    assert calls == [pytest.approx(sim.adapter_delay('u2d2', 1_000_000, READ_640_64_BYTES))]


def test_numeric_latency_is_seconds_per_exchange(monkeypatch):
    with Bus.simulated(1, latency=0.005) as bus:
        bus.read(1, 640, 64)
        calls = []
        monkeypatch.setattr(time, 'sleep', calls.append)
        bus.read(1, 640, 64)
    assert calls == [pytest.approx(0.005 + READ_640_64_BYTES * 10 / 1_000_000)]


def test_default_simulated_bus_stays_instant(sleeps):
    with Bus.simulated(1) as bus:
        bus.read(1, 640, 64)
        bus.read(1, 640, 64)
    assert sleeps == []


def test_sync_write_without_replies_costs_only_its_wire_time(monkeypatch):
    with Bus.simulated(2, latency='u2d2') as bus:
        group = bus.group([1, 2])
        group.configure()
        calls = []
        monkeypatch.setattr(time, 'sleep', calls.append)
        sent = len(bus.port.tx_log)
        group.set_gains({1: (3.5, 0.1), 2: (3.5, 0.1)}, verify=False)
        frames = [data for _, data in bus.port.tx_log[sent:]]
    assert len(frames) == 1                                  # one Sync Write, no reply
    assert calls == [pytest.approx(len(frames[0]) * 10 / 1_000_000)]


@pytest.mark.parametrize('bad', ['usb', -0.001, float('nan'), True, object()])
def test_bad_latency_is_refused(bad):
    with pytest.raises(InvalidArgument):
        Bus.simulated(1, latency=bad)
