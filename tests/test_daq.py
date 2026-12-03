"""The DAQ ring on the logging images (fast17+ '-log'): Servo.daq(decimation) and Servo.daq_drain(max_records), and the
simulated ring (Bus.simulated(variant='logging')). Firmware: app.c app_record_applied (a record every `decimation`
2 kHz ticks, ON or OFF; a full 32-record ring counts drops; ARM empties it and zeroes the drops), read 1536 (32 B per
record, zero-filled once empty, 384 B per read), write 840 (decimation 1..4, OFF only, empties the ring), status words
108 (drops) and 112 (records queued | period_us << 16)."""
from __future__ import annotations

import math
import struct

import pytest

from openxl330 import Bus, Calibration, DAQBatch, images, registers
from openxl330.errors import InvalidArgument, NotSupported, Refused
from openxl330.sim import SimPort, SimServo

LOG = images.bundled("fw231-comp2-fast18-log").packaged().raw


def log_bus(n=1, calibration=None):
    """Logging servos on a FakeClock bus: time passes only through bus.wire.sleep."""
    servos = [SimServo(i, mode="app", program=LOG, seed=i) for i in range(1, n + 1)]
    return Bus(SimPort(servos), calibration=calibration or Calibration())


def test_record_decoder_matches_the_firmware_layout():
    raw = struct.pack("<Ii4ihhhH", 123456, 2100, 411775, -65536, 32768, 1 << 23, 240, -120, -32, 0x8002)
    r = registers.decode_daq_record(raw)
    assert r == dict(t_us=123456, counts=2100, qd_q16=411775, vd_q16=-65536, v_hat_q16=32768, torque_q24=1 << 23,
                     command=240, actual=-120, a_hat_q4=-32, flags=0x8002)
    assert registers.decode_daq_record(bytes(32)) is None          # the firmware zero-fills once the ring is empty


def test_only_logging_images_report_the_daq_feature():
    with Bus.simulated(1, variant="logging") as bus:
        info = bus.servo(1).info
        assert "daq" in info.features and info.release == "fw231-comp2-fast18-log"
    with Bus.simulated(1) as bus:
        assert "daq" not in bus.servo(1).info.features


def test_simulated_variant_must_be_known():
    with pytest.raises(InvalidArgument):
        Bus.simulated(1, variant="fast")


def test_performance_image_refuses_with_the_update_command():
    with Bus.simulated(1) as bus:
        for call in (lambda s: s.daq(), lambda s: s.daq_drain()):
            with pytest.raises(NotSupported, match="--variant logging"):
                call(bus.servo(1))


def test_daq_reports_the_default_layout():
    with log_bus() as bus:
        assert bus.servo(1).daq() == dict(decimation=4, rate_hz=500.0, ring_records=32, records_per_read=12)


def test_daq_sets_the_decimation_while_off_only():
    with log_bus() as bus:
        s = bus.servo(1)
        assert s.daq(1)["rate_hz"] == 2000.0 and s.daq()["decimation"] == 1
        s.configure()
        s.enable()
        with pytest.raises(Refused, match="disable"):
            s.daq(2)
        assert s.daq()["decimation"] == 1


@pytest.mark.parametrize("bad", [0, 5, 2.0, True, "4"])
def test_daq_refuses_a_bad_decimation(bad):
    with log_bus() as bus:
        with pytest.raises(InvalidArgument):
            bus.servo(1).daq(bad)


@pytest.mark.parametrize("bad", [0, -1, 1.5, True])
def test_daq_drain_refuses_a_bad_count(bad):
    with log_bus() as bus:
        with pytest.raises(InvalidArgument):
            bus.servo(1).daq_drain(bad)


def test_drain_returns_records_every_period_in_order():
    with log_bus() as bus:
        s = bus.servo(1)
        s.daq(4)                                                   # empties the ring; the drop count stays
        base = s.daq_drain(40).drops                               # drops since boot (only ARM zeroes them)
        bus.wire.sleep(0.010)
        b = s.daq_drain()
        assert isinstance(b, DAQBatch) and 4 <= len(b) <= 6 and b.drops == base and b.queued == 0
        t = b.columns["t"]
        assert all(abs((t2 - t1) - 0.002) < 1e-6 for t1, t2 in zip(t, t[1:]))
        assert set(b.columns) == set(registers.DAQ_COLUMNS) and all(len(c) == len(b) for c in b.columns.values())
        assert s.daq_drain(counters=False).drops is None


def test_an_undrained_ring_overflows_and_counts_drops():
    with log_bus() as bus:
        s = bus.servo(1)
        s.daq(4)
        base = s.daq_drain(40).drops
        bus.wire.sleep(0.2)                                        # 100 records due, 32 fit
        b = s.daq_drain()
        assert len(b) == 12 and b.queued >= 20 and 60 <= b.drops - base <= 70
        rest = s.daq_drain(40)
        assert len(rest) >= 20 and rest.queued == 0 and rest.drops == b.drops
        assert rest.columns["t"][0] > b.columns["t"][-1]


def test_arm_empties_the_ring_and_zeroes_the_drops():
    with log_bus() as bus:
        s = bus.servo(1)
        bus.wire.sleep(0.2)
        assert s.daq_drain().drops > 0
        s.configure()
        s.enable()
        b = s.daq_drain()
        assert b.drops == 0 and len(b) <= 2


def test_records_follow_a_move_in_calibrated_units():
    cal = Calibration()
    with log_bus(calibration=cal) as bus:
        s = bus.servo(1)
        s.calibrate(zero="here", direction=-1)
        s.configure()
        s.enable()
        s.daq_drain(40)
        s.move(0.5, duration=0.2)
        cols = {k: [] for k in registers.DAQ_COLUMNS}
        for _ in range(20):
            bus.wire.sleep(0.02)
            b = s.daq_drain(40)
            assert b.drops == 0
            for k, v in b.columns.items():
                cols[k].extend(v)
        assert cols["reference"][-1] == pytest.approx(0.5, abs=1e-3)
        assert cols["position"][-1] == pytest.approx(s.position, abs=0.01) and cols["position"][-1] > 0.45
        assert max(cols["velocity"]) > 1.0 and max(cols["reference_velocity"]) > 1.0
        assert not any(f & 0x8000 for f in cols["flags"])
        assert all(-1.0 <= d <= 1.0 for d in cols["duty"])


def test_simulated_logging_bus_drains_too():
    with Bus.simulated(2, variant="logging") as bus:
        s = bus.servo(2)
        s.daq(1)
        b = s.daq_drain(40)                                        # real time: a few records at 2 kHz
        assert isinstance(b.drops, int) and isinstance(b.queued, int) and set(b.columns) == set(registers.DAQ_COLUMNS)
