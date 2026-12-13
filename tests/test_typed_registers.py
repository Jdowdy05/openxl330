"""Typed access to the protection settings (848), the gear-train compensation (324) and the PD configuration (704):
Servo.protections / set_protections, compensation / set_compensation / default_compensation, pd_config, and the Group
variants. Against the simulated bus; the firmware layouts are in firmware/firmware/app.c and joint_control.c."""
from __future__ import annotations

import re
import struct
from dataclasses import replace
from pathlib import Path

import pytest

from openxl330 import Bus, Compensation, PDConfig, Protections, models
from openxl330.errors import InvalidArgument, Refused

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def bus():
    with Bus.simulated(2) as b:
        yield b


# ------------------------------------------------------------------------------------------------ protections (848)
def test_protections_read_the_fast17_power_up_defaults(bus):
    p = bus.servo(1).protections()
    assert isinstance(p, Protections)
    assert (p.current_a, p.temperature_c, p.voltage_max_v) == (1.0, 65, 8.0)
    assert p.current_rms_a == 0.0


def test_set_protections_changes_only_the_named_settings(bus):
    s = bus.servo(1)
    s.set_protections(temperature_c=55)
    assert s.protections() == Protections(current_a=1.0, temperature_c=55, voltage_max_v=8.0, current_rms_a=0.0)
    s.set_protections(current_a=1.5, voltage_max_v=7.2)
    p = s.protections()
    assert (p.current_a, p.temperature_c, p.voltage_max_v) == (1.5, 55, 7.2)


def test_current_protection_off_reads_back_as_none(bus):
    s = bus.servo(1)
    s.set_protections(current_a=None)
    assert s.protections().current_a is None
    s.set_protections(current_a=0.8)
    assert s.protections().current_a == 0.8


@pytest.mark.parametrize('kw', [dict(current_a=100.001), dict(current_a=-0.1), dict(temperature_c=19),
                                dict(temperature_c=101), dict(temperature_c=60.5), dict(voltage_max_v=4.9),
                                dict(voltage_max_v=8.1), dict(voltage_max_v=float('nan')), dict(current_a='1'),
                                dict(temperature_c=True)])
def test_set_protections_refuses_values_the_firmware_would_reject(bus, kw):
    s = bus.servo(1)
    with pytest.raises(InvalidArgument):
        s.set_protections(**kw)
    assert s.protections().temperature_c == 65                 # nothing written


def test_set_protections_is_refused_while_enabled(bus):
    s = bus.servo(1)
    s.configure()
    s.enable()
    with pytest.raises(Refused, match='disable'):
        s.set_protections(temperature_c=50)
    s.disable()
    assert s.protections().temperature_c == 65


def test_live_rms_current_is_reported_while_enabled(bus):
    s = bus.servo(1)
    s.configure()
    s.enable()
    s.set_duty(0.5)
    assert s.protections().current_rms_a >= 0.0


# ------------------------------------------------------------------------------------------------ compensation (324)
def test_default_compensation_tables_match_the_firmware_source():
    """app.c: the M077 table (APP_GEAR=77) first, then the M288 table."""
    source = ROOT / 'firmware' / 'firmware' / 'app.c'
    if not source.is_file():
        pytest.skip('the source archive has no firmware/ folder')
    tables = re.findall(r'app_comp_default\[10\]=\{([^}]*)\}', source.read_text(encoding='utf-8'))
    words = [[int(w.rstrip('u'), 0) for w in t.split(',')[:9]] for t in tables]
    assert words == [list(models.M077.comp_default), list(models.M288.comp_default)]


def test_compensation_reads_the_power_up_table_in_si(bus):
    c = bus.servo(1).compensation()
    assert isinstance(c, Compensation) and c.active
    assert c == Compensation.from_words(models.M288.comp_default)
    assert c.friction == pytest.approx(68451 / 2 ** 23)          # c0, N*m
    assert c.friction_load == pytest.approx(20054 / 2 ** 16)     # c1
    assert c.damping == pytest.approx(1401 / 2 ** 15)            # b, N*m*s/rad
    assert c.inertia_ff == pytest.approx(6375 / 2 ** 23)         # ja, kg*m^2
    assert c.friction_speed == pytest.approx(3277 / 2 ** 16)     # veps, rad/s
    assert (c.boost, c.boost_s) == (0.0, 0.0)
    assert c.inertia_fb == pytest.approx(9040 / 2 ** 23)         # jfb, kg*m^2
    assert (c.accel_filter_shift, c.fast_accel) == (2, True)
    assert c == bus.servo(1).default_compensation()


def test_compensation_round_trips_its_words():
    words = (68451, 20054, 1401, 6375, 3277, 1000, 12, 9040, 0x102)
    assert Compensation.from_words(words).words() == words


def test_set_compensation_off_then_default_again(bus):
    s = bus.servo(1)
    s.set_compensation(Compensation.off())
    off = s.compensation()
    assert not off.active and off == Compensation.off()
    s.set_compensation(s.default_compensation())
    assert s.compensation() == s.default_compensation()


def test_set_compensation_writes_a_changed_field_live_while_enabled(bus):
    s = bus.servo(1)
    s.configure()
    s.enable()
    s.set_compensation(replace(s.compensation(), inertia_fb=0.0))
    c = s.compensation()
    assert c.inertia_fb == 0.0 and c.friction == pytest.approx(68451 / 2 ** 23)


def test_compensation_off_changes_the_configure_defaults(bus):
    s = bus.servo(1)
    s.set_compensation(Compensation.off())
    applied = s.configure()
    assert not applied['comp'] and (applied['kp'], applied['kd']) == (models.M288.kp_plain, models.M288.kd_plain)


def test_filter_settings_alone_do_not_count_as_active_compensation(bus):
    """Shift and fast_accel shape the acceleration estimate only: with every coefficient zero nothing is added."""
    s = bus.servo(1)
    s.set_compensation(Compensation(accel_filter_shift=2, fast_accel=True))
    assert not s.compensation().active
    assert not s.configure()['comp']


@pytest.mark.parametrize('kw', [dict(friction=0.21), dict(friction=-0.001), dict(friction_load=1.01),
                                dict(damping=0.101), dict(inertia_ff=0.0201), dict(friction_speed=5.1),
                                dict(boost=0.61), dict(boost_s=0.021), dict(inertia_fb=0.0101),
                                dict(accel_filter_shift=8), dict(accel_filter_shift=1.5), dict(fast_accel=1),
                                dict(friction=0.01, friction_speed=0.0), dict(damping=float('inf'))])
def test_set_compensation_refuses_what_the_firmware_would_reject(bus, kw):
    s = bus.servo(1)
    with pytest.raises(InvalidArgument):
        s.set_compensation(replace(Compensation.off(), **kw))
    assert s.compensation() == s.default_compensation()         # nothing written


def test_set_compensation_needs_a_compensation(bus):
    with pytest.raises(InvalidArgument, match='Compensation'):
        bus.servo(1).set_compensation(None)


def test_live_compensation_torque_is_read_only(bus):
    s = bus.servo(1)
    c = s.compensation()
    assert c.torque == 0.0                                        # word 9 is the live torque, not the CMP1 magic
    assert replace(c, torque=0.5) == c                            # not part of the settings
    assert replace(c, torque=0.5).words() == c.words()


def test_simulator_rejects_a_324_write_the_firmware_rejects(bus):
    words = list(models.M288.comp_default)
    words[7] = 83887                                              # jfb above 1e-2 kg*m^2
    with pytest.raises(Exception) as e:
        bus.wire.write(1, 324, struct.pack('<10I', *words, 0x31504D43))
    assert getattr(e.value, 'error', None) == 4


# ------------------------------------------------------------------------------------------------ PD config (704)
def test_pd_config_before_configure(bus):
    p = bus.servo(1).pd_config()
    assert isinstance(p, PDConfig) and not p.configured and p.compensation


def test_pd_config_after_configure_and_live_gains(bus):
    s = bus.servo(1)
    s.configure()
    p = s.pd_config()
    assert p.configured and p.kp == 7.0 and p.kd == pytest.approx(0.20, abs=2 ** -15)   # Q15
    assert p.torque_constant == pytest.approx(models.M288.k_nm_per_v, abs=1e-7)
    assert p.torque_limit == 4.0 and p.compensation
    s.set_gains(4.0, 0.10)
    assert s.pd_config().kp == 4.0 and s.pd_config().kd == pytest.approx(0.10, abs=2 ** -15)


# ------------------------------------------------------------------------------------------------ groups
def test_group_reads_all_three(bus):
    g = bus.group([1, 2])
    g.configure()
    assert set(g.protections()) == {1, 2} and g.protections()[2].temperature_c == 65
    assert g.compensation()[1] == bus.servo(1).default_compensation()
    assert all(p.configured and p.kp == 7.0 for p in g.pd_config().values())


def test_group_set_protections_and_compensation(bus):
    g = bus.group([1, 2])
    g.set_protections({1: dict(temperature_c=50), 2: dict(current_a=None)})
    p = g.protections()
    assert p[1].temperature_c == 50 and p[1].current_a == 1.0 and p[2].current_a is None
    g.set_compensation({2: Compensation.off()})
    c = g.compensation()
    assert c[1].active and not c[2].active


def test_group_set_protections_writes_nothing_if_any_member_is_enabled(bus):
    g = bus.group([1, 2])
    bus.servo(2).configure()
    bus.servo(2).enable()
    with pytest.raises(Refused, match='ID 2'):
        g.set_protections({1: dict(temperature_c=50), 2: dict(temperature_c=50)})
    assert g.protections()[1].temperature_c == 65


def test_m077_image_loads_and_reports_its_own_table():
    from openxl330 import Calibration, images
    from openxl330.sim import SimPort, SimServo, default_eeprom
    eeprom = default_eeprom(1)
    eeprom[0:2] = struct.pack('<H', 1190)
    program = images.bundled('fw231-comp2-fast19-m077').packaged().raw
    with Bus(SimPort([SimServo(1, mode='app', program=program, eeprom=eeprom)]), calibration=Calibration()) as b:
        s = b.servo(1)
        assert s.compensation() == Compensation.from_words(models.M077.comp_default) == s.default_compensation()
