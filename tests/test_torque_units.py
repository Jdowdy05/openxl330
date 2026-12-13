"""0.4.0 torque relabel: K 0.1008 N*m/V. Torques are Q23, gains Q15; every word equals 0.3.0's for the same physical
setting. The literals below were captured from the unchanged 0.3.0 code."""
from __future__ import annotations

import struct

import pytest

from openxl330 import Bus, Calibration, InvalidArgument, images, models, registers as r
from openxl330.compat import XL330_M288
from openxl330.compat.dynamixel_table import StockTable
from openxl330.servo import Compensation, check_gains, daq_columns, to_compensation
from openxl330.sim import SimPort, SimServo

RELEASE = images.Release(images.DEFAULT_RELEASE)


def _armed_sim():
    sim = SimServo(1, mode="app", program=RELEASE.packaged().raw, seed=1)
    bus = Bus(SimPort([sim]), calibration=Calibration(), check_adapter=False)
    bus.group([1]).configure()
    bus.group([1]).enable()
    return sim, bus


def test_constants():
    assert (r.TORQUE_Q, r.GAIN_Q) == (2 ** 23, 2 ** 15)
    assert (r.K_NM_PER_V, r.TORQUE_LIMIT) == (0.1008, 4.0)
    assert (r.KP_COMP, r.KD_COMP, r.KP_PLAIN, r.KD_PLAIN) == (7.0, 0.20, 3.42, 0.086)


def test_golden_words_are_those_of_0_3_0():
    assert struct.unpack('<ii', r.encode_gains(7.0, 0.20)) == (229376, 6554)
    assert struct.unpack('<IiiIIIIIiiII', r.pd_config(7.0, 0.20, 5))[:5] == (5, 229376, 6554, 845572, 33554432)
    assert struct.unpack('<IiiIIIIIiiII', r.pd_config(100, 4, 5, gain=2, limit=4))[:5] == (
        5, 3276800, 131072, 16777216, 33554432)
    with pytest.raises(InvalidArgument):
        r.pd_config(100.01, 0, 5)
    assert struct.unpack('<i', r.encode_torque(0.04)) == (335544,)
    r.encode_torque(255.9)
    with pytest.raises(InvalidArgument):
        r.encode_torque(256)
    m = models.M077
    assert (round(m.k_nm_per_v * 2 ** 23), round(m.kp_comp * 2 ** 15), round(m.kd_comp * 2 ** 15),
            round(m.kp_plain * 2 ** 15), round(m.kd_plain * 2 ** 15)) == (227225, 16564, 473, 8093, 203)
    assert (models.M288.k_nm_per_v, models.M288.kp_comp, models.M288.kd_comp,
            models.M288.kp_plain, models.M288.kd_plain) == (0.1008, 7.0, 0.20, 3.42, 0.086)
    tm, to = r.motion_model(240, 5.0, 3.0)
    assert tm == pytest.approx(2 * 0.10969964414834976, rel=1e-12)
    assert to == pytest.approx(2 * 0.0631687824406899, rel=1e-12)
    assert Compensation(friction=0.008, damping=0.04, inertia_ff=0.0008, boost=0.2, inertia_fb=0.001,
                        friction_speed=0.05).words() == (67109, 0, 1311, 6711, 3277, 1677722, 0, 8389, 0)
    c = Compensation.from_words(models.M288.comp_default)
    assert c.friction == pytest.approx(2 * 0.004079997539520264) and c.damping == pytest.approx(2 * 0.0213775634765625)
    assert c.friction_load == pytest.approx(0.305999755859375) and c.friction_speed == pytest.approx(0.0500030517578125)
    assert round(XL330_M288.kp_from_stock(400) * 2 ** 15) == 38016
    assert round(XL330_M288.kd_from_stock(800) * 2 ** 15) == 608
    assert XL330_M288.torque_per_amp_nm == 0.50


def test_simulator_motion_block_words_are_unchanged():
    sim = SimServo(1, mode="app", program=RELEASE.packaged().raw, seed=1)
    bus = Bus(SimPort([sim]), calibration=Calibration(), check_adapter=False)
    sim.motion_pwm, sim.supply_mv, sim.motion_v, sim.enabled = 240, 5000, 3.0, 1
    raw = bus.wire.read(1, *r.MOTION)
    words = struct.unpack('<iiiihh', raw)
    assert words[2] == round(0.10969964414834976 * 2 ** 24)
    assert words[3] == round(0.0631687824406899 * 2 ** 24)


def test_simulator_torque_mode_speed_is_unchanged():
    sim, bus = _armed_sim()
    bus.servo(1).set_torque(0.04)
    bus.wire.sleep(0.2)
    bus.servo(1).position
    assert sim.motion_v == pytest.approx(335544 / 2 ** 24 / 0.0214, rel=1e-12)    # 0.3.0's quantized torque word


def test_compat_goal_current_word_is_unchanged():
    with Bus.simulated(1) as bus:
        table = StockTable(bus, [1])
        table.write(1, 'Operating_Mode', 0)
        table.write(1, 'Goal_Current', 200)
        table.write(1, 'Torque_Enable', 1)
        assert bus.port.servo(1).tau_q24 == round(0.2 * 0.25 * 2 ** 24)


def test_gain_and_torque_bound_edges():
    with pytest.raises(InvalidArgument):
        r.pd_config(7.0, 4.01, 5)
    with pytest.raises(InvalidArgument):
        r.pd_config(7.0, 0.2, 5, gain=2.01)
    with pytest.raises(InvalidArgument):
        r.pd_config(7.0, 0.2, 5, limit=4.01)
    r.pd_config(100, 4, 5, gain=2, limit=4)
    assert check_gains(100, 4) == (100, 4)
    for kp, kd in ((100.01, 4), (100, 4.01)):
        with pytest.raises(InvalidArgument):
            check_gains(kp, kd)
    with Bus.simulated(1) as bus:
        servo = bus.servo(1)
        servo.configure()
        servo.set_gains(100, 4)
        for kp, kd in ((100.01, 4), (100, 4.01)):
            with pytest.raises(InvalidArgument):
                servo.set_gains(kp, kd)
    r.encode_torque(-255.9)
    with pytest.raises(InvalidArgument):
        r.encode_torque(-256)


def test_daq_torque_column_is_in_q23():
    record = dict(t_us=0, counts=2048, qd_q16=0, vd_q16=0, v_hat_q16=0, a_hat_q4=0, torque_q24=1 << 23, command=0,
                  actual=0, flags=0)
    assert daq_columns(Calibration(), 1, [record])['torque'] == [1.0]


def test_live_compensation_torque_is_in_q23():
    """Read 324 answers ten words: the nine settings of write 324, then the torque the compensation adds now."""
    settings = models.M288.comp_default
    one_newton_metre = 1 << 23                                                # Q23
    reply = struct.pack('<10I', *settings, one_newton_metre)
    assert to_compensation(reply).torque == 1.0
