"""fast18 (release 18, ABI 6): the seven rates (844), the saved start-up rate (1148, the settings log), the 200 ms
rescue window at 1 Mbaud, the WRP report in read 1144 byte 7, and the host side (feature flag, set_baud with save,
seven-rate scans)."""
from __future__ import annotations

import struct

import pytest

from openxl330 import registers
from openxl330.errors import InvalidArgument

FAST18 = dict(number=18, variant='comp', abi=6, source_id=0x4ACED1D9)
FAST18_LOG = dict(number=18, variant='comp-log', abi=6, source_id=0x4ACED1D9)


# ------------------------------------------------------------------------------------------------ register encoding
def test_rate_table_is_the_stock_code_table():
    assert registers.BAUD_RATES == (9600, 57_600, 115_200, 1_000_000, 2_000_000, 3_000_000, 4_000_000)
    assert {bps: registers.RATE_CODES[bps] for bps in registers.BAUD_RATES} == {
        9600: 0, 57_600: 1, 115_200: 2, 1_000_000: 3, 2_000_000: 4, 3_000_000: 5, 4_000_000: 6}
    assert registers.SETTINGS == 1148 and registers.SETTINGS_READ == (1148, 4)


@pytest.mark.parametrize('bps, code', [(9600, 0), (57_600, 1), (115_200, 2), (1_000_000, 3), (2_000_000, 4),
                                       (3_000_000, 5), (4_000_000, 6)])
def test_encode_save_baud(bps, code):
    assert registers.encode_save_baud(bps) == b'SET1' + bytes([2, code, 0, 0])


def test_encode_save_baud_none_clears():
    assert registers.encode_save_baud(None) == b'SET1' + bytes([2, 0xFF, 0, 0])


@pytest.mark.parametrize('bad', [4_500_000, 0, 19200, True, 1e6, '1000000'])
def test_encode_save_baud_refuses_other_rates(bad):
    with pytest.raises(InvalidArgument):
        registers.encode_save_baud(bad)


def test_decode_baud_settings():
    assert registers.decode_baud_settings(bytes([1, 1, 2, 2])) == dict(
        saved=57_600, startup=57_600, source='log', boot_state='switched')
    assert registers.decode_baud_settings(bytes([0xFF, 3, 0, 0])) == dict(
        saved=None, startup=1_000_000, source='default', boot_state='none')
    assert registers.decode_baud_settings(bytes([0, 0, 2, 3])) == dict(
        saved=9600, startup=9600, source='log', boot_state='rescued')
    assert registers.decode_baud_settings(bytes([0xFF, 5, 1, 1]))['source'] == 'devcfg'
    assert registers.decode_baud_settings(bytes([0xFF, 5, 1, 1]))['boot_state'] == 'waiting'


def test_decode_id_log_reports_formatted_and_wrp():
    raw = bytes([7, 2]) + struct.pack('<HH', 3, 252) + bytes([1, 0x80])
    assert registers.decode_id_log(raw) == dict(log_id=7, source='log', used=3, free=252, formatted=True,
                                                ecc_seen=False, log_writable=True, wrp_areas=())


@pytest.mark.parametrize('byte7, writable, areas', [(0x00, None, ()), (0x80, True, ()), (0x81, False, ('A',)),
                                                    (0x82, False, ('B',)), (0x83, False, ('A', 'B'))])
def test_decode_id_log_wrp_byte(byte7, writable, areas):
    log = registers.decode_id_log(bytes([0xFF, 0, 0, 0, 255, 0, 0, byte7]))
    assert (log['log_writable'], log['wrp_areas']) == (writable, areas)
    assert log['formatted'] is False


def test_decode_id_log_ecc_bit():
    assert registers.decode_id_log(bytes([0xFF, 0, 0, 0, 255, 0, 3, 0x80]))['ecc_seen'] is True


def test_busdiag_boot_codes_from_abi_6():
    def word0(code, abi):
        return struct.pack('<I', 1 | 1 << 8 | code << 18 | 2 << 21 | abi << 24) + bytes(60)
    assert registers.decode_busdiag(word0(0, 6))['boot_baud'] == 9600
    assert registers.decode_busdiag(word0(1, 6))['boot_baud'] == 57_600
    assert registers.decode_busdiag(word0(6, 6))['boot_baud'] == 4_000_000
    assert registers.decode_busdiag(word0(3, 6))['boot_baud'] == 1_000_000
    assert registers.decode_busdiag(word0(0, 5))['boot_baud'] == 1_000_000      # fast17 and older: 3..5 only


def _devcfg(code):
    from openxl330._protocol import framing
    head = registers.DEVCFG_MAGIC + bytes([1, 0xFF, code, 0xFF]) + bytes(20)
    return head + struct.pack('<H', framing.crc16(head)) + b'\xff\xff'


@pytest.mark.parametrize('code, bps', [(0, 9600), (1, 57_600), (2, 115_200), (3, 1_000_000), (6, 4_000_000)])
def test_devcfg_codes_0_to_6_on_fast18(code, bps):
    d = registers.parse_devcfg(_devcfg(code), all_rates=True)
    assert d['state'] == 'default' and d['boot_baud'] == bps


@pytest.mark.parametrize('code', [0, 1, 2, 6])
def test_devcfg_codes_outside_3_to_5_invalid_before_fast18(code):
    assert registers.parse_devcfg(_devcfg(code))['state'] == 'invalid'


# ------------------------------------------------------------------------------------------------ simulated firmware
from openxl330 import images                                       # noqa: E402
from openxl330.errors import NoReply, Rejected                     # noqa: E402
from openxl330.sim import SimServo                                 # noqa: E402

from conftest import make_bus                                      # noqa: E402

RELEASE = images.Release(images.DEFAULT_RELEASE)


def fast18_servo(nv_id=1, release=FAST18, **kw):
    """A servo running fast18 (release 18, ABI 6: 1148, the seven rates, the 200 ms window). fast18 is no longer
    bundled: the program is the bundled default image, and it reports the release ID `release`, also after a
    reinstall."""
    return SimServo(nv_id, mode='app', program=RELEASE.packaged().raw, seed=nv_id, release_id=release, **kw)


def bundled_servo(nv_id=1, **kw):
    """A servo running the bundled default release, which a reinstall replaces."""
    return SimServo(nv_id, mode='app', program=RELEASE.packaged().raw, seed=nv_id, **kw)


def switch(wire, servo_id, bps):
    """844 at the host's rate, then follow and confirm with a ping at `bps`."""
    wire.write(servo_id, registers.BAUD, struct.pack('<I', bps))
    wire.set_baud(bps)
    wire.ping(servo_id, timeout=0.2)


def settings(wire, servo_id):
    return registers.decode_baud_settings(wire.read(servo_id, *registers.SETTINGS_READ, timeout=0.5))


@pytest.mark.parametrize('bps', registers.BAUD_RATES)
def test_sim_844_takes_the_seven_rates(bps):
    s = fast18_servo()
    wire, _ = make_bus([s])
    switch(wire, 1, bps)
    assert s.baud == bps and not s.baud_unconfirmed
    assert struct.unpack('<I', wire.read(1, registers.BAUD, 4, timeout=0.5))[0] == bps
    assert wire.read(1, 0, 9, timeout=0.5)[8] == registers.RATE_CODES[bps]        # stock address 8: the live code


def test_sim_fast17_refuses_the_new_rates():
    s = fast18_servo(release=dict(FAST18, number=17, abi=5))
    wire, _ = make_bus([s])
    with pytest.raises(Rejected) as e:
        wire.write(1, registers.BAUD, struct.pack('<I', 57_600))
    assert e.value.error == 4


def test_sim_save_then_power_cycle_starts_at_the_saved_rate_after_the_window():
    s = fast18_servo()
    wire, port = make_bus([s])
    switch(wire, 1, 57_600)
    wire.write(1, registers.SETTINGS, registers.encode_save_baud(57_600), timeout=0.5)
    assert settings(wire, 1)['saved'] == 57_600
    s.power_cycle()
    wire.set_baud(1_000_000)
    assert s.baud == 1_000_000 and s.boot_state == 'waiting'
    port.clock.sleep(registers.RESCUE_WINDOW_S + 0.01)
    with pytest.raises(NoReply):
        wire.read(1, *registers.SETTINGS_READ)                 # gone from 1M once the window closed
    wire.set_baud(57_600)
    assert settings(wire, 1) == dict(saved=57_600, startup=57_600, source='log', boot_state='switched')


def test_sim_ping_inside_the_window_rescues():
    s = fast18_servo()
    wire, port = make_bus([s])
    s.baud_log = [0]                                             # 9600 saved
    s.power_cycle()
    port.clock.sleep(0.05)
    wire.ping(1)
    port.clock.sleep(1.0)
    assert s.baud == 1_000_000
    assert settings(wire, 1) == dict(saved=9600, startup=9600, source='log', boot_state='rescued')


def test_sim_broadcast_ping_inside_the_window_rescues():
    s = fast18_servo()
    wire, port = make_bus([s])
    s.baud_log = [1]
    s.power_cycle()
    wire.scan(5)
    port.clock.sleep(1.0)
    assert s.boot_state == 'rescued' and s.baud == 1_000_000


def test_sim_other_frames_inside_the_window_do_not_rescue():
    s, other = fast18_servo(1), fast18_servo(2)
    wire, port = make_bus([s, other])
    s.baud_log = [1]
    s.power_cycle()
    wire.read(1, *registers.SETTINGS_READ)                       # answered at 1M, but does not hold it
    wire.ping(2)                                                 # a ping to another ID does not either
    port.clock.sleep(registers.RESCUE_WINDOW_S)
    wire.read(2, 0, 4)
    assert s.boot_state == 'switched' and s.baud == 57_600


def test_sim_844_inside_the_window_ends_it():
    s = fast18_servo()
    wire, port = make_bus([s])
    s.baud_log = [1]
    s.power_cycle()
    switch(wire, 1, 3_000_000)
    port.clock.sleep(0.5)
    assert s.baud == 3_000_000 and s.boot_state == 'rescued'


def test_sim_fast17_window_is_1_5_s_and_any_frame_rescues():
    from conftest import make_devcfg
    s = fast18_servo(release=dict(FAST18, number=17, abi=5))
    s.flash[0x4000 + registers.DEVCFG_OFFSET:0x4000 + registers.DEVCFG_OFFSET + 32] = make_devcfg(boot_baud=2_000_000)
    wire, port = make_bus([s])
    s.power_cycle()
    port.clock.sleep(1.0)
    wire.read(1, 0, 4)
    assert s.boot_state == 'rescued'


def test_sim_device_block_rate_then_log_precedence():
    from conftest import make_devcfg
    s = fast18_servo()
    s.flash[0x4000 + registers.DEVCFG_OFFSET:0x4000 + registers.DEVCFG_OFFSET + 32] = make_devcfg(boot_baud=2_000_000)
    wire, port = make_bus([s])
    s.power_cycle()
    wire.ping(1)
    assert settings(wire, 1) == dict(saved=None, startup=2_000_000, source='devcfg', boot_state='rescued')
    s.baud_log = [5]
    s.power_cycle()
    wire.ping(1)
    assert settings(wire, 1) == dict(saved=3_000_000, startup=3_000_000, source='log', boot_state='rescued')
    s.baud_log = [5, 0xFF]                                       # cleared: back to the device block's rate
    s.power_cycle()
    wire.ping(1)
    assert settings(wire, 1)['source'] == 'devcfg'


def test_sim_device_block_saying_1m_reads_source_default():
    from conftest import make_devcfg
    s = fast18_servo()
    s.flash[0x4000 + registers.DEVCFG_OFFSET:0x4000 + registers.DEVCFG_OFFSET + 32] = make_devcfg(7)
    s.power_cycle()
    wire, _ = make_bus([s])
    assert settings(wire, 7) == dict(saved=None, startup=1_000_000, source='default', boot_state='none')


@pytest.mark.parametrize('data, error', [(b'SET1' + bytes([2, 3, 0]), 5),             # size
                                         (b'SET2' + bytes([2, 3, 0, 0]), 4),          # magic
                                         (b'SET1' + bytes([1, 3, 0, 0]), 4),          # kind
                                         (b'SET1' + bytes([2, 3, 1, 0]), 4),          # padding
                                         (b'SET1' + bytes([2, 1, 0, 0]), 4)])         # not the current rate
def test_sim_save_errors(data, error):
    s = fast18_servo()
    wire, _ = make_bus([s])
    with pytest.raises(Rejected) as e:
        wire.write(1, registers.SETTINGS, data)
    assert e.value.error == error and s.baud_log == []


def test_sim_save_refused_while_armed():
    s = fast18_servo()
    s.enabled = 1
    wire, _ = make_bus([s])
    with pytest.raises(Rejected) as e:
        wire.write(1, registers.SETTINGS, registers.encode_save_baud(1_000_000))
    assert e.value.error == 7


def test_sim_save_refused_inside_the_window():
    s = fast18_servo()
    wire, _ = make_bus([s])
    s.baud_log = [1]
    s.power_cycle()
    with pytest.raises(Rejected) as e:
        wire.write(1, registers.SETTINGS, registers.encode_save_baud(1_000_000))
    assert e.value.error == 7


def test_sim_save_frame_confirms_a_pending_switch():
    s = fast18_servo()
    wire, _ = make_bus([s])
    wire.write(1, registers.BAUD, struct.pack('<I', 115_200))
    wire.set_baud(115_200)
    wire.write(1, registers.SETTINGS, registers.encode_save_baud(115_200), timeout=0.5)   # confirms, then saves
    assert not s.baud_unconfirmed and s.baud_log == [2]


def test_sim_broadcast_save_commits_on_every_off_servo():
    a, b, c = fast18_servo(1), fast18_servo(2), fast18_servo(3)
    c.enabled = 1
    wire, _ = make_bus([a, b, c])
    wire.write_broadcast(registers.SETTINGS, registers.encode_save_baud(1_000_000))
    assert a.baud_log == [3] and b.baud_log == [3] and c.baud_log == []


def test_sim_log_is_shared_and_reformat_keeps_the_other_type():
    s = fast18_servo()
    wire, _ = make_bus([s])
    wire.write(1, 1144, registers.encode_set_id(9))
    for _ in range(254):
        wire.write(9, registers.SETTINGS, registers.encode_save_baud(1_000_000), timeout=0.5)
    log = registers.decode_id_log(wire.read(9, *registers.SET_ID))
    assert (log['used'], log['free']) == (255, 0)
    wire.write(9, registers.SETTINGS, registers.encode_save_baud(None), timeout=0.5)   # full: re-format
    log = registers.decode_id_log(wire.read(9, *registers.SET_ID))
    assert (log['log_id'], log['used'], log['free']) == (9, 2, 253)
    assert settings(wire, 9)['saved'] is None


def test_sim_fast18_reports_wrp_and_formatted():
    s = fast18_servo()
    wire, _ = make_bus([s])
    log = registers.decode_id_log(wire.read(1, *registers.SET_ID))
    assert (log['formatted'], log['log_writable'], log['wrp_areas']) == (False, True, ())
    wire.write(1, registers.SETTINGS, registers.encode_save_baud(1_000_000))
    assert registers.decode_id_log(wire.read(1, *registers.SET_ID))['formatted'] is True


def test_sim_wrp_protected_page_refuses_writes():
    s = fast18_servo()
    s.log_wrp = 0x81
    wire, _ = make_bus([s])
    log = registers.decode_id_log(wire.read(1, *registers.SET_ID))
    assert (log['log_writable'], log['wrp_areas']) == (False, ('A',))
    for address, data in ((registers.SETTINGS, registers.encode_save_baud(1_000_000)),
                          (1144, registers.encode_set_id(4))):
        with pytest.raises(Rejected) as e:
            wire.write(1, address, data)
        assert e.value.error == 7


def test_sim_logging_image_has_no_settings_register():
    s = fast18_servo(release=FAST18_LOG)
    wire, _ = make_bus([s])
    with pytest.raises(Rejected) as e:
        wire.read(1, *registers.SETTINGS_READ)
    assert e.value.error == 4
    with pytest.raises(Rejected) as e:
        wire.write(1, registers.SETTINGS, registers.encode_save_baud(1_000_000))
    assert e.value.error == 7
    switch(wire, 1, 4_000_000)                                     # the seven rates still work there
    assert s.baud == 4_000_000


def test_sim_upload_over_the_log_page_erases_both_types():
    s = fast18_servo()
    s.id_log, s.baud_log = [5], [1]
    s.flash_write(0x4000, bytes(0xD800 - 0x4000 + 8))
    assert s.id_log == [] and s.baud_log == []


def test_sim_broadcast_ping_replies_collide_at_9600():
    servos = [fast18_servo(i) for i in (1, 2, 9)]
    for s in servos:
        s.baud = 9600
    wire, port = make_bus(servos, baud=9600)
    from openxl330.errors import BusUncertain
    with pytest.raises(BusUncertain) as e:
        wire.scan(252)                                           # IDs 1 and 2: 3 ms apart, a 14.6 ms reply
    assert 'write failed' not in str(e.value)
    assert s.counts['fe'] == 0                                   # the servos heard the ping at their own rate


def test_sim_broadcast_ping_replies_far_apart_do_not_collide_at_9600():
    servos = [fast18_servo(i) for i in (1, 9)]
    for s in servos:
        s.baud = 9600
    wire, _ = make_bus(servos, baud=9600)
    assert sorted(wire.scan(252)) == [1, 9]


@pytest.mark.parametrize('n', (32, 48, 52))
def test_sim_fast18_performance_drops_the_long_timing_reads(n):
    """fast18 performance images keep only the 16 and 24 B forms of read 1064 (an unsupported size: error 5)."""
    wire, _ = make_bus([fast18_servo()])
    assert len(wire.read(1, 1064, 24)) == 24 and len(wire.read(1, 1064, 16)) == 16
    with pytest.raises(Rejected) as e:
        wire.read(1, 1064, n)
    assert e.value.error == 5


@pytest.mark.parametrize('n', (16, 24, 32, 48))
def test_sim_fast18_performance_drops_read_1080(n):
    """No read 1080 on fast18 performance images: an unknown read address (error 4)."""
    wire, _ = make_bus([fast18_servo()])
    with pytest.raises(Rejected) as e:
        wire.read(1, 1080, n)
    assert e.value.error == 4


def test_sim_fast18_logging_keeps_the_long_reads():
    wire, _ = make_bus([fast18_servo(release=FAST18_LOG)])
    assert len(wire.read(1, 1064, 52)) == 52 and len(wire.read(1, 1080, 48)) == 48


@pytest.mark.parametrize('release', (FAST18, dict(FAST18, number=17, abi=5)))
@pytest.mark.parametrize('address, data', ((1064, bytes(4)), (1080, struct.pack('<I', 40)), (1084, b'\0')))
def test_sim_test_knob_writes_are_logging_only(release, address, data):
    """fast17+: the 1064 reset, the 1080 gap and the 1084 fast-start switch are logging-build test writes; a
    performance image does not know the address (error 4)."""
    wire, _ = make_bus([fast18_servo(release=release)])
    with pytest.raises(Rejected) as e:
        wire.write(1, address, data)
    assert e.value.error == 4
    log, _ = make_bus([fast18_servo(release=dict(release, variant='comp-log'))])
    log.write(1, address, data)


# ------------------------------------------------------------------------------------------------ host: identity, Servo
from openxl330 import Bus, Calibration                                # noqa: E402
from openxl330.errors import NotSupported, Refused                    # noqa: E402
from openxl330.sim import SimPort                                      # noqa: E402


def fast18_bus(*servos):
    return Bus(SimPort(list(servos)), calibration=Calibration(), check_adapter=False)


def test_fast18_is_supported_with_the_saved_baud_feature():
    info = fast18_bus(fast18_servo(1)).servo_info(1)
    assert info.supported and info.abi == 6 and {'saved_baud', 'set_id', 'release_id'} <= info.features


def test_logging_fast18_has_no_saved_baud_feature():
    info = fast18_bus(fast18_servo(1, release=FAST18_LOG)).servo_info(1)
    assert info.supported and info.abi == 6
    assert 'saved_baud' not in info.features and 'set_id' not in info.features and 'daq' in info.features


def test_fast17_has_no_saved_baud_feature():
    info = fast18_bus(fast18_servo(1, release=dict(FAST18, number=17, abi=5))).servo_info(1)
    assert info.supported and 'saved_baud' not in info.features and 'set_id' in info.features


def test_abi_8_is_newer_than_this_version():
    bus = fast18_bus(fast18_servo(1, release=dict(FAST18, number=20, abi=8)))
    info = bus.servo_info(1)
    assert not info.supported and info.abi == 8


def test_servo_baud_settings():
    bus = fast18_bus(fast18_servo(1))
    assert bus.servo(1).baud_settings() == dict(saved=None, startup=1_000_000, source='default', boot_state='none')


def test_servo_baud_settings_not_supported_before_fast18():
    bus = fast18_bus(fast18_servo(1, release=dict(FAST18, number=17, abi=5)))
    with pytest.raises(NotSupported) as e:
        bus.servo(1).baud_settings()
    assert 'release 18' in str(e.value)


def test_servo_settings_log_reports_wrp():
    s = fast18_servo(1)
    s.log_wrp = 0x82
    log = fast18_bus(s).servo(1).settings_log()
    assert log['log_writable'] is False and log['wrp_areas'] == ('B',) and log['used'] == 0


def test_servo_settings_log_on_fast17_reports_no_wrp():
    log = fast18_bus(fast18_servo(1, release=dict(FAST18, number=17, abi=5))).servo(1).settings_log()
    assert log['log_writable'] is None


def test_servo_settings_log_not_supported_on_logging_images():
    with pytest.raises(NotSupported):
        fast18_bus(fast18_servo(1, release=FAST18_LOG)).servo(1).settings_log()


def test_set_id_refused_before_writing_on_a_write_protected_log_page():
    s = fast18_servo(1)
    s.log_wrp = 0x81
    bus = fast18_bus(s)
    with pytest.raises(Refused) as e:
        bus.servo(1).set_id(5)
    assert 'write-protect' in str(e.value) and 'Nothing was' in str(e.value)
    assert s.id_log == [] and not any(len(d) > 9 and d[7] == 3 and struct.unpack_from('<H', d, 8)[0] == 1144
                                      for _, d in bus.port.tx_log)


# ------------------------------------------------------------------------------------------------ slow rates on the wire
def slow_bus(servos, bps):
    """A Wire at `bps` whose simulated replies take their wire time (request + reply bytes) to arrive."""
    for s in servos:
        s.baud = bps
    wire, port = make_bus(servos, baud=bps)
    port.wire_time = True
    return wire, port


def test_sim_wire_time_delays_replies():
    wire, port = slow_bus([fast18_servo(1)], 9600)
    t0 = port.clock.t
    wire.ping(1)
    assert port.clock.t - t0 >= 24 * 10 / 9600                  # 10-byte ping + 14-byte reply


def test_long_read_at_9600_default_timeout():
    wire, _ = slow_bus([fast18_servo(1)], 9600)
    assert len(wire.read(1, 0, 256)) == 256                       # 14 + 267 bytes: 0.29 s at 9600, timeout 0.1 s


def test_write_at_9600_default_timeout():
    wire, _ = slow_bus([fast18_servo(1)], 9600)
    wire.write(1, registers.LED, b'\x01')                         # 13 + 11 bytes: 25 ms
    wire.write(1, 1072, struct.pack('<III', 0, 0, registers.LEASE_MAGIC))


def test_write_broadcast_waits_for_the_whole_frame():
    wire, port = make_bus([fast18_servo(1)], baud=9600)
    t0 = port.clock.t
    wire.write_broadcast(registers.BAUD, struct.pack('<I', 1_000_000))
    assert port.clock.t - t0 >= 16 * 10 / 9600                  # 16-byte frame


def test_scan_window_covers_the_last_reply_at_9600():
    wire, port = slow_bus([fast18_servo(252)], 9600)
    assert list(wire.scan(252)) == [252]


# ------------------------------------------------------------------------------------------------ census at every rate
def test_census_at_9600_falls_back_to_unicast_pings_after_a_collision():
    wire, port = slow_bus([fast18_servo(i) for i in (1, 2, 9)], 9600)
    port.ping_slots = True
    found = wire.census(252)
    assert sorted(found) == [1, 2, 9] and not wire.uncertain
    assert all(p['firmware'] == 231 for p in found.values())


def test_census_without_collision_needs_one_broadcast():
    wire, port = make_bus([fast18_servo(1), fast18_servo(9)])
    assert sorted(wire.census(252)) == [1, 9]
    assert len(port.tx_log) == 1


def test_census_at_1m_with_duplicate_ids_still_latches():
    from openxl330.errors import BusUncertain
    wire, _ = make_bus([fast18_servo(3), fast18_servo(3)])
    with pytest.raises(BusUncertain):
        wire.census(252)


def at_rate(servo, bps):
    servo.baud = bps
    return servo


def test_scan_all_bauds_covers_the_seven_rates():
    servos = [fast18_servo(1), at_rate(fast18_servo(2), 2_000_000), at_rate(fast18_servo(3), 3_000_000),
              at_rate(fast18_servo(4), 4_000_000), at_rate(fast18_servo(5), 57_600), at_rate(fast18_servo(6), 115_200),
              at_rate(fast18_servo(7), 9600)]
    bus = fast18_bus(*servos)
    found = {info.id: info.baud for info in bus.scan(all_bauds=True)}
    assert found == {1: 1_000_000, 2: 2_000_000, 3: 3_000_000, 4: 4_000_000, 5: 57_600, 6: 115_200, 7: 9600}
    assert bus.port.baudrate == 1_000_000


class NoFourMegabaud(SimPort):
    """An adapter that cannot run 4 Mbaud (its driver refuses the setting)."""
    @property
    def baudrate(self):
        return self._baud

    @baudrate.setter
    def baudrate(self, bps):
        if bps == 4_000_000:
            raise ValueError('unsupported baud rate')
        self._baud = bps


def test_scan_all_bauds_skips_a_rate_the_adapter_refuses():
    from openxl330.errors import AdapterWarning
    bus = Bus(NoFourMegabaud([fast18_servo(1), at_rate(fast18_servo(5), 57_600)]), calibration=Calibration(),
              check_adapter=False)
    with pytest.warns(AdapterWarning, match='4000000'):
        found = {info.id: info.baud for info in bus.scan(all_bauds=True)}
    assert found == {1: 1_000_000, 5: 57_600}
    assert bus.port.baudrate == 1_000_000 and not bus.wire.uncertain


# ------------------------------------------------------------------------------------------------ set_baud and save
def baud_writes(bus):
    return [d for _, d in bus.port.tx_log if len(d) > 9 and d[7] == 3 and struct.unpack_from('<H', d, 8)[0] == 844]


def save_writes(bus):
    return [d for _, d in bus.port.tx_log if len(d) > 9 and d[7] == 3
            and struct.unpack_from('<H', d, 8)[0] == registers.SETTINGS]


def test_set_baud_57600_and_save():
    a, b = fast18_servo(1), fast18_servo(2)
    bus = fast18_bus(a, b)
    r = bus.set_baud(57_600, save=True)
    assert r == dict(baud=57_600, confirmed=[1, 2], missing=[], previous=1_000_000, saved=[1, 2], unsaved={})
    assert a.baud == b.baud == 57_600 and a.baud_log == b.baud_log == [1]
    assert bus.port.baudrate == 57_600
    assert bus.servo(1).baud_settings()['saved'] == 57_600
    a.power_cycle()
    bus.port.clock.sleep(registers.RESCUE_WINDOW_S + 0.05)
    assert bus.ping(1)['firmware'] == 231                       # back at 57600 after the window


def test_set_baud_without_save_saves_nothing():
    a = fast18_servo(1)
    bus = fast18_bus(a)
    r = bus.set_baud(4_000_000)
    assert (r['confirmed'], r['saved'], r['unsaved']) == ([1], [], {}) and a.baud_log == []
    assert not save_writes(bus)


def test_set_baud_9600_and_save_with_close_ids():
    servos = [fast18_servo(i) for i in (1, 2, 3)]
    port = SimPort(servos)
    port.wire_time = port.ping_slots = True
    bus = Bus(port, calibration=Calibration(), check_adapter=False)
    r = bus.set_baud(9600, save=True)
    assert (r['confirmed'], r['saved']) == ([1, 2, 3], [1, 2, 3])
    assert all(s.baud == 9600 and s.baud_log == [0] for s in servos)
    assert not bus.wire.uncertain


def test_set_baud_save_at_the_current_rate_saves_without_switching():
    a = fast18_servo(1)
    bus = fast18_bus(a)
    r = bus.set_baud(1_000_000, save=True)
    assert (r['baud'], r['confirmed'], r['saved']) == (1_000_000, [1], [1]) and a.baud_log == [3]
    assert not baud_writes(bus)


def test_set_baud_new_rate_refused_on_an_older_release_before_writing():
    a, b = fast18_servo(1), fast18_servo(2, release=dict(FAST18, number=17, abi=5))
    bus = fast18_bus(a, b)
    with pytest.raises(NotSupported) as e:
        bus.set_baud(115_200)
    assert 'ID 2' in str(e.value) and 'release 18' in str(e.value)
    assert not baud_writes(bus) and a.baud == b.baud == 1_000_000


def test_set_baud_older_release_still_switches_between_1_2_3_mbaud():
    a, b = fast18_servo(1), fast18_servo(2, release=dict(FAST18, number=17, abi=5))
    bus = fast18_bus(a, b)
    assert bus.set_baud(3_000_000)['confirmed'] == [1, 2]


def test_set_baud_save_refused_on_a_logging_image_before_writing():
    a, b = fast18_servo(1), fast18_servo(2, release=FAST18_LOG)
    bus = fast18_bus(a, b)
    with pytest.raises(NotSupported) as e:
        bus.set_baud(57_600, save=True)
    assert 'ID 2' in str(e.value)
    assert not baud_writes(bus) and not save_writes(bus)


def test_set_baud_save_refused_while_armed_before_writing():
    a, b = fast18_servo(1), fast18_servo(2)
    b.enabled = 1
    bus = fast18_bus(a, b)
    with pytest.raises(Refused) as e:
        bus.set_baud(57_600, save=True)
    assert 'ID 2' in str(e.value) and 'OFF' in str(e.value)
    assert not baud_writes(bus) and not save_writes(bus)


def test_set_baud_save_refused_on_a_write_protected_log_page():
    a = fast18_servo(1)
    a.log_wrp = 0x83
    bus = fast18_bus(a)
    with pytest.raises(Refused) as e:
        bus.set_baud(57_600, save=True)
    assert 'write-protect' in str(e.value)
    assert not baud_writes(bus) and not save_writes(bus)


def test_set_baud_refused_when_the_id_is_taken_at_the_new_rate():
    from openxl330.sim import stock_servo
    a = fast18_servo(1)
    stock = stock_servo(1)                                       # a stock servo at ID 1, 57600 (mixed bus)
    bus = fast18_bus(a, stock)
    with pytest.raises(Refused) as e:
        bus.set_baud(57_600)
    assert 'ID 1' in str(e.value)
    assert not baud_writes(bus) and a.baud == 1_000_000


def test_set_baud_joins_a_mixed_bus_with_free_ids():
    from openxl330.sim import stock_servo
    a = fast18_servo(1)
    stock = stock_servo(7)
    bus = fast18_bus(a, stock)
    r = bus.set_baud(57_600, save=True)
    assert (r['confirmed'], r['saved']) == ([1], [1]) and a.baud == 57_600


def test_set_baud_inside_the_start_up_window():
    """The census ping rescues a servo still in its 200 ms window, so the switch and the save stick."""
    a = fast18_servo(1)
    bus = fast18_bus(a)
    a.baud_log = [1]                                             # 57600 saved
    a.power_cycle()
    r = bus.set_baud(115_200, save=True)
    assert (r['confirmed'], r['saved']) == ([1], [1])
    bus.port.clock.sleep(1.0)
    assert a.baud == 115_200 and a.baud_log[-1] == 2


def test_set_baud_reports_a_save_the_servo_refused():
    a, b = fast18_servo(1), fast18_servo(2)
    bus = fast18_bus(a, b)
    real = b.write
    b.write = lambda address, data, broadcast=False: 7 if address == registers.SETTINGS else real(address, data, broadcast)
    r = bus.set_baud(57_600, save=True)
    assert r['confirmed'] == [1, 2] and r['saved'] == [1] and list(r['unsaved']) == [2]
    assert 'error 7' in r['unsaved'][2]


def test_servo_save_and_clear():
    a = fast18_servo(1)
    bus = fast18_bus(a)
    bus.set_baud(2_000_000)
    s = bus.servo(1)
    assert s.save_baud()['saved'] == 2_000_000 and a.baud_log == [4]
    assert s.clear_saved_baud()['saved'] is None and a.baud_log == [4, 0xFF]


def test_servo_save_refused_while_armed():
    a = fast18_servo(1)
    a.enabled = 1
    with pytest.raises(Refused):
        fast18_bus(a).servo(1).save_baud()
    assert a.baud_log == []


# ------------------------------------------------------------------------------------------ reboot (fast18)
def _reboots(bus):
    from openxl330.sim import parse_requests
    return [f for _, raw in bus.port.tx_log for kind, f in parse_requests(raw) if kind == 'frame' and f['instruction'] == 8]


def test_reboot_comes_back_at_its_saved_rate():
    """The 0x08 reboot drains 0.3 s, longer than the 200 ms window: the servo is then at its start-up rate."""
    a, b = fast18_servo(1), fast18_servo(2)
    bus = fast18_bus(a, b)
    bus.set_baud(57_600, save=True)
    bus.servo(1).reboot()
    assert (a.baud, a.baud_unconfirmed, bus.port.baudrate) == (57_600, False, 57_600)
    assert bus.servo(1).last_reset()['reason'] == 'host reboot' and bus.ping(2)['firmware'] == 231
    assert not bus.wire.uncertain


def test_reboot_on_a_1m_bus_brings_a_saved_rate_servo_back_to_1m():
    a = fast18_servo(1)
    bus = fast18_bus(a)
    a.baud_log = [1]                                             # 57600 saved, but running at 1M (rescued/switched)
    bus.servo(1).reboot()
    assert (a.baud, a.baud_unconfirmed, bus.port.baudrate) == (1_000_000, False, 1_000_000)
    assert bus.servo(1).baud_settings()['startup'] == 57_600 and not bus.wire.uncertain


def test_reboot_uses_the_device_block_rate_when_nothing_is_saved():
    from conftest import make_devcfg
    a = fast18_servo(1)
    a.flash[0x4000 + registers.DEVCFG_OFFSET:0x4000 + registers.DEVCFG_OFFSET + 32] = make_devcfg(boot_baud=115_200)
    bus = fast18_bus(a)
    a.power_cycle()
    bus.ping(1)                                                  # rescue: stays at 1M
    bus.servo(1).reboot()
    assert (a.baud, bus.port.baudrate, a.boot_state) == (1_000_000, 1_000_000, 'switched')


def test_reboot_refused_when_the_id_is_taken_at_the_start_up_rate():
    from openxl330.sim import stock_servo
    a = fast18_servo(1)
    stock = stock_servo(1)                                       # ID 1 at 57600: where `a` would come back
    bus = fast18_bus(a, stock)
    a.baud_log = [1]
    with pytest.raises(Refused) as e:
        bus.servo(1).reboot()
    assert 'ID 1' in str(e.value) and '57600' in str(e.value)
    assert not _reboots(bus) and bus.port.baudrate == 1_000_000 and a.baud == 1_000_000


# ------------------------------------------------------------------------------------- set-id across the seven rates
def test_set_id_refuses_an_id_taken_at_57600(tmp_path):
    """A servo can come back at a saved rate, so an ID held at any of the seven rates collides later."""
    from openxl330 import install
    from openxl330.sim import stock_servo
    a, stock = fast18_servo(1), stock_servo(5)                  # a stock servo: ID 5 at 57600
    wire, port = make_bus([a, stock])
    with pytest.raises(Refused) as e:
        install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    assert 'ID 5' in str(e.value) and '57600 baud' in str(e.value)
    assert a.effective_id() == 1 and wire.port.baudrate == 1_000_000 and not wire.uncertain


def test_set_id_skips_a_rate_the_adapter_refuses(tmp_path):
    from openxl330 import install
    from conftest import FakeClock
    from openxl330.wire import Wire
    clock = FakeClock()
    port = NoFourMegabaud([fast18_servo(1)], clock)
    port.baudrate = 1_000_000
    wire = Wire(port, clock=clock, sleep=clock.sleep)
    assert install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)['completed']
    assert wire.port.baudrate == 1_000_000 and not wire.uncertain


# --------------------------------------------------------------------- update keeps a saved start-up rate
def _log_ops(port):
    """In order: ('save', code) for each 1148 write, ('f9',) for each F9 frame."""
    out = []
    for _, d in port.tx_log:
        if len(d) > 7 and d[7] == 0xF9:
            out.append(('f9',))
        elif len(d) > 15 and d[7] == 3 and struct.unpack_from('<H', d, 8)[0] == registers.SETTINGS:
            out.append(('save', d[15]))
    return out


def test_update_keeps_a_saved_rate(tmp_path):
    """The log page survives the install: the rate is cleared before F9 (so the new image comes up at 1 Mbaud, no
    window to race) and saved again once the install is verified."""
    from openxl330 import install
    a, b = bundled_servo(1), fast18_servo(2)
    a.baud_log = [1]                                             # 57600 saved, running at 1M
    wire, port = make_bus([a, b])
    r = install.update(wire, servo_id=1, records=tmp_path)
    assert r['completed'] and r['saved_baud'] == dict(before=57_600, after=57_600)
    ops = _log_ops(port)
    assert ops.index(('save', 0xFF)) < ops.index(('f9',)) < ops.index(('save', 1))
    assert a.baud_log[-1] == 1 and (a.baud, a.baud_unconfirmed) == (1_000_000, False)
    assert wire.port.baudrate == 1_000_000 and not wire.uncertain and b.baud == 1_000_000


def test_update_without_a_saved_rate_writes_no_1148(tmp_path):
    from openxl330 import install
    a = bundled_servo(1)
    wire, port = make_bus([a])
    r = install.update(wire, servo_id=1, records=tmp_path)
    assert r['completed'] and r['saved_baud'] == dict(before=None, after=None)
    assert not [o for o in _log_ops(port) if o[0] == 'save']


def test_update_to_the_logging_image_clears_the_saved_rate(tmp_path):
    """The logging images have no settings log: the rate is cleared (a later performance image would bring a stale one
    back) and the receipt says so."""
    from openxl330 import install
    a = bundled_servo(1)
    a.baud_log = [1]
    wire, port = make_bus([a])
    r = install.update(wire, servo_id=1, variant='logging', records=tmp_path)
    assert r['completed'] and r['saved_baud'] == dict(before=57_600, after=None)
    assert any('57600' in w and 'fw231-comp2-fast19-log' in w for w in r['warnings'])
    # The fast19 logging images (39088 B) reach into the log page, so the sim's loader erases it: an empty log proves
    # nothing here. The clearing save (0xFF) must have been sent before F9, and no rate after it.
    assert _log_ops(port) == [('save', 0xFF), ('f9',)]
    assert (a.baud_log[-1:] in ([0xFF], [])) and a.baud == 1_000_000


def left_in_loader_by(servo, start):
    """Run `start(wire)` with one flash byte corrupted: the loader's check fails and the servo stays in the loader.
    Returns a wire at the loader's rate."""
    from openxl330.errors import InstallError
    from openxl330.wire import LOADER_BAUD
    real = servo.flash_write

    def corrupt(address, data):
        data = bytearray(data)
        data[1000] ^= 0xFF
        real(address, bytes(data))
    servo.flash_write = corrupt
    with pytest.raises(InstallError):
        start(make_bus([servo], LOADER_BAUD if servo.mode == 'loader' else 1_000_000)[0])
    servo.flash_write = real
    assert servo.mode == 'loader'
    return make_bus([servo], LOADER_BAUD)


@pytest.mark.parametrize('failed_recovers', [0, 1])
@pytest.mark.parametrize('variant', ['performance', 'logging'])
def test_recover_says_that_the_failed_update_cleared_the_saved_rate(tmp_path, variant, failed_recovers):
    """`update` clears the saved rate before F9 and saves it again at the end. When it fails in between, `recover` does
    not save it: its own receipt must say that the rate is lost, also after a recover that failed as well."""
    from openxl330 import install
    a = bundled_servo(1)
    a.baud_log = [4]                                             # 2 Mbaud saved, running at 1M
    wire, _ = left_in_loader_by(a, lambda w: install.update(w, servo_id=1, variant=variant, records=tmp_path))
    for _ in range(failed_recovers):
        wire, _ = left_in_loader_by(a, lambda w: install.recover(w, servo_id=1, records=tmp_path))
    r = install.recover(wire, servo_id=1, records=tmp_path)
    assert a.mode == 'app' and a.baud_log[-1:] in ([0xFF], []) and r['saved_baud_lost'] == 2_000_000
    (warning,) = [w for w in r['warnings'] if '2 Mbaud' in w]
    assert warning.startswith('ID 1 had 2 Mbaud saved as its start-up rate') and 'starts at 1 Mbaud' in warning
    again = '`openxl330 set-baud --port SIM --to 2000000 --save`'
    if variant == 'performance':
        assert again in warning and 'settings log' not in warning
    else:
        assert again not in warning and 'fw231-comp2-fast19-log has no settings log' in warning


def test_recover_says_nothing_about_a_saved_rate_that_is_still_there(tmp_path, monkeypatch):
    """The warning is about what the servo holds now, not about what the failed run did."""
    from openxl330 import install
    a = bundled_servo(1)
    a.baud_log = [4]
    wire, _ = left_in_loader_by(a, lambda w: install.update(w, servo_id=1, records=tmp_path))
    real = install._verify_installed

    def verify(*args):
        a.baud_log = [4]                                         # the rate is in the log again
        return real(*args)
    monkeypatch.setattr(install, '_verify_installed', verify)
    r = install.recover(wire, servo_id=1, records=tmp_path)
    assert 'saved_baud_lost' not in r and not [w for w in r['warnings'] if 'start-up rate' in w]


def test_recover_says_nothing_about_a_cleared_1_mbaud(tmp_path):
    """1 Mbaud is where a servo starts without a saved rate, so nothing is lost."""
    from openxl330 import install
    a = bundled_servo(1)
    a.baud_log = [3]
    wire, _ = left_in_loader_by(a, lambda w: install.update(w, servo_id=1, records=tmp_path))
    r = install.recover(wire, servo_id=1, records=tmp_path)
    assert a.baud_log == [3, 0xFF] and 'saved_baud_lost' not in r
    assert not [w for w in r['warnings'] if 'start-up rate' in w]


@pytest.mark.parametrize('failed_recovers', [0, 1])
def test_recover_finishes_when_the_reply_about_the_saved_rate_is_lost(tmp_path, failed_recovers):
    from openxl330 import install
    a = bundled_servo(1)
    a.baud_log = [4]
    wire, _ = left_in_loader_by(a, lambda w: install.update(w, servo_id=1, records=tmp_path))
    for _ in range(failed_recovers):
        wire, _ = left_in_loader_by(a, lambda w: install.recover(w, servo_id=1, records=tmp_path))
    real, lost = a.on_frame, []

    def deaf(f, clock):
        if f['instruction'] == 2 and f['params'] == struct.pack('<HH', *registers.SETTINGS_READ):
            lost.append(f)
            return None
        return real(f, clock)
    a.on_frame = deaf
    r = install.recover(wire, servo_id=1, records=tmp_path)
    assert lost and r['completed'] and r['saved_baud_lost'] == 2_000_000 and not r['in_loader']
    (warning,) = [w for w in r['warnings'] if '2 Mbaud' in w]
    assert 'did not answer' in warning and 'may start at 1 Mbaud' in warning
    assert '`openxl330 set-baud --port SIM --to 2000000 --save`' in warning


def test_recover_without_a_cleared_rate_does_not_ask_for_it(tmp_path):
    from openxl330 import install
    a = bundled_servo(1)
    wire, port = left_in_loader_by(a, lambda w: install.update(w, servo_id=1, records=tmp_path))
    r = install.recover(wire, servo_id=1, records=tmp_path)
    assert 'saved_baud_lost' not in r and not [w for w in r['warnings'] if 'start-up rate' in w]
    assert struct.pack('<HH', *registers.SETTINGS_READ) not in b''.join(d for _, d in port.tx_log)


def test_cli_recover_prints_the_lost_rate_and_the_printed_command_saves_it_again(tmp_path, capsys, monkeypatch):
    import re
    import shlex
    from openxl330 import cli
    from openxl330.wire import LOADER_BAUD
    from test_cli import use_sim
    monkeypatch.setattr(cli, '_sim_records', lambda args: tmp_path)
    a = bundled_servo(1)
    a.baud_log = [4]
    real, a.flash_write = a.flash_write, lambda address, data: real(address, b'\0' * len(data))
    use_sim(monkeypatch, a)
    assert cli.main(['--sim', '1', 'update', '--id', '1']) == 1 and a.mode == 'loader'
    a.flash_write = real
    use_sim(monkeypatch, a, baud=LOADER_BAUD)
    capsys.readouterr()
    assert cli.main(['--sim', '1', 'recover', '--id', '1']) == 0
    err = capsys.readouterr().err
    assert 'warning: ID 1 had 2 Mbaud saved as its start-up rate' in err and a.baud_log[-1] == 0xFF
    command = re.search(r'`(openxl330 set-baud [^`]*)`', err)[1]
    use_sim(monkeypatch, a)
    assert cli.main(['--sim', '1', *shlex.split(command.replace('--port SIM ', ''))[1:]]) == 0
    assert a.baud_log[-1] == 4


def test_update_refused_before_f9_when_the_saved_rate_cannot_be_cleared(tmp_path):
    from openxl330 import install
    from openxl330.errors import InstallError
    a = fast18_servo(1)
    a.baud_log = [1]
    a.log_wrp = 0x81                                             # the log page became write-protected
    wire, port = make_bus([a])
    with pytest.raises(InstallError) as e:
        install.update(wire, servo_id=1, records=tmp_path)
    assert 'Nothing was installed' in str(e.value) and ('f9',) not in _log_ops(port) and a.mode == 'app'


def test_update_refuses_an_id_taken_at_115200(tmp_path):
    """The census before F9 covers the seven rates."""
    from openxl330 import install
    from openxl330.errors import InstallError
    a, twin = fast18_servo(1), at_rate(fast18_servo(1), 115_200)
    wire, port = make_bus([a, twin])
    with pytest.raises(InstallError) as e:
        install.update(wire, servo_id=1, records=tmp_path)
    assert '115200' in str(e.value) and ('f9',) not in _log_ops(port)


def test_update_census_skips_a_rate_the_adapter_refuses(tmp_path):
    from openxl330 import install
    from conftest import FakeClock
    from openxl330.wire import Wire
    clock = FakeClock()
    port = NoFourMegabaud([bundled_servo(1)], clock)
    port.baudrate = 1_000_000
    wire = Wire(port, clock=clock, sleep=clock.sleep)
    assert install.update(wire, servo_id=1, records=tmp_path)['completed']
    assert wire.port.baudrate == 1_000_000 and not wire.uncertain



def test_update_at_another_host_rate_names_the_runtime_switch(tmp_path):
    """Release 18 leaves 1 Mbaud 200 ms after power-up unless a PING keeps it there, so the hint is the runtime
    switch back to 1 Mbaud (without --save), not a power cycle and a 1.5 s reconnect."""
    from openxl330 import install
    from openxl330.errors import InstallError
    wire, port = make_bus([at_rate(fast18_servo(1), 3_000_000)], 3_000_000)
    with pytest.raises(InstallError) as e:
        install.update(wire, servo_id=1, records=tmp_path)
    message = str(e.value)
    assert 'set-baud' in message and '--to 1000000' in message and '--save' not in message
    assert '1.5 s' not in message and 'Nothing was sent' in message


class _Run:
    """The parts of an install run that _resave_rate uses."""
    def __init__(self):
        self.at, self.steps, self.receipt = None, [], dict(warnings=[])

    def step(self, name, **kw):
        self.steps.append((name, kw))


def test_resave_warning_when_the_save_worked_but_the_switch_back_failed():
    """The rate is saved; only the 844 back to 1 Mbaud went unanswered, so the servo keeps that rate after its revert:
    the receipt must not say it starts at 1 Mbaud."""
    from openxl330 import install
    from openxl330.errors import NoReply
    a = fast18_servo(1)
    wire, port = make_bus([a])
    write = wire.write

    def lossy(servo_id, address, data, *args, **kw):
        if address == registers.BAUD and struct.unpack('<I', bytes(data))[0] == 1_000_000:
            raise NoReply('no reply to the 844 back to 1 Mbaud')
        return write(servo_id, address, data, *args, **kw)

    wire.write = lossy
    run = _Run()
    assert install._resave_rate(wire, run, 1, 57_600) == 57_600
    assert a.baud_log[-1] == 1                                   # 57600 is saved
    [warning] = run.receipt['warnings']
    assert 'saved' in warning and '57600' in warning and 'starts at 1 Mbaud' not in warning
    assert '--all-bauds' in warning
    assert wire.port.baudrate == 1_000_000 and not wire.uncertain


def test_resave_warning_when_the_save_failed():
    """The save itself failed: the servo is back at 1 Mbaud with no saved rate, as the warning says."""
    from openxl330 import install
    a = fast18_servo(1)
    a.log_wrp = 0x81                                             # the save is refused
    wire, port = make_bus([a])
    run = _Run()
    assert install._resave_rate(wire, run, 1, 57_600) is None
    [warning] = run.receipt['warnings']
    assert 'could not be saved again' in warning and 'starts at 1 Mbaud' in warning
    assert a.baud == 1_000_000


# ------------------------------------------------------------------------------------- flash-all and saved rates
def test_flash_all_skips_a_fw231_servo_at_its_saved_rate(tmp_path):
    """A FW231 servo found at its saved rate (115200) is skipped and expected there afterwards."""
    from openxl330 import experimental as X
    from openxl330.sim import stock_servo
    ours, fresh = at_rate(fast18_servo(3), 115_200), stock_servo(5)
    wire, port = make_bus([ours, fresh], 57_600)
    result = X.flash_all(wire, confirm=lambda plan: True, records=tmp_path)
    assert result['skipped'] == [dict(id=3, baud=115_200, firmware=231)]
    assert [s['id'] for s in result['installed']] == [5] and ours.baud == 115_200


def test_flash_all_refuses_a_fw231_servo_at_57600(tmp_path):
    """57600 is where the loader sessions run: a FW231 servo parked there is an untested bystander."""
    from openxl330 import experimental as X
    from openxl330.errors import InstallError
    from openxl330.sim import stock_servo
    ours, fresh = at_rate(fast18_servo(3), 57_600), stock_servo(5)
    wire, port = make_bus([ours, fresh], 57_600)
    seen = []
    with pytest.raises(InstallError) as e:
        X.flash_all(wire, confirm=lambda plan: seen.append(plan) or True, records=tmp_path)
    assert e.value.step == 'plan' and not seen
    assert 'ID 3' in str(e.value) and '57600' in str(e.value) and ('f9',) not in _log_ops(port)
    assert 'set at runtime, or saved as its start-up rate' in str(e.value)          # pings only
    assert 'update' in str(e.value)                               # a device block's 57600 start-up code
    with pytest.raises(InstallError):                            # allow_untested lets a stock bystander stay, not this
        X.flash_all(wire, confirm=lambda plan: True, allow_untested=True, records=tmp_path)
