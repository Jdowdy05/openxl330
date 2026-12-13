"""Over-the-bus ID change (fast17+, ABI 5): register 1144, the simulated ID log, and the recorded run,
Servo.set_id and the CLI."""
from __future__ import annotations

import struct

import pytest

from openxl330 import Bus, Calibration, images, registers
from openxl330.errors import InvalidArgument, NoReply
from openxl330.sim import SimPort, SimServo

from conftest import make_bus, make_fw231_program

RELEASE = images.Release(images.DEFAULT_RELEASE)
FAST17 = dict(number=17, variant='comp', abi=5, source_id=0x17171717)


def fast17_servo(nv_id=1, **kw):
    """A servo standing in for fast17 (release 17, ABI 5: register 1144 and the ID log)."""
    return SimServo(nv_id, mode='app', program=RELEASE.packaged().raw, seed=nv_id, release_id=FAST17, **kw)


def write_frame(port, address):
    return [d for _, d in port.tx_log if len(d) > 9 and d[7] == 3 and struct.unpack_from('<H', d, 8)[0] == address]


# ------------------------------------------------------------------------------------------------ register encoding
def test_encode_set_id_layout():
    assert registers.SET_ID == (1144, 8)
    assert registers.encode_set_id(5) == b'SID1' + bytes([5, 0, 0, 0])
    assert registers.encode_set_id(0) == b'SID1' + bytes(4)
    assert registers.encode_set_id(0xFF) == b'SID1' + bytes([0xFF, 0, 0, 0])      # drop the override


@pytest.mark.parametrize('bad', [253, 254, 256, -1, True, 1.0, None, '5'])
def test_encode_set_id_refuses_bad_ids(bad):
    with pytest.raises(InvalidArgument):
        registers.encode_set_id(bad)


def test_decode_id_log():
    raw = bytes([7, 2]) + struct.pack('<HHH', 3, 252, 0)
    assert registers.decode_id_log(raw) == dict(log_id=7, source='log', used=3, free=252, formatted=False, ecc_seen=False, log_writable=None, wrp_areas=())
    raw = bytes([0xFF, 0]) + struct.pack('<HHH', 0, 255, 0)
    assert registers.decode_id_log(raw) == dict(log_id=None, source='nv', used=0, free=255, formatted=False, ecc_seen=False, log_writable=None, wrp_areas=())
    assert registers.decode_id_log(bytes([0xFF, 1]) + bytes(6))['source'] == 'devcfg'


# ------------------------------------------------------------------------------------------------ simulated firmware
def test_sim_set_id_replies_from_old_id_then_answers_new():
    s = fast17_servo(1)
    wire, port = make_bus([s])
    wire.write(1, 1144, registers.encode_set_id(5), timeout=0.1)      # the ACK comes from ID 1
    assert s.effective_id() == 5
    assert wire.ping(5)['firmware'] == 231
    with pytest.raises(NoReply):
        wire.ping(1)
    log = registers.decode_id_log(wire.read(5, *registers.SET_ID))
    assert log == dict(log_id=5, source='log', used=1, free=254, formatted=True, ecc_seen=False, log_writable=None, wrp_areas=())
    assert registers.decode_busdiag(wire.read(5, *registers.BUSDIAG))['id'] == 5


@pytest.mark.parametrize('data, error', [(b'SID1' + bytes([5, 0, 0]), 5), (b'SID2' + bytes([5, 0, 0, 0]), 4),
                                         (b'SID1' + bytes([5, 1, 0, 0]), 4), (b'SID1' + bytes([253, 0, 0, 0]), 4)])
def test_sim_set_id_errors(data, error):
    s = fast17_servo(1)
    wire, _ = make_bus([s])
    from openxl330.errors import Rejected
    with pytest.raises(Rejected) as e:
        wire.write(1, 1144, data)
    assert e.value.error == error and s.effective_id() == 1 and s.id_log == []


def test_sim_set_id_refused_while_armed_error_7():
    s = fast17_servo(1)
    bus = Bus(SimPort([s]), calibration=Calibration(), check_adapter=False)
    servo = bus.servo(1)
    servo.configure()
    servo.enable()
    from openxl330.errors import Rejected
    with pytest.raises(Rejected) as e:
        bus.wire.write(1, 1144, registers.encode_set_id(5))
    assert e.value.error == 7 and s.effective_id() == 1


def test_sim_id_log_survives_power_cycle_and_ff_drops_back_to_nv_id():
    s = fast17_servo(3)
    wire, _ = make_bus([s])
    wire.write(3, 1144, registers.encode_set_id(9))
    s.power_cycle()
    assert s.effective_id() == 9
    wire.write(9, 1144, registers.encode_set_id(0xFF))
    assert s.effective_id() == 3
    assert registers.decode_id_log(wire.read(3, *registers.SET_ID)) == dict(log_id=None, source='nv', used=2, free=253, formatted=True,
                                                                                              ecc_seen=False, log_writable=None, wrp_areas=())


def test_sim_broadcast_and_sync_write_set_id_ignored():
    s = fast17_servo(1)
    wire, _ = make_bus([s])
    wire.write_broadcast(1144, registers.encode_set_id(5))
    wire.sync_write(1144, 8, {1: registers.encode_set_id(6)})
    assert s.effective_id() == 1 and s.id_log == []


def test_sim_older_release_has_no_id_log():
    s = SimServo(1, mode='app', program=make_fw231_program())            # an older image: no release 17
    wire, _ = make_bus([s])
    from openxl330.errors import Rejected
    with pytest.raises(Rejected):
        wire.read(1, *registers.SET_ID)
    with pytest.raises(Rejected):
        wire.write(1, 1144, registers.encode_set_id(5))
    assert s.effective_id() == 1


def test_sim_install_of_an_image_reaching_the_log_page_erases_it():
    """An image over 38904 B (fast17's logging images, 39220 B) reaches into the log page 0x0800D800..0x0800DFFF; the
    fast19 performance images (38604 / 38596 B) end below it and keep the log unless the loader erases the whole region
    (SimServo.loader_erases_region); the fast19 logging images (39088 B) have no settings log and reach into the
    page."""
    s = fast17_servo(1)
    s.id_log = [4]
    s.flash_write(0x4000, make_fw231_program(size=39220))
    assert s.id_log == []
    g = fast17_servo(5)
    g.id_log = [4]
    g.flash_write(0x4000, images.Release('fw231-comp2-fast19-m077').packaged().raw)   # 38600 B: below the page
    assert g.id_log == [4]
    k = fast17_servo(4)
    k.id_log = [4]
    k.flash_write(0x4000, RELEASE.packaged().raw)                       # the performance image: below the page
    assert k.id_log == [4]
    assert s.id_log == []
    t = fast17_servo(2, loader_erases_region=True)
    t.id_log = [4]
    t.flash_write(0x4000, RELEASE.packaged().raw[:0x9000])
    assert t.id_log == []
    u = fast17_servo(3)
    u.id_log = [4]
    u.flash_write(0x4000, RELEASE.packaged().raw[:0x9000])
    assert u.id_log == [4]


# ------------------------------------------------------------------------------------------------ feature gate
def test_feature_set_id_needs_release_17():
    bus = Bus(SimPort([fast17_servo(1), SimServo(2, mode='app', program=make_fw231_program(), seed=2)]),
              calibration=Calibration(), check_adapter=False)
    assert 'set_id' in bus.servo(1).info.features
    assert 'set_id' not in bus.servo(2).info.features


# ------------------------------------------------------------------------------------------------ the recorded run
import json                                                    # noqa: E402
from pathlib import Path                                       # noqa: E402

from openxl330 import install                                  # noqa: E402
from openxl330.errors import (BusUncertain, CalibrationError, InstallError, NotSupported,  # noqa: E402,F401
                              Refused)
from openxl330.wire import APP_BAUD, Wire                      # noqa: E402


def bus_of(*sims, calibration=None):
    return Bus(SimPort(list(sims)), calibration=calibration or Calibration(), check_adapter=False)


def history(records, receipt):
    return [json.loads(line) for line in (records / receipt['servo_dir'] / 'history.jsonl').read_text().splitlines()]


def test_set_id_happy_path_receipt_and_history(tmp_path):
    s = fast17_servo(1)
    wire, port = make_bus([s])
    r = install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    assert r['completed'] and r['servo_id'] == 5 and r['previous_id'] == 1 and r['write_sent'] is True
    assert r['id_log_before']['source'] == 'nv' and r['id_log_after'] == dict(log_id=5, source='log', used=1, free=254, formatted=True, ecc_seen=False, log_writable=None, wrp_areas=())
    assert history(tmp_path, r)[-1]['id'] == 5 and history(tmp_path, r)[-1]['completed'] is True
    assert s.effective_id() == 5 and len(write_frame(port, 1144)) == 1


def test_set_id_refuses_taken_id_before_sending(tmp_path):
    a, b = fast17_servo(1), fast17_servo(5)
    wire, port = make_bus([a, b])
    with pytest.raises(Refused) as e:
        install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    assert 'ID 5' in str(e.value) and 'already' in str(e.value)
    assert write_frame(port, 1144) == [] and a.effective_id() == 1


def test_set_id_refuses_enabled_servo_before_sending(tmp_path):
    s = fast17_servo(1)
    bus = bus_of(s)
    bus.servo(1).configure()
    bus.servo(1).enable()
    with pytest.raises(Refused) as e:
        install.set_id(bus.wire, servo_id=1, new_id=5, records=tmp_path)
    assert 'disable()' in str(e.value) and write_frame(bus.port, 1144) == [] and s.enabled


@pytest.mark.parametrize('new_id', [1, 253, -1, True])
def test_set_id_refuses_same_id_and_bad_ids(tmp_path, new_id):
    wire, port = make_bus([fast17_servo(1)])
    with pytest.raises(InvalidArgument):
        install.set_id(wire, servo_id=1, new_id=new_id, records=tmp_path)
    assert port.tx_log == []


def test_set_id_refuses_older_release(tmp_path):
    s = SimServo(1, mode='app', program=make_fw231_program())
    wire, port = make_bus([s])
    with pytest.raises(NotSupported) as e:
        install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    assert 'release 17' in str(e.value) and 'openxl330 update' in str(e.value)
    assert write_frame(port, 1144) == []


def test_set_id_no_reply_after_write_records_write_sent(tmp_path):
    s = fast17_servo(1)
    real_status = s.status

    def lose_the_1144_reply(*a, **kw):
        frame = real_status(*a, **kw)
        return b'' if s.id_log else frame                     # the write took effect, its reply is lost
    s.status = lose_the_1144_reply
    wire, _ = make_bus([s])
    with pytest.raises(InstallError) as e:
        install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    receipt = json.loads((tmp_path / '_runs').glob('*/receipt.json').__next__().read_text())
    assert receipt['write_sent'] is True and receipt['completed'] is False
    assert 'ID 1' in str(e.value) and 'ID 5' in str(e.value) and 'openxl330 scan' in str(e.value)


def test_servo_set_id_moves_calibration_and_invalidates_old_handle(tmp_path):
    cal = Calibration(tmp_path / 'calibration.json')
    cal.set(1, zero_counts=1500, direction=-1)
    cal.save()
    bus = bus_of(fast17_servo(1), calibration=cal)
    old = bus.servo(1)
    new = old.set_id(5, records=tmp_path / 'records')
    assert new.id == 5 and new.info.id == 5
    assert (cal.joint(5).zero_counts, cal.joint(5).direction) == (1500, -1) and cal.joint(1).zero_counts == 2048
    assert Calibration.load(tmp_path / 'calibration.json').joint(5).zero_counts == 1500
    with pytest.raises(Refused) as e:
        old.position
    assert 'ID 5' in str(e.value)
    new.position


def test_set_id_refuses_when_new_id_has_calibration(tmp_path):
    cal = Calibration()
    cal.set(5, zero_counts=100)
    bus = bus_of(fast17_servo(1), calibration=cal)
    with pytest.raises(Refused) as e:
        bus.servo(1).set_id(5, records=tmp_path)
    assert 'calibrate --id 5 --reset' in str(e.value) and write_frame(bus.port, 1144) == []


def test_group_holding_old_id_refuses_after_set_id(tmp_path):
    bus = bus_of(fast17_servo(1), fast17_servo(2))
    group = bus.group([1, 2])
    bus.servo(1).set_id(7, records=tmp_path)
    with pytest.raises(Refused) as e:
        group.read()
    assert 'ID 7' in str(e.value)
    bus.group([7, 2]).read()


def test_a_new_servo_at_the_old_id_is_usable(tmp_path):
    first, second = fast17_servo(1), fast17_servo(9)
    bus = bus_of(first, second)
    bus.servo(1).set_id(5, records=tmp_path)
    bus.servo(9).set_id(1, records=tmp_path)
    assert bus.servo(1).position is not None and second.effective_id() == 1


# ------------------------------------------------------------------------------------------------ CLI
def test_cli_set_id_prints_the_receipt_and_moves_the_id(capsys, monkeypatch, tmp_path):
    from openxl330.cli import main
    from test_cli import use_sim
    s = fast17_servo(2)
    use_sim(monkeypatch, s)
    assert main(['--sim', '1', 'set-id', '--id', '2', '--new-id', '6', '--json']) == 0
    out, err = capsys.readouterr()
    receipt = json.loads(out)
    assert receipt['completed'] and receipt['servo_id'] == 6 and s.effective_id() == 6


def test_cli_set_id_needs_yes_off_a_terminal(capsys, monkeypatch):
    import io
    import sys
    from openxl330.cli import main
    from test_cli import _stock_on_port
    s = fast17_servo(2)
    opened = _stock_on_port(monkeypatch, s)
    monkeypatch.setattr(sys, 'stdin', io.StringIO('y\n'))
    assert main(['set-id', '--port', '/dev/ttyUSB9', '--id', '2', '--new-id', '6']) == 1
    out, err = capsys.readouterr()
    assert '--yes' in err and 'Nothing was sent' in err and opened == [] and s.effective_id() == 2


# ------------------------------------------------------------------------------------------------ update keeps the ID
def fast17_release():
    """The bundled program standing in for a fast17 release (the sim servo keeps reporting FAST17 after the upload)."""
    release = images.Release(images.DEFAULT_RELEASE)
    release.release_id = dict(FAST17)
    release.set_id = True                                      # its manifest says it has the ID log
    return release


def logged_servo(nv_id=1, logged=5, **kw):
    s = fast17_servo(nv_id, **kw)
    s.id_log = [logged]
    return s


def test_update_refuses_to_lose_a_logged_id_to_an_older_release(tmp_path):
    s = logged_servo()
    wire, port = make_bus([s])
    with pytest.raises(InstallError) as e:                     # a logging image has no ID log
        install.update(wire, servo_id=5, release='fw231-comp2-fast19-log', records=tmp_path)
    assert 'set-id' in str(e.value) and 'ID 1' in str(e.value) and 'allow_id_change' in str(e.value)
    assert [d for _, d in port.tx_log if len(d) > 7 and d[7] == 0xF9] == [] and s.effective_id() == 5


def test_update_reapplies_an_erased_logged_id(tmp_path):
    s = logged_servo(loader_erases_region=True)
    wire, port = make_bus([s])
    r = install.update(wire, servo_id=5, release=fast17_release(), records=tmp_path)
    assert r['completed'] and r['servo_id'] == 5 and s.effective_id() == 5
    assert [st['step'] for st in r['steps']].count('id_reapplied') == 1 and len(write_frame(port, 1144)) == 1


def test_update_keeps_a_surviving_logged_id_without_a_write(tmp_path):
    s = logged_servo()
    real = s.flash_write

    def keep_the_log(address, data):                           # a loader that erases only the pages it programs,
        real(address, data)                                     # with an image ending below the log page
        s.id_log = [5]
    s.flash_write = keep_the_log
    wire, port = make_bus([s])
    r = install.update(wire, servo_id=5, release=fast17_release(), records=tmp_path)
    assert r['completed'] and r['servo_id'] == 5 and write_frame(port, 1144) == []
    assert 'id_reapplied' not in [st['step'] for st in r['steps']]


def test_update_of_a_logged_id_needs_its_fallback_id_free(tmp_path):
    s, other = logged_servo(), fast17_servo(1)
    other.id_log = []
    wire, port = make_bus([s, other])
    with pytest.raises(InstallError) as e:
        install.update(wire, servo_id=5, release=fast17_release(), records=tmp_path)
    assert 'ID 1' in str(e.value) and [d for _, d in port.tx_log if len(d) > 7 and d[7] == 0xF9] == []


# ------------------------------------------------------------------------------------------------ regressions
def read_frames(port, address):
    return [d for _, d in port.tx_log if len(d) > 9 and d[7] == 2 and struct.unpack_from('<H', d, 8)[0] == address]


def test_update_of_a_release_16_servo_never_reads_1144(tmp_path):
    """Update traffic to an older servo (ABI below 5) never reads 1144."""
    s = SimServo(1, mode='app', program=make_fw231_program())
    wire, port = make_bus([s])
    assert install.update(wire, servo_id=1, records=tmp_path)['completed']
    assert read_frames(port, 1144) == []


def test_set_id_refuses_an_id_taken_at_another_bus_baud(tmp_path):
    """FW231 servos boot at 1 Mbaud, so an ID held at 3 Mbaud collides after the next power cycle."""
    a, b = fast17_servo(1), fast17_servo(5)
    b.baud = 3_000_000
    wire, port = make_bus([a, b])
    with pytest.raises(Refused) as e:
        install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    assert 'ID 5' in str(e.value) and '3 Mbaud' in str(e.value)
    assert write_frame(port, 1144) == [] and a.effective_id() == 1 and wire.port.baudrate == 1_000_000


def garble_after_set_id(s):
    """The 1144 write takes effect, and its reply arrives with a corrupted CRC (line noise)."""
    real_status = s.status

    def garbled(*a, **kw):
        frame = real_status(*a, **kw)
        return frame[:-1] + bytes([frame[-1] ^ 0xFF]) if s.id_log else frame
    s.status = garbled


def lose_after_set_id(s):
    real_status = s.status
    s.status = lambda *a, **kw: b'' if s.id_log else real_status(*a, **kw)


def test_set_id_garbled_reply_names_both_ids_and_the_scan(tmp_path):
    """A corrupted reply (BusUncertain) gets the same advice as a lost one."""
    s = fast17_servo(1)
    garble_after_set_id(s)
    wire, _ = make_bus([s])
    with pytest.raises(InstallError) as e:
        install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    text = str(e.value)
    assert 'ID 1' in text and 'ID 5' in text and 'openxl330 scan' in text and 'reset()' in text
    receipt = json.loads(next((tmp_path / '_runs').glob('*/receipt.json')).read_text())
    assert receipt['write_sent'] is True and receipt['recovery'].startswith('openxl330 scan')


@pytest.mark.parametrize('fault', [lose_after_set_id, garble_after_set_id])
def test_servo_set_id_failure_after_the_write_retires_handles_and_names_the_calibration(tmp_path, fault):
    cal = Calibration()
    cal.set(1, zero_counts=1500)
    s = fast17_servo(1)
    bus = bus_of(s, calibration=cal)
    old = bus.servo(1)
    fault(s)
    with pytest.raises(InstallError) as e:
        old.set_id(5, records=tmp_path)
    assert 'calibration' in str(e.value) and 'set-id --id 1 --new-id 5' in str(e.value)
    assert cal.joint(1).zero_counts == 1500 and not cal.has(5)
    with pytest.raises(Refused):
        old.position


def test_cli_sim_rerun_without_proof_leaves_the_calibration(capsys, monkeypatch):
    """Without the failed run's receipt (a --sim run keeps no records) a servo answering at the new ID is not
    proven to be the one that moved: nothing is moved, and the old ID's silence is reported."""
    from openxl330.cli import main
    from test_cli import use_sim
    s = fast17_servo(1)
    s.id_log = [5]                                             # something answers at 5 with 5 logged
    cal = Calibration()
    cal.set(1, zero_counts=1500, direction=-1)
    use_sim(monkeypatch, s, calibration=cal)
    assert main(['--sim', '1', 'set-id', '--id', '1', '--new-id', '5']) == 1
    assert 'no servo answers at ID 1' in capsys.readouterr().err
    assert cal.has(1) and not cal.has(5)


def test_cli_set_id_rerun_refuses_when_neither_id_answers_as_changed(capsys, monkeypatch):
    from openxl330.cli import main
    from test_cli import use_sim
    use_sim(monkeypatch, fast17_servo(9))
    assert main(['--sim', '1', 'set-id', '--id', '1', '--new-id', '5']) == 1
    assert 'no servo answers at ID 1' in capsys.readouterr().err


def interrupted_update(s, tmp_path, release, keep_log, allow_id_change=False):
    """update() of logged servo `s` (ID 5, NV 1) fails its FA check and leaves it in the loader; the loader then
    keeps (keep_log) or erases the ID log page on the recover's upload."""
    from openxl330.wire import LOADER_BAUD
    real = s.flash_write

    def write(address, data, corrupt=True):
        data = bytearray(data)
        if corrupt:
            data[1000] ^= 0xFF
        logged = list(s.id_log)
        real(address, bytes(data))
        if keep_log:
            s.id_log = logged
    s.flash_write = write
    wire, _ = make_bus([s])
    with pytest.raises(InstallError):
        install.update(wire, servo_id=5, release=release, records=tmp_path, allow_id_change=allow_id_change)
    s.flash_write = lambda address, data: write(address, data, corrupt=False)
    wire, port = make_bus([s], LOADER_BAUD)
    return wire, port


@pytest.mark.parametrize('keep_log', [False, True])
def test_recover_after_an_interrupted_update_keeps_the_logged_id(tmp_path, keep_log):
    """The recover command names the NV ID; the servo must end at its set-id ID either way the loader behaves."""
    s = logged_servo(loader_erases_region=not keep_log)
    wire, port = interrupted_update(s, tmp_path, fast17_release(), keep_log)
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    assert r['servo_id'] == 5 and s.effective_id() == 5
    steps = [st['step'] for st in r['steps']]
    assert ('id_reapplied' in steps) is (not keep_log)
    assert len(write_frame(port, 1144)) == (0 if keep_log else 1)


def test_recover_to_a_release_without_an_id_log_says_the_logged_id_is_lost(tmp_path):
    s = logged_servo()
    wire, _ = interrupted_update(s, tmp_path, images.Release('fw231-comp2-fast19-log'), keep_log=False,
                                 allow_id_change=True)
    s.release_override = None                                 # what boots now is the logging image itself (no log)
    r = install.recover(wire, servo_id=1, records=tmp_path)
    assert r['servo_id'] == 1 and s.effective_id() == 1 and r['logged_id_lost'] == 5
    (warning,) = [w for w in r['warnings'] if 'ID 5' in w]
    assert '`openxl330 update --port SIM --id 1 --variant performance`' in warning
    assert '`openxl330 set-id --port SIM --id 1 --new-id 5`' in warning
    wire, _ = make_bus([s])                                   # both commands bring the ID back
    install.update(wire, servo_id=1, variant='performance', records=tmp_path)
    assert install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)['servo_id'] == 5 and s.effective_id() == 5


def fails_in_the_loader(s, start, keep_log=False):
    """Run `start(wire)` on `s` with one flash byte corrupted: the loader's check fails and the servo stays in the
    loader. Afterwards the loader writes cleanly and keeps (keep_log) or erases the ID log page. Returns (wire, port) at
    the loader's rate."""
    from openxl330.wire import LOADER_BAUD
    real = type(s).flash_write

    def write(address, data, corrupt=False):
        data, logged = bytearray(data), list(s.id_log)
        if corrupt:
            data[1000] ^= 0xFF
        real(s, address, bytes(data))
        if keep_log:
            s.id_log = logged
    s.flash_write = lambda address, data: write(address, data, corrupt=True)
    wire, _ = make_bus([s], LOADER_BAUD if s.mode == 'loader' else 1_000_000)
    with pytest.raises(InstallError):
        start(wire)
    assert s.mode == 'loader'
    s.flash_write = write
    return make_bus([s], LOADER_BAUD)


def two_failures(s, tmp_path, keep_log=False, servo_id=5, **update):
    """An update of `s` fails in the loader, and so does the recover that follows. Returns (wire, port, the update's
    receipt path)."""
    fails_in_the_loader(s, lambda w: install.update(w, servo_id=servo_id, records=tmp_path, **update), keep_log)
    (path,) = [p for p in (tmp_path / '_runs').glob('*/receipt.json') if f'update-id{servo_id}' in p.parent.name
               and json.loads(p.read_text()).get('in_loader')][-1:]
    wire, port = fails_in_the_loader(s, lambda w: install.recover(w, servo_id=1, records=tmp_path), keep_log)
    return wire, port, path


def pinged(port):
    return {d[4] for _, d in port.tx_log if len(d) > 7 and d[:4] == b'\xff\xff\xfd\x00' and d[7] == 1}


@pytest.mark.parametrize('keep_log', [False, True], ids=['log lost', 'log kept'])
def test_a_second_recover_keeps_the_logged_id(tmp_path, keep_log):
    """The record of the first recover does not name the set-id ID; the update that it recovered does."""
    s = logged_servo(loader_erases_region=not keep_log)
    wire, port, _ = two_failures(s, tmp_path, keep_log, release=fast17_release())
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    assert r['completed'] and r['servo_id'] == 5 and s.effective_id() == 5 and 'logged_id_lost' not in r
    assert ('id_reapplied' in [st['step'] for st in r['steps']]) is (not keep_log)
    assert len(write_frame(port, 1144)) == (0 if keep_log else 1)


def test_a_second_recover_to_a_logging_image_says_the_logged_id_is_lost(tmp_path):
    s = logged_servo()
    wire, port, _ = two_failures(s, tmp_path, variant='logging', allow_id_change=True)
    s.release_override = None
    r = install.recover(wire, servo_id=1, records=tmp_path)
    assert r['servo_id'] == 1 and s.effective_id() == 1 and r['logged_id_lost'] == 5
    assert any('ID 5' in w and 'set-id' in w for w in r['warnings']) and not write_frame(port, 1144)


def without(*keys):
    def damage(path):
        path.write_text(json.dumps({k: v for k, v in json.loads(path.read_text()).items() if k not in keys}))
    return damage


def id_from_the_device_block(path):
    receipt = json.loads(path.read_text())
    (step,) = [st for st in receipt['steps'] if st['step'] == 'device_block']
    step['id_log']['source'] = 'devcfg'
    path.write_text(json.dumps(receipt))


@pytest.mark.parametrize('damage', [Path.unlink, lambda p: p.write_text('{"steps": ['), without('steps'),
                                    without('fingerprint'), without('run_dir'), id_from_the_device_block],
                         ids=['missing', 'damaged', 'without its steps', 'without the calibration fingerprint',
                              'without its folder name', 'names an ID that set-id did not give'])
def test_a_second_recover_writes_no_id_that_the_records_do_not_prove(tmp_path, damage):
    s = logged_servo(loader_erases_region=True)
    wire, port, path = two_failures(s, tmp_path, release=fast17_release())
    damage(path)
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    assert r['servo_id'] == 1 and s.effective_id() == 1 and 'logged_id_lost' not in r
    assert not write_frame(port, 1144) and 5 not in pinged(port)


def test_a_second_recover_without_a_logged_id_sends_nothing_more(tmp_path):
    """The same bytes as a recover that knows no earlier run at all."""
    sent = []
    for records in (tmp_path / 'chain', tmp_path / 'empty'):
        s = fast17_servo(1)
        wire, port, _ = two_failures(s, tmp_path / 'chain' if records.name == 'chain' else tmp_path / 'other',
                                     servo_id=1, release=fast17_release())
        r = install.recover(wire, servo_id=1, release=fast17_release(), records=records)
        assert r['servo_id'] == 1 and bool(r['failed_run']) is (records.name == 'chain')
        sent.append([d for _, d in port.tx_log])
    assert sent[0] == sent[1] and not write_frame(port, 1144) and pinged(port) == {1}


@pytest.mark.parametrize('failed_recovers', [0, 1])
def test_recover_never_writes_a_logged_id_to_another_servo(tmp_path, failed_recovers):
    """Two servos with the stock ID 1. The records name the first one's set-id ID, but the second one is in the loader:
    its calibration differs, so recover stops before it writes the ID."""
    first, second = logged_servo(), SimServo(1, mode='app', program=RELEASE.packaged().raw, seed=77, release_id=FAST17)
    fails_in_the_loader(first, lambda w: install.update(w, servo_id=5, release=fast17_release(), records=tmp_path))
    second.reset('loader')
    second.pending_banner = False
    from openxl330.wire import LOADER_BAUD
    wire, port = make_bus([second], LOADER_BAUD)
    fresh = True
    for _ in range(failed_recovers):
        wire, port = fails_in_the_loader(second, lambda w: install.recover(w, servo_id=1, loader_fresh=True,
                                                                           records=tmp_path))
        fresh = False
    with pytest.raises(InstallError, match='calibration fingerprint'):
        install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path, loader_fresh=fresh)
    assert not write_frame(port, 1144) and second.effective_id() == 1


def with_a_spare(s, tmp_path, failed_recovers=0, rates=(1_000_000,), port=SimPort):
    """The update of logged servo `s` (ID 5) fails, and `failed_recovers` recovers after it. Meanwhile a spare at each
    of `rates` got ID 5. Returns (wire, port, spares) with `s` in the loader."""
    from openxl330.wire import LOADER_BAUD
    fails_in_the_loader(s, lambda w: install.update(w, servo_id=5, release=fast17_release(), records=tmp_path))
    for _ in range(failed_recovers):
        fails_in_the_loader(s, lambda w: install.recover(w, servo_id=1, records=tmp_path))
    spares = [SimServo(9, mode='app', program=RELEASE.packaged().raw, seed=90 + k, release_id=FAST17)
              for k in range(len(rates))]
    for spare, rate in zip(spares, rates):
        spare.id_log, spare.baud = [5], rate
    port = port([s, *spares])
    port.baudrate = LOADER_BAUD
    return Wire(port, clock=port.clock, sleep=port.clock.sleep), port, spares


def id_not_given_back(r, wire, port, s, spares, where):
    """`s` stays at its stock ID 1 at 1 Mbaud, no ID was written, the host is at 1 Mbaud, and the warning names the
    ID, the rate and the command for a free ID."""
    assert r['servo_id'] == 1 and s.effective_id() == 1 and r['logged_id_lost'] == 5
    assert not write_frame(port, 1144) and [x.effective_id() for x in spares] == [5] * len(spares)
    assert port.baudrate == s.baud == 1_000_000 and not wire.uncertain
    (warning,) = [w for w in r['warnings'] if 'ID 5' in w]
    assert where in warning and 'stock ID 1' in warning
    assert '`openxl330 set-id --port SIM --id 1 --new-id <free ID>`' in warning
    assert '`openxl330 scan --port SIM --all-bauds`' in warning


@pytest.mark.parametrize('failed_recovers', [0, 1], ids=['first recover', 'second recover'])
@pytest.mark.parametrize('rate,where', [(1_000_000, '1 Mbaud'), (3_000_000, '3 Mbaud'), (115_200, '115200 baud')])
def test_recover_does_not_write_an_id_that_another_servo_uses_by_now(tmp_path, failed_recovers, rate, where):
    s = logged_servo(loader_erases_region=True)
    wire, port, spares = with_a_spare(s, tmp_path, failed_recovers, (rate,))
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    assert r['completed']
    id_not_given_back(r, wire, port, s, spares, where)
    assert install.set_id(wire, servo_id=1, new_id=6, records=tmp_path)['servo_id'] == 6


@pytest.mark.parametrize('firmware', ['openxl330', 'stock', 'refuses the read'])
def test_recover_waits_for_its_own_servo_while_another_one_answers_at_the_logged_id(tmp_path, firmware):
    """The recovered servo needs a moment to start; the one that uses its ID now answers at once."""
    s = logged_servo(loader_erases_region=True)
    wire, port, spares = with_a_spare(s, tmp_path)
    if firmware == 'stock':
        spares[:] = [SimServo(5, mode='stock', seed=90)]
        spares[0].clock, spares[0].baud, port.servos[1:] = port.clock, 1_000_000, spares
    elif firmware == 'refuses the read':
        answer = spares[0].on_frame
        spares[0].on_frame = (lambda f, clock: (0, spares[0].status(2)) if f['id'] == 5 and f['instruction'] == 0xA0
                              else answer(f, clock))
    real = s.on_frame
    s.on_frame = lambda f, clock: None if s.mode == 'app' and clock.t < s.boot_t + 0.8 else real(f, clock)
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    assert r['completed']
    reads = [d for _, d in port.tx_log if len(d) > 7 and d[:5] == b'\xff\xff\xfd\x00\x05' and d[7] == 0xA0]
    assert bool(reads) is (firmware != 'stock')                # stock firmware has no such read: it is not asked
    id_not_given_back(r, wire, port, s, spares, '1 Mbaud')


def test_an_error_reply_means_that_the_id_is_in_use(tmp_path):
    s = logged_servo(loader_erases_region=True)
    wire, port, spares = with_a_spare(s, tmp_path)
    real = spares[0].on_frame
    spares[0].on_frame = lambda f, clock: (0, spares[0].status(4)) if f['id'] == 5 else real(f, clock)
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    id_not_given_back(r, wire, port, s, spares, '1 Mbaud')


class NoThreeMegabaud(SimPort):
    """An adapter that cannot run 3 Mbaud (its driver refuses the setting)."""
    @property
    def baudrate(self):
        return self._baud

    @baudrate.setter
    def baudrate(self, bps):
        if bps == 3_000_000:
            raise ValueError('unsupported baud rate')
        self._baud = bps


@pytest.mark.parametrize('rate', [None, 2_000_000, 4_000_000])
def test_recover_skips_a_rate_that_the_adapter_refuses(tmp_path, rate):
    """As set_id does: the other rates are still checked, after the refused one too."""
    s = logged_servo(loader_erases_region=True)
    wire, port, spares = with_a_spare(s, tmp_path, rates=(rate,) if rate else (), port=NoThreeMegabaud)
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    if rate:
        id_not_given_back(r, wire, port, s, spares, f'{rate // 1_000_000} Mbaud')
    else:
        assert r['completed'] and r['servo_id'] == 5 and s.effective_id() == 5
    assert port.baudrate == 1_000_000 and not wire.uncertain


@pytest.mark.parametrize('failed_recovers', [0, 1], ids=['first recover', 'second recover'])
def test_a_check_that_fails_half_way_leaves_host_and_servo_at_1_mbaud(tmp_path, failed_recovers):
    """Two spares share ID 5 at 3 Mbaud: their replies collide, so the check cannot finish."""
    s = logged_servo(loader_erases_region=True)
    wire, port, spares = with_a_spare(s, tmp_path, failed_recovers, (3_000_000, 3_000_000))
    with pytest.raises(InstallError) as e:
        install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    assert e.value.step == 'reapply_id' and wire.uncertain
    for words in ('ID 5', 'stock ID 1', '`openxl330 set-id --port SIM --id 1 --new-id 5`'):
        assert words in str(e.value), words
    assert 'update --port SIM --id 1' in e.value.recovery
    r = json.loads(Path(e.value.receipt).read_text())
    assert r['logged_id_lost'] == 5 and r['servo_id'] == 1 and not r['completed'] and not r['in_loader']
    assert not write_frame(port, 1144) and s.effective_id() == 1
    assert port.baudrate == s.baud == 1_000_000


def test_set_id_puts_the_host_back_when_its_check_at_the_other_rates_fails(tmp_path):
    a, b, c = fast17_servo(1), fast17_servo(5), fast17_servo(5)
    b.baud = c.baud = 3_000_000
    c.eeprom[0] ^= 1                                          # two different replies, so they collide
    wire, port = make_bus([a, b, c])
    with pytest.raises(BusUncertain):
        install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    assert port.baudrate == 1_000_000 and not write_frame(port, 1144)


def back_in_the_loader(s):
    """`s` was power-cycled into the loader, without a run that recorded it, and its log page is erased next time."""
    from openxl330.wire import LOADER_BAUD
    s.reset('loader')
    s.pending_banner = False
    s.loader_erases_region = True
    return make_bus([s], LOADER_BAUD)


@pytest.mark.parametrize('again', [0, 1], ids=['first recover', 'second recover'])
@pytest.mark.parametrize('named', ['newest run', '--receipt', 'a copy of the receipt'])
@pytest.mark.parametrize('new_id', [None, 7], ids=['recovered', 'recovered, then set-id'])
def test_recover_does_not_bring_back_an_id_from_before_a_later_run(tmp_path, new_id, named, again):
    """A run that finished files the servo under the ID it answers at (5 or 7), so the newest run for the stock ID 1 is
    still the old failed update. What that one says about the ID is out of date."""
    s = logged_servo()
    wire, _ = fails_in_the_loader(s, lambda w: install.update(w, servo_id=5, release=fast17_release(),
                                                              records=tmp_path))
    old = max((tmp_path / '_runs').iterdir()) / 'receipt.json'
    assert install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)['servo_id'] == 5
    if new_id:
        install.set_id(make_bus([s])[0], servo_id=5, new_id=new_id, records=tmp_path)
    wire, port = back_in_the_loader(s)
    copy = tmp_path / 'zz' / 'receipt.json'
    copy.parent.mkdir()
    copy.write_text(old.read_text())
    how = {'newest run': {}, '--receipt': dict(receipt=old), 'a copy of the receipt': dict(receipt=copy)}[named]
    fresh = True
    for _ in range(again):
        wire, port = fails_in_the_loader(s, lambda w: install.recover(w, servo_id=1, loader_fresh=True,
                                                                      records=tmp_path, **how))
        how, fresh = {}, False
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path, loader_fresh=fresh, **how)
    assert r['servo_id'] == 1 and s.effective_id() == 1 and 'logged_id_lost' not in r
    assert not write_frame(port, 1144) and 5 not in pinged(port)
    assert bool(r['failed_run']) is (again == 1 or named != 'newest run')


@pytest.mark.parametrize('named', [False, True], ids=['newest run', '--receipt'])
def test_recover_uses_nothing_from_a_failed_run_before_a_later_run(tmp_path, named):
    """The update to the logging image failed and cleared the saved rate; recover put a performance image on instead.
    Later the servo is in the loader again: the old run decides neither the image nor the warnings, unless the user
    names its receipt."""
    s = SimServo(1, mode='app', program=RELEASE.packaged().raw, seed=1)
    s.id_log, s.baud_log = [5], [4]
    wire, _ = fails_in_the_loader(s, lambda w: install.update(w, servo_id=5, variant='logging', allow_id_change=True,
                                                              records=tmp_path))
    old = max((tmp_path / '_runs').iterdir()) / 'receipt.json'
    r = install.recover(wire, servo_id=1, release=images.DEFAULT_RELEASE, records=tmp_path)
    assert r['servo_id'] == 5 and r['saved_baud_lost'] == 2_000_000
    wire, port = back_in_the_loader(s)
    r = install.recover(wire, servo_id=1, records=tmp_path, loader_fresh=True, **(dict(receipt=old) if named else {}))
    assert r['completed'] and r['servo_id'] == 1 and 'logged_id_lost' not in r and not write_frame(port, 1144)
    if named:
        assert r['failed_run'] and r['release'] == 'fw231-comp2-fast19-log' and r['saved_baud_lost'] == 2_000_000
    else:
        assert r['failed_run'] is None and 'expected_fingerprint' not in r
        assert r['release'] == images.DEFAULT_RELEASE and 'saved_baud_lost' not in r and r['warnings'] == []


def test_a_failed_run_before_a_later_run_does_not_stop_the_recover_of_another_servo(tmp_path):
    """The first servo was recovered to ID 5. A second one, with the same stock ID 1, is in the loader now."""
    first = logged_servo()
    wire, _ = fails_in_the_loader(first, lambda w: install.update(w, servo_id=5, release=fast17_release(),
                                                                  records=tmp_path))
    install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    second = SimServo(1, mode='app', program=RELEASE.packaged().raw, seed=77, release_id=FAST17)
    wire, port = back_in_the_loader(second)
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path, loader_fresh=True)
    assert r['servo_id'] == 1 and r['failed_run'] is None and not write_frame(port, 1144)


def test_the_way_back_from_uninstall_uses_nothing_from_an_older_failed_run(tmp_path):
    """uninstall files its receipt under the set-id ID and prints `recover --id <stock ID>`."""
    from openxl330 import experimental
    s = SimServo(1, mode='app', program=RELEASE.packaged().raw, seed=1)
    s.id_log = [5]
    wire, _ = fails_in_the_loader(s, lambda w: install.update(w, servo_id=5, variant='logging', allow_id_change=True,
                                                              records=tmp_path))
    assert install.recover(wire, servo_id=1, release=images.DEFAULT_RELEASE, records=tmp_path)['servo_id'] == 5
    out = experimental.uninstall_prepare(make_bus([s])[0], servo_id=5, records=tmp_path)
    assert '  openxl330 recover --port SIM --id 1 --loader-fresh' in out['next'].splitlines()
    s.loader_erases_region = True
    from openxl330.wire import LOADER_BAUD
    wire, port = make_bus([s], LOADER_BAUD)
    r = install.recover(wire, servo_id=1, records=tmp_path, loader_fresh=True)
    assert r['failed_run'] is None and r['release'] == images.DEFAULT_RELEASE and r['servo_id'] == 1
    assert not write_frame(port, 1144) and r['warnings'] == []


@pytest.mark.parametrize('steps', [5, {'step': 'device_block'}, 'device_block', True, None, [5, None, 'x']], ids=repr)
def test_recover_reads_a_receipt_whose_steps_are_no_list(tmp_path, steps):
    s = logged_servo(loader_erases_region=True)
    wire, port = fails_in_the_loader(s, lambda w: install.update(w, servo_id=5, release=fast17_release(),
                                                                 records=tmp_path))
    path = max((tmp_path / '_runs').iterdir()) / 'receipt.json'
    path.write_text(json.dumps(dict(json.loads(path.read_text()), steps=steps)))
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    assert r['completed'] and r['servo_id'] == 1 and not write_frame(port, 1144)


@pytest.mark.parametrize('lost', ['receipts', 'history'])
def test_a_later_run_is_found_in_its_receipt_or_in_the_servos_history(tmp_path, lost):
    """A receipt can be damaged, and a run that was killed leaves no line in the servo's history."""
    s = logged_servo()
    wire, _ = fails_in_the_loader(s, lambda w: install.update(w, servo_id=5, release=fast17_release(),
                                                              records=tmp_path))
    install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    install.set_id(make_bus([s])[0], servo_id=5, new_id=7, records=tmp_path)
    if lost == 'receipts':
        for run in sorted((tmp_path / '_runs').iterdir())[1:]:
            (run / 'receipt.json').write_text('{')
    else:
        (history,) = tmp_path.glob('*/history.jsonl')
        history.write_text('not a record\n{}\n[]\n')
    wire, port = back_in_the_loader(s)
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path, loader_fresh=True)
    assert r['servo_id'] == 1 and not write_frame(port, 1144) and 5 not in pinged(port)


def test_the_newest_failed_update_names_the_logged_id(tmp_path):
    """ID 5, a failed update and its recover, set-id to 7, then another update and recover that fail: 7 comes back."""
    s = logged_servo()
    wire, _, _ = two_failures(s, tmp_path, release=fast17_release())
    assert install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)['servo_id'] == 5
    install.set_id(make_bus([s])[0], servo_id=5, new_id=7, records=tmp_path)
    s.loader_erases_region = True
    wire, port, _ = two_failures(s, tmp_path, servo_id=7, release=fast17_release())
    r = install.recover(wire, servo_id=1, release=fast17_release(), records=tmp_path)
    assert r['servo_id'] == 7 and s.effective_id() == 7 and 5 not in pinged(port)


def timed(port):
    """Record (clock time, frame) for every host write on this SimPort."""
    log, real = [], port.write

    def write(data):
        log.append((port.clock(), bytes(data)))
        return real(data)
    port.write = write
    return log


def quiet_after_1144(log):
    """Seconds between each 1144 write and the host's next frame."""
    gaps = []
    for k, (t, d) in enumerate(log):
        if len(d) > 9 and d[7] == 3 and struct.unpack_from('<H', d, 8)[0] == 1144 and k + 1 < len(log):
            gaps.append(log[k + 1][0] - t)
    return gaps


def test_the_bus_stays_quiet_for_100_ms_after_a_1144_write(tmp_path):
    """The first 1144 after an install erases the log page (20-40 ms CPU stall); traffic meanwhile can overrun the
    servo's RX ring. So the bus stays quiet for 100 ms after every 1144 write."""
    wire, port = make_bus([fast17_servo(1)])
    first = timed(port)
    install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    s = logged_servo(loader_erases_region=True)
    wire2, port2 = make_bus([s])
    second = timed(port2)
    install.update(wire2, servo_id=5, release=fast17_release(), records=tmp_path)
    for gaps in (quiet_after_1144(first), quiet_after_1144(second)):
        assert gaps and min(gaps) >= 0.1


# ------------------------------------------------------------------------------------------------ full log, lost log, update and calibration
def test_set_id_on_a_full_log_compacts_it(tmp_path):
    """The firmware erases a full page and writes the new record; the write always succeeds."""
    s = fast17_servo(1)
    s.id_log = [7, 0xFF] * 127 + [0xFF]                        # 255 records, none active: answers at its NV ID 1
    wire, _ = make_bus([s])
    r = install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    assert r['completed'] and r['id_log_before']['free'] == 0
    assert r['id_log_after'] == dict(log_id=5, source='log', used=1, free=254, formatted=True, ecc_seen=False, log_writable=None, wrp_areas=())


def test_set_id_error_7_rereads_the_log_and_warns_when_it_was_erased(tmp_path):
    """A 7 on the erase/format path can leave the log empty: the servo then answers at its stock ID after the
    next reset."""
    s = logged_servo(nv_id=1, logged=5)
    real = s.write

    def write(a, data, broadcast=False):
        if a == 1144 and not broadcast:
            s.id_log = []                                         # erased, then the program step failed
            s.pending_effective = 5
            return 7
        return real(a, data, broadcast)
    s.write = write
    real_effective = s.effective_id
    s.effective_id = lambda: getattr(s, 'pending_effective', None) or real_effective()   # until the next reset
    wire, _ = make_bus([s])
    with pytest.raises(InstallError) as e:
        install.set_id(wire, servo_id=5, new_id=6, records=tmp_path)
    receipt = json.loads(next((tmp_path / '_runs').glob('*/receipt.json')).read_text())
    assert receipt['id_log_after_error']['source'] == 'nv'
    assert 'ID 1' in str(e.value) and 'power cycle' in str(e.value)
    assert any('ID 1' in w for w in receipt['warnings'])


def test_update_of_a_logged_id_on_a_shared_bus_says_to_update_it_alone(tmp_path):
    """The servo answers at its stock ID during the update, so that ID must be free."""
    s, other = logged_servo(), fast17_servo(1)
    wire, _ = make_bus([s, other])
    with pytest.raises(InstallError) as e:
        install.update(wire, servo_id=5, release=fast17_release(), records=tmp_path)
    assert 'alone' in str(e.value) and 'disconnect ID 1' in str(e.value)


def test_finished_set_id_needs_the_failed_run_and_the_same_servo(tmp_path):
    """A re-run moves the calibration only onto the servo the failed run changed (same calibration
    fingerprint), proven by that run's receipt."""
    s = fast17_servo(1)
    lose_after_set_id(s)
    wire, _ = make_bus([s])
    with pytest.raises(InstallError):
        install.set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    s.status = SimServo.status.__get__(s)                     # replies work again
    found = install.finished_set_id(wire, servo_id=1, new_id=5, records=tmp_path)
    assert found is not None and found['write_sent'] and not found['completed']
    stranger = fast17_servo(9)                                 # another servo now answering at 5, its own calibration
    stranger.id_log = [5]
    wire2, _ = make_bus([stranger])
    assert install.finished_set_id(wire2, servo_id=1, new_id=5, records=tmp_path) is None
    assert install.finished_set_id(wire, servo_id=1, new_id=5, records=tmp_path / 'elsewhere') is None


def test_cli_rerun_after_a_lost_reply_finishes_the_calibration_move(capsys, monkeypatch):
    """End to end on a named port (the real records and calibration file)."""
    from openxl330 import paths
    from openxl330.cli import main
    from test_cli import _stock_on_port
    cal = Calibration(paths.home() / 'calibration.json')
    cal.set(1, zero_counts=1500, direction=-1)
    cal.save()
    s = fast17_servo(1)
    lose_after_set_id(s)
    _stock_on_port(monkeypatch, s)
    assert main(['set-id', '--port', '/dev/ttyUSB9', '--id', '1', '--new-id', '5', '--yes']) == 1
    s.status = SimServo.status.__get__(s)
    assert main(['set-id', '--port', '/dev/ttyUSB9', '--id', '1', '--new-id', '5', '--yes']) == 0
    out, err = capsys.readouterr()
    assert 'already' in out
    moved = Calibration.load(paths.home() / 'calibration.json')
    assert (moved.joint(5).zero_counts, moved.joint(5).direction) == (1500, -1) and not moved.has(1)


def test_sim_release_17_with_abi_4_has_no_id_log():
    """Register 1144 needs ABI 5: a servo that reports release 17 with ABI 4 has no ID log."""
    s = SimServo(1, mode='app', program=RELEASE.packaged().raw, release_id=dict(FAST17, abi=4))
    wire, _ = make_bus([s])
    from openxl330.errors import Rejected
    with pytest.raises(Rejected):
        wire.read(1, *registers.SET_ID)


# ------------------------------------------------------------------------------------------------ logging images
FAST17_LOG = dict(number=17, variant='comp-log', abi=5, source_id=0x80d4d494)


def test_sim_logging_image_has_no_id_log():
    """fast17 logging builds report ABI 5 but have no ID log: read 1144 answers 4, write 7."""
    from openxl330.errors import Rejected
    s = SimServo(1, mode='app', program=RELEASE.packaged().raw, release_id=FAST17_LOG)
    wire, _ = make_bus([s])
    with pytest.raises(Rejected) as e:
        wire.read(1, *registers.SET_ID)
    assert e.value.error == 4
    with pytest.raises(Rejected) as e:
        wire.write(1, 1144, registers.encode_set_id(5))
    assert e.value.error == 7 and s.effective_id() == 1


def test_logging_image_has_no_set_id_feature_and_set_id_is_not_supported(tmp_path):
    s = SimServo(1, mode='app', program=RELEASE.packaged().raw, release_id=FAST17_LOG)
    bus = bus_of(s)
    assert 'set_id' not in bus.servo(1).info.features
    with pytest.raises(NotSupported):
        install.set_id(bus.wire, servo_id=1, new_id=5, records=tmp_path)
    assert write_frame(bus.port, 1144) == []


def test_update_to_a_release_without_an_id_log_follows_its_manifest(tmp_path):
    """The target release's manifest says whether it has the ID log (set_id), not its ABI."""
    release = fast17_release()
    release.set_id = False                                     # a logging build: ABI 5, no ID log
    s = logged_servo()
    wire, port = make_bus([s])
    with pytest.raises(InstallError) as e:
        install.update(wire, servo_id=5, release=release, records=tmp_path)
    assert 'set-id' in str(e.value) and 'allow_id_change' in str(e.value)


def test_bundled_release_manifest_fields_default():
    assert (RELEASE.set_id, RELEASE.kind, RELEASE.beta) == (True, 'performance', False)
