"""Release 19 (ABI 7): the two RAM-only driver options at register 1156 (brake at zero command, the PA12 driver-fault
check), the 16-byte read-back, and fault bit 2048 'driver'. The servos are built from release-ID dicts, so nothing here
depends on the bundled image."""
from __future__ import annotations

import struct

import pytest

from openxl330 import Bus, Calibration, DriverStatus, images, registers
from openxl330.errors import InvalidArgument, NotSupported, Refused, Rejected
from openxl330.sim import SimPort, SimServo
from test_api import writes_to

RELEASE = images.Release(images.DEFAULT_RELEASE)
FAST19 = dict(number=19, variant='comp', abi=7, source_id=0x75cbf253)
FAST18 = dict(number=18, variant='comp', abi=6, source_id=0x4aced1d9)


def servos_and_bus(*release_ids):
    servos = [SimServo(i + 1, mode='app', program=RELEASE.packaged().raw, release_id=rid)
              for i, rid in enumerate(release_ids)]
    return servos, Bus(SimPort(servos), calibration=Calibration(), check_adapter=False)


def servo_and_bus(release_id=FAST19):
    servos, bus = servos_and_bus(release_id)
    return servos[0], bus


def test_options_write_and_read_back():
    s, bus = servo_and_bus()
    assert bus.servo(1).set_driver_options(brake=True, fault_check=True) == DriverStatus(True, True, 0, 0, 0, 0)
    assert s.driver['options'] == 3
    assert bus.servo(1).driver_status() == DriverStatus(True, True, 0, 0, 0, 0)


def test_each_write_zeroes_the_counters():
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    servo.set_driver_options(brake=True)
    s.driver['checked'] = 50
    assert servo.driver_status().checked == 50
    assert servo.set_driver_options(brake=True).checked == 0


def test_refused_while_armed_and_nothing_written():
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    servo.configure()
    servo.enable()
    with pytest.raises(Refused):
        servo.set_driver_options(brake=True, fault_check=True)
    assert s.driver['options'] == 0
    assert writes_to(bus.port, registers.DRIVER_OPTIONS) == []        # refused before any write was sent


def test_a_write_answered_7_is_the_same_refusal():
    """The servo was armed between the status read and the write: Rejected 7 comes back as Refused."""
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    servo.configure()
    real_read, armed = servo._wire.read, []

    def read(servo_id, address, size):
        data = real_read(servo_id, address, size)
        if address == registers.STATUS_CONTROL[0] and not armed:
            armed.append(1)
            servo.enable()                     # arms after the pre-check has looked
        return data
    servo._wire.read = read
    with pytest.raises(Refused):
        servo.set_driver_options(brake=True)
    assert s.driver['options'] == 0
    assert len(writes_to(bus.port, registers.DRIVER_OPTIONS)) == 1     # this one did reach the servo


def test_options_are_off_after_a_reboot():
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    servo.set_driver_options(brake=True, fault_check=True)
    s.reset()
    assert servo.driver_status() == DriverStatus(False, False, 0, 0, 0, 0)


def test_older_release_raises_not_supported_with_the_update_command():
    s, bus = servo_and_bus(FAST18)
    servo = bus.servo(1)
    for call in (lambda: servo.set_driver_options(brake=True), servo.driver_status):
        with pytest.raises(NotSupported) as e:
            call()
        assert 'ID 1' in str(e.value) and 'release 19' in str(e.value)
        assert 'openxl330 update' in str(e.value) and '--id 1' in str(e.value)
    # the simulated release 18 answers like the real one: write 1156 -> 7, read 1156 -> 4
    with pytest.raises(Rejected) as e:
        bus.write(1, 1156, b'\x01')
    assert e.value.error == 7
    with pytest.raises(Rejected) as e:
        bus.read(1, 1156, 16)
    assert e.value.error == 4


def test_mixed_bus_only_the_older_servo_refuses():
    servos, bus = servos_and_bus(FAST18, FAST19)
    assert bus.servo(2).set_driver_options(fault_check=True).fault_check is True
    with pytest.raises(NotSupported) as e:
        bus.servo(1).set_driver_options(fault_check=True)
    assert 'ID 1' in str(e.value) and 'openxl330 update' in str(e.value) and '--id 1' in str(e.value)
    assert servos[1].driver['options'] == 2
    assert writes_to(bus.port, registers.DRIVER_OPTIONS)[0]['id'] == 2     # nothing was sent to ID 1


def test_non_bool_arguments_are_invalid():
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    for kwargs in (dict(brake=1), dict(fault_check=1), dict(brake='yes'), dict(fault_check=None)):
        with pytest.raises(InvalidArgument):
            servo.set_driver_options(**kwargs)
    assert s.driver['options'] == 0


def test_firmware_rules_on_the_wire():
    s, bus = servo_and_bus()
    with pytest.raises(Rejected) as e:
        bus.write(1, 1156, b'\x01\x00')
    assert e.value.error == 5
    with pytest.raises(Rejected) as e:
        bus.read(1, 1156, 8)
    assert e.value.error == 5
    servo = bus.servo(1)
    servo.configure()
    servo.enable()
    with pytest.raises(Rejected) as e:
        bus.write(1, 1156, b'\x01')
    assert e.value.error == 7
    assert s.driver['options'] == 0


@pytest.mark.parametrize('value', [4, 5])
def test_an_unknown_option_bit_is_rejected_whole(value):
    """Only bits 0 and 1 exist: 4 is none of them, and 5 is the brake bit plus an unknown one. Error 4, and the options
    and counters stay as they were."""
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    servo.set_driver_options(fault_check=True)
    s.driver['checked'] = 50
    with pytest.raises(Rejected) as e:
        bus.write(1, registers.DRIVER_OPTIONS, bytes([value]))
    assert e.value.error == 4
    status = servo.driver_status()
    assert (status.brake, status.fault_check, status.checked) == (False, True, 50)


def test_release_19_with_an_older_register_map_has_no_driver_options():
    """Register 1156 came with ABI 7, so the release number alone does not give the feature. Nothing is sent."""
    s, bus = servo_and_bus(dict(FAST19, abi=6))
    servo = bus.servo(1)
    assert servo.info.supported and servo.info.abi == 6 and 'driver_options' not in servo.info.features
    sent = len(bus.port.tx_log)
    for call in (lambda: servo.set_driver_options(brake=True), servo.driver_status):
        with pytest.raises(NotSupported):
            call()
    assert len(bus.port.tx_log) == sent


def test_checked_counts_while_armed_with_fault_check():
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    servo.set_driver_options(fault_check=True)
    servo.configure()
    servo.enable()
    bus.port.clock.t += 0.1
    assert abs(servo.driver_status().checked - 200) <= 2
    servo.disable()
    done = servo.driver_status().checked
    bus.port.clock.t += 0.1
    assert servo.driver_status().checked == done          # nothing is checked while OFF


def test_checked_stays_zero_without_the_fault_check():
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    servo.set_driver_options(brake=True)
    servo.configure()
    servo.enable()
    bus.port.clock.t += 0.1
    assert servo.driver_status().checked == 0


def test_fault_2048_is_named_driver_and_clears():
    s, bus = servo_and_bus()
    servo = bus.servo(1)
    s.faults = 2048
    assert servo.status().faults == ['driver']
    servo.clear_faults()
    assert servo.status().faults == []


def test_feature_and_max_abi():
    servos, bus = servos_and_bus(FAST19, FAST18)
    assert 'driver_options' in bus.servo(1).info.features
    assert 'driver_options' not in bus.servo(2).info.features
    from openxl330 import bus as bus_module
    assert bus_module.MAX_ABI == 7


def test_later_releases_keep_the_feature():
    _, bus = servo_and_bus(dict(number=20, variant='comp', abi=7, source_id=1))
    assert 'driver_options' in bus.servo(1).info.features


def test_registers_encode_decode():
    assert registers.encode_driver_options(True, False) == b'\x01'
    assert registers.encode_driver_options(False, True) == b'\x02'
    assert registers.DRIVER_OPTIONS == 1156 and registers.DRIVER_STATUS == (1156, 16)
    d = registers.decode_driver_status(struct.pack('<4I', 3, 10, 2, 1 | 5 << 16))
    assert d == dict(brake=True, fault_check=True, checked=10, lows=2, run=1, run_max=5)
    with pytest.raises(InvalidArgument):
        registers.decode_driver_status(bytes(8))
    assert registers.FAULT_NAMES[2048] == 'driver'
