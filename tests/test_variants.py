"""The package bundles four fast19 images, {XL330-M288, XL330-M077 (beta)} x {performance (default), logging}, chosen
by the servo's model and the variant asked for."""
from __future__ import annotations

import ast
import dataclasses
import json
import re
import shlex
import struct
from pathlib import Path

import pytest

import openxl330
from openxl330 import Bus, Calibration, images, install, models, registers
from openxl330.errors import InstallError, InvalidArgument, NotSupported, Rejected, UnsupportedServo
from openxl330.sim import SimPort, SimServo, default_eeprom
from openxl330.wire import LOADER_BAUD

from test_install import records, stock_servo, tamper_after_launch  # noqa: F401  (records is a fixture)

FOUR = {('fw231-comp2-fast19', 1200, 'performance'), ('fw231-comp2-fast19-log', 1200, 'logging'),
        ('fw231-comp2-fast19-m077', 1190, 'performance'), ('fw231-comp2-fast19-m077-log', 1190, 'logging')}


def test_exactly_the_four_fast19_images_are_bundled():
    assert {(n, images.bundled(n).model, images.bundled(n).kind) for n in images.RELEASES} == FOUR
    assert images.DEFAULT_RELEASE == 'fw231-comp2-fast19'
    for name in images.RELEASES:
        r = images.bundled(name)
        assert (r.release_id['number'], r.release_id['abi']) == (19, 7)
        assert r.beta == (r.model == 1190) and r.set_id == r.save_baud == (r.kind == 'performance')
        assert models.for_variant(r.release_id['variant']).number == r.model


@pytest.mark.parametrize('name, model, kind', sorted(FOUR))
def test_release_for_picks_by_model_and_variant(name, model, kind):
    assert images.release_for(model, kind) == name


def test_release_for_defaults_to_performance_and_refuses_unknowns():
    assert images.release_for(1200) == 'fw231-comp2-fast19'
    with pytest.raises(InvalidArgument):
        images.release_for(1200, 'debug')
    with pytest.raises(InvalidArgument):
        images.release_for(1060)


def m077_stock(nv_id=1):
    return stock_servo(nv_id, model=1190, version=52)


def test_install_picks_the_m077_image_for_an_m077(sim_bus, records):
    s = m077_stock()
    wire, _ = sim_bus([s], LOADER_BAUD)
    r = install.from_stock(wire, allow_beta=True, records=records)
    assert r['completed'] and r['release'] == 'fw231-comp2-fast19-m077' and s.mode == 'app'


def test_install_logging_variant(sim_bus, records):
    s = stock_servo(version=52)
    wire, _ = sim_bus([s], LOADER_BAUD)
    r = install.from_stock(wire, variant='logging', records=records)
    assert r['completed'] and r['release'] == 'fw231-comp2-fast19-log'


def test_an_explicit_release_must_match_the_model(sim_bus, records):
    s = m077_stock()
    wire, port = sim_bus([s], LOADER_BAUD)
    from openxl330.errors import UnsupportedServo
    with pytest.raises(UnsupportedServo):
        install.from_stock(wire, allow_beta=True, release='fw231-comp2-fast19', records=records)
    assert s.mode == 'stock'


def test_update_keeps_the_running_variant(sim_bus, records):
    s = stock_servo(version=52)
    wire, _ = sim_bus([s], LOADER_BAUD)
    install.from_stock(wire, variant='logging', records=records)
    wire, _ = sim_bus([s])
    assert install.update(wire, servo_id=1, records=records)['release'] == 'fw231-comp2-fast19-log'
    wire, _ = sim_bus([s])
    assert install.update(wire, servo_id=1, variant='performance', records=records)['release'] == 'fw231-comp2-fast19'


def test_recover_uses_the_failed_runs_release(sim_bus, records):
    s = m077_stock()
    real = s.flash_write

    def corrupt(address, data):
        data = bytearray(data)
        data[1000] ^= 0xFF
        real(address, bytes(data))
    s.flash_write = corrupt
    wire, _ = sim_bus([s], LOADER_BAUD)
    with pytest.raises(InstallError):
        install.from_stock(wire, allow_beta=True, records=records)     # FA mismatch: left in the loader
    s.flash_write = real
    wire, _ = sim_bus([s], LOADER_BAUD)
    r = install.recover(wire, servo_id=1, records=records)
    assert r['release'] == 'fw231-comp2-fast19-m077'


def left_in_loader(sim_bus, records, servo, start, **fields):
    """Run `start(wire)` (an install) on `servo` with one flash byte corrupted, so the loader's check fails and the
    servo stays in the loader. Then edit that run's receipt: `fields` replace its own, and None removes one. This is
    how a receipt that an older openxl330 wrote is made. Returns the receipt's path."""
    real = servo.flash_write

    def corrupt(address, data):
        data = bytearray(data)
        data[1000] ^= 0xFF
        real(address, bytes(data))
    servo.flash_write = corrupt
    baud = LOADER_BAUD if servo.mode in ('stock', 'loader') else 1_000_000
    with pytest.raises(InstallError):
        start(sim_bus([servo], baud)[0])
    servo.flash_write = real
    assert servo.mode == 'loader'
    path = sorted((records / '_runs').iterdir())[-1] / 'receipt.json'
    receipt = json.loads(path.read_text())
    assert receipt['in_loader'] is True
    receipt.update(fields)
    path.write_text(json.dumps({k: v for k, v in receipt.items() if v is not None}))
    return path


@pytest.mark.parametrize('model, variant, named, expected', [
    (1190, 'performance', 'fw231-comp2-fast18-m077', 'fw231-comp2-fast19-m077'),
    (1190, 'logging', 'fw231-comp2-fast18-m077-log', 'fw231-comp2-fast19-m077-log'),
    (1200, 'logging', 'fw231-comp2-fast18-log', 'fw231-comp2-fast19-log'),
    (1200, 'performance', 'fw231-comp2-fast18', 'fw231-comp2-fast19'),
])
@pytest.mark.parametrize('gone', [dict(), dict(model=None, variant=None), dict(release=None)],
                         ids=['all fields', 'release name only', 'no release name'])
def test_recover_after_an_upgrade_picks_the_image_of_the_failed_runs_model_and_variant(
        sim_bus, records, model, variant, named, expected, gone):
    """A 0.3.0 install failed, then openxl330 was upgraded: the receipt names a release that is no longer bundled. The
    image must still be the servo's: never the XL330-M288 one for an XL330-M077, nor performance for logging."""
    s = stock_servo(model=model, version=52)
    left_in_loader(sim_bus, records, s, lambda wire: install.from_stock(
        wire, allow_beta=True, variant=variant, records=records), **dict(dict(release=named), **gone))
    r = install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, records=records)
    assert r['release'] == expected and s.mode == 'app'


@pytest.mark.parametrize('model, variant, expected', [
    (1190, 'performance', 'fw231-comp2-fast19-m077'), (1200, 'logging', 'fw231-comp2-fast19-log')])
def test_recover_after_an_upgrade_follows_a_failed_update(sim_bus, records, model, variant, expected):
    """An update's receipt has no model field: its variant and its release name say which image it was."""
    s = stock_servo(model=model, version=52)
    assert install.from_stock(sim_bus([s], LOADER_BAUD)[0], allow_beta=True, variant=variant,
                              records=records)['completed']
    path = left_in_loader(sim_bus, records, s, lambda wire: install.update(
        wire, servo_id=1, allow_beta=True, records=records), release=expected.replace('fast19', 'fast18'))
    assert 'model' not in json.loads(path.read_text())
    assert install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, records=records)['release'] == expected


@pytest.mark.parametrize('second', ['fw231-comp2-fast18-m077', 'fw231-comp2-fast18'])
def test_recover_after_an_upgrade_follows_a_failed_recover_to_the_run_it_recovered(sim_bus, records, second):
    """The newest receipt is a recover's, which holds no model. The run it recovered does. That run decides even when
    the recover itself took the XL330-M288 image, as 0.3.0 did after an upgrade from 0.2.1."""
    s = m077_stock()
    left_in_loader(sim_bus, records, s, lambda wire: install.from_stock(wire, allow_beta=True, records=records),
                   release='fw231-comp2-fast17-m077')
    path = left_in_loader(sim_bus, records, s, lambda wire: install.recover(wire, servo_id=1, records=records),
                          release=second)
    assert json.loads(path.read_text())['failed_run'] and 'model' not in json.loads(path.read_text())
    r = install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, records=records)
    assert r['release'] == 'fw231-comp2-fast19-m077'


@pytest.mark.parametrize('fields', [
    dict(release=None, model=None, variant=None),                  # names nothing
    dict(release='some-other-build', model=None, variant=None),    # a name that is none of ours
    dict(release=['fw231'], model='M077', variant='debug'),        # damaged
])
def test_recover_takes_the_default_image_when_the_receipt_names_no_model_or_variant(sim_bus, records, fields):
    s = stock_servo(version=52)
    left_in_loader(sim_bus, records, s, lambda wire: install.from_stock(wire, records=records), **fields)
    r = install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, records=records)
    assert r['release'] == images.DEFAULT_RELEASE


def test_recover_survives_a_failed_run_link_that_goes_nowhere_or_in_circles(sim_bus, records):
    s = stock_servo(version=52)
    path = left_in_loader(sim_bus, records, s, lambda wire: install.from_stock(wire, records=records),
                          release='fw231-comp2-fast18-log', model=None, variant=None)
    own = path.relative_to(records).as_posix()
    for link in ('_runs/gone/receipt.json', own, 7):
        receipt = json.loads(path.read_text())
        path.write_text(json.dumps(dict(receipt, failed_run=link)))
        s.reset('loader')
        s.pending_banner = False
        r = install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, receipt=path, loader_fresh=True, records=records)
        assert r['release'] == 'fw231-comp2-fast19-log', link


def test_recover_keeps_a_release_that_is_still_bundled(sim_bus, records):
    """The failed run's own release wins while it is bundled, whatever the other fields say (unchanged)."""
    s = stock_servo(version=52)
    left_in_loader(sim_bus, records, s, lambda wire: install.from_stock(wire, variant='logging', records=records),
                   variant='performance')
    r = install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, records=records)
    assert r['release'] == 'fw231-comp2-fast19-log'


def test_an_explicit_release_still_overrides_the_failed_run(sim_bus, records):
    s = stock_servo(version=52)
    left_in_loader(sim_bus, records, s, lambda wire: install.from_stock(wire, variant='logging', records=records),
                   release='fw231-comp2-fast18-log')
    r = install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, release='fw231-comp2-fast19', records=records)
    assert r['release'] == 'fw231-comp2-fast19'


@pytest.mark.parametrize('model, flag', [(1190, ' --beta'), (1200, '')])
def test_the_next_step_after_a_recover_names_beta_for_an_m077(sim_bus, records, model, flag):
    """After the launch the way on is `update`, which refuses an XL330-M077 without --beta: the printed command has it,
    and so has the one in the no-reply message."""
    s = stock_servo(model=model, version=52)
    left_in_loader(sim_bus, records, s, lambda wire: install.from_stock(wire, allow_beta=True, records=records))
    tamper_after_launch(s, lambda v: v.flash.__setitem__(0x9000, v.flash[0x9000] ^ 1))
    with pytest.raises(InstallError) as e:
        install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, records=records)
    assert e.value.step == 'verify' and e.value.recovery == 'openxl330 update --port SIM --id 1' + flag
    assert str(e.value).endswith('run: ' + e.value.recovery)

    other = stock_servo(3, model=model, version=52, seed=3)        # recovered under the wrong ID: no reply there
    left_in_loader(sim_bus, records, other, lambda wire: install.from_stock(
        wire, stock_id=3, allow_beta=True, records=records), servo_id=5)
    with pytest.raises(InstallError) as e:
        install.recover(sim_bus([other], LOADER_BAUD)[0], servo_id=5, records=records)
    assert f'"openxl330 update --port SIM --id <that ID>{flag}"' in str(e.value)


@pytest.mark.parametrize('recovering', [False, True], ids=['update', 'recover'])
def test_a_silent_m077_with_a_set_id_gets_the_beta_command_too(sim_bus, records, recovering):
    """A servo whose ID came from set-id is looked for at two IDs after the launch: that no-reply message names --beta
    for an XL330-M077 as well, from a failed update and from the recover that follows one."""
    s = m077_stock()
    install.from_stock(sim_bus([s], LOADER_BAUD)[0], allow_beta=True, records=records)
    install.set_id(sim_bus([s])[0], servo_id=1, new_id=6, records=records)

    def update(wire):
        return install.update(wire, servo_id=6, allow_beta=True, records=records)
    if recovering:
        left_in_loader(sim_bus, records, s, update)
    tamper_after_launch(s, lambda v: setattr(v, 'on_frame', lambda f, clock: None))
    with pytest.raises(InstallError) as e:
        if recovering:
            install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, records=records)
        else:
            update(sim_bus([s])[0])
    assert 'no reply at ID 1 or 6 after the launch' in str(e.value)
    assert '"openxl330 update --port SIM --id <that ID> --beta"' in str(e.value)


def waiting_in_loader(model=1190):
    """A servo of `model` that was power-cycled into the loader (it waits for the prompt) and has no records here."""
    s = stock_servo(model=model, version=52)
    s.reset('loader')
    s.pending_banner = False
    return s


def test_recover_without_a_record_on_an_m077_then_the_printed_update_finishes_it(capsys, monkeypatch):
    """Without a record of the failed run, recover installs the XL330-M288 image, also on an XL330-M077, and then
    refuses the result. The command it prints must work as it stands: `update` refuses an XL330-M077 without --beta."""
    from openxl330.cli import main
    from test_cli import use_sim
    s = waiting_in_loader()
    use_sim(monkeypatch, s, baud=LOADER_BAUD)
    assert main(['--sim', '1', 'recover', '--id', '1', '--loader-fresh']) == 1
    err = capsys.readouterr().err
    assert 'answers as model 1190' in err and s.mode == 'app'
    command = re.search(r'run: (openxl330 update .*)$', err, re.M)[1]
    assert command == 'openxl330 update --port SIM --id 1 --beta'
    use_sim(monkeypatch, s)
    assert main(['--sim', '1', '--json', *shlex.split(command.replace('--port SIM ', ''))[1:]]) == 0
    receipt = json.loads(capsys.readouterr().out)
    assert receipt['completed'] and receipt['release'] == 'fw231-comp2-fast19-m077'
    assert Bus(SimPort([s]), calibration=Calibration(), check_adapter=False).servo(1).info.beta


@pytest.mark.parametrize('model, image, flag', [(1190, 'fw231-comp2-fast19', ' --beta'),
                                                (1200, 'fw231-comp2-fast19-m077', '')])
def test_the_printed_update_follows_the_servo_not_the_image(sim_bus, records, model, image, flag):
    """The servo got the other model's image. Once it has answered a ping, its own model decides about --beta."""
    s = waiting_in_loader(model)
    with pytest.raises(InstallError) as e:
        install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, release=image, loader_fresh=True, records=records)
    assert e.value.step == 'verify' and e.value.recovery == 'openxl330 update --port SIM --id 1' + flag


def test_a_servo_that_answered_once_keeps_its_model_in_the_no_reply_message(sim_bus, records):
    """A servo with a set-id ID is pinged twice after the launch. It answers the first ping as an XL330-M077 (with the
    XL330-M288 image on it) and then falls silent: the no-reply message still names --beta."""
    s = m077_stock()
    install.from_stock(sim_bus([s], LOADER_BAUD)[0], allow_beta=True, records=records)
    install.set_id(sim_bus([s])[0], servo_id=1, new_id=6, records=records)
    left_in_loader(sim_bus, records, s, lambda wire: install.update(wire, servo_id=6, allow_beta=True, records=records))

    def answer_once(servo):
        real = servo.on_frame

        def first(f, clock):
            reply = real(f, clock)
            if reply is not None:
                servo.on_frame = lambda f, clock: None
            return reply
        servo.on_frame = first
    tamper_after_launch(s, answer_once)
    with pytest.raises(InstallError) as e:
        install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, release='fw231-comp2-fast19', records=records)
    assert 'no reply from ID' in str(e.value)
    assert '"openxl330 update --port SIM --id <that ID> --beta"' in str(e.value)


def app_bus(model, number, variant, abi):
    """A bus with one servo of `model` at ID 4 whose firmware reports release `number`, `variant` and `abi`."""
    eeprom = default_eeprom(4)
    eeprom[0:2] = struct.pack('<H', model)
    s = SimServo(4, mode='app', program=images.bundled(images.release_for(model)).packaged().raw, eeprom=eeprom,
                 release_id=dict(number=number, variant=variant, abi=abi, source_id=1))
    return Bus(SimPort([s]), calibration=Calibration(), check_adapter=False), s


def no_voltage_switch(bus, servo, sim):
    real = sim.write
    sim.write = lambda a, data, *rest: 4 if a == registers.VOLTAGE_PROTECTION else real(a, data, *rest)
    servo.voltage_protection = False


def no_target(bus, servo, sim):
    from openxl330.servo import targets_rejected
    raise targets_rejected(bus, [4], {4: servo.info})


def compat_release(bus, servo, sim):
    from openxl330.compat.dynamixel_table import check_release
    check_release(bus, 4, servo.info)


# the call -> the feature it needs (None: the release alone decides), what follows the command, and the call itself
PRINTING = {
    'last_reset': ('last_reset', '', lambda bus, servo, sim: servo.last_reset()),
    'baud_settings': ('saved_baud', ' --variant performance', lambda bus, servo, sim: servo.baud_settings()),
    'save_baud': ('saved_baud', ' --variant performance', lambda bus, servo, sim: servo.save_baud()),
    'set_baud': (None, '', lambda bus, servo, sim: bus.set_baud(4_000_000)),
    'driver_status': ('driver_options', '', lambda bus, servo, sim: servo.driver_status()),
    'settings_log': ('set_id', ' --variant performance', lambda bus, servo, sim: servo.settings_log()),
    'set_id': ('set_id', ' --variant performance', lambda bus, servo, sim: servo.set_id(5)),
    'set_torque': ('torque_command', '', lambda bus, servo, sim: servo.set_torque(0.0)),
    'voltage_protection': (None, '', no_voltage_switch),
    'a new target': ('release_id', '', no_target),
    'daq': ('daq', ' --variant logging', lambda bus, servo, sim: servo.daq()),
    'compat': (None, '', compat_release),
}


@pytest.mark.parametrize('model, variant, flag', [(1190, 'comp-m077', ' --beta'), (1200, 'comp', '')])
@pytest.mark.parametrize('call', PRINTING)
def test_every_refusal_that_prints_the_update_command_names_beta_for_an_m077(model, variant, flag, call):
    """On a release 17 servo, with the feature the call needs taken away (a servo before release 17 answers a ping as
    an XL330-M288 whatever it is, so an XL330-M077 is known from release 17 on)."""
    feature, tail, action = PRINTING[call]
    bus, sim = app_bus(model, 17, variant, 5)
    servo = bus.servo(4)
    servo._info = dataclasses.replace(servo.info, features=servo.info.features - {feature})
    with pytest.raises((NotSupported, Rejected)) as e:
        action(bus, servo, sim)
    assert f'`openxl330 update --port SIM --id 4{flag}{tail}`' in str(e.value)


@pytest.mark.parametrize('model, variant, flag', [(1190, 'comp-m077', ' --beta'), (1200, 'comp', '')])
def test_the_update_command_names_beta_for_every_m077_that_is_refused(sim_bus, model, variant, flag):
    """The refusals of a servo that openxl330 may not drive: a register map out of range and the other model's image;
    set-id below the API (its preflight), and an install over a servo that already runs openxl330."""
    command = 'openxl330 update --port SIM --id 4' + flag
    for number, abi in ((17, 1), (30, 9)):                           # a register map too old, and one too new to know
        bus, _ = app_bus(model, number, variant, abi)
        with pytest.raises(UnsupportedServo, match=f'`{command}`'):
            bus.servo(4)
    bus, _ = app_bus(model, 19, 'comp' if model == 1190 else 'comp-m077', 7)     # the other model's image
    with pytest.raises(UnsupportedServo, match=f'`{command}`'):
        bus.servo(4)
    bus, _ = app_bus(model, 17, variant, 4)                                      # no ID log before ABI 5
    with pytest.raises(NotSupported, match=f'`{command} --variant performance`'):
        install.set_id(bus.wire, servo_id=4, new_id=5)
    bus, _ = app_bus(model, 19, variant, 7)
    with pytest.raises(InstallError) as e:
        install.from_stock(bus.wire, stock_id=4, stock_baud=1_000_000, allow_beta=True)
    assert f'`{command}`' in str(e.value)


# a command that needs the settings log, which only the performance images have
NEEDS_THE_LOG = {
    'save-baud': ['save-baud', '--baud', '1000000', '--ids', '4'],
    'set-baud --save': ['set-baud', '--to', '1000000', '--save'],
    'set-id': ['set-id', '--id', '4', '--new-id', '5', '--yes'],
}


@pytest.mark.parametrize('model', [1200, 1190])
@pytest.mark.parametrize('name', NEEDS_THE_LOG)
def test_the_update_printed_on_a_logging_servo_brings_the_feature(capsys, monkeypatch, model, name):
    """`update` keeps the variant a servo runs, so the command printed on a logging servo must ask for the performance
    image: it is run as printed, and the refused command then works."""
    from openxl330.cli import main
    from test_cli import use_sim
    eeprom = default_eeprom(4)
    eeprom[0:2] = struct.pack('<H', model)
    logging_image = images.bundled(images.release_for(model, 'logging')).packaged().raw
    s = SimServo(4, mode='app', program=logging_image, eeprom=eeprom)
    use_sim(monkeypatch, s)
    assert main(['--sim', '1', *NEEDS_THE_LOG[name]]) == 1
    command = re.search(r'`(openxl330 update [^`]*)`', capsys.readouterr().err)[1]
    use_sim(monkeypatch, s)
    assert main(['--sim', '1', *shlex.split(command.replace('--port SIM ', ''))[1:]]) == 0
    use_sim(monkeypatch, s)
    assert main(['--sim', '1', *NEEDS_THE_LOG[name]]) == 0, capsys.readouterr().err


@pytest.mark.parametrize('model, variant, flag', [(1190, 'comp-m077', ' --beta'), (1200, 'comp', '')])
def test_cli_status_offers_the_update_with_beta_for_an_m077(capsys, monkeypatch, model, variant, flag):
    from openxl330.cli import main
    from test_cli import use_sim
    use_sim(monkeypatch, app_bus(model, 18, variant, 6)[1])
    assert main(['--sim', '1', 'status', '--ids', '4']) == 0
    assert capsys.readouterr().out.splitlines()[-1] == \
        'ID 4 update available: openxl330 update --port SIM --id 4' + flag


def test_no_call_forgets_to_say_whether_the_servo_is_a_beta_model():
    """Every `openxl330 update` command in the package comes from install.update_command, and every call of it passes
    `beta`. So a new message cannot leave --beta out unnoticed."""
    calls, literal = [], []
    for path in sorted(Path(openxl330.__file__).parent.rglob('*.py')):
        tree = ast.parse(path.read_text(encoding='utf-8'))
        for node in ast.walk(tree):
            if isinstance(node, ast.Call) and 'update_command' in (getattr(node.func, 'id', ''),
                                                                   getattr(node.func, 'attr', '')):
                calls.append((path.name, node.lineno, {k.arg for k in node.keywords}))
            if isinstance(node, ast.JoinedStr) and 'openxl330 update --' in ast.unparse(node):
                literal.append(path.name)
    assert calls and not [c for c in calls if 'beta' not in c[2]]
    assert literal == ['install.py']                                             # update_command itself


def test_recover_takes_the_image_named_on_the_command_line(capsys, monkeypatch):
    """An XL330-M077 without a record of its failed run: the first recover gets its image with --release."""
    from openxl330.cli import main
    from test_cli import use_sim
    s = waiting_in_loader()
    use_sim(monkeypatch, s, baud=LOADER_BAUD)
    assert main(['--sim', '1', '--json', 'recover', '--id', '1', '--loader-fresh', '--release',
                 'fw231-comp2-fast19-m077']) == 0
    assert json.loads(capsys.readouterr().out)['release'] == 'fw231-comp2-fast19-m077'
    assert Bus(SimPort([s]), calibration=Calibration(), check_adapter=False).servo(1).info.supported


def test_the_next_recover_keeps_the_image_named_on_the_command_line(sim_bus, records):
    """The recover command that a failed recover prints has no --release: the failed run's record holds the name."""
    s = waiting_in_loader()
    with pytest.raises(InstallError) as e:                               # no prompt yet, so nothing answers
        install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, release='fw231-comp2-fast19-m077', records=records)
    assert '`openxl330 recover --port SIM --id 1 --loader-fresh`' in str(e.value)
    r = install.recover(sim_bus([s], LOADER_BAUD)[0], servo_id=1, loader_fresh=True, records=records)
    assert r['release'] == 'fw231-comp2-fast19-m077'


@pytest.mark.parametrize('linked', [False, True], ids=['the failed run', 'the run it recovered'])
def test_recover_names_the_receipt_of_an_unknown_model(sim_bus, records, linked):
    """A hand-edited or damaged receipt names a model without an image: nothing is sent, and the message says which
    receipt it is and that --release chooses the image. With a release named, the receipt's model does not matter."""
    s = stock_servo(version=52)
    path = left_in_loader(sim_bus, records, s, lambda wire: install.from_stock(wire, records=records),
                          release='fw231-comp2-fast18', model=1060)
    if linked:
        newer = records / '_runs' / '99991231T000000.000000Z-recover-id1' / 'receipt.json'
        newer.parent.mkdir()
        newer.write_text(json.dumps(dict(servo_id=1, in_loader=True, release='fw231-comp2-fast18',
                                         failed_run=path.relative_to(records).as_posix())))
    runs = sorted((records / '_runs').iterdir())
    wire, port = sim_bus([s], LOADER_BAUD)
    with pytest.raises(InstallError) as e:
        install.recover(wire, servo_id=1, records=records)
    text = str(e.value)
    assert e.value.step == 'receipt' and e.value.recovery is None
    assert str(path) in text and 'model 1060' in text and 'Nothing was sent' in text and '--release' in text
    assert port.tx_log == [] and sorted((records / '_runs').iterdir()) == runs
    r = install.recover(wire, servo_id=1, release='fw231-comp2-fast19', records=records)
    assert r['release'] == 'fw231-comp2-fast19' and s.mode == 'app'


def test_cli_install_variant_logging(capsys, monkeypatch):
    from openxl330.cli import main
    from test_cli import use_sim
    use_sim(monkeypatch, stock_servo(version=52))
    assert main(['--sim', '1', 'install', '--stock-id', '1', '--variant', 'logging', '--json']) == 0
    assert json.loads(capsys.readouterr().out)['release'] == 'fw231-comp2-fast19-log'
