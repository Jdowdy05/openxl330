"""One servo running openxl330 firmware (FW231), in SI units: Servo, and the State and Status it reports.

A Servo comes from Bus.servo(id). Units: radians, rad/s, N*m, N*m/rad, N*m*s/rad, seconds, volts, amps, degrees C;
degrees only through units="deg". Positions go through the Bus's calibration (zero and direction per servo; by default
0 rad = encoder count 2048, the horn's centre mark, continuous over many turns). The
firmware turns the torque OFF on a protection trip, a fault or an expired command lease (lease()).

The helpers below are shared with Group (group.py).
"""
from __future__ import annotations

import json
import math
import numbers
import struct
from dataclasses import dataclass, field

from . import models
from .errors import BusUncertain, CalibrationError, Error, Faulted, InvalidArgument, NoReply, NotEnabled, NotSupported, Refused, Rejected
from .registers import (GAIN_Q, TORQUE_Q,
                        VOLTAGE_PROTECTION, warning_names, BAUD, BUSDIAG, CLEAR_FAULTS, COMP, DUTY, DUTY_FULL,
                        FAULT_NAMES, GAINS, HEARTBEAT,
                        LAST_RESET, LEASE, LED, MAX_TARGET_COUNTS, MIN_TARGET_COUNTS,
                        FW231_MARKER, MARKER, MAX_REFERENCE_TICKS, MOTION, PD_CONFIG, PD_CONFIG_READ, POSITION,
                        REPLY_TIMING, SNAPSHOT, STATUS, STATUS_ARM, STATUS_CONTROL, TARGET, TICK_HZ, TORQUE, COUNTS_PER_REV,
                        TORQUE_ENABLE, TORQUE_RAW, TORQUE_RELEASE, decode_busdiag, decode_control_status, decode_drive,
                        decode_lease, decode_motion, decode_reply_timing, decode_reset, decode_status, encode_gains,
                        encode_lease, encode_target, encode_torque, pd_config, PROTECT, PROTECT_READ,
                        decode_comp, decode_pd_config, decode_protections, encode_comp, encode_protections,
                        DAQ_COLUMNS, DAQ_COUNTERS, DAQ_DECIMATION, DAQ_DRAIN, DAQ_READS, DAQ_RECORD_BYTES,
                        DAQ_RING_RECORDS, decode_daq_counters, decode_daq_record, SET_ID, SETTINGS, SETTINGS_READ,
                        SET_ID_QUIET_S, SET_ID_REPLY_S, decode_baud_settings, decode_id_log, encode_save_baud,
                        DEVBLOCK, RESCUE_WINDOW_S, parse_devcfg, rate_text, DRIVER_STATUS, DRIVER_OPTIONS,
                        decode_driver_status, encode_driver_options)
from .wire import APP_BAUD

PROFILES = {'quintic': 0, 'linear': 1}
UNITS = ('rad', 'deg')
RETRIES, RETRY_GAP = 20, 0.005          # ARM and PD-config writes: error 7 = a control tick was due (retry)
DUTY_PD = -2 ** 31                      # write 260: back to the PD controller
LEASE_MAX_S = 60.0


@dataclass(frozen=True)
class State:
    """Read 1088 (the motion block), calibrated and direction-signed: position rad, velocity rad/s, torque_motor and
    torque_out N*m (estimates: see registers.decode_motion for when torque_out can be trusted), current A (|I| with
    the sign of the duty), duty -1..1. raw: the decoded block in firmware units (counts, mA, pwm)."""
    id: int
    position: float
    velocity: float
    torque_motor: float
    torque_out: float
    current: float
    duty: float
    raw: dict = field(default_factory=dict, repr=False, hash=False)


@dataclass(frozen=True)
class Status:
    """Read 64/68 (the status block): enabled (ARMed), ready, faults by name (registers.FAULT_NAMES) and as bits,
    supply voltage V, temperature degrees C, calibrated position rad, worst control-tick time us; warnings by name
    (registers.warning_names: 'supply_high' above 7.0 V, 'voltage_protection_off'; never latched). raw: the decoded
    block."""
    id: int
    enabled: bool
    ready: bool
    faults: list = field(hash=False)
    fault_bits: int
    voltage: float
    temperature: float
    position: float
    worst_tick_us: int
    warnings: list = field(default_factory=list, hash=False)
    raw: dict = field(default_factory=dict, repr=False, hash=False)


@dataclass(frozen=True)
class Protections:
    """Read 848 (Servo.protections): the I2t RMS current limit in A (None = off; default 1.0), the temperature limit
    in degrees C (default 65), the upper supply-voltage limit in V (default 8.0 from release 17, 7.0 before; the 3.5 V
    lower limit is fixed) and the live I2t RMS current estimate in A. The limits are RAM: every boot restores the
    defaults."""
    current_a: float | None
    temperature_c: int
    voltage_max_v: float
    current_rms_a: float


@dataclass(frozen=True)
class DriverStatus:
    """Read 1156 (Servo.driver_status, release 19+): the two RAM driver options (both off after every boot) and the
    counters since the last write of them. checked: control ticks checked with the driver gate high (counts only
    while the servo is enabled and fault_check is on); lows: PA12 low samples among them; run: the current run of
    consecutive lows; run_max: the longest run. 51 in a row (25.5 ms) latch the fault 'driver'. A real driver cut-out
    has not been seen on hardware."""
    brake: bool
    fault_check: bool
    checked: int
    lows: int
    run: int
    run_max: int


# (field, scale, firmware bound on the word, SI text) for the six scaled coefficients of 324, in word order 0..5
_COMP_SCALED = (('friction', 2 ** 23, 1677722, '0..0.2 N*m'), ('friction_load', 2 ** 16, 65536, '0..1'),
                ('damping', 2 ** 15, 3277, '0..0.1 N*m*s/rad'), ('inertia_ff', 2 ** 23, 167772, '0..0.02 kg*m^2'),
                ('friction_speed', 2 ** 16, 327680, '0..5 rad/s'), ('boost', 2 ** 23, 5033165, '0..0.6 N*m'))
_COMP_JFB_MAX = 83886                    # inertia_fb <= 1e-2 kg*m^2 (Q23)
_COMP_VEPS_MIN = 655                     # friction_speed >= 0.01 rad/s when friction or friction_load is used


@dataclass(frozen=True)
class Compensation:
    """The gear-train compensation (register 324), in SI. The firmware adds it to the PD's (or set_torque's) output
    torque every control tick:
      friction        N*m, Coulomb friction, signed by the velocity and blended in over friction_speed rad/s
      friction_load   extra friction per N*m of load torque (dimensionless)
      damping         N*m*s/rad, viscous and back-EMF loss
      inertia_ff      kg*m^2, times the reference acceleration of a move
      friction_speed  rad/s, the velocity over which friction turns on (>= 0.01 when friction or friction_load is used)
      boost / boost_s N*m for boost_s seconds (<= 0.02, 2 kHz ticks) after a direction change
      inertia_fb      kg*m^2, rotor-inertia cancellation times the estimated acceleration
      accel_filter_shift 0..7, low-pass on that acceleration (2^-shift per tick); fast_accel: take it from the
                      fixed fast tracker
    torque: the compensation torque added at the last control tick, N*m (read only: not part of the settings, ignored
    by set_compensation and by ==). The comp images load Model.comp_default at every boot
    (Servo.default_compensation); Compensation.off() is all zero."""
    friction: float = 0.0
    friction_load: float = 0.0
    damping: float = 0.0
    inertia_ff: float = 0.0
    friction_speed: float = 0.0
    boost: float = 0.0
    boost_s: float = 0.0
    inertia_fb: float = 0.0
    accel_filter_shift: int = 0
    fast_accel: bool = False
    torque: float = field(default=0.0, compare=False)

    @classmethod
    def off(cls) -> Compensation:
        """No compensation: every word zero (what configure() and pd_config() count as off)."""
        return cls()

    @classmethod
    def from_words(cls, words, torque_q24=0) -> Compensation:
        """From the nine 324 words (registers.decode_comp, Model.comp_default)."""
        w = tuple(words)
        scaled = {name: w[k] / scale for k, (name, scale, _, _) in enumerate(_COMP_SCALED)}
        return cls(**scaled, boost_s=w[6] / TICK_HZ, inertia_fb=w[7] / TORQUE_Q, accel_filter_shift=w[8] & 0xFF,
                   fast_accel=bool(w[8] >> 8 & 1), torque=torque_q24 / TORQUE_Q)

    def words(self) -> tuple:
        """The nine 324 words, checked against the firmware's bounds (InvalidArgument names the field)."""
        out = []
        for name, scale, top, text in _COMP_SCALED:
            q = round(real(getattr(self, name), name) * scale)
            if not 0 <= q <= top:
                raise InvalidArgument(f'compensation {name} {getattr(self, name)!r} is out of range: use {text}')
            out.append(q)
        ticks = round(real(self.boost_s, 'boost_s') * TICK_HZ)
        if not 0 <= ticks <= 40:
            raise InvalidArgument(f'compensation boost_s {self.boost_s!r} is out of range: use 0..0.02 s')
        jfb = round(real(self.inertia_fb, 'inertia_fb') * TORQUE_Q)
        if not 0 <= jfb <= _COMP_JFB_MAX:
            raise InvalidArgument(f'compensation inertia_fb {self.inertia_fb!r} is out of range: use 0..0.01 kg*m^2')
        shift = self.accel_filter_shift
        if isinstance(shift, bool) or not isinstance(shift, numbers.Integral) or not 0 <= shift <= 7:
            raise InvalidArgument(f'compensation accel_filter_shift {shift!r}: use an integer 0..7')
        if type(self.fast_accel) is not bool:
            raise InvalidArgument(f'compensation fast_accel must be True or False, not {self.fast_accel!r}')
        if (out[0] or out[1]) and out[4] < _COMP_VEPS_MIN:
            raise InvalidArgument('compensation friction_speed must be at least 0.01 rad/s when friction or '
                                  'friction_load is used')
        return (*out[:6], ticks, jfb, int(shift) | self.fast_accel << 8)

    @property
    def active(self) -> bool:
        """Whether it adds any torque: a non-zero friction, friction_load, damping, inertia_ff or inertia_fb, or a
        boost with a duration. The filter settings alone add nothing."""
        return bool(self.friction or self.friction_load or self.damping or self.inertia_ff or self.inertia_fb
                    or (self.boost and self.boost_s))


@dataclass(frozen=True)
class PDConfig:
    """Read 704 (Servo.pd_config) with 324: configured (a PD config was accepted since power-up; the firmware loses
    it at every boot), the live gains kp N*m/rad and kd N*m*s/rad (set_gains changes them), the torque constant
    N*m/V and the torque limit N*m that configure() wrote, compensation (the gear-train compensation is active,
    Compensation.active), and the config token and epoch. raw: the decoded 704 words."""
    configured: bool
    kp: float
    kd: float
    torque_constant: float
    torque_limit: float
    compensation: bool
    token: int
    epoch: int
    raw: dict = field(default_factory=dict, repr=False, compare=False)


@dataclass(frozen=True)
class DAQBatch:
    """Servo.daq_drain: the drained records as columns {name: list}, oldest first (registers.DAQ_COLUMNS):
      t                 s, the tick's microsecond clock / 1e6 (wraps every 4294.967296 s)
      position          rad, calibrated
      reference         rad, calibrated: the reference the PD tracks (the position while OFF or in duty/torque mode)
      reference_velocity, velocity   rad/s (velocity: the firmware's estimate)
      acceleration      rad/s^2, the firmware's estimate
      torque            N*m, the requested output torque after the configured limit
      duty_command, duty   -1..1, the planned and the applied duty
      flags             int, registers.decode_daq_record's bits (0x8000: a fault was latched)
    Signs follow the joint's calibrated direction. drops: records the full ring could not take since the last ARM
    (or boot; a decimation write keeps the count); queued: records still in the ring after this drain (None for both
    with counters=False)."""
    columns: dict
    drops: int | None
    queued: int | None

    def __len__(self):
        return len(self.columns['t'])


def daq_columns(calibration, servo_id, records) -> dict:
    sign = calibration.sign(servo_id)
    cols = {k: [] for k in DAQ_COLUMNS}
    for r in records:
        cols['t'].append(r['t_us'] / 1e6)
        cols['position'].append(calibration.to_rad(servo_id, r['counts']))
        cols['reference'].append(calibration.to_rad(servo_id, r['qd_q16'] * COUNTS_PER_REV / 411775))
        cols['reference_velocity'].append(sign * r['vd_q16'] / 65536)
        cols['velocity'].append(sign * r['v_hat_q16'] / 65536)
        cols['acceleration'].append(sign * r['a_hat_q4'] / 16)
        cols['torque'].append(sign * r['torque_q24'] / TORQUE_Q)
        cols['duty_command'].append(sign * r['command'] / DUTY_FULL)
        cols['duty'].append(sign * r['actual'] / DUTY_FULL)
        cols['flags'].append(r['flags'])
    return cols


def to_pd_config(config_raw, comp_raw) -> PDConfig:
    w = decode_pd_config(config_raw)
    return PDConfig(bool(w['configured']), w['kp_q16'] / GAIN_Q, w['kd_q16'] / GAIN_Q, w['gain_q24'] / TORQUE_Q,
                    w['torque_limit_q24'] / TORQUE_Q, to_compensation(comp_raw).active, w['token'], w['epoch'], w)


def to_compensation(raw) -> Compensation:
    return Compensation.from_words(*decode_comp(raw))


def to_protections(raw) -> Protections:
    p = decode_protections(raw)
    return Protections(p['current_ma'] / 1000 if p['current_ma'] else None, p['temperature_c'], p['vmax_dv'] / 10,
                       p['rms_ma'] / 1000)


KEEP = object()                          # set_protections: leave this setting as it is


def protection_words(current_a=KEEP, temperature_c=KEEP, voltage_max_v=KEEP):
    """Check set_protections' arguments (before anything is sent): {'current_ma'|'temperature_c'|'vmax_dv': int}
    for the settings given."""
    out = {}
    if current_a is not KEEP:
        a = 0.0 if current_a is None else real(current_a, 'current_a')
        if not 0 <= a <= 100:
            raise InvalidArgument(f'current_a {current_a!r}: use 0 < A <= 100, or None to switch the current '
                                  f'protection off')
        out['current_ma'] = round(a * 1000)
    if temperature_c is not KEEP:
        t = real(temperature_c, 'temperature_c')
        if not (t.is_integer() and 20 <= t <= 100):
            raise InvalidArgument(f'temperature_c {temperature_c!r}: use a whole number of degrees C, 20..100')
        out['temperature_c'] = int(t)
    if voltage_max_v is not KEEP:
        dv = round(real(voltage_max_v, 'voltage_max_v') * 10)
        if not 50 <= dv <= 80:
            raise InvalidArgument(f'voltage_max_v {voltage_max_v!r}: use 5.0..8.0 V (0.1 V steps; 7.0 V at most '
                                  f'before release 17)')
        out['vmax_dv'] = dv
    return out


def write_protections(wire, servo_id, changes):
    """Read 848, apply `changes` (protection_words) and write 848/12. The caller checked that the servo is OFF."""
    p = decode_protections(wire.read(servo_id, *PROTECT_READ))
    p.update(changes)
    try:
        wire.write(servo_id, PROTECT, encode_protections(p['current_ma'], p['temperature_c'], p['vmax_dv']))
    except Rejected as e:
        if e.error == 4:
            raise InvalidArgument(f'ID {servo_id} rejected the protection settings {changes}: its image accepts at '
                                  f'most 7.0 V (releases before 17)') from None
        raise


def check_compensation(comp):
    if not isinstance(comp, Compensation):
        raise InvalidArgument(f'set_compensation needs a Compensation (Compensation.off() for none, '
                              f'default_compensation() for the power-up table), not {comp!r}')
    return encode_comp(comp.words())


# ---------------------------------------------------------------------------------------------- conversions
def fault_names(bits: int) -> list:
    """Names of the fault bits (registers.FAULT_NAMES); an unknown bit is 'bit N'."""
    if bits == 0:
        return []
    names = [name for bit, name in sorted(FAULT_NAMES.items()) if bits & bit]
    unknown = bits & ~sum(FAULT_NAMES)
    return names + [f'bit {b}' for b in range(32) if unknown >> b & 1]


def to_state(calibration, servo_id, raw) -> State:
    m = decode_motion(raw)
    sign = calibration.sign(servo_id)
    return State(id=servo_id, position=calibration.to_rad(servo_id, m['position_counts']),
                 velocity=sign * m['velocity_rad_s'], torque_motor=sign * m['tau_motor_nm'],
                 torque_out=sign * m['tau_out_nm'], current=sign * m['current_ma'] / 1000.0, duty=sign * m['duty'],
                 raw=m)


def to_status(calibration, servo_id, raw) -> Status:
    d = decode_status(raw)
    return Status(id=servo_id, enabled=bool(d['enabled']), ready=bool(d['ready']), faults=fault_names(d['faults']),
                  fault_bits=d['faults'], voltage=d['voltage_mV'] / 1000.0, temperature=float(d['temperature']),
                  position=calibration.to_rad(servo_id, d['position_counts']), worst_tick_us=d['worst_tick_us'],
                  warnings=warning_names(d['warnings']), raw=d)


# ---------------------------------------------------------------------------------------------- argument checks
def real(value, what) -> float:
    """A finite real number (bool refused), as float."""
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise InvalidArgument(f'{what} must be a number, not {value!r}')
    try:
        value = float(value)
    except OverflowError:
        raise InvalidArgument(f'{what} is too large to represent') from None
    if not math.isfinite(value):
        raise InvalidArgument(f'{what} must be a finite number, not {value!r}')
    return value


def check_gains(kp, kd):
    """Gains within the firmware's PD bounds: 0 <= kp <= 100 N*m/rad, 0 <= kd <= 4 N*m*s/rad."""
    kp, kd = real(kp, 'kp'), real(kd, 'kd')
    if not 0 <= kp <= 100:
        raise InvalidArgument(f'kp {kp!r} N*m/rad is out of range: use 0 <= kp <= 100')
    if not 0 <= kd <= 4:
        raise InvalidArgument(f'kd {kd!r} N*m*s/rad is out of range: use 0 <= kd <= 4')
    return kp, kd


def check_config_gains(kp, kd):
    """configure(): each gain may be None (the image's default)."""
    if kp is not None:
        check_gains(kp, 1.0)
    if kd is not None:
        check_gains(1.0, kd)


def check_move(duration, profile, units):
    """(duration ticks at 2 kHz, profile code). duration 0 = a step (1 tick)."""
    duration = real(duration, 'duration')
    if duration < 0:
        raise InvalidArgument(f'duration {duration!r} s: use 0 (a step) or more seconds')
    if duration * TICK_HZ > MAX_REFERENCE_TICKS:
        raise InvalidArgument(f'duration {duration!r} s is too long: use at most {MAX_REFERENCE_TICKS / TICK_HZ} s')
    ticks = max(1, round(duration * TICK_HZ))
    if not isinstance(profile, str) or profile not in PROFILES:
        raise InvalidArgument(f"profile {profile!r}: use 'quintic' or 'linear'")
    check_units(units)
    # A step uses the one-tick quintic encoding. The firmware's linear planner requires at least two ticks.
    return ticks, PROFILES[profile] if ticks > 1 else PROFILES['quintic']


def check_units(units):
    if units not in UNITS:
        raise InvalidArgument(f"units {units!r}: use 'rad' or 'deg'")


def to_counts(calibration, servo_id, position, units) -> int:
    value = real(position, 'position')
    radians = math.radians(value) if units == 'deg' else value
    try:
        counts = calibration.to_counts(servo_id, radians)
    except OverflowError:
        counts = None
    if counts is None or not MIN_TARGET_COUNTS <= counts <= MAX_TARGET_COUNTS:
        raise InvalidArgument(f'position {position!r} {units} for ID {servo_id} is outside the firmware reference '
                              f'range ({MIN_TARGET_COUNTS} to {MAX_TARGET_COUNTS} raw encoder counts after calibration)')
    return counts


def lease_ms(timeout) -> int:
    timeout = real(timeout, 'lease timeout')
    if not 0 <= timeout <= LEASE_MAX_S:
        raise InvalidArgument(f'lease timeout {timeout!r} s: use 0 (no lease) up to {LEASE_MAX_S:.0f} s')
    return max(1, round(timeout * 1000)) if timeout > 0 else 0


def check_zero(zero):
    """calibrate(zero=...): None (keep), 'here' (the current position) or an encoder count (int)."""
    if zero is None or zero == 'here':
        return zero
    if isinstance(zero, bool) or not isinstance(zero, int) or not -2 ** 31 <= zero < 2 ** 31:
        raise InvalidArgument(f"zero {zero!r}: use 'here' (the current position), an encoder count (int) or None")
    return zero


def check_direction(direction):
    if direction is not None and (isinstance(direction, bool) or not isinstance(direction, int)
                                  or direction not in (1, -1)):
        raise InvalidArgument(f'direction {direction!r}: use 1 or -1 (or None to keep it)')
    return direction


def led_byte(on):
    if on not in (True, False) or not isinstance(on, (bool, int)):
        raise InvalidArgument(f'led {on!r}: use True (on) or False (off)')
    return b'\x01' if on else b'\x00'


def next_startup_baud(wire, servo_id, features) -> int:
    """The rate a release 18+ servo runs at after its next reset: its saved rate, else its device block's, else 1 Mbaud
    (read 1148 reports the rate THIS power cycle started at; a later save or clear does not change that)."""
    if 'saved_baud' in features:
        saved = decode_baud_settings(wire.read(servo_id, *SETTINGS_READ))['saved']
        if saved is not None:
            return saved
    block = parse_devcfg(wire.read(servo_id, *DEVBLOCK), all_rates='seven_rates' in features)
    return block['boot_baud'] if block['state'] in ('default', 'override') else APP_BAUD


REBOOT_RETURN_S = RESCUE_WINDOW_S + 1.0   # after the reboot drain: the window, plus a slow start-up


def ids_text(ids):
    return ('ID ' if len(ids) == 1 else 'IDs ') + ', '.join(str(i) for i in ids)


def save_preflight(wire, infos, ids):
    """Before saving a start-up rate on `ids` (write 1148), with nothing written: NotSupported naming those without the
    settings log (performance images of release 18 and later have it), Refused naming those that are enabled or whose log page an
    option-byte write protection covers."""
    no_log = [i for i in ids if 'saved_baud' not in infos[i].features]
    if no_log:
        raise NotSupported(f'{ids_text(no_log)} cannot save a start-up rate (performance images of release 18 and later can; the '
                           f'logging images have no settings log): update with '
                           f'`{update_command_of(wire, infos[no_log[0]])} --variant performance`. Nothing was written')
    armed, protected = [], []
    for i in ids:
        if decode_control_status(wire.read(i, *STATUS_CONTROL))['enabled']:
            armed.append(i)
        log = decode_id_log(wire.read(i, *SET_ID))
        if log['log_writable'] is False:
            protected.append(f'ID {i} (WRP area {" and ".join(log["wrp_areas"])})')
    if armed:
        raise Refused(f'{ids_text(armed)} {"is" if len(armed) == 1 else "are"} enabled, and a start-up rate is saved '
                      f'only while OFF: call disable() first. Nothing was written')
    if protected:
        raise Refused(f'the settings-log page is write-protected on {", ".join(protected)}, so the start-up rate '
                      f'cannot be saved there. Nothing was written')


def save_rate(wire, servo_id, bps) -> dict:
    """Write 1148 (bps, or None to clear) and read it back: the decoded settings. Error when the read-back disagrees.
    The reply waits for the flash write (a page format takes 20-40 ms), then the bus stays quiet briefly."""
    try:
        wire.write(servo_id, SETTINGS, encode_save_baud(bps), timeout=SET_ID_REPLY_S)
    finally:
        wire.sleep(SET_ID_QUIET_S)
    got = decode_baud_settings(wire.read(servo_id, *SETTINGS_READ))
    if got['saved'] != bps:
        raise Error(f'ID {servo_id} accepted the save of {bps} baud but reports {got["saved"]} saved')
    return got


def require_torque_command(bus, ids, infos):
    """NotSupported naming the members whose firmware has no torque command (before release 16 / ABI 4)."""
    old = [i for i in ids if 'torque_command' not in infos[i].features]
    if old:
        raise NotSupported(f'{ids_text(old)} run{"s" if len(old) == 1 else ""} firmware without the torque command '
                           f'(release 16, ABI 4, adds it): `{update_command_of(bus.wire, infos[old[0]])}` installs '
                           f'the bundled release')


def check_torque(value, what='torque'):
    """A torque in N*m as a float, and its Q23 bytes (InvalidArgument outside -256..256)."""
    value = real(value, what)
    encode_torque(value)
    return value


def torque_refused(servo_id, error):
    """The Rejected for a torque command the servo answered with an error."""
    e = Rejected(servo_id, error)
    if error == 7:
        e.args = (f"ID {servo_id} refused the torque command (error 7): an expired 'hold' lease refuses motion until "
                  f'enable() re-arms the servo (lease_status() shows it)',)
    elif error == 4:
        e.args = (f'ID {servo_id} refused the torque command (error 4): it is not configured since boot, or a built-in '
                  f'trajectory runs; call configure() with torque OFF first',)
    return e


def drive_of(cal, servo_id, raw):
    """control_mode()'s dict from a read-640 snapshot, in the calibrated direction."""
    d, sign = decode_drive(raw), cal.sign(servo_id)
    return dict(mode=d['mode'], torque=sign * d['torque_nm'] + 0.0, duty=sign * d['duty'] + 0.0,   # no -0.0
                saturated=d['saturated'], limited=d['limited'])


def emergency_note(exc, sent):
    """Record an emergency OFF on a BusUncertain: emergency_off_ids, and a message that says what was sent."""
    exc.emergency_off_ids = list(sent)
    reason = str(exc).split(' The bus state is unknown', 1)[0].rstrip('.')
    exc.args = (f'{reason}. The bus state is unknown; torque OFF was then sent once, unconfirmed, to '
                f'{ids_text(sent) if sent else "no servo (nothing could be sent)"}. Support the joints and check '
                f'them on a new connection.',)


# ---------------------------------------------------------------------------------------------- shared operations
def voltage_switch(servo, on):
    """Read (on=None) or write register 1152; NotSupported (with the update command) on images without it."""
    if on is not None and type(on) is not bool:
        raise InvalidArgument(f'voltage_protection must be True or False, not {on!r}')
    wire = servo._wire
    try:
        if on is None:
            return wire.read(servo.id, VOLTAGE_PROTECTION, 1) == b'\x01'
        wire.write(servo.id, VOLTAGE_PROTECTION, b'\x01' if on else b'\x00')
    except Rejected:                                       # 1152 is allowed at any time: a refusal means no 1152
        raise NotSupported(f'ID {servo.id} runs {servo.info.release}, which has no upper-voltage protection switch '
                           f'(register 1152, the release 17 images have it): update it with '
                           f'`{update_command_of(wire, servo.info)}`') from None
    return on


def _write_was_sent(error):
    """Whether a failed set-id run had sent its 1144 write (its receipt says write_sent)."""
    path = getattr(error, 'receipt', None)
    if not path:
        return False
    try:
        with open(path, encoding='utf-8') as f:
            return bool(json.load(f).get('write_sent'))
    except (OSError, ValueError):
        return True                                       # unknown: assume the worst


def _retire(bus, old, new, why_old):
    """Every Servo / Group handle for `old` or `new` made before now refuses further use (Bus._moved)."""
    bus._invalidate_identities()
    generation = bus._identity_generation
    bus._moved[old] = (generation, why_old)
    bus._moved[new] = (generation, f'ID {new} now belongs to the servo that was ID {old} (set_id): get a new '
                                   f'handle with bus.servo({new})')


def change_id(servo, new_id, records=None):
    """Servo.set_id, also returning the run's receipt: (Servo for the new ID, receipt)."""
    return servo._change_id(new_id, records)


def configured(wire, servo_id) -> bool:
    """Read 704 word 2: the PD configuration was written since this power-up (the firmware loses it at every boot)."""
    return bool(struct.unpack_from('<3I', wire.read(servo_id, *PD_CONFIG_READ))[2])


def not_configured(servo_id) -> Refused:
    return Refused(f'ID {servo_id} is not configured since power-up: call configure() first (the firmware loses the PD '
                   f'configuration at every power-up and reboot)')


def check_arm_status(servo_id, status, *, require_ready=False):
    if status['enabled']:
        return
    if status['faults']:
        names = fault_names(status['faults'])
        error = Faulted(f'ID {servo_id} cannot be enabled: latched faults ({", ".join(names)}). Fix the cause, '
                        f'then call clear_faults() (it is OFF) and enable() again')
        error.servo_id, error.faults = servo_id, names
        raise error
    if not status['allowed']:
        raise Refused(f'ID {servo_id} firmware does not allow torque. Check that it is a motion-capable release')
    if require_ready and not status['ready']:
        raise Refused(f'ID {servo_id} is not ready to enable. Check status() and wait for the servo to be ready')


def arm(bus, servo_id, *, preflighted=False):
    """Enable and return True if an OFF servo ACKed ARM. Refresh the hold position on every retry."""
    wire = bus.wire
    st = decode_control_status(wire.read(servo_id, *STATUS_ARM))
    cleared_duty = False
    for attempt in range(RETRIES):
        check_arm_status(servo_id, st)
        if not st['enabled'] and not cleared_duty:
            if not preflighted and not configured(wire, servo_id):
                raise not_configured(servo_id)
            wire.write(servo_id, DUTY, struct.pack('<i', DUTY_PD))
            cleared_duty = True
            st = decode_control_status(wire.read(servo_id, *STATUS_ARM))
            check_arm_status(servo_id, st)
        try:
            if not st['enabled']:
                wire.write(servo_id, TARGET[0], encode_target(st['position_counts'], 1, PROFILES['quintic']))
            wire.write(servo_id, TORQUE_ENABLE, b'\x01')
            return not st['enabled']
        except Rejected as e:
            if e.error != 7 or attempt + 1 == RETRIES:
                raise
        if not st['enabled']:
            wire.sleep(RETRY_GAP)
        st = decode_control_status(wire.read(servo_id, *STATUS_ARM))
        if st['enabled']:
            return False
        check_arm_status(servo_id, st)
        if not configured(wire, servo_id):
            raise not_configured(servo_id)
        preflighted = True


def model_of(info):
    """The openxl330.models.Model of a supported ServoInfo (the XL330-M288 for anything older that names none)."""
    return models.by_name(info.model) or models.M288


def update_command_of(wire, info):
    """install.update_command for the servo of a ServoInfo: with --beta when its own model is a beta."""
    from .install import update_command
    return update_command(wire, info.id, beta=model_of(info).beta)


def configure(bus, servo_id, kp, kd, model=models.M288):
    """Read the current compensation and config before writing new acknowledged PD settings."""
    wire = bus.wire
    compensation = wire.read(servo_id, *COMP)
    previous_config = wire.read(servo_id, *PD_CONFIG_READ)
    return write_config(wire, servo_id, kp, kd, compensation, previous_config, model)


def write_config(wire, servo_id, kp, kd, compensation, previous_config, model=models.M288):
    """Write the PD config (320; the servo must be OFF, which the caller checked) with the model's torque constant.
    The default gains depend on the model and the image: the model's kp_comp/kd_comp when the image's gear-train
    cancellation is loaded (324 non-zero), else its kp_plain/kd_plain (openxl330.models). The token
    is read 704 word 0 + 1. Error 7 on an OFF servo means a control tick was due (firmware before release 12 did not
    retry that race itself): retried up to 20 times, 5 ms apart; the token stays valid because a 7 never applies the
    config. Returns dict(kp, kd, comp)."""
    comp = to_compensation(compensation).active
    kp = kp if kp is not None else (model.kp_comp if comp else model.kp_plain)
    kd = kd if kd is not None else (model.kd_comp if comp else model.kd_plain)
    token = struct.unpack_from('<I', previous_config)[0] % 0xFFFFFFFF + 1
    data = pd_config(kp, kd, token, gain=model.k_nm_per_v)
    for attempt in range(RETRIES):
        try:
            wire.write(servo_id, PD_CONFIG, data)
            break
        except Rejected as e:
            if e.error != 7 or attempt + 1 == RETRIES:
                raise
        wire.sleep(RETRY_GAP)
    return dict(kp=kp, kd=kd, comp=comp)


def refused_while_enabled(ids, what):
    verb = 'is' if len(ids) == 1 else 'are'
    return Refused(f'{what}: {ids_text(ids)} {verb} enabled, and this needs the servo OFF: call disable() first. '
                   f'Nothing was written')


def not_enabled(statuses) -> NotEnabled:
    """NotEnabled for {id: decoded status} of servos that are OFF, naming their faults."""
    parts, faults = [], {}
    for servo_id, st in statuses.items():
        faults[servo_id] = fault_names(st['faults'])
        what = ('faults: ' + ', '.join(faults[servo_id])) if faults[servo_id] else 'no faults'
        parts.append(f'ID {servo_id} is OFF ({what})')
    advice = ('fix the cause, clear the faults with clear_faults(), call enable() (it then holds where it is) and '
              'send the move again' if any(faults.values())
              else 'call enable() first (it then holds where it is) and send the move again')
    e = NotEnabled(f'{"; ".join(parts)}: it will not move. To move it, {advice}')
    e.servo_ids, e.faults = list(statuses), faults
    return e


def targets_rejected(bus, ids, infos) -> Rejected:
    """Rejected (error 7) naming the servos whose new target did not take, with the likely reason for each."""
    reasons = []
    for servo_id in ids:
        if 'release_id' not in infos[servo_id].features:
            reasons.append(f'ID {servo_id}: a move is still running (firmware older than release 12): it takes a new '
                           f'target once the running move ends; `{update_command_of(bus.wire, infos[servo_id])}` '
                           f'installs a release that retargets a running move')
        elif 'torque_command' in infos[servo_id].features:
            reasons.append(f"ID {servo_id}: refused; it is in torque mode (call release_torque() first), or an expired "
                           f"'hold' lease refuses motion until enable() re-arms the servo (lease_status() shows it)")
        else:
            reasons.append(f"ID {servo_id}: refused; an expired 'hold' lease refuses motion until enable() re-arms the "
                           f'servo (lease_status() shows it)')
    e = Rejected(ids[0], 7)
    e.args = (f'{ids_text(ids)} did not take the new target. ' + '; '.join(reasons),)
    e.servo_ids = list(ids)
    return e


# ---------------------------------------------------------------------------------------------- Servo
class Servo:
    """One FW231 servo on a Bus. Get it with Bus.servo(id), which refuses servos that do not run supported openxl330
    firmware. `info` is what the Bus probed (ServoInfo)."""

    def __init__(self, bus, info):
        self._bus, self._info = bus, info
        self.id = info.id
        self._identity_generation = self._born = bus._identity_generation

    def __repr__(self):
        return f'Servo(id={self.id}, release={self._info.release!r})'

    @property
    def info(self):
        return self._info

    @property
    def bus(self):
        return self._bus

    @property
    def _wire(self):
        self._require_current_identity()
        return self._bus.wire

    def _require_current_identity(self):
        bus = self._bus
        moved = bus._moved.get(self.id)
        if moved and self._born < moved[0]:
            raise Refused(moved[1])
        if self._identity_generation != bus._identity_generation or self._info.baud != bus.port.baudrate:
            self._info = bus._revalidate_handle(self._info)
            self._identity_generation = bus._identity_generation

    @property
    def _cal(self):
        return self._bus.calibration

    # ------------------------------------------------------------ reading
    def status(self) -> Status:
        """Read the status block: enabled, faults, voltage, temperature, position, worst tick."""
        return to_status(self._cal, self.id, self._wire.read(self.id, *STATUS))

    def state(self) -> State:
        """Read the motion block: position, velocity, torques, current, duty."""
        return to_state(self._cal, self.id, self._wire.read(self.id, *MOTION))

    @property
    def position(self) -> float:
        """The calibrated position in radians."""
        return self._cal.to_rad(self.id, self._position_counts())

    def _position_counts(self) -> int:
        return struct.unpack('<i', self._wire.read(self.id, *POSITION))[0]

    def lease_status(self) -> dict:
        """The command lease: dict(ms, action, state 'off'/'running'/'expired', expiries, since_renewal_ms)."""
        return decode_lease(self._wire.read(self.id, LEASE, 16))

    def last_reset(self) -> dict:
        """Why the servo last started (registers.decode_reset). NotSupported before release 11."""
        wire = self._wire
        if 'last_reset' not in self._info.features:
            raise NotSupported(f'ID {self.id} runs {self._info.release}, which has no last-reset register (release 11 '
                               f'and later have it): update it with `{update_command_of(wire, self._info)}`')
        return decode_reset(wire.read(self.id, *LAST_RESET))

    def baud_settings(self) -> dict:
        """The start-up rate (read 1148, release 18+): dict(saved = the saved start-up rate or None, startup = the rate
        this power cycle started at, source 'log' / 'devcfg' / 'default' (1 Mbaud), boot_state of the 1 Mbaud start-up
        window 'none' / 'waiting' / 'switched' / 'rescued'); see registers.decode_baud_settings. NotSupported before
        release 18 and on the logging images (no settings log)."""
        wire = self._wire
        if 'saved_baud' not in self._info.features:
            raise NotSupported(f'ID {self.id} runs {self._info.release}, which cannot save a start-up rate (the release 18 '
                               f'performance images can): update it with '
                               f'`{update_command_of(wire, self._info)} --variant performance`')
        return decode_baud_settings(wire.read(self.id, *SETTINGS_READ))

    def _driver_gate(self):
        if 'driver_options' not in self._info.features:
            raise NotSupported(f'ID {self.id} runs {self._info.release}, which has no driver options (the release 19 '
                               f'images have them): update it with `{update_command_of(self._wire, self._info)}`')

    def driver_status(self) -> DriverStatus:
        """The driver options and counters (read 1156, release 19+); see DriverStatus. Both options are RAM: off after
        every boot, and each set_driver_options write zeroes the counters.
          brake: set_duty(0) and set_torque(0, compensate=False) brake; set_torque(0) with compensation does not.
            Braking current is not seen by the current reading or the I2t shutoff.
          fault_check: 51 lows in a row latch the fault 'driver'. A real driver cut-out has not been seen on hardware.
        NotSupported before release 19."""
        self._driver_gate()
        return DriverStatus(**decode_driver_status(self._wire.read(self.id, *DRIVER_STATUS)))

    def set_driver_options(self, *, brake=False, fault_check=False) -> DriverStatus:
        """Set the two driver options (write 1156, release 19+) and return driver_status(). Both are RAM: they are off
        after every boot, and every write sets both (an argument left out is off) and zeroes the counters. The servo
        must be OFF (Refused otherwise, nothing written). NotSupported before release 19.
          brake: with it on, set_duty(0) (260) and set_torque(0, compensate=False) (268) brake: the driver shorts the
            motor through both low sides, and the PD brakes only when its output rounds to zero duty.
            set_torque(0) with compensation (264) does NOT brake: a loaded joint falls faster than with torque OFF.
            OFF and every fault still coast. Braking current bypasses the current sense, so the current reading and
            the I2t shutoff do not see it.
          fault_check: 51 lows in a row (25.5 ms) on the driver's fault line (PA12) latch the fault 'driver' and turn
            the servo OFF. A real driver cut-out has not been seen on hardware."""
        if not isinstance(brake, bool) or not isinstance(fault_check, bool):
            raise InvalidArgument(f'brake and fault_check must be True or False, got {brake!r} and {fault_check!r}')
        self._driver_gate()
        wire = self._wire
        if decode_control_status(wire.read(self.id, *STATUS_CONTROL))['enabled']:
            raise refused_while_enabled([self.id], 'driver options not written')
        try:
            wire.write(self.id, DRIVER_OPTIONS, encode_driver_options(brake, fault_check))
        except Rejected as e:
            if e.error == 7:                               # armed between the status read and the write
                raise refused_while_enabled([self.id], 'driver options not written') from None
            raise
        return self.driver_status()

    def save_baud(self) -> dict:
        """Keep the rate this servo runs at now (the bus rate) as its start-up rate (write 1148; performance images of
        release 18 and later; OFF only): after a power cycle it listens at 1 Mbaud for 200 ms, then runs at this rate (log > device
        block > 1M). Returns baud_settings(). NotSupported without the settings log; Refused while enabled or when the
        log page is write-protected (nothing written). Bus.set_baud(bps, save=True) switches and saves in one."""
        return self._save(self.bus.port.baudrate)

    def clear_saved_baud(self) -> dict:
        """Drop the saved start-up rate (write 1148 0xFF): the next power-up uses the device block's rate, else 1 Mbaud.
        Returns baud_settings(). Same rules as save_baud()."""
        return self._save(None)

    def _save(self, bps):
        wire = self._wire
        save_preflight(wire, {self.id: self._info}, [self.id])
        return save_rate(wire, self.id, bps)

    def settings_log(self) -> dict:
        """The settings log page (read 1144, release 17+ performance images): the logged ID, where the ID comes from,
        records used / free, whether the page is formatted, and (release 18+) log_writable: False when an option-byte
        write protection covers the page, so set_id and saving a rate are refused (None before release 18); see
        registers.decode_id_log. NotSupported on releases without the log."""
        wire = self._wire
        if 'set_id' not in self._info.features:
            raise NotSupported(f'ID {self.id} runs {self._info.release}, which has no settings log (the release 17 '
                               f'performance images and later have one): update it with '
                               f'`{update_command_of(wire, self._info)} --variant performance`')
        return decode_id_log(wire.read(self.id, *SET_ID))

    def reply_timing(self) -> dict[str, int]:
        """Return firmware reply timing maxima in microseconds and late-chain count, when available."""
        address, size = REPLY_TIMING
        for length in (size, 16):
            try:
                return decode_reply_timing(self._wire.read(self.id, address, length))
            except Rejected as exc:
                if exc.error not in (2, 4, 5):
                    raise
        raise NotSupported(f'ID {self.id} does not expose reply timing at register {address}')

    def diagnostics(self) -> dict:
        """Bus counters, release, last reset and reply timing. Unavailable diagnostics are None."""
        d = decode_busdiag(self._wire.read(self.id, *BUSDIAG))
        d['last_reset'] = self.last_reset() if 'last_reset' in self._info.features else None
        d['release'] = self._info.release
        try:
            d['reply_timing'] = self.reply_timing()
        except NotSupported:
            d['reply_timing'] = None
        return d

    def protections(self) -> Protections:
        """The protection settings and the live I2t RMS current (read 848): see Protections."""
        return to_protections(self._wire.read(self.id, *PROTECT_READ))

    def pd_config(self) -> PDConfig:
        """The PD configuration as the servo holds it (read 704, and 324 for the compensation flag): see PDConfig."""
        wire = self._wire
        return to_pd_config(wire.read(self.id, *PD_CONFIG_READ), wire.read(self.id, *COMP))

    def configured(self) -> bool:
        """Whether configure() ran since this power-up (one read of 704; pd_config().configured with one read fewer).
        The firmware forgets its PD configuration at every power-up and reboot."""
        return configured(self._wire, self.id)

    def compensation(self) -> Compensation:
        """The gear-train compensation in use (read 324): see Compensation."""
        return to_compensation(self._wire.read(self.id, *COMP))

    def default_compensation(self) -> Compensation:
        """The compensation openxl330's comp images load at every boot for this servo's model (Model.comp_default).
        Nothing is read: pass it to set_compensation() to switch the compensation back on."""
        return Compensation.from_words(model_of(self._info).comp_default)

    def _require_daq(self):
        wire = self._wire
        if 'daq' not in self._info.features:
            raise NotSupported(f'ID {self.id} runs {self._info.release}, which has no DAQ ring (only the logging images '
                               f'have it): install one with `{update_command_of(wire, self._info)} --variant logging`')
        return wire

    def daq(self, decimation=None) -> dict:
        """The DAQ ring of a logging image (NotSupported on a performance image, with the update command). With
        `decimation` (1..4: a record every 1..4 control ticks, 2000..500 Hz; 4 after every boot) it is written first,
        which empties the ring (the drop count stays until the next ARM); the servo must be OFF (Refused otherwise: call disable() first). Returns dict(decimation,
        rate_hz, ring_records, records_per_read). The ring records ON and OFF; drain it with daq_drain()."""
        wire = self._require_daq()
        if decimation is not None:
            if isinstance(decimation, bool) or not isinstance(decimation, numbers.Integral) or not 1 <= decimation <= 4:
                raise InvalidArgument(f'decimation {decimation!r}: use an integer 1..4 (a record every 1..4 control '
                                      f'ticks: 2000, 1000, 667 or 500 Hz)')
            if decode_control_status(wire.read(self.id, *STATUS_CONTROL))['enabled']:
                raise refused_while_enabled([self.id], 'DAQ decimation not written')
            wire.write(self.id, DAQ_DECIMATION, struct.pack('<I', int(decimation)))
        d = struct.unpack('<I', wire.read(self.id, DAQ_DECIMATION, 4))[0]
        return dict(decimation=d, rate_hz=TICK_HZ / d, ring_records=DAQ_RING_RECORDS, records_per_read=DAQ_READS)

    def daq_drain(self, max_records=DAQ_READS, *, counters=True) -> DAQBatch:
        """Drain up to `max_records` DAQ records, oldest first, in reads of up to 12 (one read for the default); stops
        after a read that found the ring empty. counters=True (default) then reads the drop counter and the fill level
        (one more read); counters=False leaves them None. The ring holds 32 records: at 500 Hz drain at least every
        64 ms, at 2 kHz every 16 ms, or records are dropped (counted, never a fault). See DAQBatch."""
        wire = self._require_daq()
        if isinstance(max_records, bool) or not isinstance(max_records, numbers.Integral) or max_records < 1:
            raise InvalidArgument(f'max_records {max_records!r}: use an integer >= 1')
        records, left = [], int(max_records)
        while left:
            k = min(left, DAQ_READS)
            raw = wire.read(self.id, DAQ_DRAIN, k * DAQ_RECORD_BYTES)
            got = [decode_daq_record(raw[i:i + DAQ_RECORD_BYTES]) for i in range(0, len(raw), DAQ_RECORD_BYTES)]
            records.extend(r for r in got if r is not None)
            left -= k
            if None in got:
                break
        drops = queued = None
        if counters:
            c = decode_daq_counters(wire.read(self.id, *DAQ_COUNTERS))
            drops, queued = c['drops'], c['queued']
        return DAQBatch(daq_columns(self._cal, self.id, records), drops, queued)

    # ------------------------------------------------------------ control
    def configure(self, kp=None, kd=None) -> dict:
        """Write the PD configuration (N*m/rad, N*m*s/rad). The servo must be OFF (Refused otherwise: call disable()
        first). Defaults per model (openxl330.models): its kp_comp/kd_comp when the image's gear-train cancellation is
        loaded, else its kp_plain/kd_plain; the XL330-M288's are KP_COMP/KD_COMP and KP_PLAIN/KD_PLAIN.
        Returns dict(kp, kd, comp)."""
        check_config_gains(kp, kd)
        if decode_control_status(self._wire.read(self.id, *STATUS_CONTROL))['enabled']:
            raise refused_while_enabled([self.id], 'PD config not written')
        return configure(self._bus, self.id, kp, kd, model_of(self._info))

    def enable(self):
        """Turn the PD controller on, holding the servo where it is and discarding any target or duty written while
        OFF. Requires configure() once per power-up and raises Faulted for latched faults. If already enabled, it
        retains the target and rearms an expired hold lease. Retries a busy answer (error 7) up to 20 attempts,
        5 ms apart. Keep the shaft still across the hold target write and ARM."""
        self._require_current_identity()
        arm(self._bus, self.id)

    def disable(self):
        """OFF: no torque (a loaded joint falls). If the bus becomes (or already is) uncertain, also while this handle
        is being re-checked, the OFF write is still sent once through Wire.emergency_off (at the current host baud and
        at the baud this servo answered at; its reply is drained, not judged) and BusUncertain is raised with
        emergency_off_ids: the OFF is then unconfirmed."""
        try:
            self._wire.write(self.id, TORQUE_ENABLE, b'\x00')
        except BusUncertain as exc:
            bus = self._bus                                    # not self._wire: no identity re-check on this path
            sent = bus.wire.emergency_off([self.id], bauds=[bus.port.baudrate, self._info.baud])
            emergency_note(exc, sent)
            raise

    def move(self, position, duration=0.0, profile='quintic', units='rad', verify=True):
        """Move to `position` (calibrated; radians, or degrees with units='deg') over `duration` seconds with a
        'quintic' or 'linear' profile; duration 0 is a step. The servo answers the target write itself, so a refused
        target raises Rejected (error 7: a move still running on firmware before release 12, or an expired 'hold'
        lease). verify=True (default) then reads the status: a servo that is OFF raises NotEnabled with its faults.
        Call release_duty() before sending position targets when using open-loop duty. An accepted target does not
        switch the controller from open loop to position control."""
        ticks, kind = check_move(duration, profile, units)
        data = encode_target(to_counts(self._cal, self.id, position, units), ticks, kind)
        try:
            self._wire.write(self.id, TARGET[0], data)
        except Rejected as e:
            if e.error == 7:
                raise targets_rejected(self._bus, [self.id], {self.id: self._info}) from None
            raise
        if verify:
            st = decode_control_status(self._wire.read(self.id, *STATUS_CONTROL))
            if not st['enabled']:
                raise not_enabled({self.id: st})

    def set_gains(self, kp, kd):
        """Live PD gains (N*m/rad, N*m*s/rad), applied at once: 0 <= kp <= 100, 0 <= kd <= 4. Needs configure() once per
        power-up (Refused otherwise)."""
        kp, kd = check_gains(kp, kd)
        try:
            self._wire.write(self.id, GAINS, encode_gains(kp, kd))
        except Rejected as e:
            if e.error == 4 and not configured(self._wire, self.id):
                raise not_configured(self.id) from None
            raise

    def set_protections(self, *, current_a=KEEP, temperature_c=KEEP, voltage_max_v=KEEP):
        """Change the protection settings (write 848); a setting left out stays as it is. current_a: the I2t RMS
        current limit, 0 < A <= 100 (None switches it off); temperature_c: 20..100 (whole degrees); voltage_max_v:
        the upper supply-voltage limit, 5.0..8.0 V in 0.1 V steps (7.0 V at most before release 17). The servo must
        be OFF (Refused otherwise: call disable() first). RAM only: every boot restores 1.0 A, 65 C and 8.0 V."""
        changes = protection_words(current_a, temperature_c, voltage_max_v)
        wire = self._wire
        if decode_control_status(wire.read(self.id, *STATUS_CONTROL))['enabled']:
            raise refused_while_enabled([self.id], 'protections not written')
        if changes:
            write_protections(wire, self.id, changes)

    def set_compensation(self, compensation):
        """Write the gear-train compensation (324), applied from the next control tick, also while enabled. Pass a
        Compensation: Compensation.off(), default_compensation(), or one edited with dataclasses.replace(). It is
        checked against the firmware's bounds first (InvalidArgument, nothing sent). RAM only: every boot loads the
        image's table again. configure() picks its default gains by whether it is active, so call configure() again
        after switching it (while OFF). The 7.0 / 0.20 gains are tuned with it: on the bench they buzzed
        at hold (about 30 Hz) on a servo with the compensation zeroed."""
        data = check_compensation(compensation)
        self._wire.write(self.id, COMP[0], data)

    def set_duty(self, duty):
        """Open-loop duty -1..1 (direction-signed), replacing the PD output; release_duty() returns to PD. Only while
        enabled (Refused otherwise: the firmware would keep a duty written while OFF and apply it at the next ARM)."""
        duty = real(duty, 'duty')
        if not -1 <= duty <= 1:
            raise InvalidArgument(f'duty {duty!r}: use -1..1')
        pwm = round(self._cal.sign(self.id) * duty * DUTY_FULL)
        if not decode_control_status(self._wire.read(self.id, *STATUS_CONTROL))['enabled']:
            raise Refused(f'duty not written: ID {self.id} is OFF, and a duty written while OFF would wait and apply '
                          f'at the next enable(); call enable() first')
        self._wire.write(self.id, DUTY, struct.pack('<i', pwm))

    def set_torque(self, nm, compensate=True, verify=True):
        """Command torque directly instead of a position (release 16+). nm: output torque at the horn in N*m, signed in
        the joint's calibrated direction. compensate=True (default) passes it through the gear-train compensation
        (friction, back-EMF, rotor inertia) like the PD's own output; compensate=False commands motor torque referred to
        the output with no compensation (duty = torque / (K x supply voltage)). It replaces the PD from the next control
        tick (<= 0.5 ms) until release_torque(), set_duty(), disable() or a fault. The command is bounded by the
        configured torque limit (configure()) and by full duty. The voltage, temperature and current protections and a
        command lease, if set, still apply. A move() is refused while it is active. verify=True (default) first checks that the
        servo is enabled (Refused otherwise: a command written while OFF would wait and apply at the next ARM);
        verify=False sends the write alone, one bus transaction, for torque loops (a servo that is OFF keeps the command,
        and enable() clears it before arming). The torque is set, not measured: see the torque guide for what the model
        assumes."""
        nm = check_torque(nm)
        require_torque_command(self._bus, [self.id], {self.id: self._info})
        if verify and not decode_control_status(self._wire.read(self.id, *STATUS_CONTROL))['enabled']:
            raise Refused(f'torque not commanded: ID {self.id} is OFF, and a torque written while OFF would wait and '
                          f'apply at the next enable(); call enable() first')
        data = encode_torque(self._cal.sign(self.id) * nm)
        try:
            self._wire.write(self.id, TORQUE if compensate else TORQUE_RAW, data)
        except Rejected as e:
            raise torque_refused(self.id, e.error) from None

    def release_torque(self):
        """Back from torque (or open-loop duty) to the PD controller, holding where the servo is (which also becomes its
        target)."""
        require_torque_command(self._bus, [self.id], {self.id: self._info})
        self._wire.write(self.id, TORQUE, struct.pack('<i', TORQUE_RELEASE))

    def control_mode(self) -> dict:
        """What drives the motor now (read 640): {'mode': 'position' | 'duty' | 'torque' | 'raw_torque',
        'torque': the requested output torque in N*m after the configured limit (calibrated direction; the PD's own
        output in position mode), 'duty': the applied duty -1..1 (calibrated direction), 'saturated': the request needs
        more than full duty, so the motor delivers less than asked (at the default 4 N*m limit, saturation is what
        bounds a large request), 'limited': the configured torque limit clipped the request}."""
        return drive_of(self._cal, self.id, self._wire.read(self.id, *SNAPSHOT))

    def release_duty(self):
        """Back from open-loop duty to the PD controller, holding where the servo is (which also becomes its
        target)."""
        self._wire.write(self.id, DUTY, struct.pack('<i', DUTY_PD))

    def _set_led(self, on):
        self._wire.write(self.id, LED, led_byte(on))

    led = property(None, _set_led, doc='The LED: True on, False off. Set only (the firmware has no LED read-back).')

    def clear_faults(self):
        """Clear latched faults. The servo must be OFF (Refused otherwise: call disable() first)."""
        if decode_control_status(self._wire.read(self.id, *STATUS_CONTROL))['enabled']:
            raise refused_while_enabled([self.id], 'faults not cleared')
        self._wire.write(self.id, CLEAR_FAULTS, b'\x5a')

    def lease(self, timeout, action='off'):
        """Opt-in command lease: if no motion command or heartbeat() reaches the enabled servo for `timeout` seconds
        (up to 60), it goes OFF (action='off') or holds where it is ('hold', refusing motion until enable()). Once per
        expiry. timeout=0 switches the lease off; it is off after every boot."""
        data = encode_lease(lease_ms(timeout), action)
        self._wire.write(self.id, LEASE, data)

    def heartbeat(self):
        """Renew the lease without moving anything."""
        self._wire.write(self.id, HEARTBEAT, b'\x01')

    @property
    def voltage_protection(self) -> bool:
        """The upper-voltage protection (register 1152, fast17): True (every boot) = the upper-voltage trip at
        the configured limit (default 8.0 V) and the 'supply_high' warning above 7.0 V; False = neither. The 3.5 V
        lower limit always applies. Settable at any time, also while enabled; back to True at every boot."""
        return voltage_switch(self, None)

    @voltage_protection.setter
    def voltage_protection(self, on):
        if type(on) is not bool:
            raise InvalidArgument(f'voltage_protection must be True or False, not {on!r}')
        voltage_switch(self, on)

    def set_id(self, new_id, *, records=None) -> 'Servo':
        """Change this servo's ID over the bus (openxl330 release 17+, register 1144) and return a Servo for the new
        ID. The servo must be OFF and new_id free on the bus; nothing is sent until those checks pass (Refused,
        NotSupported, InvalidArgument). The change is a recorded run like an install (openxl330.install.set_id: receipt
        and history under records_root(), or `records`). The host calibration entry moves with it, and new_id must not
        have one of its own (Refused: reset it first). Afterwards this handle, and every Servo or Group handle made
        before the change for either ID, refuses further use (Refused)."""
        return change_id(self, new_id, records)[0]

    def _change_id(self, new_id, records):
        from .install import set_id as set_id_run
        wire = self._wire
        if 'set_id' not in self._info.features:
            raise NotSupported(f'ID {self.id} runs {self._info.release}, which cannot change its ID over the bus '
                               f'(the release 17 performance images and later can): update it with '
                               f'`{update_command_of(wire, self._info)} --variant performance`')
        cal = self._cal
        if type(new_id) is int and new_id != self.id and 0 <= new_id <= 252 and cal.has(new_id):
            raise Refused(f'ID {new_id} already has a calibration entry on this host: reset it first (`openxl330 '
                          f'calibrate --id {new_id} --reset`) or choose another ID. Nothing was sent')
        bus, old = self._bus, self.id
        try:
            receipt = set_id_run(wire, servo_id=self.id, new_id=new_id, records=records)
        except Error as e:
            if _write_was_sent(e):                       # the servo may already answer at new_id
                _retire(bus, old, new_id, f'the ID change of ID {old} to ID {new_id} did not finish (set_id): find '
                                          f'the servo with bus.scan(), then get a new handle')
                note = (f' The host calibration of ID {old} was not moved: once the servo answers at ID {new_id}, run '
                        f'`openxl330 set-id --id {old} --new-id {new_id}` again (it finishes the move) or call '
                        f'bus.calibration.move({old}, {new_id}).') if cal.has(old) else ''
                e.args = (str(e).rstrip() + note,) + e.args[1:]
            raise
        _retire(bus, old, new_id, f'ID {old} changed to ID {new_id} (set_id): get a new handle with '
                                  f'bus.servo({new_id}), or a new Group with ID {new_id}')
        if cal.has(old):
            try:
                cal.move(old, new_id)
            except CalibrationError as e:
                raise CalibrationError(f'ID {old} is now ID {new_id}, but its calibration entry could not be moved: '
                                       f'{e}') from e
        return bus.servo(new_id), receipt

    def reboot(self):
        """Restart the firmware, verify its return and bring it back to the bus rate. Release 18+ comes back at its
        start-up rate (saved, else the device block's, else 1 Mbaud) once its 200 ms window at 1 Mbaud closes, and is
        met there; older releases are met at 1 Mbaud inside their 1.5 s window. Its ID must be free at the rate it is
        met (Refused before the reboot when it is not)."""
        wire = self._wire
        bus_baud = wire.port.baudrate
        features = self._info.features
        meet = next_startup_baud(wire, self.id, features) if 'seven_rates' in features else APP_BAUD
        try:
            if meet != bus_baud:
                wire.set_baud(meet)
                if self._reboot_baud_in_use(wire):
                    raise Refused(f'ID {self.id} is already in use at {rate_text(meet)}, where it comes back after a '
                                  f'reboot. Isolate the servo before rebooting it')
                wire.set_baud(bus_baud)
            wire.reboot(self.id)
            if meet != bus_baud:
                wire.set_baud(meet)
            if meet != APP_BAUD:
                self._await_start_up_rate(wire)
            if not wire.read(self.id, *MARKER).startswith(FW231_MARKER):
                raise Refused(f'ID {self.id} did not return to the openxl330 application after reboot')
            if meet != bus_baud:
                wire.write(self.id, BAUD, struct.pack('<I', bus_baud))
        except BaseException:
            if wire.port.baudrate != bus_baud:
                try:
                    wire.restore_baud(bus_baud)
                except Exception:
                    pass
            raise
        if meet != bus_baud:
            wire.set_baud(bus_baud)
            wire.ping(self.id)                       # a frame at the new baud confirms the switch

    def _await_start_up_rate(self, wire):
        """Ping at the start-up rate until the window at 1 Mbaud closes and the servo answers there."""
        deadline = wire.clock() + REBOOT_RETURN_S
        while True:
            try:
                wire.ping(self.id, timeout=0.05)
                return
            except Rejected:
                return                              # an error status still says it is back
            except NoReply:
                if wire.clock() >= deadline:
                    raise

    def _reboot_baud_in_use(self, wire) -> bool:
        try:
            wire.ping(self.id)
        except NoReply:
            return False
        except Rejected:
            return True                             # a valid error reply is still an occupied ID
        return True

    def calibrate(self, zero=None, direction=None):
        """Set this joint's zero (zero='here': the current position; or an encoder count) and/or direction (1 or -1),
        and save the calibration when it has a file. Returns the joint (calibration.Joint)."""
        zero, direction = check_zero(zero), check_direction(direction)
        if zero == 'here':
            zero = self._position_counts()
        self._cal._apply({self.id: (zero, direction)})
        return self._cal.joint(self.id)
