"""FW231 control-table layout, decoders and encoders. Pure functions, no I/O.

Control-table addresses of the FW231 register map, all little-endian:
   0..63  R   stock EEPROM view of the NV journal; 0/1 model 1200, 6 firmware 231,
              7 effective ID, 8 live baud index (3 = 1M, 4 = 2M, 5 = 3M)
   64     W1  1 = ARM (PD from the current position), 0 = OFF        R 64/68: 17 status words
   65     W1  LED (1 on, 0 off)                                       126 W1 0x5A: fault clear (OFF)
   208/16 R   marker "FW231-PD-BUS"                                   224/32 R first trip
   256/16 RW  target {i32 counts, u32 duration ticks (2 kHz), u32 profile 0 quintic/1 linear, u32 0}
              profile word is reserved and reads zero
   260/4  W   open-loop duty i32 -480..480 (INT32_MIN = back to PD)
   264/4  W   torque command (fast16+, ABI 4): output torque at the horn, i32 N*m Q23, through the gear-train
              compensation; 268/4 W the same as motor torque referred to the output, no compensation. INT32_MIN to
              260, 264 or 268 leaves torque or duty mode (the PD then holds where the shaft is). Only the configured
              torque limit and duty saturation apply. OFF and faults clear the mode; a target (256) answers 7 in it.
   320/48 RW  PD config (OFF only; read back 704/56)   328/8 W live gains {i32 Kp Q15 Nm/rad, i32 Kd Q15 Nm*s/rad}
   324/40 RW  live compensation   640/64 R snapshot (word 4 commanded output torque Q23,
              word 13 bit 1 duty mode, bits 2-3 torque mode 0 PD / 1 compensated / 2 raw; decode_drive)
   844/4  RW  baud: write 1000000/2000000/3000000 (also broadcast); read = bps | 1 while unconfirmed. Release 18 (ABI 6)
              takes the seven stock rates (BAUD_RATES: 9600 .. 4000000); an accepted write inside the start-up
              window ends that window (the host has the rate)
   848    protections W 12 / R 16 (upper voltage limit 50..80 x 0.1 V, default 80; before fast17 50..70)
   1152/1 RW  upper-voltage protection (fast17): 1 (every boot) = trip at the 848 limit and warn above 7.0 V
              (status word 3 bit 0, clears at 6.8 V); 0 = neither (status word 3 bit 1); allowed while armed
   852/16 deadline   856/24|32 sample budget and 1536/32*n DAQ drain (fast17: logging images only)
   1000/64 R  bus diagnostics (decode_busdiag)  1048/32 R device block (parse_devcfg)
   1064/24 R  common reply timing maxima (16 B on older releases; W 4 B zero = reset, fast17: logging images only)
   1072/12 W  command lease {ms 0..60000 (0 = off), action 0 OFF / 1 hold, 'LEAS'}  R 1072/16 status
   1076/1  W  lease heartbeat (unicast or Sync Write row; a plain broadcast write does not count)
   1080/32 R  Fast Sync Read / fast start counters   1080/4 W gap us (RAM)   1084/1 W fast start on/off (RAM)
   1112/12 R  last reset (fast11+): cause (stall / fault + exception / DMA / watchdog / host reboot / software /
              reset pin / power-on), the RCC reset flags, hang reboots since power-on and the quick-hang streak
              (decode_reset)
   1088/20 R  motion block: position, v_hat, estimated torque at the motor and at the horn, signed
              current, applied duty; one Sync / Fast Sync Read for all (decode_motion)
   1120/16 R  release ID (fast12+): release number, variant, ABI, source ID (decode_release_id)
   1144/8  W  set ID (fast17+, ABI 5): {'SID1', u8 new ID 0..252 or 0xFF (drop the override), u8 0, u16 0}; unicast
              only (any 0xFE-addressed 1144 is ignored), OFF only (7); size 5, magic/reserved/253/254 error 4. The record
              is in flash before the reply, which comes from the old ID; the new ID answers right after it (allow
              0.1 s: the first record after an install formats the page). R 1144/8 {u8 logged ID or 0xFF, u8 source
              0 NV / 1 device block / 2 log, u16 records used, u16 records free, u8 page state (bit 0
              formatted, bit 1 an ECC error seen), u8 WRP report (fast18: bit 7 reported, bit 0/1 = write-protection
              area A/B covers the log page, so every 1144/1148 write answers 7; fast17 reads 0)}. The effective ID is the
              logged one, else the device block's, else the NV journal's
   1148/8  W  save the start-up rate (fast18+, ABI 6, performance images): {'SET1', u8 kind 2, u8 stock code of the
              CURRENT confirmed rate 0..6 or 0xFF (clear), u16 0}; OFF only (7), unicast or broadcast, in flash before the
              reply; 7 also while a switch is unconfirmed or the start-up window is open; 4 bad magic/kind/padding or a
              code that is not the current rate's. The logging images answer 7 (W) and 4 (R).
              R 1148/4 {u8 saved code or 0xFF, u8 start-up code this power cycle, u8 source 0 default 1M (also a device
              block that says 1M) / 1 device block / 2 log, u8 boot state 0 none / 1 waiting / 2 switched / 3 rescued}.
              Start-up rate: log > device block > 1M; when it is not 1M the servo listens at 1 Mbaud for 200 ms first,
              and only a PING to its ID or to 0xFE (or an accepted 844) keeps it there for the power cycle
   1156/1  W  driver options (fast19+, ABI 7; RAM, both off after every boot): bit 0 brake at zero duty (260 = 0,
              268 = 0; not 264 = 0; braking current is not in the current reading or the I2t), bit 1 the PA12
              driver-fault check (51 lows in a row = 25.5 ms latch fault 2048 'driver' and turn the servo OFF; a real
              driver cut-out has not been seen on hardware). OFF only
              (7 while armed); 5 for a size other than 1; 4 for bits 2..7. Every accepted write zeroes the counters.
              R 1156/16 <4I> options, ticks checked, PA12 lows, run | run_max << 16 (decode_driver_status); releases
              before 19 answer 7 (W) and 4 (R)
   1136/8  R  loader digest (fast12+): {u32 CRC-32 (zlib) of 0x08000000..0x08003FFF, u32 bytes covered}; fast12
              computes it on request (about 13 ms), fast13 and later at boot. From fast12 on, A0 never returns bytes of that
              region
The command lease is off after every boot; write 1072 turns it on.

This module sits at the bottom of the dependency graph: it imports nothing from the wire or later layers.
"""
from __future__ import annotations

import struct

from ._protocol import framing
from .errors import InvalidArgument

# --- addresses: single byte/word addresses are ints, ranges are (address, length) ---------------------------
STATUS = (64, 68)
STATUS_CONTROL = (STATUS[0], 20)     # enable, readiness, permission and faults
STATUS_ARM = (STATUS[0], 36)         # through current position
POSITION = (96, 4)
TORQUE_ENABLE = 64
LED = 65
CLEAR_FAULTS = 126
MARKER = (208, 16)
TARGET = (256, 16)
DUTY = 260
TORQUE = 264                         # fast16+: output torque at the horn, N*m Q23, compensated
TORQUE_RAW = 268                     # fast16+: motor torque referred to the output, N*m Q23, no compensation
TORQUE_RELEASE = -2 ** 31            # INT32_MIN to 260, 264 or 268: back to the PD, holding where the shaft is
SNAPSHOT = (640, 64)
PD_CONFIG = 320
PD_CONFIG_READ = (704, 56)
COMP = (324, 40)
GAINS = 328
BAUD = 844
PROTECT = 848
PROTECT_READ = (PROTECT, 16)                 # + the live I2t RMS current
DAQ_DRAIN = 1536                           # logging images: read 32 B per record, oldest first, zero-filled once empty
DAQ_DECIMATION = 840                       # logging images: 4 B, a record every 1..4 control ticks (OFF only)
DAQ_COUNTERS = (108, 8)                    # status words: drops since ARM, records queued | period_us << 16
DAQ_RECORD_BYTES, DAQ_RING_RECORDS = 32, 32
DAQ_READS = 384 // DAQ_RECORD_BYTES        # records per read (the firmware's 384-byte read limit)
DAQ_COLUMNS = ('t', 'position', 'reference', 'reference_velocity', 'velocity', 'acceleration', 'torque',
               'duty_command', 'duty', 'flags')
COMP_MAGIC = 0x31504D43                    # 'CMP1', the last word of a 324 write
BUSDIAG = (1000, 64)
DEVBLOCK = (1048, 32)
TIMING = (1064, 32)
REPLY_TIMING = (TIMING[0], 24)
LEASE = 1072
HEARTBEAT = 1076
FSR_COUNTERS = (1080, 48)
MOTION = (1088, 20)
LAST_RESET = (1112, 12)
RELEASE_ID = (1120, 16)
LOADER_DIGEST = (1136, 8)
SET_ID = (1144, 8)                   # fast17+ (ABI 5): over-the-bus ID change, R: the ID log
SETTINGS = 1148                      # fast18+ (ABI 6): write 8 B, save the start-up rate (encode_save_baud)
SETTINGS_READ = (SETTINGS, 4)        # the saved rate, the start-up rate and the start-up window (decode_baud_settings)
VOLTAGE_PROTECTION = 1152            # fast17: 1 B RW, 1 = upper-voltage trip + >7 V warning on (boot), 0 = off
DRIVER_OPTIONS = 1156                # fast19 (ABI 7): write 1 B, bit 0 brake at zero duty (260 = 0, 268 = 0; not
                                     # 264 = 0), bit 1 PA12 driver-fault check
DRIVER_STATUS = (DRIVER_OPTIONS, 16)  # read 16 B: options, ticks checked, PA12 lows, run | run_max << 16
DRIVER_BRAKE = 1
DRIVER_FAULT_CHECK = 2

# --- constants ----------------------------------------------------------------------------------------------
COUNTS_PER_REV = 4096
CENTER_COUNTS = 2048
# The firmware rounds counts * 411775 / 4096 to a signed Q16 reference angle.
MIN_TARGET_COUNTS = -((2 ** 31 * 4096 + 2047) // 411775)
MAX_TARGET_COUNTS = ((2 ** 31 - 1) * 4096 + 2047) // 411775
TICK_HZ = 2000
MAX_REFERENCE_TICKS = 3037000499     # largest duration whose square fits signed int64
DUTY_FULL = 480
TORQUE_Q = 2 ** 23             # firmware torque words: N*m Q23 (the firmware's torque unit, its Q24 1.0, is 2 N*m)
GAIN_Q = 2 ** 15               # firmware gain words: N*m/rad and N*m*s/rad, Q15
K_NM_PER_V = 0.1008            # actuator torque constant, N*m per volt at full duty
TORQUE_LIMIT = 4.0             # default PD torque limit, N*m
# Gains for the gear-train-compensated controller: quintic tracking RMS 0.14-1.09 deg, quiet hold.
# Without the gear-train cancellation these gains buzz at hold.
KP_COMP, KD_COMP = 7.0, 0.20
KP_PLAIN, KD_PLAIN = 3.42, 0.086
FW231_MARKER = b"FW231-PD-BUS"
MIN_ABI = 2

FAULT_NAMES = {1: 'sensor', 2: 'timeout', 4: 'current', 8: 'voltage', 16: 'temperature', 32: 'timing',
               64: 'config', 128: 'travel', 256: 'speed', 512: 'daq', 1024: 'energy', 2048: 'driver'}

# PD config (write 320, OFF only): velocity estimator gains.
CONFIG_MAGIC = 0x31424450
EST_KF30 = (737857423, 69489982, 3272216)
LEASE_MAGIC = 0x5341454C
LEASE_ACTIONS = {'off': 0, 'hold': 1}
LEASE_MAX_MS = 60000
SET_ID_MAGIC = b'SID1'
SET_ID_DROP = 0xFF                   # write 1144 with this ID: drop the logged ID (back to the device block / NV ID)
SET_ID_REPLY_S = 0.1                 # the 1144 reply can wait for a page format after an install (20-40 ms)
SET_ID_QUIET_S = 0.1                 # bus quiet after a 1144 write: a log-page erase stalls the CPU, and other
                                     # traffic meanwhile can overrun the servo's RX ring
ID_SOURCES = ('nv', 'devcfg', 'log')
# fast18 (ABI 6): the seven rates 844 takes, index = the stock XL330 baud code (control table address 8, read 1148,
# read 1000 bits 18-20, the device block). Earlier releases take 1M, 2M and 3M only.
BAUD_RATES = (9600, 57_600, 115_200, 1_000_000, 2_000_000, 3_000_000, 4_000_000)
RATE_CODES = {bps: code for code, bps in enumerate(BAUD_RATES)}
SAVE_BAUD_MAGIC = b'SET1'
SAVE_BAUD_KIND = 2
BAUD_SOURCES = ('default', 'devcfg', 'log')       # read 1148 byte 2: 'default' = 1M (also a device block saying 1M)
BOOT_STATES = ('none', 'waiting', 'switched', 'rescued')
RESCUE_WINDOW_S = 0.2                             # fast18: the 1 Mbaud start-up window (1.5 s before release 18)

RESET_REASONS = {0: 'none', 1: 'stall', 2: 'fault', 3: 'DMA', 4: 'watchdog', 5: 'host reboot', 6: 'software',
                 7: 'reset pin', 8: 'power-on'}
HANG_RESETS = ('stall', 'fault', 'DMA', 'watchdog')
RCC_FLAGS = ((1, 'OBL'), (2, 'PIN'), (3, 'POWER'), (4, 'SOFTWARE'), (5, 'IWDG'), (6, 'WWDG'), (7, 'LOWPOWER'))
# read 1120 word 0 bits 16..23, by code: PD without/with gear-train compensation, reserved, lab build, then (release 17+)
# the compensated PD for the XL330-M077 (beta) and the logging builds (DAQ drain + extra counters) for the XL330-M288
# and the XL330-M077
RELEASE_VARIANTS = ('pd', 'comp', 'reserved', 'lab', 'comp-m077', 'comp-log', 'comp-m077-log')

# --- device block (read 1048/32, at DEVCFG_OFFSET in the program; the default one in every bundled image) ---
# 'XLDC', version 1, ID (0xFF = the stock NV journal ID), start-up baud code (0xFF = 1 Mbaud, 4 = 2M, 5 = 3M), 0xFF,
# 20-byte ASCII label, CRC-16 of the 28 bytes before it, FF FF. openxl330 only reads this block. One that is
# not the default may set an ID, label or start-up baud (parse_devcfg reports it).
DEVCFG_OFFSET = 0xC0                # 0x080040C0, right after the 192-byte vector table
DEVCFG_BYTES = 32
DEVCFG_MAGIC = b'XLDC'


def rate_text(bps):
    """'1 Mbaud', '57600 baud'."""
    return f'{bps // 1_000_000} Mbaud' if bps % 1_000_000 == 0 else f'{bps} baud'


def parse_devcfg(block, all_rates=False):
    """Mirror of firmware bus_devcfg_resolve: returns dict(state, id, label, boot_baud). all_rates=True: the fast18 rules,
    start-up codes 0..6 (BAUD_RATES); before fast18 only 3..5 (or 0xFF), and any other code makes the block invalid."""
    if len(block) != DEVCFG_BYTES or block[:4] != DEVCFG_MAGIC:
        return dict(state='absent', id=None, label='', boot_baud=1000000)
    codes = range(len(BAUD_RATES)) if all_rates else range(3, 6)
    ok = (block[4] == 1 and (block[6] == 0xFF or block[6] in codes) and block[7] == 0xFF and block[30:] == b'\xff\xff'
          and struct.unpack_from('<H', block, 28)[0] == framing.crc16(block[:28])
          and (block[5] <= 252 or block[5] == 0xFF))
    if not ok:
        return dict(state='invalid', id=None, label='', boot_baud=1000000)
    label = block[8:28].rstrip(b'\0').decode('ascii', 'replace')
    boot = BAUD_RATES[block[6]] if block[6] != 0xFF else 1000000
    return dict(state='default' if block[5] == 0xFF else 'override', id=None if block[5] == 0xFF else block[5],
                label=label, boot_baud=boot)


# --- decoders -----------------------------------------------------------------------------------------------
def decode_status(raw):
    """Read 64/68: 17 little-endian words. On fast17 'drops' (word 11) and 'queue_period' (word 12) are constants (0 and
    500 << 16) outside the logging images, which have the data-acquisition queue."""
    v = struct.unpack('<8I2i7I', raw)
    names = ('enabled', 'ready', 'allowed', 'warnings', 'faults', 'hardware_faults', 'samples', 'time_us',
             'position_counts', 'velocity_mrad_s', 'worst_tick_us', 'drops', 'queue_period', 'origin', 'raw',
             'supply', 'temperature')
    d = dict(zip(names, v))
    d['voltage_mV'] = d['supply'] & 0xFFFF
    d['reserved'] = d['warnings']        # 0.1.0's name for word 3
    return d


WARNING_NAMES = {1: 'supply_high', 2: 'voltage_protection_off'}   # status word 3 (fast17), never latched


def warning_names(bits):
    """Names of the status warning bits: 'supply_high' (supply above 7.0 V; clears at 6.8 V), 'voltage_protection_off'
    (register 1152 is 0: no upper-voltage trip and no warning); an unknown bit is 'bit N'."""
    names = [name for bit, name in sorted(WARNING_NAMES.items()) if bits & bit]
    return names + [f'bit {b}' for b in range(32) if (bits & ~sum(WARNING_NAMES)) >> b & 1]


DRIVE_MODES = ('position', 'torque', 'raw_torque')
JC_SATURATED, JC_LIMITED = 2, 8       # read 640 word 9 controller flags (firmware joint_control.h)


def decode_drive(raw):
    """Read 640/64 (the controller snapshot): what drives the motor. mode 'position' (the PD), 'duty' (open loop,
    write 260), 'torque' (write 264) or 'raw_torque' (write 268); torque_nm = the commanded output torque after the
    configured limit (N*m, hardware direction; the PD's own output in position mode); duty = the applied duty -1..1
    (word 5 high half, hardware direction); from the controller flags (word 9): saturated = the request needed more
    than full duty, so the motor delivers less than asked (with the default 4 N*m limit this, not the limit, bounds the
    torque), limited = the configured torque limit clipped the request."""
    if len(raw) != SNAPSHOT[1]:
        raise InvalidArgument(f'controller snapshot received {len(raw)} bytes, expected {SNAPSHOT[1]}')
    words = struct.unpack('<16i', raw)
    flags = words[13] & 0xFFFF
    tau_mode = (flags >> 2) & 3
    mode = DRIVE_MODES[tau_mode] if tau_mode < len(DRIVE_MODES) else f'mode {tau_mode}'
    if flags & 2 and not tau_mode:
        mode = 'duty'
    applied = struct.unpack_from('<h', raw, 5 * 4 + 2)[0]
    controller = words[9] & 0xFFFF
    return dict(mode=mode, torque_nm=words[4] / TORQUE_Q, duty=applied / DUTY_FULL,
                saturated=bool(controller & JC_SATURATED), limited=bool(controller & JC_LIMITED))


def encode_torque(nm):
    """The 4 bytes of a torque command (264 / 268): N*m as Q23. |nm| must be below 256 (the Q23 range)."""
    q = round(nm * TORQUE_Q)
    if not -2 ** 31 < q < 2 ** 31:
        raise InvalidArgument(f'torque {nm!r} N*m: use -256 < torque < 256 (the command is N*m in Q23)')
    return _pack('torque', '<i', q)


def decode_control_status(raw):
    """Decode the compact status prefix. The ARM read also covers the current position."""
    enabled, ready, allowed, faults = struct.unpack_from('<3I4xI', raw)
    status = dict(enabled=enabled, ready=ready, allowed=allowed, faults=faults)
    if len(raw) == STATUS_ARM[1]:
        status['position_counts'] = struct.unpack_from('<i', raw, POSITION[0] - STATUS[0])[0]
    return status


def decode_busdiag(raw):
    """Read 1000/64: bus diagnostics."""
    v = struct.unpack('<16I', raw)
    abi = v[0] >> 24
    code = (v[0] >> 18) & 7
    if abi >= 6:                                  # fast18: codes 0..6 (BAUD_RATES)
        boot = BAUD_RATES[code] if code < len(BAUD_RATES) else 1000000
    else:
        boot = {3: 1000000, 4: 2000000, 5: 3000000}.get(code, 1000000) if abi >= 2 else 1000000
    boot_state = ('none', 'waiting', 'switched', 'rescued')[(v[0] >> 21) & 3] if abi >= 2 else 'none'
    return dict(id=v[0] & 0xFF, nv_id=(v[0] >> 8) & 0xFF,
                devcfg_state=('default', 'override', 'invalid', 'absent')[(v[0] >> 16) & 3],
                abi=abi, boot_baud=boot, boot_state=boot_state, baud=v[1] & ~1, baud_unconfirmed=bool(v[1] & 1),
                uart=dict(pe=v[2], fe=v[3], ne=v[4], ore=v[5], rx_overflow=v[6], tx_abort=v[7]),
                replies=dict(direct=v[8], chained=v[9], fallback=v[10], slotted=v[11], superseded=v[12]),
                statuses_seen=v[13], deferrals=v[14], baud_switches=v[15] & 0xFFFF, baud_reverts=v[15] >> 16)


def decode_reset(raw):
    """Read 1112 (fast11+). A hang the firmware caught (main loop stalled > 250 ms, a fault, a DMA stop
    failure) or a watchdog reset reboots the APPLICATION once it has run healthy for 2 s; it comes back OFF. Before
    that (start-up), or at the 5th hang in a row within 60 s of boot, it goes to the loader instead (recover).
    detail = the exception number of a fault. app_reboots_armed = the boot-time loader request is cleared, i.e. a hang
    now reboots the application. record = the cause came from the firmware's own reset record (else from RCC flags).
    iwdg_update_timeout (fast15+; always False on older images) = the independent watchdog never confirmed its settings
    at start-up, so it runs at its reset default (about 0.5 s) instead of its configured timeout; diagnostic only."""
    w0, hangs, quick = struct.unpack('<3I', raw)
    reason = RESET_REASONS.get(w0 & 0xFF, f'code {w0 & 0xFF}')
    return dict(reason=reason, hang=reason in HANG_RESETS, detail=(w0 >> 8) & 0xFF,
                rcc_flags=[n for b, n in RCC_FLAGS if (w0 >> 16) & (1 << b)], record=bool(w0 >> 24 & 1),
                app_reboots_armed=bool(w0 >> 25 & 1), iwdg_update_timeout=bool(w0 >> 26 & 1), hang_reboots=hangs,
                quick_hangs=quick)


def decode_reply_timing(raw: bytes) -> dict[str, int]:
    """Decode the firmware's shared 16- or 24-byte reply timing block."""
    if len(raw) not in (16, 24):
        raise InvalidArgument(f'reply timing received {len(raw)} bytes, expected 16 or 24')
    direct, armed, chained, primask, *extra = struct.unpack(f'<{len(raw) // 4}I', raw)
    timing = dict(direct_max_us=direct, chained_max_us=chained, primask_max_us=primask)
    if armed:                                  # later releases reserve this word and return zero
        timing['direct_armed_max_us'] = armed
    if extra:
        timing['predecessor_done_max_us'], timing['late_chains'] = extra
    return timing


def decode_motion(raw):
    """Read 1088 (firmware/motion.h). Torques in Nm (Q23), velocity in rad/s (v_hat, Q16), duty -1..1.
    tau_motor: electromagnetic torque referred to the output, K*V*d - b(d)*v_hat, fixed constants (fit to
    hardware runs).
    tau_out: torque at the horn, tau_motor - J_rotor*a_ref - loss(v, |tau_out|), with a_ref the PLANNED acceleration
    of the running profile (quintic; 0 for linear) and 0 otherwise (hold, steps, open-loop duty, OFF). During
    planned moves it approximates the load torque at the horn; during steps, open-loop or external pushes it includes
    the rotor's inertia torque J_rotor*alpha, and a tracking error shows as J_rotor*(a_ref - a). Unreliable near zero
    speed (stiction, backlash).
    USE tau_out while holding, at slow or steady speed, and on planned (quintic) moves the motor can follow
    (constant speed within a few mNm at 35 % duty, -48..+28 mNm at 85 %; 450 ms quintic rms 44-54 mNm).
    NOT during steps, saturated moves (planned acceleration not achieved; 150 ms quintic rms 288-330 mNm) or external
    pushes in fast motion: there J_rotor*alpha dominates (peaks 0.8-1.6 Nm). Braking (tau_out against v_hat) is
    amplified 1/(1 - C1) = 1.56x by the load-dependent loss term.
    current_ma: |I| with the sign of the duty, an approximation (regeneration can reverse it).
    Both torques are 0 while OFF."""
    pos, v, tm, to, cur, pwm = struct.unpack('<iiiihh', raw)
    return dict(position_counts=pos, velocity_rad_s=v / 65536.0, tau_motor_nm=tm / TORQUE_Q,
                tau_out_nm=to / TORQUE_Q, current_ma=cur, pwm=pwm, duty=pwm / 480.0)


def decode_release_id(raw):
    """Read 1120 (fast12+): word 0 = release number (bits 0..15) | variant << 16 (RELEASE_VARIANTS) | ABI << 24
    (the same ABI byte as read 1000), word 1 = source ID (the first 4 bytes of the release's source-tree SHA-256),
    words 2 and 3 reserved (0)."""
    w0, w1, _, _ = struct.unpack('<4I', raw)
    code = (w0 >> 16) & 0xFF
    variant = RELEASE_VARIANTS[code] if code < len(RELEASE_VARIANTS) else f'code {code}'
    return dict(number=w0 & 0xFFFF, variant=variant, abi=w0 >> 24, source_id=w1)


def encode_set_id(new_id):
    """Write 1144/8: the new ID 0..252, or SET_ID_DROP (0xFF) to drop the logged ID."""
    if type(new_id) is not int or not (0 <= new_id <= 252 or new_id == SET_ID_DROP):
        raise InvalidArgument(f'new ID {new_id!r}: use an integer 0..252 (253 and 254 are not servo IDs)')
    return SET_ID_MAGIC + bytes([new_id, 0, 0, 0])


def decode_id_log(raw):
    """Read 1144/8: dict(log_id (None when no ID is logged), source of the effective ID 'nv' / 'devcfg' / 'log',
    used, free records (the page is shared with the saved rate from fast18), formatted (the page has its header),
    ecc_seen, log_writable (fast18's WRP report: True = the page can be written; False = an option-byte write
    protection covers it, so every 1144/1148 write answers 7; None = not reported, fast17), wrp_areas (the protection
    areas that cover it: 'A', 'B'))."""
    log_id, source, used, free, page, wrp = struct.unpack('<BBHHBB', raw)
    areas = tuple(name for bit, name in ((1, 'A'), (2, 'B')) if wrp & bit) if wrp & 0x80 else ()
    return dict(log_id=None if log_id == SET_ID_DROP else log_id,
                source=ID_SOURCES[source] if source < len(ID_SOURCES) else f'code {source}', used=used, free=free,
                formatted=bool(page & 1), ecc_seen=bool(page & 2),
                log_writable=(not areas) if wrp & 0x80 else None, wrp_areas=areas)


def encode_save_baud(bps):
    """Write 1148/8 (fast18+): save `bps` as the start-up rate, or clear it with None. The servo accepts only its
    current, confirmed rate (switch with 844 first, then save)."""
    if bps is None:
        code = 0xFF
    elif type(bps) is int and bps in RATE_CODES:
        code = RATE_CODES[bps]
    else:
        raise InvalidArgument(f'baud {bps!r}: use one of {", ".join(map(str, BAUD_RATES))} (an integer), or None to '
                              f'clear the saved rate')
    return SAVE_BAUD_MAGIC + bytes([SAVE_BAUD_KIND, code, 0, 0])


def encode_driver_options(brake, fault_check):
    """Write 1156/1 (fast19+): bit 0 brake at zero duty (260 = 0, 268 = 0; not 264 = 0), bit 1 the PA12 driver-fault
    check."""
    return bytes([(DRIVER_BRAKE if brake else 0) | (DRIVER_FAULT_CHECK if fault_check else 0)])


def decode_driver_status(raw):
    """Read 1156/16 (fast19+): dict(brake, fault_check = the two options, checked = control ticks checked with the
    driver gate high since the last write, lows = PA12 low samples among them, run = the current run of lows,
    run_max = the longest run; 51 in a row latch fault 'driver')."""
    if len(raw) != 16:
        raise InvalidArgument(f'driver status is 16 bytes, got {len(raw)}')
    options, checked, lows, runs = struct.unpack('<4I', raw)
    return dict(brake=bool(options & DRIVER_BRAKE), fault_check=bool(options & DRIVER_FAULT_CHECK), checked=checked,
                lows=lows, run=runs & 0xFFFF, run_max=runs >> 16)


def decode_baud_settings(raw):
    """Read 1148/4 (fast18+): dict(saved = the saved start-up rate or None, startup = the rate this power cycle started
    at, source = where that came from: 'log' (a saved rate), 'devcfg' (the device block) or 'default' (1 Mbaud; also a
    device block that says 1M), boot_state = the 1 Mbaud start-up window: 'none' (start-up rate 1M), 'waiting' (open),
    'switched' (closed, now at the start-up rate) or 'rescued' (a PING or an 844 kept 1M / set the rate))."""
    saved, startup, source, state = struct.unpack('<4B', raw)

    def rate(code):
        return BAUD_RATES[code] if code < len(BAUD_RATES) else None
    return dict(saved=rate(saved), startup=rate(startup) or 1_000_000,
                source=BAUD_SOURCES[source] if source < len(BAUD_SOURCES) else f'code {source}',
                boot_state=BOOT_STATES[state] if state < len(BOOT_STATES) else f'code {state}')


def decode_lease(raw):
    """Read 1072/16: {ms, action word, state | expiries << 8, ms since the last renewal}."""
    ms, act, st, age = struct.unpack('<4I', raw)
    state = st & 0xFF
    if act not in (0, 1) or state not in (0, 1, 2):
        raise InvalidArgument(f'lease readback contains an unknown action or state ({act}, {state})')
    return dict(ms=ms, action='hold' if act else 'off', state=('off', 'running', 'expired')[state],
                expiries=st >> 8, since_renewal_ms=age)


# --- the firmware's motion model in floating point, for analysis and the simulator --------------------------
# Specified: K 0.1240 Nm/V, b0 0.0556, bdrop 0.0508 Nm s/rad, kq 0.00422 Nm/(rad/s)^2, C0 0.0096 Nm, C1 0.36,
# J_rotor 1.80e-3 kg m^2, knee 0.05 rad/s (fit to hardware runs, horn only, <= 50 % duty at constant speed).
# Below are the firmware's fixed-point values of those (firmware/motion.h), so this mirror reproduces what
# the servos report (within the firmware's rounding, a few tens of uNm).
MOTION_K = 2219 * 480000 / 1024 / TORQUE_Q
MOTION_B0, MOTION_BDROP, MOTION_KQ = 1822 / GAIN_Q, 1665 / GAIN_Q, 35400 / TORQUE_Q
MOTION_C0, MOTION_C1, MOTION_J_ROTOR, MOTION_VEPS = 80531 / TORQUE_Q, 23593 / 65536, 15099 / TORQUE_Q, 3277 / 65536


def motion_model(pwm, volts, v_rad_s, a_ref_rad_s2=0.0, enabled=True):
    """(tau_motor_nm, tau_out_nm) the firmware reports for this duty (-480..480), supply, velocity and PLANNED
    acceleration (the running profile's, else 0). tau_out = tau_motor - J_rotor*a_ref - s*(C0 + KQ*v^2 + C1*|tau_out|),
    solved exactly."""
    if not enabled:
        return 0.0, 0.0
    d = pwm / 480.0
    v = max(-32.0, min(32.0, v_rad_s))
    tm = MOTION_K * min(volts, 9.0) * d - (MOTION_B0 - MOTION_BDROP * abs(d)) * v
    s = (1.0 if v > 0 else -1.0) if abs(v) >= MOTION_VEPS else v / MOTION_VEPS
    t = tm - MOTION_J_ROTOR * a_ref_rad_s2 - s * (MOTION_C0 + MOTION_KQ * v * v)
    return tm, t / (1.0 + s * MOTION_C1 * (-1.0 if t < 0 else 1.0))


# --- encoders -----------------------------------------------------------------------------------------------
def _pack(what, fmt, *values):
    try:
        return struct.pack(fmt, *values)
    except struct.error as e:
        raise InvalidArgument(f'{what} value out of range ({e}): check the arguments') from None


def encode_protections(current_ma, temperature_c, vmax_dv):
    """Write 848/12 (OFF only): I2t RMS current limit mA (0 = off, <= 100000), temperature limit degrees C (20..100),
    upper supply-voltage limit in 0.1 V (50..80; 50..70 before release 17)."""
    return _pack('protections', '<3I', current_ma, temperature_c, vmax_dv)


def decode_protections(raw):
    """Read 848/16: the three limits as written (encode_protections) and the live I2t RMS current estimate, mA."""
    current_ma, temperature_c, vmax_dv, rms_ma = struct.unpack_from('<4I', raw)
    return dict(current_ma=current_ma, temperature_c=temperature_c, vmax_dv=vmax_dv, rms_ma=rms_ma)


def encode_comp(words):
    """Write 324/40: the nine compensation words (c0 Q23, c1 Q16, b Q15, ja Q23, veps Q16, boost Q23, boost ticks,
    jfb Q23, afilt_shift | fast_accel << 8) and the CMP1 magic. The firmware checks the bounds (error 4)."""
    return _pack('compensation', '<9iI', *words, COMP_MAGIC)


def decode_comp(raw):
    """Read 324/40: (the nine words encode_comp writes, the compensation torque added at the last tick in N*m Q23)."""
    *words, torque_q24 = struct.unpack_from('<10i', raw)
    words[6] &= 0xFFFFFFFF
    words[8] &= 0xFFFFFFFF
    return tuple(words), torque_q24


def decode_daq_record(raw):
    """One 32-byte DAQ record (app.c app_record), or None for the all-zero fill after the last queued one: t_us (the
    tick's microsecond clock, wraps every 2^32 us), counts (position), qd_q16 / vd_q16 (the reference position, rad Q16
    in the firmware's counts frame, and velocity, rad/s Q16), v_hat_q16 (estimated velocity), torque_q24 (the requested
    output torque, N*m Q23), command / actual (duty, -480..480), a_hat_q4 (estimated acceleration, rad/s^2 Q4) and
    flags (controller bits: 1 quantized, 2 saturated, 4 blanked, 8 limited, 16 driver reject, 32 observation reject,
    64 resync; 0x4000 encoder coast; 0x8000 a fault was latched)."""
    if not any(raw):
        return None
    t, counts, qd, vd, v_hat, torque, command, actual, a_hat, flags = struct.unpack('<Ii4ihhhH', raw)
    return dict(t_us=t, counts=counts, qd_q16=qd, vd_q16=vd, v_hat_q16=v_hat, torque_q24=torque, command=command,
                actual=actual, a_hat_q4=a_hat, flags=flags)


def decode_daq_counters(raw):
    """Status words 108 and 112: drops since the last ARM, records queued, the control period in us."""
    drops, word = struct.unpack_from('<2I', raw)
    return dict(drops=drops, queued=word & 0xFFFF, period_us=word >> 16)


PD_CONFIG_WORDS = ('token', 'epoch', 'configured', 'kp_q16', 'kd_q16', 'gain_q24', 'torque_limit_q24', 'est_k0',
                   'est_k1', 'est_k2', 'deadzone_q20', 'resync_q20', 'lead_ticks', 'nominal_q24')


def decode_pd_config(raw):
    """Read 704/56: the PD configuration as the firmware holds it. kp_q16/kd_q16 are the live gains (328 replaces
    them); configured is 0 until the first accepted 320 write after power-up."""
    words = struct.unpack_from('<3I2i2I3I2i1Ii', raw)
    return dict(zip(PD_CONFIG_WORDS, words))


def encode_target(counts, duration_ticks, profile):
    """Write 256/16: profile 0 = quintic, 1 = linear; duration in 2 kHz ticks (1 = step)."""
    return _pack('target', '<iIII', counts, duration_ticks, profile, 0)


def encode_release_id(number, variant, abi, source_id):
    """The 16 bytes read 1120 returns for this release (see decode_release_id; the simulator answers with them)."""
    if variant not in RELEASE_VARIANTS:
        raise InvalidArgument(f'release variant {variant!r}: use one of {", ".join(RELEASE_VARIANTS)}')
    if not (type(number) is int and 0 <= number <= 0xFFFF and type(abi) is int and 0 <= abi <= 0xFF):
        raise InvalidArgument(f'release number {number!r} / ABI {abi!r}: use 0..65535 and 0..255')
    return _pack('release ID', '<4I', number | RELEASE_VARIANTS.index(variant) << 16 | abi << 24, source_id, 0, 0)


def encode_gains(kp, kd):
    """Write 328/8: live gains, Q15 (N*m/rad, N*m*s/rad)."""
    try:
        q = round(kp * GAIN_Q), round(kd * GAIN_Q)
    except (TypeError, ValueError, OverflowError):
        raise InvalidArgument(f'gains kp {kp!r}, kd {kd!r}: use finite numbers') from None
    return _pack('gains', '<ii', *q)


def encode_lease(ms, action):
    """Write 1072/12: ms 0..60000 (0 = off); action 'off' or 'hold'."""
    if not isinstance(action, str) or action not in LEASE_ACTIONS:
        raise InvalidArgument(f"lease action {action!r}: use 'off' or 'hold'")
    if type(ms) is not int or not 0 <= ms <= LEASE_MAX_MS:
        raise InvalidArgument(f'lease ms {ms!r}: use an integer 0..60000 (0 = no lease)')
    return struct.pack('<III', ms, LEASE_ACTIONS[action], LEASE_MAGIC)


def pd_config(kp, kd, token, gain=K_NM_PER_V, limit=TORQUE_LIMIT):
    """Write 320/48 (OFF only). token: non-zero u32 that must differ from the previous accepted one."""
    if not (0 <= kp <= 100 and 0 <= kd <= 4 and 0 < gain <= 2 and 0 < limit <= 4):
        raise InvalidArgument(f'PD config kp {kp!r}, kd {kd!r}, gain {gain!r}, limit {limit!r}: the firmware accepts '
                              f'0 <= kp <= 100, 0 <= kd <= 4, 0 < gain <= 2, 0 < limit <= 4')
    if type(token) is not int or not 0 < token < 2**32:
        raise InvalidArgument(f'PD config token {token!r}: use a non-zero 32-bit integer')
    return struct.pack('<IiiIIIIIiiII', token, round(kp * GAIN_Q), round(kd * GAIN_Q), round(gain * TORQUE_Q),
                       round(limit * TORQUE_Q), *EST_KF30, 0, 16 << 20, 1, CONFIG_MAGIC)
