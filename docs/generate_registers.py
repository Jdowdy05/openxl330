"""Generate registers.md from the public register map."""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from openxl330 import registers as r


def render() -> str:
    # Numeric literals cover sizes and addresses documented in registers.py without named constants.
    rows = (
        (0, 64, "R", "Device identity view. Model at 0–1, firmware version at 6, effective ID at 7, and live baud index at 8."),
        (r.TORQUE_ENABLE, 1, "W", "Torque control. 1 requests ARM and 0 turns torque OFF."),
        (*r.STATUS, "R", "Status block. Includes torque state, readiness, fault bits, position, supply voltage, temperature, and worst tick time."),
        (r.LED, 1, "W", "Status LED. 1 is on and 0 is off."),
        (r.CLEAR_FAULTS, 1, "W", "Write `0x5A` to clear faults while torque is OFF and the sensor is healthy."),
        (*r.MARKER, "R", f"Firmware signature, beginning with `{r.FW231_MARKER.decode('ascii')}`."),
        (224, 32, "R", "First-trip diagnostic record. Logging images only."),
        (*r.TARGET, "R/W", f"Signed encoder counts, duration in {r.TICK_HZ:,} Hz ticks, profile (0 for quintic or 1 for linear), then a reserved zero word. One tick requests a step. The profile word reads zero."),
        (r.DUTY, 4, "W", f"Signed open-loop duty from −{r.DUTY_FULL} to +{r.DUTY_FULL}. The signed 32-bit minimum returns to PD control."),
        (r.TORQUE, 4, "W", "Torque command (release 16, ABI 4): signed output torque at the horn in N·m as Q23, passed through the gear-train compensation. The signed 32-bit minimum returns to PD control, holding where the shaft is. Kept while OFF and applied at the next ARM."),
        (r.TORQUE_RAW, 4, "W", "Raw torque command (release 16, ABI 4): signed motor torque referred to the output in N·m as Q23, with no compensation. The signed 32-bit minimum returns to PD control."),
        (r.PD_CONFIG, 48, "W", "PD and estimator configuration. Write while torque is OFF and read back at the PD configuration status block."),
        (*r.COMP, "R/W", "Primary gear-train compensation settings. The final word returns the current compensation contribution on read and carries the settings signature on write."),
        (r.GAINS, 8, "W", "Live Kp and Kd as signed Q15 values in N·m/rad and N·m·s/rad."),
        (640, 64, "R", "Controller snapshot. Includes reference, motion, duty and observer state. Word 4 is the requested output torque after the limit (Q23); word 5's high half is the applied duty; word 9 holds the controller flags (2 saturated, 8 limited); word 13 bit 1 is duty mode and bits 2–3 the torque mode (0 PD, 1 compensated, 2 raw)."),
        (*r.PD_CONFIG_READ, "R", "PD configuration status and readback, including the configured flag, token and gains."),
        (r.DAQ_DECIMATION, 4, "R/W", "DAQ decimation (logging images): a record every 1–4 control ticks, 4 after every boot. Write while torque is OFF; a write empties the ring."),
        (r.BAUD, 4, "R/W", "Live baud in bit/s. Bit 0 is set while a switch is unconfirmed. Accepts 1000000, 2000000 or 3000000 on write; release 18 also 9600, 57600, 115200 and 4000000. The servo switches after its reply; the first valid frame at the new rate confirms it, and an unconfirmed switch reverts after 2 s. On release 18, an accepted write inside the 200 ms start-up window (see 1148) also ends the window."),
        (r.PROTECT, "12 W / 16 R", "R/W", "Current, temperature and voltage protection settings. Write while torque is OFF. The extra read word gives filtered RMS current."),
        (852, 16, "R", "Deadline misses. Total, current window, worst window, and packed miss limit and window size."),
        (856, "24 or 32", "R", "Sample-budget counters for sensing and encoder quality; 32 bytes add the sensor reacquisitions and rejected candidates. Logging images only."),
        (*r.BUSDIAG, "R", "Bus identity and diagnostics, including the ABI, UART errors, reply counters, and baud switches and reversions. Word 0 bits 18–20 hold the start-up rate code this power cycle (the stock codes 0–6 on release 18) and bits 21–22 the start-up window state, as read 1148."),
        (*r.DEVBLOCK, "R", "Program device block. Firmware installed by another tool may carry an ID, label or boot baud override here."),
        (r.TIMING[0], f"4 W / 16, {r.REPLY_TIMING[1]}, {r.TIMING[1]}, 48 or 52 R", "R/W", "Reply timing maxima in microseconds. Reads of 24 bytes or more also include predecessor completion timing and late-chain count. Four zero bytes on write reset the timing counters (logging images only). Release 18 performance images answer only the 16 and 24 B reads."),
        (r.LEASE, "12 W / 16 R", "R/W", f"Optional command lease, from 0 (disabled) to {r.LEASE_MAX_MS:,} ms. Read back the configured action, state, expiry count and time since renewal."),
        (r.HEARTBEAT, 1, "W", "Renew an active command lease by an addressed write or Sync Write row."),
        (r.FSR_COUNTERS[0], f"4 W / 16, 24, 32 or {r.FSR_COUNTERS[1]} R", "R/W", "Fast Sync Read counters (release 18: logging images only). A write changes the reply gap in microseconds until reboot (logging images only)."),
        (1084, 1, "W", "Fast-start path switch. 1 enables it and 0 disables it until reboot. Logging images only."),
        (*r.MOTION, "R", "Position, estimated velocity, estimated torques, approximate signed current, and applied duty. See [torque estimates](torque.md)."),
        (*r.LAST_RESET, "R", "Last-reset reason, reset flags and hang counts. Available from fast11."),
        (*r.RELEASE_ID, "R", "Release number, variant, ABI, and source identifier. Available from fast12."),
        (*r.LOADER_DIGEST, "R", "Retained loader CRC-32 and covered byte count. Available from fast12."),
        (r.SET_ID[0], r.SET_ID[1], "R/W", "Set the ID (release 17, ABI 5). Write `SID1`, the new ID (0–252, or 255 to drop the logged ID) and three zero bytes, addressed to the servo while torque is OFF. The reply comes from the old ID, and the new ID answers right after it. A broadcast or Sync Write is ignored. Reads give the logged ID (255 if none), where the effective ID comes from (0 the stock ID, 1 the device block, 2 the log), the records used and free (16-bit each), then a flags byte (bit 0 page formatted, bit 1 a flash ECC error seen) and, from release 18, the write-protection byte: 0x80 = reported and writable; bit 0 or 1 = option-byte WRP area A or B covers the page, so writes answer error 7 (0 on release 17: not reported)."),
        (r.SETTINGS, 8, "W", "Save the start-up rate (release 18 performance images, ABI 6). Write `SET1`, kind 2, the stock code of the rate the servo runs at now (0 9600, 1 57600, 2 115200, 3 1M, 4 2M, 5 3M, 6 4M) or 255 to clear, and two zero bytes, while torque is OFF; unicast or broadcast. Error 5: wrong size; 4: wrong magic, kind, padding or a code other than the current rate; 7: armed, a switch pending or unconfirmed, the start-up window still open, a flash failure, or the page write-protected. The logging images answer 7. The same settings-log page as 1144 holds it, so the rate survives a reinstall."),
        (r.SETTINGS, 4, "R", "Start-up rate (release 18 performance images; the logging images answer 4). Bytes: the saved code (255 if none); the code this power cycle started at; its source (0 default 1 Mbaud, 1 the device block, 2 the saved rate; a device block that sets 1 Mbaud also reads 0); the start-up window (0 none, 1 open, 2 closed and switched, 3 rescued: a PING to this ID or 0xFE, or an accepted 844, kept 1 Mbaud or set the rate). Precedence at power-up: saved rate, then the device block, then 1 Mbaud. When the result is not 1 Mbaud the servo listens at 1 Mbaud for 200 ms first."),
        (r.VOLTAGE_PROTECTION, 1, "R/W", "Upper-voltage protection (release 17). 1, the default at every boot, trips at the upper limit (up to 8.0 V) and warns above 7.0 V; status word 3 bit 0 is the warning, and it clears at 6.8 V. 0 turns off both, and status word 3 bit 1 reads 1. Writable while torque is on."),
        (r.DRIVER_OPTIONS, "1 W / 16 R", "R/W", "Driver options (release 19, ABI 7), RAM, both off after every boot. Write 1 byte while torque is OFF: bit 0 brake at zero duty (260 = 0 or 268 = 0, not 264 = 0; braking current is not in the current reading or the I2t shutoff), bit 1 the driver-fault check (51 lows in a row latch fault 2048 'driver'; a real driver cut-out has not been seen on hardware). A write zeroes the counters. Read 16 bytes: options, ticks checked, fault-line lows, run, longest run. Releases before 19 answer 7 on write and 4 on read."),
        (r.DAQ_DRAIN, f"{r.DAQ_RECORD_BYTES} × n", "R", f"Drain n data-acquisition records (n ≤ {r.DAQ_READS} per read), oldest first; slots past the last queued record read as zeros. Logging images only: `registers.decode_daq_record` has the layout, and `Servo.daq_drain` decodes it. Status words 108 and 112 give the drop count and the records queued."),
    )
    heading = """# Firmware registers

This reference follows the application register map in [`openxl330.registers`](../src/openxl330/registers.py).
Addresses and sizes are in bytes. Multi-byte values use little-endian order. R means read, W means write, and R/W allows both.
Firmware variants and older releases can expose fewer diagnostics. Where operations share an address, use the size for the operation you want.

Use the [Python API](api.md) for joint coordinates and normal torque control. An ARM write at address 64 uses the stored target. The API samples position and writes a hold target before arming.

<!-- Generated by docs/generate_registers.py. -->

| Address | Size (bytes) | Access | Meaning |
| ---: | :--- | :---: | --- |
"""
    return heading + "".join(f"| {address} | {size} | {access} | {meaning} |\n" for address, size, access, meaning in rows)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="check the existing reference without changing it")
    args = parser.parse_args()
    target = Path(__file__).with_name("registers.md")
    content = render()
    if args.check:
        if not target.is_file() or target.read_text(encoding="utf-8") != content:
            print("docs/registers.md is out of date. Run python docs/generate_registers.py.", file=sys.stderr)
            return 1
    else:
        target.write_text(content, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
