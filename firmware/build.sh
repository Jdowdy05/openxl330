#!/bin/sh
# Builds the motor-enabled image.
# FW231 (multi-servo bus): + firmware/bus.c (chained group replies, baud, device block)
# and firmware/devcfg.c (the 32-byte device block linked at 0x080040C0).
# COMP=1 builds the PD-comp image into build/role-1-comp: boots OFF, gear-train cancellation loaded at power-up.
# LAB=1: extra diagnostic reads (976 command trace, 896 observation snapshot + its per-tick publish and idle stack scan,
# 864 DMA counters) and the boot/fault stage marks in retained RAM. Off by default to save flash.
# MOTION=0: leaves out the read-1088 motion block (on by default).
# FAST=0/1: fast start (chained / Fast Sync Read replies started from PendSV). Default on.
# BAM=1: native BAM profiles (write 272). Off by default to save flash.
# Every file except nv_read.c is built -Os. DAQ=1 / TUNE2=1 / DIAG860=1 put back the DAQ ring (1536/840/600), the live tunings 336/340 and read
# 860, all off in the performance images (the openxl330 host library does not use them; LOG=1 turns on the DAQ ring and read 860, not 336/340).
# IDLOG=0: leaves out the settings log (set ID 1144, saved baud 1148), so the image may use its page, 0x0800D800.
# With COMP=1 and the other defaults, LAB=1, BAM=1, DAQ=1, TUNE2=1, DIAG860=1 and LOG=1 each fit only with IDLOG=0.
# GEAR=77 (with COMP=1): the XL330-M077 BETA PD-comp image into build/role-1-comp-m077 (constants scaled
# from the M288, not measured; accepts only stock model 1190). Default GEAR=288 (XL330-M288).
# LOG=1 (openxl330 bundles performance + logging images): the logging build = DAQ=1 DIAG860=1
# (2 kHz DAQ ring and read 860 back; LAB stays 0), into build/role-1-comp-log or build/role-1-comp-m077-log.
set -eu
cd "$(dirname "$0")"
role=1
comp=${COMP:-0};dir="build/role-$role";[ "$comp" = 1 ] && dir="build/role-$role-comp";gear=${GEAR:-288};case "$gear" in 288) ;; 77) [ "$comp" = 1 ] || { echo "GEAR=77 needs COMP=1" >&2; exit 2; };dir="build/role-$role-comp-m077";; *) echo "GEAR must be 288 or 77" >&2; exit 2;; esac;log=${LOG:-0};daq=${DAQ:-$log};diag860=${DIAG860:-$log};[ "$log" = 1 ] && { [ "$comp" = 1 ] || { echo "LOG=1 needs COMP=1" >&2; exit 2; };[ "$daq$diag860" = 11 ] || { echo "LOG=1 means DAQ=1 DIAG860=1" >&2; exit 2; };dir="$dir-log"; };bam=${BAM:-0};lab=${LAB:-0};fast=${FAST:-1};motion=${MOTION:-1};rm -rf "$dir";mkdir -p "$dir"
for source in firmware/*.c research/calibration/xl330_calibration.c research/calibration/nv_read.c; do
 name=$(basename "$source" .c)
 set -- -Os
 if [ "$name" = nv_read ]; then
  # Boot-only journal scan. Keep the compact decoder out of line on Cortex-M0+.
  set -- -O2 -fno-inline-small-functions -fno-tree-dominator-opts
 fi
 arm-none-eabi-gcc -std=c11 "$@" -g -mcpu=cortex-m0plus -mthumb -ffreestanding -fno-builtin -fno-stack-protector -fdata-sections -ffunction-sections -fno-unwind-tables -fno-asynchronous-unwind-tables -fno-tree-loop-distribute-patterns -fstack-usage -Wall -Wextra -Werror -Wno-misleading-indentation -DAPP_ALLOW_MOTOR="$role" -DAPP_DEFAULT_COMP="$comp" -DAPP_BAM="$bam" -DAPP_LAB="$lab" -DPLATFORM_DEBUG_MARKS="$lab" -DAPP_FAST_START="$fast" -DAPP_MOTION="$motion" -DAPP_DAQ="$daq" -DAPP_TUNE2="${TUNE2:-0}" -DAPP_DIAG860="$diag860" -DAPP_GEAR="$gear" -DAPP_IDLOG="${IDLOG:-1}" -DFW_SOURCE_ID="${FW_SOURCE_ID:-0}u" -DAPP_ASYNC_TX=0 -DSENSING_FAST_I2C=1 -I firmware -I research/calibration -c "$source" -o "$dir/$name.o"
done
arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -nostdlib -Wl,--gc-sections,--no-undefined,-Map="$dir/candidate.map" -T firmware/controller.ld "$dir"/*.o -lgcc -o "$dir/candidate.elf"
arm-none-eabi-objcopy -O binary "$dir/candidate.elf" "$dir/candidate.bin"
arm-none-eabi-objdump -d "$dir/candidate.elf" > "$dir/candidate.disassembly.txt"
arm-none-eabi-nm -n "$dir/candidate.elf" > "$dir/candidate.symbols.txt"
arm-none-eabi-size "$dir/candidate.elf"
python3 -B tests/check_image.py "$dir/candidate.bin" $([ "${IDLOG:-1}" = 1 ] && echo --idlog)
