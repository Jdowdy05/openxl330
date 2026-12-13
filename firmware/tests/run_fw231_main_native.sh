#!/bin/sh
# Compile the production main loop, ISR, protocol and controller with synthetic
# peripherals. Run from any directory. Optional arguments select named cases.
set -eu
cd "$(dirname "$0")/.."
build_dir=$(mktemp -d "${TMPDIR:-/tmp}/fw231-main-test.XXXXXX")
trap 'rm -rf "$build_dir"' EXIT
trap 'exit 1' HUP INT TERM

"${CC:-clang}" -std=c11 -O1 -g -Wall -Wextra -Werror \
    -Wno-misleading-indentation -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
    -DAPP_ALLOW_MOTOR=1 -DAPP_FAST_START=1 -DAPP_LAB=0 -DPLATFORM_DEBUG_MARKS=0 \
    -DAPP_DEFAULT_COMP=1 -DAPP_BAM=0 -DAPP_DAQ=0 -DAPP_TUNE2=0 -DAPP_DIAG860=0 \
    -Ifirmware -Iresearch/calibration \
    tests/test_fw231_main.c firmware/app.c firmware/bam_native.c firmware/bus.c \
    firmware/deadline.c firmware/est32.c firmware/general_reference.c \
    firmware/joint_control.c firmware/motion.c firmware/observability.c \
    firmware/protocol.c firmware/torque.c firmware/idlog.c research/calibration/nv_read.c \
    research/calibration/xl330_calibration.c -o "$build_dir/test_fw231_main"
# fast18: the parser-reset counters are counted only with APP_DIAG860 (logging builds); a second binary runs the cases
# that name the reset path through them (parser-*, slow-long-reply) with the counters on (built only when one is asked for).
diag=0; [ "$#" -eq 0 ] && diag=1
for test_case do case "$test_case" in parser-*|slow-long-reply) diag=1;; esac; done
[ "$diag" = 1 ] && "${CC:-clang}" -std=c11 -O1 -g -Wall -Wextra -Werror \
    -Wno-misleading-indentation -fsanitize=address,undefined \
    -fno-sanitize-recover=undefined -fno-omit-frame-pointer \
    -DAPP_ALLOW_MOTOR=1 -DAPP_FAST_START=1 -DAPP_LAB=0 -DPLATFORM_DEBUG_MARKS=0 \
    -DAPP_DEFAULT_COMP=1 -DAPP_BAM=0 -DAPP_DAQ=0 -DAPP_TUNE2=0 -DAPP_DIAG860=1 \
    -Ifirmware -Iresearch/calibration \
    tests/test_fw231_main.c firmware/app.c firmware/bam_native.c firmware/bus.c \
    firmware/deadline.c firmware/est32.c firmware/general_reference.c \
    firmware/joint_control.c firmware/motion.c firmware/observability.c \
    firmware/protocol.c firmware/torque.c firmware/idlog.c research/calibration/nv_read.c \
    research/calibration/xl330_calibration.c -o "$build_dir/test_fw231_main_diag"

if [ "$#" -eq 0 ]; then
    set -- deadline-51 deadline-threshold deadline-overrun parser-fragmented parser-loss \
        parser-skip-loss goal-unicast-pending goal-sync-pending \
        goal-retry-ceiling goal-invalid goal-reference-race watchdog-main-loop-only loader-crc-cached lease-renew-torque lease-renew-other torque-writes-masked trimmed-registers-0 trimmed-registers-1 trimmed-registers-2 trimmed-registers-3 trimmed-registers-4 ping-model set-id set-id-wrp set-id-guards \
        baud-844-rates commit-save commit-errors commit-clear commit-broadcast-mixed boot-precedence-0 boot-precedence-1 \
        boot-precedence-2 boot-precedence-3 rescue-ping-only-0 rescue-ping-only-1 rescue-ping-only-2 rescue-ping-only-3 \
        commit-while-rescued slow-long-reply release-19 \
        driver-options-1156 driver-options-armed driver-check-trip driver-check-trip-armed driver-check-off driver-brake-on driver-brake-off
fi
for test_case do
    "$build_dir/test_fw231_main" "$test_case"
    case "$test_case" in parser-*|slow-long-reply) "$build_dir/test_fw231_main_diag" "$test_case";; esac
done
