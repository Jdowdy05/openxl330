"""fast18 (v1.1 Stage 6): every mutant of the UART rate table and the scaled transmit limits in firmware/platform.c must make
tests/test_platform_uart.c fail."""
import os, pathlib, shutil, subprocess, sys, tempfile
ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = (ROOT / 'firmware/platform.c').read_text()
MUTANTS = {
    'TX limit fixed at 200 ms (fast17)': ('const uint32_t k = 1u + (uint32_t)size * uart_byte_us / UART_TX_TIMEOUT_US,', 'const uint32_t k = 1u,'),
    'byte time not tracked': ('    uart_byte_us = (10000000u + bps - 1u) / bps;\n', ''),
    'final REACK wait unscaled': ('    if (ok) ok = uart_wait(UART_REACK, UART_REACK, start, limit_us);', '    if (ok) ok = uart_wait(UART_REACK, UART_REACK, start, UART_TX_TIMEOUT_US);'),
    'divider rounded down': ('64000000u) + bps / 2u) / bps', '64000000u)) / bps'),
    '1M divider from 64 MHz': ('(bps == 1000000u ? 16000000u : 64000000u)', '64000000u'),
    '3M by formula (no OVER8 divider)': ('brr = bps == 3000000u ? UART_FAST_BRR : ', 'brr = '),
    '1M from SYSCLK': ('const uint32_t clksel = bps == 1000000u ? UART_CLKSEL : UART_FAST_CLKSEL,', 'const uint32_t clksel = UART_FAST_CLKSEL,'),
    '3M without OVER8': ('over8 = bps == 3000000u ? UART_FAST_OVER8 : 0u;', 'over8 = 0u;'),
    'unknown rate accepted': ('    if (!bus_baud_supported(bps)) return false;\n', '    if (!bps) return false;\n'),
}
flags = ['clang', '-std=c11', '-O1', '-g', '-w', '-fsanitize=address,undefined', '-fno-sanitize-recover=undefined', '-DAPP_ASYNC_TX=0',
         '-DSENSING_FAST_I2C=1', '-DPLATFORM_UART_TEST']
survived = []
with tempfile.TemporaryDirectory() as tmp:
    tmp = pathlib.Path(tmp)
    shutil.copytree(ROOT / 'firmware', tmp / 'firmware')
    (tmp / 'research').symlink_to(ROOT / 'research')
    for name, (old, new) in MUTANTS.items():
        if SRC.count(old) != 1: sys.exit(f'mutation anchor not unique: {name}')
        (tmp / 'firmware/platform.c').write_text(SRC.replace(old, new))
        exe = tmp / 'uart'
        b = subprocess.run(flags + ['-I', str(tmp / 'firmware'), str(ROOT / 'tests/test_platform_uart.c'), str(tmp / 'firmware/platform.c'),
                                    str(tmp / 'firmware/observability.c'), str(tmp / 'firmware/bus.c'), str(tmp / 'firmware/protocol.c'), '-o', str(exe)], capture_output=True, text=True)
        if b.returncode: sys.exit(f'mutant failed to build: {name}\n{b.stderr}')
        r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=600, env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
        killed = r.returncode != 0
        print(('killed   ' if killed else 'SURVIVED ') + name)
        if not killed: survived.append(name)
if survived: sys.exit('UART rate mutants survived: ' + ', '.join(survived))
print(f'UART rate/transmit-limit mutations: {len(MUTANTS)}/{len(MUTANTS)} killed')
