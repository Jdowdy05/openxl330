"""fast18 (v1.1 Stage 6): every mutant of the typed settings log in firmware/idlog.c must make tests/test_idlog.c fail."""
import os, pathlib, shutil, subprocess, sys, tempfile
ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = (ROOT / 'firmware/idlog.c').read_text()
MUTANTS = {
    're-format drops the other type': ('if (t != type && l->value[t] != IDLOG_NONE && !append(l, t, l->value[t])) goto fail;', ';'),
    're-format writes back the same type too': ('if (t != type && l->value[t]', 'if (l->value[t]'),
    'byte-3 check removed': ('(uint8_t)(r[1] ^ r[2]) == 0xffu && !r[3] && sealed(r)', '(uint8_t)(r[1] ^ r[2]) == 0xffu && sealed(r)'),
    'baud range off by one': ('{0, 252, 6}', '{0, 252, 7}'),
    'ID range off by one': ('{0, 252, 6}', '{0, 253, 6}'),
    'unknown type 3 accepted': ('type && type < IDLOG_TYPES &&', 'type && type <= IDLOG_TYPES &&'),
    'type 0 accepted': ('return type && type < IDLOG_TYPES', 'return type < IDLOG_TYPES'),
    'newest overall instead of per type': ('l->value[r[0]] = r[1];', 'l->value[1] = l->value[2] = IDLOG_NONE; l->value[r[0]] = r[1];'),
    'write-back not read back': ('    for (unsigned i = 0; i < 8u; i++) if (back[i] != r[i]) return false;\n', ''),
    'range not checked on write': ('    if (!known(type, value)) return 4;\n', '    if (!type || type >= IDLOG_TYPES) return 4;\n'),
    'WRP start bound off by one': ('if ((area[i] & 31u) <= page &&', 'if ((area[i] & 31u) < page &&'),
    'WRP end bound off by one': ('((area[i] >> 16) & 31u) >= page)', '((area[i] >> 16) & 31u) > page)'),
    'WRP end field unmasked': ('((area[i] >> 16) & 31u) >= page)', '(area[i] >> 16) >= page)'),
    'WRP start field unmasked': ('if ((area[i] & 31u) <= page &&', 'if (area[i] <= page &&'),
    'WRP area B ignored': ('for (unsigned i = 0; i < 2u; i++)', 'for (unsigned i = 0; i < 1u; i++)'),
    'WRP reported marker missing': ('uint8_t bits = 0x80u;', 'uint8_t bits = 0;'),
    'P1-L1: a failed write keeps the scanned values': ('    memcpy(l->value, keep, sizeof keep);   /* P1-L1', '    (void)keep;   /* P1-L1'),
    'WRP areas swapped': ('bits |= (uint8_t)(1u << i);', 'bits |= (uint8_t)(2u >> i);'),
}
flags = ['clang', '-std=c11', '-O1', '-g', '-w', '-fsanitize=address,undefined', '-fno-sanitize-recover=undefined', '-DAPP_ASYNC_TX=0',
         '-DSENSING_FAST_I2C=1']
survived = []
with tempfile.TemporaryDirectory() as tmp:
    tmp = pathlib.Path(tmp)
    shutil.copytree(ROOT / 'firmware', tmp / 'firmware')
    (tmp / 'research').symlink_to(ROOT / 'research')
    for name, (old, new) in MUTANTS.items():
        if SRC.count(old) != 1: sys.exit(f'mutation anchor not unique: {name}')
        (tmp / 'firmware/idlog.c').write_text(SRC.replace(old, new))
        exe = tmp / 'idlog'
        b = subprocess.run(flags + ['-I', str(tmp / 'firmware'), str(ROOT / 'tests/test_idlog.c'), str(tmp / 'firmware/idlog.c'),
                                    str(tmp / 'firmware/protocol.c'), '-o', str(exe)], capture_output=True, text=True)
        if b.returncode: sys.exit(f'mutant failed to build: {name}\n{b.stderr}')
        r = subprocess.run([str(exe)], capture_output=True, text=True, timeout=600, env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
        killed = r.returncode != 0
        print(('killed   ' if killed else 'SURVIVED ') + name)
        if not killed: survived.append(name)
if survived: sys.exit('settings log mutants survived: ' + ', '.join(survived))
print(f'settings log mutations: {len(MUTANTS)}/{len(MUTANTS)} killed')
