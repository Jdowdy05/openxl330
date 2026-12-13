"""fast18: every mutant of the saved-baud wiring in firmware/main.c (write/read 1148, start-up precedence,
rescue filter, 9600 stall allowance and frame gap, release) must make a tests/test_fw231_main.c fast18 case fail."""
import os, pathlib, shutil, subprocess, sys, tempfile
ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = (ROOT / 'firmware/main.c').read_text()
CASES = ['baud-844-rates', 'commit-save', 'commit-errors', 'commit-clear', 'commit-broadcast-mixed'] + \
        [f'boot-precedence-{k}' for k in range(4)] + [f'rescue-ping-only-{k}' for k in range(4)] + \
        ['commit-while-rescued', 'slow-long-reply', 'release-19', 'set-id', 'set-id-wrp', 'set-id-guards']
MUTANTS = {
    'no stall allowance during the send': ('main_stall_allow_us=bus_wire_us(pending_size,baud.current);', 'main_stall_allow_us=0u;'),
    'stall check ignores the allowance': ('>MAIN_STALL_US+main_stall_allow_us)', '>MAIN_STALL_US)'),
    'frame gap fixed at 3 ms': ('if(!rx_held){if((have||skip_left)&&(uint32_t)(now-last_byte_us)>=bus_frame_gap_us(baud.current))',
                                'if(!rx_held){if((have||skip_left)&&(uint32_t)(now-last_byte_us)>=3000u)'),
    'frame gap fixed at 3 ms on receive': ('if(rxn){if((have||skip_left)&&(uint32_t)(now-last_byte_us)>=bus_frame_gap_us(baud.current))',
                                           'if(rxn){if((have||skip_left)&&(uint32_t)(now-last_byte_us)>=3000u)'),
    'any frame rescues': ('if(instruction==1u&&(frame[4]==bus_id||frame[4]==0xfeu))bus_baud_rescue(&baud);', 'bus_baud_rescue(&baud);'),
    'a PING to any ID rescues': ('if(instruction==1u&&(frame[4]==bus_id||frame[4]==0xfeu))bus_baud_rescue(&baud);', 'if(instruction==1u)bus_baud_rescue(&baud);'),
    'broadcast PING does not rescue': ('if(instruction==1u&&(frame[4]==bus_id||frame[4]==0xfeu))bus_baud_rescue(&baud);', 'if(instruction==1u&&frame[4]==bus_id)bus_baud_rescue(&baud);'),
    'saved rate ignored at boot': ('if(saved!=IDLOG_NONE){boot_bps=bus_baud_bps(saved);baud_source=2u;}', ''),
    'device block wins over the log': ('if(saved!=IDLOG_NONE){', 'if(saved!=IDLOG_NONE&&!baud_source){'),
    'source not reported': ('baud_source=boot_bps!=BUS_BOOT_BAUD;', 'baud_source=0u;'),
    '1148 any value saved': ('(in[5]!=IDLOG_NONE&&in[5]!=bus_baud_code(baud.current))', '(in[5]>6u&&in[5]!=IDLOG_NONE)'),
    '1148 clear refused': ('(in[5]!=IDLOG_NONE&&in[5]!=bus_baud_code(baud.current))', '(in[5]!=bus_baud_code(baud.current))'),
    '1148 kind unchecked': ('||in[4]!=2u||', '||'),
    '1148 padding unchecked': ('in[4]!=2u||in[6]||in[7]||(', 'in[4]!=2u||('),
    '1148 magic unchecked': ('get32(in)!=0x31544553u||', ''),
    '1148 size unchecked': (' if(n!=8u)return 5;\n if(get32(in)!=0x31544553u', ' if(get32(in)!=0x31544553u'),
    '1148 accepted in the rescue window': ('if(baud.state!=BUS_BAUD_STABLE||baud.boot_state==BUS_BOOT_WAITING)return 7;', 'if(baud.state!=BUS_BAUD_STABLE)return 7;'),
    '1148 accepted while a switch is pending': ('if(baud.state!=BUS_BAUD_STABLE||baud.boot_state==BUS_BOOT_WAITING)return 7;', 'if(baud.boot_state==BUS_BOOT_WAITING)return 7;'),
    'commit while armed': ('return off?idlog_write(&id_log,type,v):7u;}', 'return idlog_write(&id_log,type,v);}'),
    'read 1148 reports the live rate': ('|((uint32_t)bus_baud_code(boot_bps)<<8)|', '|((uint32_t)bus_baud_code(baud.current)<<8)|'),
    'read 1148 boot state missing': ('|((uint32_t)baud.boot_state<<24);ok=n==4u;', ';ok=n==4u;'),
    'WRP not reported': ('out[7]=log_wrp;}', 'out[7]=0;}'),
    'WRP registers swapped': ('idlog_wrp(hw_read32(0x4002202cu),hw_read32(0x40022030u))', 'idlog_wrp(hw_read32(0x40022030u),hw_read32(0x4002202cu))'),
    'release 18': ('#define FW231_RELEASE 19u', '#define FW231_RELEASE 18u'),   # fast19: release 19 / ABI 7
    'ABI 6': ('#define FW231_ABI 7u', '#define FW231_ABI 6u'),
}
survived = []
with tempfile.TemporaryDirectory() as tmp:
    tmp = pathlib.Path(tmp)
    shutil.copytree(ROOT / 'firmware', tmp / 'firmware')
    (tmp / 'tests').mkdir()
    for f in ('test_fw231_main.c', 'run_fw231_main_native.sh'): shutil.copy(ROOT / 'tests' / f, tmp / 'tests' / f)
    (tmp / 'research').symlink_to(ROOT / 'research')
    # fast19: the unmutated source must pass the cases first (a stale case name fails every run, so every mutant
    # would count as killed).
    r = subprocess.run(['sh', str(tmp / 'tests/run_fw231_main_native.sh')] + CASES, capture_output=True, text=True, timeout=900,
                       env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
    if r.returncode != 0: sys.exit(f'unmutated main.c fails the saved-baud cases:\n{(r.stdout + r.stderr)[-2000:]}')
    for name, (old, new) in MUTANTS.items():
        if SRC.count(old) != 1: sys.exit(f'mutation anchor not unique: {name}')
        (tmp / 'firmware/main.c').write_text(SRC.replace(old, new))
        r = subprocess.run(['sh', str(tmp / 'tests/run_fw231_main_native.sh')] + CASES, capture_output=True, text=True, timeout=900,
                           env={**os.environ, 'ASAN_OPTIONS': 'detect_leaks=0'})
        if 'error:' in r.stderr and 'test_fw231_main' not in r.stderr: sys.exit(f'mutant failed to build: {name}\n{r.stderr[-2000:]}')
        killed = r.returncode != 0
        print(('killed   ' if killed else 'SURVIVED ') + name, flush=True)
        if not killed: survived.append(name)
if survived: sys.exit('main.c saved-baud mutants survived: ' + ', '.join(survived))
print(f'main.c saved-baud mutations: {len(MUTANTS)}/{len(MUTANTS)} killed')
