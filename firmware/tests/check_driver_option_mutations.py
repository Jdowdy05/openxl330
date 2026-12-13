"""fast19 driver options: mutation check.

Each mutant changes one rule of brake at zero (firmware/bridge.c, joint_control.c), the PA12 run check (driver_check.h) or
their main.c wiring (write/read 1156, the tick check, the release ID). tests/test_driver_options.c and, for the planner, the
run check and main.c, the fast19 cases of tests/run_fw231_main_native.sh must fail for every one of them. Run from the tree
root; needs clang.
"""
import os, shutil, subprocess, sys, tempfile

W = os.getcwd()
FL = ('-std=c11 -O1 -g -Wall -Wextra -Werror -Wno-misleading-indentation -fsanitize=address,undefined '
      '-fno-sanitize-recover=undefined -fno-omit-frame-pointer -DAPP_ASYNC_TX=0 -DSENSING_FAST_I2C=1').split()
UNIT = 'tests/test_driver_options.c firmware/bridge.c firmware/joint_control.c firmware/est32.c'.split()
MAIN_CASES = ['release-19', 'driver-options-1156', 'driver-options-armed', 'driver-check-trip', 'driver-check-trip-armed', 'driver-check-off',
              'driver-brake-on', 'driver-brake-off']
B, J, D, M = 'firmware/bridge.c', 'firmware/joint_control.c', 'firmware/driver_check.h', 'firmware/main.c'
MUTANTS = [
 (B, 'if (signed_high_ticks == 0 && !brake) bridge_disable();', 'if (signed_high_ticks == 0) bridge_disable();'),
 (B, 'if (signed_high_ticks == 0 && !brake) return true;', 'if (signed_high_ticks == 0) return true;'),
 (B, 'bool reverse = live && signed_high_ticks != 0 && negative_now != (signed_high_ticks < 0);',
     'bool reverse = negative_now && applied != 0 && ((applied < 0) != (signed_high_ticks < 0));'),     # fast18's rule
 (B, '} else if (live) {', '} else if (applied != 0) {'),
 (B, '    applied = 0;\n    live = false;\n}', '    applied = 0;\n}'),                                     # disable keeps live
 (B, 'if (!live) hw_write32(GPIOA + BSRR, GATE_PIN);', 'if (applied == 0) hw_write32(GPIOA + BSRR, GATE_PIN);'),
 (B, '        (signed_high_ticks != 0 &&\n', '        (1 &&\n'),                                          # zero checks PB2
 (B, '    applied = signed_high_ticks;\n    live = true;', '    applied = signed_high_ticks;'),
 (B, 'modify(GPIOA + PUPDR, (uint32_t)3u << 24, (uint32_t)1u << 24);', 'modify(GPIOA + PUPDR, (uint32_t)3u << 24, 0u);'),
 (B, 'modify(GPIOA + MODER, (uint32_t)3u << 24, 0u);', 'modify(GPIOA + MODER, (uint32_t)3u << 22, 0u);'),
 (B, '& FAULT_PIN) == 0u ? 2u : 0u', '& FAULT_PIN) != 0u ? 2u : 0u'),
 (B, '& GATE_PIN) != 0u ? 1u : 0u', '& PWM_PIN) != 0u ? 1u : 0u'),
 (B, 'void bridge_set_brake(bool on) { brake = on; }', 'void bridge_set_brake(bool on) { brake = !on; }'),
 (J, 'return s->brake&&permit&&!s->terminal&&s->history>=3;', 'return s->brake&&!s->terminal&&s->history>=3;'),
 (J, 'return s->brake&&permit&&!s->terminal&&s->history>=3;', 'return s->brake&&permit&&!s->terminal;'),
 (J, 'return s->brake&&permit&&!s->terminal&&s->history>=3;', 'return s->brake&&permit&&s->history>=3;'),
 (J, 'return s->brake&&permit&&!s->terminal&&s->history>=3;', 'return permit&&!s->terminal&&s->history>=3;'),
 (J, 'if(!p&&joint_off(s)&&!holds_zero(s,permit)){', 'if(!p&&joint_off(s)){'),
 (J, 'if(!plan.pwm&&joint_off(s)&&!holds_zero(s,permit))return false;', 'if(!plan.pwm&&joint_off(s))return false;'),
 (D, 'return c->run >= DRV_FAULT_RUN;', 'return c->run > DRV_FAULT_RUN;'),
 (D, '#define DRV_FAULT_RUN 51u', '#define DRV_FAULT_RUN 50u'),
 (D, 'if (!pa12_low) { c->run = 0u; return false; }', 'if (!pa12_low) { return false; }'),
 (D, 'if (!gate_high) { c->run = 0u; return false; }', 'if (!gate_high) { return false; }'),
 (D, '    if (!gate_high) { c->run = 0u; return false; }\n    if (c->checked != UINT32_MAX) c->checked++;',
     '    if (c->checked != UINT32_MAX) c->checked++;\n    if (!gate_high) { c->run = 0u; return false; }'),
 (D, 'if (c->run != 0xffffu) c->run++;', 'c->run++;'),
 (D, 'if (c->lows != UINT32_MAX) c->lows++;', 'c->lows++;'),
 (D, 'if (c->run > c->run_max) c->run_max = c->run;', 'c->run_max = c->run;'),
 (M, 'if(app.enabled){platform_irq_restore(irq);return 7;}\n  bridge_disable();drv_options', '\n  bridge_disable();drv_options'),
 (M, 'if(a==1156u){if(n!=1u)return 5;if(in[0]&~3u)return 4;', 'if(a==1156u){if(n!=1u)return 5;if(in[0]&~7u)return 4;'),
 (M, 'bridge_set_brake(on);app.control.brake=on;', 'bridge_set_brake(on);'),
 (M, 'bridge_set_brake(on);app.control.brake=on;', 'app.control.brake=on;'),
 (M, 'if(in[0]&2u)bridge_fault_pin_init();', 'bridge_fault_pin_init();'),
 (M, 'drv=(drv_check){0};platform_irq_restore(irq);return 0;}', 'platform_irq_restore(irq);return 0;}'),
 (M, ' if(drv_options&2u){uint32_t pins', ' if(drv_options&1u){uint32_t pins'),
 (M, 'drv_check_tick(&drv,(pins&1u)!=0u,(pins&2u)!=0u)', 'drv_check_tick(&drv,true,(pins&2u)!=0u)'),
 (M, 'drv_check_tick(&drv,(pins&1u)!=0u,(pins&2u)!=0u))app_fault(&app,APP_FAULT_DRIVER);',
     'drv_check_tick(&drv,(pins&1u)!=0u,(pins&2u)!=0u))app_fault(&app,APP_FAULT_SENSOR);'),
 (M, 'v[3]=drv.run|((uint32_t)drv.run_max<<16);ok=n==16u;', 'v[3]=drv.run_max|((uint32_t)drv.run<<16);ok=n==16u;'),
 (M, 'v[3]=drv.run|((uint32_t)drv.run_max<<16);ok=n==16u;', 'v[3]=drv.run|((uint32_t)drv.run_max<<16);ok=n>=12u;'),
 (M, 'case 1156u:v[0]=drv_options;v[1]=drv.checked;v[2]=drv.lows;', 'case 1156u:v[0]=drv_options;v[1]=drv.lows;v[2]=drv.checked;'),
 (M, '#define FW231_RELEASE 19u', '#define FW231_RELEASE 18u'),
 (M, '#define FW231_ABI 7u', '#define FW231_ABI 6u'),
 # the check after the tick's fault disable (a trip would drive one more tick)
 (M, ' if(drv_options&2u){uint32_t pins=bridge_fault_pins();if(drv_check_tick(&drv,(pins&1u)!=0u,(pins&2u)!=0u))app_fault(&app,APP_FAULT_DRIVER);}\n platform_irq_restore(saved);\n if(APP_DAQ)app_record_applied(&app);if(app.faults)bridge_disable();\n',
     ' platform_irq_restore(saved);\n if(APP_DAQ)app_record_applied(&app);if(app.faults)bridge_disable();\n if(drv_options&2u){uint32_t pins=bridge_fault_pins();if(drv_check_tick(&drv,(pins&1u)!=0u,(pins&2u)!=0u))app_fault(&app,APP_FAULT_DRIVER);}\n'),
]


def ok(tree, cmd):
    return subprocess.run(cmd, cwd=tree, capture_output=True).returncode == 0


def survives(tree, f):
    if not (ok(tree, ['clang', *FL, '-Ifirmware', *UNIT, '-o', 'driver_options']) and ok(tree, ['./driver_options'])):
        return False
    if f in (J, D, M):
        return ok(tree, ['sh', 'tests/run_fw231_main_native.sh', *MAIN_CASES])
    return True


def main():
    killed = 0
    with tempfile.TemporaryDirectory() as tmp:
        base = os.path.join(tmp, 'm0')                   # the unmutated tree must pass, or every mutant counts as killed
        for d in ('firmware', 'tests', 'research'):
            shutil.copytree(os.path.join(W, d), os.path.join(base, d))
        if not survives(base, M):
            print('driver option mutations: the unmutated tree fails the unit test or the main cases')
            return 1
        for i, (f, a, b) in enumerate(MUTANTS, 1):
            tree = os.path.join(tmp, f'm{i}')
            for d in ('firmware', 'tests', 'research'):
                shutil.copytree(os.path.join(W, d), os.path.join(tree, d))
            path = os.path.join(tree, f)
            text = open(path).read()
            if text.count(a) != 1:
                print(f'driver option mutant {i}: anchor not found once in {f}: {a!r}')
                return 1
            open(path, 'w').write(text.replace(a, b))
            if survives(tree, f):
                print(f'driver option mutant {i} SURVIVED ({f}: {b!r})')
            else:
                killed += 1
    print(f'driver option mutations: {killed}/{len(MUTANTS)} killed')
    return 0 if killed == len(MUTANTS) else 1


if __name__ == '__main__':
    sys.exit(main())
