/* fast19 driver options: brake at zero and the PA12 driver fault check, both off by default.
 * Real bridge.c / joint_control.c / driver_check.h against the MMIO mock of tests/test_bridge.c. The
 * activation check allows CCR1 = 0 at the gate write only when braking is expected. The planner holds a zero only with
 * the brake on, the output permitted, not terminal and history >= 3, so every tick that may not drive is fast18's path.
 * Build: clang ... -Ifirmware tests/test_driver_options.c firmware/bridge.c firmware/joint_control.c firmware/est32.c */
#include "bridge.h"
#include "driver_check.h"
#include "hw_io.h"
#include "joint_control.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define A ((uintptr_t)0x50000000u)
#define B ((uintptr_t)0x50000400u)
#define T ((uintptr_t)0x40012c00u)
#define R ((uintptr_t)0x40021000u)
#define GATE 0x800u
#define PWM 0x100u
#define PA12 0x1000u
#define DIR 4u
#define MOE 0x8000u
#define AOE 0x4000u
#define CHECK(c) do { if (!(c)) { fprintf(stderr, "%s:%d: FAIL %s\n", __func__, __LINE__, #c); return false; } } while (0)
struct reg { uintptr_t a; uint32_t v; };
struct event { uintptr_t a; uint32_t v; };
static struct reg regs[128];
static struct event trace[4096];
static size_t nr, nt;
static bool activation_violation, unexpected_write, allow_zero_duty;
static int expected_direction;
static uint32_t micros_now;

static uint32_t get(uintptr_t a) { for (size_t i=0;i<nr;++i) if (regs[i].a==a) return regs[i].v; return 0; }
static void put(uintptr_t a, uint32_t v) {
    for (size_t i=0;i<nr;++i) if (regs[i].a==a) { regs[i].v=v; return; }
    if (nr==128) abort();
    regs[nr++]=(struct reg){a,v};
}
uint32_t hw_read32(uintptr_t a) { return get(a); }
static bool allowed(uintptr_t a) {
    if (a==R+0x30 || a==R+0x34 || a==R+0x40) return true;
    if (a==A || a==A+4 || a==A+8 || a==A+12 || a==A+0x18 || a==A+0x20 || a==A+0x24 || a==A+0x28) return true;
    if (a==B || a==B+4 || a==B+8 || a==B+12 || a==B+0x18 || a==B+0x20 || a==B+0x28) return true;
    return a>=T && a<=T+0x68 && !(a&3u);
}
void hw_write32(uintptr_t a, uint32_t v) {
    if (nt==4096) abort();
    trace[nt++]=(struct event){a,v};
    if (!allowed(a)) unexpected_write=true;
    if (a==A+0x28 && (v&~(GATE|PWM))) unexpected_write=true;
    if (a==A+0x18 && (v&~GATE)) unexpected_write=true;
    if ((a==B+0x28 || a==B+0x18) && (v&~DIR)) unexpected_write=true;
    if (a==T+0x44 && (v&AOE)) activation_violation=true;
    if (a==A+0x18 && (v&GATE)) {
        bool ok=((get(B+0x14)&DIR)!=0)==(expected_direction<0);
        ok=ok && (allow_zero_duty || get(T+0x34)>0) && get(T+0x34)<=480u;
        ok=ok && (get(T+0x44)&MOE) && !(get(T+0x44)&AOE) && (get(T+0x20)&1u) && (get(T)&1u);
        if (!ok) activation_violation=true;
    }
    put(a,v);
    if (a==A+0x18 || a==B+0x18) { uintptr_t p=a-0x18; put(p+0x14,(get(p+0x14)|(v&0xffffu))&~(v>>16)); }
    if (a==A+0x28 || a==B+0x28) { uintptr_t p=a-0x28; put(p+0x14,get(p+0x14)&~v); }
    if (a==R+0x30 && (v&0x800u)) { for (uintptr_t x=T;x<=T+0x68;x+=4) put(x,0); put(T+0x60,1); put(T+0x64,1); }
}
uint32_t hw_micros(void) { return micros_now; }
void hw_relax(void) { ++micros_now; }
static bool initialize(void) {
    nr=nt=0; activation_violation=unexpected_write=allow_zero_duty=false; expected_direction=1;
    put(A,0x6c3c5a5au); put(B,0x9b6f33c3u); put(A+12,0x56789abcu); put(A+0x24,0xfedcba98u);
    bridge_set_brake(false);
    return bridge_init();
}
static bool off(void) { return !(get(A+0x14)&GATE) && get(T+0x34)==0 && !(get(T+0x44)&(MOE|AOE)) && !(get(T+0x20)&1u); }
static bool braking(void) {
    return (get(A+0x14)&GATE) && get(T+0x34)==0 && (get(T+0x44)&(MOE|AOE))==MOE && get(T+0x20)==1u && (get(T)&1u);
}
static size_t count_writes(size_t from, uintptr_t a, uint32_t bits) {
    size_t n=0; for (size_t i=from;i<nt;++i) if (trace[i].a==a && (trace[i].v&bits)) ++n; return n;
}

/* ---- brake at zero (bridge) ---- */
static bool test_zero_still_coasts_without_brake(void) {
    CHECK(initialize()); CHECK(bridge_set(120,480)); CHECK(bridge_set(0,480)); CHECK(off()); CHECK(bridge_applied()==0);
    CHECK(!activation_violation && !unexpected_write);
    return true;
}
static bool test_brake_from_off_holds_gate_with_zero_duty(void) {
    CHECK(initialize()); bridge_set_brake(true); allow_zero_duty=true;
    CHECK(bridge_set(0,480)); CHECK(braking()); CHECK(bridge_applied()==0); CHECK(bridge_faults()==0);
    CHECK(!activation_violation && !unexpected_write);
    bridge_disable(); CHECK(off());
    return true;
}
static bool test_brake_after_drive_keeps_direction_then_reverses(void) {
    CHECK(initialize()); bridge_set_brake(true); allow_zero_duty=true;
    CHECK(bridge_set(120,480)); CHECK(bridge_set(0,480)); CHECK(braking()); CHECK(!(get(B+0x14)&DIR));
    size_t mark=nt; expected_direction=-1;
    CHECK(bridge_set(-90,480)); CHECK(bridge_applied()==-90); CHECK(get(T+0x34)==90); CHECK(get(B+0x14)&DIR);
    /* the direction flips only with the PWM driven low first (CCR 0 + UG), as the fast reversal */
    size_t ug=nt,dir=nt;
    for (size_t i=mark;i<nt;++i){ if(trace[i].a==T+0x14&&trace[i].v==1u&&ug==nt)ug=i; else if(trace[i].a==B+0x18&&(trace[i].v&DIR)&&dir==nt)dir=i; }
    CHECK(ug<dir && dir<nt);
    CHECK(count_writes(mark,A+0x28,GATE)==0);                 /* the gate never drops on the way */
    CHECK(bridge_set(0,480)); CHECK(braking()); CHECK(get(B+0x14)&DIR);
    CHECK(!activation_violation && !unexpected_write);
    return true;
}
static bool test_brake_then_same_direction_only_loads_duty(void) {
    CHECK(initialize()); bridge_set_brake(true); allow_zero_duty=true; expected_direction=-1;
    CHECK(bridge_set(-60,480)); CHECK(bridge_set(0,480)); CHECK(braking()); CHECK(get(B+0x14)&DIR);
    size_t mark=nt;
    CHECK(bridge_set(-50,480)); CHECK(get(T+0x34)==50); CHECK(bridge_applied()==-50);
    CHECK(count_writes(mark,T+0x14,1u)==0);                   /* no UG: not a reversal */
    CHECK(count_writes(mark,B+0x18,DIR)+count_writes(mark,B+0x28,DIR)==0);
    CHECK(count_writes(mark,A+0x28,GATE)+count_writes(mark,A+0x18,GATE)==0);
    CHECK(!activation_violation && !unexpected_write);
    return true;
}
static bool test_brake_turned_off_while_braking_coasts_at_next_zero(void) {
    CHECK(initialize()); bridge_set_brake(true); allow_zero_duty=true;
    CHECK(bridge_set(0,480)); CHECK(braking());
    bridge_set_brake(false); CHECK(bridge_set(0,480)); CHECK(off());
    allow_zero_duty=false; CHECK(bridge_set(70,480)); CHECK(get(T+0x34)==70); CHECK(get(A+0x14)&GATE);
    CHECK(!activation_violation && !unexpected_write);
    return true;
}
static bool test_brake_turned_off_while_braking_then_drive(void) {
    /* brake cleared with the gate still high (not reachable through 1156, which is OFF only): the next drive must still be a
     * clean update of the live bridge, in either direction */
    CHECK(initialize()); bridge_set_brake(true); allow_zero_duty=true;
    CHECK(bridge_set(30,480)); CHECK(bridge_set(0,480)); CHECK(braking());
    bridge_set_brake(false); expected_direction=-1; CHECK(bridge_set(-40,480)); CHECK(get(T+0x34)==40); CHECK(get(B+0x14)&DIR);
    CHECK(get(A+0x14)&GATE); CHECK(!activation_violation && !unexpected_write);
    return true;
}
static bool test_brake_still_rejects_bad_requests(void) {
    CHECK(initialize()); bridge_set_brake(true); allow_zero_duty=true;
    CHECK(bridge_set(0,480)); CHECK(braking());
    CHECK(!bridge_set(481,480)); CHECK(off()); CHECK(bridge_faults()&BRIDGE_FAULT_BAD_REQUEST);
    CHECK(!bridge_set(0,480)); CHECK(off());                   /* latched until bridge_init */
    return true;
}

/* ---- PA12 pin ---- */
static bool test_fault_pin_init_makes_pa12_an_input_with_pull_up(void) {
    CHECK(initialize());
    put(A,get(A)|(3u<<24)); put(A+12,get(A+12)|(3u<<24));      /* reset state: analog, no pull */
    uint32_t moder=get(A), pupdr=get(A+12);
    size_t mark=nt;
    bridge_fault_pin_init();
    CHECK(get(A)==(moder&~(3u<<24)));                           /* input, other pins untouched */
    CHECK(get(A+12)==((pupdr&~(3u<<24))|(1u<<24)));             /* pull-up */
    CHECK(count_writes(mark,A+0x28,~0u)+count_writes(mark,A+0x18,~0u)==0);
    CHECK(!unexpected_write);
    return true;
}
static bool test_fault_pins_reads_gate_latch_and_pa12(void) {
    CHECK(initialize());
    put(A+0x10,PA12); CHECK(bridge_fault_pins()==0u);           /* gate low, PA12 high */
    put(A+0x10,0u); CHECK(bridge_fault_pins()==2u);             /* PA12 low */
    CHECK(bridge_set(10,480));
    put(A+0x10,PA12); CHECK(bridge_fault_pins()==1u);
    put(A+0x10,0x0fffu); CHECK(bridge_fault_pins()==3u);        /* only bit 12 of IDR counts */
    return true;
}

/* ---- planner ---- */
static bool test_brake_keeps_planning_zero(void) {
    /* Seen on hardware: a zero command with the output already zero returned "no output", so the tick disabled the bridge
     * after one braking tick. With the brake on, zero must stay a planned output (open-loop and PD/torque planners) while
     * permitted; without it, or not permitted, terminal or before history 3: fast18 (no output). */
    joint_control s; memset(&s,0,sizeof s); s.configured=true; s.history=3; s.actual_pwm=0;
    s.gain_q24=838861u; s.config.torque_limit_q24=INT32_MAX;
    CHECK(!joint_prepare_pwm(&s,0,5000,true));
    CHECK(!joint_prepare(&s,s.angle_q32,0,0,5000,true));
    s.brake=true;
    CHECK(joint_prepare_pwm(&s,0,5000,true)); CHECK(s.planned_pwm==0);
    CHECK(joint_prepare(&s,s.angle_q32,0,0,5000,true)); CHECK(s.planned_pwm==0);
    CHECK(!joint_prepare_pwm(&s,100,5000,false)); CHECK(s.planned_pwm==0);
    s.config.kp_q16=1<<20;
    CHECK(!joint_prepare(&s,s.angle_q32+((int64_t)1<<32),0,0,5000,false)); CHECK(s.planned_pwm==0);
    CHECK(joint_prepare(&s,s.angle_q32+((int64_t)1<<32),0,0,5000,true)); CHECK(s.planned_pwm!=0);
    s.config.kp_q16=0; s.actual_pwm=0;
    s.history=2; CHECK(!joint_prepare_pwm(&s,0,5000,true)); CHECK(!joint_prepare(&s,s.angle_q32,0,0,5000,true));
    s.history=3; s.terminal=true; CHECK(!joint_prepare_pwm(&s,0,5000,true)); CHECK(!joint_prepare(&s,s.angle_q32,0,0,5000,true));
    return true;
}

/* ---- PA12 run check ---- */
static bool test_check_trips_at_a_run_of_51(void) {
    drv_check c; memset(&c,0,sizeof c);
    for (unsigned i=0;i<50u;i++) CHECK(!drv_check_tick(&c,true,true));
    CHECK(c.run==50 && c.run_max==50 && c.checked==50 && c.lows==50);
    CHECK(drv_check_tick(&c,true,true)); CHECK(c.run==51);
    CHECK(DRV_FAULT_RUN==51u);
    return true;
}
static bool test_check_run_resets_on_high_and_gate_low(void) {
    drv_check c; memset(&c,0,sizeof c);
    for (unsigned i=0;i<50u;i++) CHECK(!drv_check_tick(&c,true,true));
    CHECK(!drv_check_tick(&c,true,false)); CHECK(c.run==0 && c.run_max==50 && c.checked==51 && c.lows==50);
    for (unsigned i=0;i<10u;i++) CHECK(!drv_check_tick(&c,true,true));
    CHECK(c.run==10 && c.run_max==50);                                                          /* a shorter run keeps the longest */
    CHECK(!drv_check_tick(&c,true,false)); CHECK(c.checked==62 && c.lows==60);
    for (unsigned i=0;i<50u;i++) CHECK(!drv_check_tick(&c,true,true));
    CHECK(!drv_check_tick(&c,false,true)); CHECK(c.run==0 && c.checked==112 && c.lows==110);   /* gate low: not counted */
    CHECK(!drv_check_tick(&c,false,false)); CHECK(c.checked==112);
    for (unsigned i=0;i<50u;i++) CHECK(!drv_check_tick(&c,true,true));
    CHECK(c.run_max==50);
    return true;
}
static bool test_check_saturates(void) {
    drv_check c; memset(&c,0,sizeof c);
    c.run=0xffffu; c.run_max=0xffffu; c.checked=UINT32_MAX; c.lows=UINT32_MAX;
    CHECK(drv_check_tick(&c,true,true)); CHECK(c.run==0xffffu && c.run_max==0xffffu && c.checked==UINT32_MAX && c.lows==UINT32_MAX);
    return true;
}

int main(void) {
    const struct { const char *name; bool (*fn)(void); } cases[]={
        {"zero_coasts_without_brake",test_zero_still_coasts_without_brake},
        {"brake_from_off",test_brake_from_off_holds_gate_with_zero_duty},
        {"brake_after_drive_then_reverse",test_brake_after_drive_keeps_direction_then_reverses},
        {"brake_then_same_direction",test_brake_then_same_direction_only_loads_duty},
        {"brake_off_coasts_next_zero",test_brake_turned_off_while_braking_coasts_at_next_zero},
        {"brake_off_then_drive",test_brake_turned_off_while_braking_then_drive},
        {"brake_rejects_bad_requests",test_brake_still_rejects_bad_requests},
        {"fault_pin_init",test_fault_pin_init_makes_pa12_an_input_with_pull_up},
        {"fault_pins",test_fault_pins_reads_gate_latch_and_pa12},
        {"brake_keeps_planning_zero",test_brake_keeps_planning_zero},
        {"check_trips_at_51",test_check_trips_at_a_run_of_51},
        {"check_run_resets",test_check_run_resets_on_high_and_gate_low},
        {"check_saturates",test_check_saturates},
    };
    unsigned failed=0;
    for (size_t i=0;i<sizeof cases/sizeof cases[0];++i){bool ok=cases[i].fn();printf("%s %s\n",ok?"PASS":"FAIL",cases[i].name);if(!ok)++failed;}
    printf("driver option tests: %zu cases, %u failed\n",sizeof cases/sizeof cases[0],failed);
    return failed?1:0;
}
