/* Native integration tests for FW231 main.c with synthetic boot data,
 * simulated peripheral I/O, and an interrupt interleave after goal capture. */
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "app.h"
#include "idlog.h"
#include "bus.h"

static uint8_t test_calibration[4096], test_nv[4096];
static uint8_t test_devcfg[BUS_DEVCFG_BYTES];   /* fast18: tests may write a valid block */
static void capture_with_schedule(const app_state *, app_write_plan *);
#define BUS_DEVCFG_ADDRESS ((uintptr_t)test_devcfg)
#define app_init(state, cal, nv, allow) app_init(state, test_calibration, test_nv, allow)
#define app_write_capture capture_with_schedule
/* fast16: main.c must call app_write for the duty/torque commands with interrupts masked, so the
 * control tick never sees tau_mode and tau_q24 half updated. The wrapper records the mask depth of every such call. */
static unsigned irq_depth, motion_writes, unmasked_motion_writes;
static uint8_t app_write_masked_check(void *, uint16_t, uint16_t, const uint8_t *);
#define app_write app_write_masked_check
#include "../firmware/main.c"
#undef app_write
#undef app_write_capture
#undef app_init
#undef BUS_DEVCFG_ADDRESS

#define CHECK(expr) do { \
    if (!(expr)) { \
        fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #expr); \
        exit(EXIT_FAILURE); \
    } \
} while (0)

enum { DEVICE_ID = 3, GOAL = 256, DIAG_DEADLINE = 852, MAX_BATCH = 32 };

typedef struct {
    uint8_t bytes[MAX_BATCH];
    uint32_t count;
    bool rx_lost;
    uint32_t gap_us;      /* fast18: line quiet this long before the batch (an empty read advances the clock first, */
    bool quiet_after;     /* then one more empty read lets the loop look at the quiet line at the new time) */
    void (*hook)(void);   /* fast18: runs just before the batch is delivered */
} rx_batch;

typedef struct {
    uint8_t bytes[DXL_REPLY_CAP];
    uint16_t count;
} tx_frame;

static rx_batch batches[16];
static tx_frame replies[12];
static size_t batch_count, batch_index, reply_count;
static unsigned idle_reads, pending_checks, pending_checks_left, captures;
static uint32_t mock_us, timer_release, sensor_work_us, rx_epoch, rx_cursor;
static int16_t applied_pwm;
static bool running_tick, advance_after_capture, advance_on_unlock;
static jmp_buf finished;

static void put16(uint8_t *out, uint16_t value)
{
    out[0] = (uint8_t)value;
    out[1] = (uint8_t)(value >> 8);
}

static void put32(uint8_t *out, uint32_t value)
{
    put16(out, (uint16_t)value);
    put16(out + 2, (uint16_t)(value >> 16));
}

static void init_boot_data(void)
{
    /* Uniform synthetic four-segment calibration and a minimal RAM fixture
     * for NV parsing. No data was read from a servo. */
    memset(test_calibration, 0xff, sizeof test_calibration);
    put16(test_calibration + 8, 0);
    for (unsigned i = 1; i < 4; ++i)
        put16(test_calibration + 8u + 8u * (4u - i), (uint16_t)(i * 1024u));

    memset(test_nv, 0xff, sizeof test_nv);
    memset(test_nv, 0, 16);
    put16(test_nv, 0xabab);
    const uint8_t keys[] = {0, 1, 7, 8, 10, 11, 20, 21, 22, 23, 36, 37, 38, 39};
    const uint8_t vals[] = {176, 4, DEVICE_ID, 3, 0, 3, 0, 0, 0, 0, 224, 1, 0, 0};
    for (unsigned i = 0; i < sizeof keys; ++i) {
        put32(test_nv + 16u + 8u * i, keys[i] | ((uint32_t)vals[i] << 16));
        put32(test_nv + 20u + 8u * i, 0);
    }
}

static void enqueue(const uint8_t *bytes, size_t size, bool loss_before)
{
    CHECK(batch_count < sizeof batches / sizeof batches[0]);
    CHECK(size > 0 && size <= MAX_BATCH);
    rx_batch *b = &batches[batch_count++];
    memcpy(b->bytes, bytes, size);
    b->count = (uint32_t)size;
    b->rx_lost = loss_before;
    b->gap_us = 0;
    b->quiet_after = false;
    b->hook = NULL;
}
static void enqueue_at(const uint8_t *bytes, size_t size, uint32_t gap_us, void (*hook)(void))
{
    enqueue(bytes, size, false);
    batches[batch_count - 1].gap_us = gap_us;
    batches[batch_count - 1].hook = hook;
}

/* All fixture payloads are chosen to require no byte stuffing. */
static size_t instruction(uint8_t *packet, uint8_t id, uint8_t inst,
                          const uint8_t *params, size_t n)
{
    CHECK(n + 10 <= MAX_BATCH);
    memcpy(packet, "\xff\xff\xfd\x00", 4);
    packet[4] = id;
    put16(packet + 5, (uint16_t)(n + 3));
    packet[7] = inst;
    if (n)
        memcpy(packet + 8, params, n);
    for (size_t i = 9; i < n + 8; ++i)
        CHECK(packet[i - 2] != 0xffu || packet[i - 1] != 0xffu || packet[i] != 0xfdu);
    put16(packet + 8 + n, dxl_crc(packet, (uint16_t)(n + 8)));
    return n + 10;
}

static void check_status(size_t row, uint8_t error, size_t payload_size)
{
    CHECK(row < reply_count);
    const tx_frame *r = &replies[row];
    CHECK(r->count == payload_size + 11);
    CHECK(memcmp(r->bytes, "\xff\xff\xfd\x00", 4) == 0);
    CHECK(r->bytes[4] == DEVICE_ID);
    CHECK((size_t)(r->bytes[5] | (r->bytes[6] << 8)) + 7 == r->count);
    CHECK(r->bytes[7] == 0x55 && r->bytes[8] == error);
    CHECK(frame_crc_ok(r->bytes, r->count));
}

static void run_foreground(void)
{
    /* A fresh process hosts each case, just like reset of main.c statics. */
    if (setjmp(finished) == 0)
        firmware_main();
    CHECK(batch_index == batch_count);
}

uint32_t hw_micros(void) { return mock_us; }
static unsigned loader_reads;
static uint32_t mock_wrp[2] = {0x1fu, 0x1fu};   /* fast18: FLASH_WRP1AR / WRP1BR; factory: no area */
static unsigned wrp_reads;
uint32_t hw_read32(uintptr_t addr)
{
    if (addr == 0x4002202cu || addr == 0x40022030u) { ++wrp_reads; return mock_wrp[(addr - 0x4002202cu) / 4u]; }
    if (addr >= APP_LOADER_BASE && addr < APP_PROGRAM_BASE) {   /* count reads of the loader region */
        ++loader_reads;
        return (uint32_t)addr * 2654435761u;
    }
    return 0;
}
void hw_write32(uintptr_t addr, uint32_t value) { (void)addr; (void)value; }
uint32_t platform_irq_save(void) { ++irq_depth; return 0; }
void platform_irq_restore(uint32_t saved)
{
    (void)saved;
    CHECK(irq_depth > 0u);
    --irq_depth;
    if (advance_on_unlock) {
        advance_on_unlock = false;
        /* The control tick advances this reference after the capture mask. */
        CHECK(general_reference_tick(&app.reference));
    }
}
void platform_irq_enable(void) {}
uint32_t platform_irq_max_us(void) { return 0; }
uint32_t platform_irq_max_site(void) { return 0; }
void platform_irq_max_reset(void) {}
static unsigned watchdog_reloads, watchdog_starts;
void platform_watchdog_reload(void) { ++watchdog_reloads; }
void platform_watchdog_start(void) { ++watchdog_starts; }
bool platform_arm_loader(void) { return true; }
bool platform_init(void) { return true; }
void platform_boot_capture(void) {}
void platform_app_healthy(void) {}
void platform_app_long_run(void) {}
void platform_reset_info(uint32_t out[3]) { memset(out, 0, 3 * sizeof *out); }
void platform_led(bool on) { (void)on; }
/* fast17: the ID log page (firmware/idlog.h), simulated: program only on erased double words, whole-page erase */
static uint8_t idlog_page[IDLOG_BYTES];
static unsigned idlog_programs, idlog_erases;
static bool idlog_fail;   /* fast18: every flash operation fails */
static void idlog_blank(void) { memset(idlog_page, 0xff, sizeof idlog_page); }
bool platform_flash_idlog(uint32_t offset, const uint8_t record[8])
{
    CHECK(offset < IDLOG_BYTES && !(offset & 7u));
    if (idlog_fail) return false;
    if (!record) { ++idlog_erases; idlog_blank(); return true; }
    for (unsigned i = 0; i < 8u; ++i) if (idlog_page[offset + i] != 0xffu) return false;
    memcpy(idlog_page + offset, record, 8); ++idlog_programs; return true;
}
bool platform_idlog_ecc_take(void) { return false; }
const volatile uint8_t *platform_idlog_page(void) { return idlog_page; }
void platform_enter_loader(void) { abort(); }
void platform_reset_app(void) { abort(); }
void platform_hang_reset(uint32_t reason) { (void)reason; abort(); }
void platform_dma_read(uint8_t out[32]) { memset(out, 0, 32); }
uint32_t platform_uart_rx_loss(void) { return rx_epoch; }
uint32_t platform_uart_rx_next(void) { return rx_cursor; }
uint32_t platform_uart_rx_written(void) { return rx_cursor; }
uint32_t platform_uart_rx_backlog_max(void) { return 0; }
void platform_uart_rx_discard(void) {}
/* fast18: every UART rate change main.c makes */
static uint32_t uart_bps[16];
static unsigned uart_sets;
void platform_uart_counts(uint32_t out[PLATFORM_UART_COUNTS])
{
    memset(out, 0, PLATFORM_UART_COUNTS * sizeof *out);
}
uint32_t platform_uart_fatal(void) { return 0; }
uint32_t platform_uart_pending_faults(void) { return 0; }
bool platform_uart_tx_idle(void) { return true; }
bool platform_uart_set_baud(uint32_t bps)
{
    CHECK(uart_sets < sizeof uart_bps / sizeof uart_bps[0]);
    uart_bps[uart_sets++] = bps;
    return true;
}
void platform_uart_set_rto(uint32_t bits) { (void)bits; }
const volatile uint8_t *platform_uart_rx_ring(void) { abort(); }
bool platform_uart_tx_irq(const uint8_t *data, uint16_t size)
{
    (void)data; (void)size;
    abort();
}
uint32_t platform_uart_read(uint8_t *out, uint32_t limit)
{
    if (batch_index == 0 && advance_after_capture) {
        CHECK(general_reference_start_linear(&app.reference, 65536, 10));
        app.enabled = true;
    }
    if (batch_index == batch_count) {
        /* A direct reply may still be due after the final read. */
        if (++idle_reads > 2)
            longjmp(finished, 1);
        return 0;
    }
    rx_batch *b = &batches[batch_index];
    if (bus_baud_switch_ready(&baud))   /* fast18: a host waits for an 844 reply before it talks at the new rate */
        return 0;
    if (b->gap_us) {                    /* the line was quiet: time passes with nothing received */
        mock_us += b->gap_us;
        b->gap_us = 0;
        b->quiet_after = true;
        return 0;
    }
    if (b->quiet_after) {
        b->quiet_after = false;
        return 0;
    }
    if (b->hook)
        b->hook();
    ++batch_index;
    CHECK(b->count <= limit);
    if (b->rx_lost)
        ++rx_epoch;
    mock_us += 50;
    rx_cursor += b->count;
    memcpy(out, b->bytes, b->count);
    return b->count;
}

/* fast18: with tx_byte_us set, the blocking transmit takes the frame's wire time and the control tick keeps running on
 * time meanwhile (as TIM16 preempts the foreground wait on hardware), so the tick's main-loop stall check sees it */
static uint32_t tx_byte_us;
static unsigned tx_ticks;
bool platform_uart_transmit(const uint8_t *data, uint16_t n)
{
    CHECK(reply_count < sizeof replies / sizeof replies[0]);
    CHECK(n <= sizeof replies[0].bytes);
    tx_frame *r = &replies[reply_count++];
    r->count = n;
    memcpy(r->bytes, data, n);
    if (tx_byte_us) {
        const uint32_t end = mock_us + (uint32_t)n * tx_byte_us;
        next_tick_us = mock_us;   /* the tick has been running all along */
        while ((int32_t)(end - next_tick_us) >= 0) {
            timer_release = next_tick_us;
            mock_us = next_tick_us;
            running_tick = true;
            TIM16_IRQHandler();
            running_tick = false;
            ++tx_ticks;
        }
        mock_us = end;
    }
    return true;
}

bool platform_uart_transmit_if_quiet(const uint8_t *data, uint16_t n, bool *deferred)
{
    *deferred = false;
    return platform_uart_transmit(data, n);
}

uint32_t platform_control_timer_start(void) { return mock_us; }
void platform_control_timer_ack(void) {}
bool platform_control_timer_pending(void)
{
    if (running_tick)
        return mock_us - timer_release >= APP_PERIOD_US;
    ++pending_checks;
    if (pending_checks_left == 0)
        return false;
    --pending_checks_left;
    return true;
}

/* fast19: the driver options reach the bridge through bridge_set_brake / bridge_fault_pin_init; the tick reads
 * bridge_fault_pins (bit 0 gate latch high, bit 1 PA12 low), which a test sets. */
static unsigned zero_sets, disables, fault_pin_inits;
static bool mock_brake;
static uint32_t mock_fault_pins;
bool bridge_init(void) { return true; }
void bridge_disable(void) { applied_pwm = 0; ++disables; }
uint32_t bridge_faults(void) { return 0; }
int16_t bridge_applied(void) { return applied_pwm; }
bool bridge_set(int16_t pwm, uint16_t cap)
{
    CHECK(pwm >= -(int)cap && pwm <= (int)cap);
    applied_pwm = pwm;
    if (!pwm) ++zero_sets;
    return true;
}
void bridge_set_brake(bool on) { mock_brake = on; }
void bridge_fault_pin_init(void) { ++fault_pin_inits; }
uint32_t bridge_fault_pins(void) { return mock_fault_pins; }

bool sensing_init(void) { return true; }
bool sensing_encoder_restore(void) { return true; }
bool sensing_encoder_config(uint16_t *before, uint16_t *after)
{
    *before = *after = 0;
    return true;
}
uint32_t sensing_last_faults(void) { return 0; }
uint16_t sensing_last_encoder_word(void) { return 512; }
bool sensing_read_encoder(uint16_t *raw)
{
    mock_us += sensor_work_us;
    *raw = sensing_last_encoder_word();
    return true;
}
bool sensing_read_encoder_status_byte(uint8_t *status)
{
    *status = 0x20u;
    return true;
}
bool sensing_read_adc(sensing_adc *adc)
{
    *adc = (sensing_adc){.voltage_decivolts = 50, .temperature_c = 25};
    return true;
}
bool sensing_read_adc_tick(sensing_adc *adc) { return sensing_read_adc(adc); }

static void capture_with_schedule(const app_state *state, app_write_plan *plan)
{
    app_write_capture(state, plan);
    ++captures;
    if (advance_after_capture) {
        advance_after_capture = false;
        advance_on_unlock = true;
    }
}

static void run_tick(uint32_t release, uint32_t latency, uint32_t work)
{
    timer_release = release;
    mock_us = release + latency;
    main_progress_us = mock_us;
    sensor_work_us = work;
    running_tick = true;
    TIM16_IRQHandler();
    running_tick = false;
}

static void check_deadline(uint32_t total, uint32_t window, uint32_t maximum, bool tripped)
{
    uint8_t payload[16];
    CHECK(read_atomic(&app, DIAG_DEADLINE, sizeof payload, payload) == 0);
    fprintf(stdout, "deadline total=%u window=%u maximum=%u faults=%#x\n",
            get32(payload), get32(payload + 4), get32(payload + 8), app.faults);
    CHECK(get32(payload) == total);
    CHECK(get32(payload + 4) == window);
    CHECK(get32(payload + 8) == maximum);
    CHECK(app.faults == (tripped ? APP_FAULT_TIMING : 0u));
}

static void deadline_regression(void)
{
    CHECK(app_init(&app, test_calibration, test_nv, true));
    next_tick_us = 1000;
    unsigned skipped = 0;
    for (unsigned i = 0; i < 2000; ++i) {
        if (i % 30 == 1 && skipped < 51) {
            ++skipped;
            continue;
        }
        run_tick(1000u + i * APP_PERIOD_US, 0, 8);
    }
    CHECK(skipped == 51);
    check_deadline(51, 51, 51, false);
    for (unsigned i = 2000; i < 4000; ++i)
        run_tick(1000u + i * APP_PERIOD_US, 0, 8);
    check_deadline(51, 0, 51, false);
}

static void deadline_threshold(void)
{
    CHECK(app_init(&app, test_calibration, test_nv, true));
    next_tick_us = 1000;
    run_tick(1000, 0, 8);
    for (unsigned i = 1; i <= 100; ++i)
        run_tick(1000u + 2u * i * APP_PERIOD_US, 0, 8);
    check_deadline(100, 100, 100, false);
    run_tick(1000u + 202u * APP_PERIOD_US, 0, 8);
    check_deadline(101, 101, 101, true);
}

static void deadline_overrun(void)
{
    CHECK(app_init(&app, test_calibration, test_nv, true));
    next_tick_us = 1000;
    run_tick(1000, 0, 8);
    /* The next release is dropped and the service after it also crosses its
     * own deadline, even though its useful work takes only 8 us. */
    run_tick(1000u + 2u * APP_PERIOD_US, APP_PERIOD_US - 1u, 8);
    check_deadline(2, 2, 2, false);
}

/* the tick never refreshes the IWDG (it keeps running when the main loop hangs);
 * the main loop does, and boot starts it. */
static void watchdog_only_from_main_loop(void)
{
    CHECK(app_init(&app, test_calibration, test_nv, true));
    next_tick_us = 1000;
    for (unsigned i = 0; i < 2000; ++i)
        run_tick(1000u + i * APP_PERIOD_US, 0, 8);
    CHECK(watchdog_reloads == 0);
    uint8_t ping[MAX_BATCH];
    enqueue(ping, instruction(ping, DEVICE_ID, 1, NULL, 0), false);
    run_foreground();
    CHECK(watchdog_starts == 1 && watchdog_reloads > 0);
}

/* the loader CRC is computed once at boot; read 1136 answers it without reading the loader
 * again (a per-read computation would hold the main loop). */
static void loader_crc_cached(void)
{
    uint8_t packet[MAX_BATCH], params[4];
    put16(params, 1136);
    put16(params + 2, 8);
    enqueue(packet, instruction(packet, DEVICE_ID, 2, params, sizeof params), false);
    loader_reads = 0;
    run_foreground();
    CHECK(loader_reads == APP_LOADER_BYTES / 4u);                /* the boot computation, once */
    CHECK(reply_count == 1);
    check_status(0, 0, 8);
    uint32_t want = 0xffffffffu;                                  /* zlib CRC-32, bitwise, over the same words */
    for (uintptr_t a = APP_LOADER_BASE; a < APP_PROGRAM_BASE; ++a) {
        want ^= (uint8_t)(((uint32_t)(a & ~(uintptr_t)3u) * 2654435761u) >> (8u * (a & 3u)));
        for (int k = 0; k < 8; ++k) want = (want >> 1) ^ (0xedb88320u & -(want & 1u));
    }
    want = ~want;
    CHECK(get32(replies[0].bytes + 9) == want && get32(replies[0].bytes + 13) == APP_LOADER_BYTES);
}

/* fast16: an accepted torque write (264/268) renews a running opt-in lease (main.c write_atomic -> bus_lease_motion); a
 * write that is not a motion command does not. INT32_MIN is accepted without a configuration, so no config 320 here. */
static void lease_renewal(bool torque)
{
    uint8_t packet[MAX_BATCH], params[6];
    lease = (bus_lease){.ms = 100u, .action = BUS_LEASE_ACT_HOLD, .state = BUS_LEASE_RUNNING, .last_us = 0u};
    mock_us = 50000u;
    put16(params, torque ? 268 : 1152); put32(params + 2, torque ? 0x80000000u : 1u);   /* fast17: 1152 = 1 (1064 is logging-only) */
    enqueue(packet, instruction(packet, DEVICE_ID, 3, params, torque ? sizeof params : 3u), false);
    run_foreground();
    check_status(0, 0, 0);
    CHECK(lease.state == BUS_LEASE_RUNNING && (torque ? lease.last_us >= 50000u : lease.last_us == 0u));
}

static uint8_t app_write_masked_check(void *ctx, uint16_t a, uint16_t n, const uint8_t *in)
{
    if (a == 260u || a == 264u || a == 268u) {
        ++motion_writes;
        if (irq_depth == 0u) ++unmasked_motion_writes;
    }
    return app_write(ctx, a, n, in);
}

/* Unicast 264/268/260 and a Sync Write 264 row all reach app_write under the mask (INT32_MIN: accepted unconfigured). */
static void torque_writes_masked(void)
{
    uint8_t packet[MAX_BATCH], params[6], sync[9];
    const uint16_t addresses[3] = {264, 268, 260};
    for (unsigned k = 0; k < 3u; ++k) {
        put16(params, addresses[k]); put32(params + 2, 0x80000000u);
        enqueue(packet, instruction(packet, DEVICE_ID, 3, params, sizeof params), false);
    }
    put16(sync, 264); put16(sync + 2, 4); sync[4] = DEVICE_ID; put32(sync + 5, 0x80000000u);
    enqueue(packet, instruction(packet, 0xfe, 0x83, sync, sizeof sync), false);
    run_foreground();
    for (unsigned k = 0; k < 3u; ++k) check_status(k, 0, 0);
    CHECK(motion_writes == 4u && unmasked_motion_writes == 0u && irq_depth == 0u);
}

/* The performance images leave out reads 860, 1536, 840, 600, 336, 340 and writes 840, 336, 340 (build.sh DAQ=0
 * TUNE2=0 DIAG860=0, as this harness is built): reads answer 4 and writes 7, like any address the firmware does not have;
 * the kept neighbours (852, 324, 1088) still answer; fast17 moved 856 (sample budget) to the logging builds too. fast18
 * (flash) moved read 1080 (fast-start counters) and the 32/48/52 B forms of read 1064 there as well: 1080 answers 4, a long
 * 1064 answers 5 (wrong size), the 16 and 24 B forms (openxl330 0.2.1 reads 24) still answer. One boot per case holds at
 * most 4 replies: part 0..4. */
static void trimmed_registers(unsigned part)
{
    static const struct { uint16_t address, size; bool write; uint8_t error; } rq[5][4] = {
        {{860, 20, false, 4}, {860, 12, false, 4}, {1536, 32, false, 4}, {840, 4, false, 4}},
        {{600, 32, false, 4}, {336, 16, false, 4}, {340, 12, false, 4}, {852, 16, false, 0}},
        {{840, 4, true, 7}, {336, 16, true, 7}, {340, 12, true, 7}, {324, 40, false, 0}},
        {{856, 24, false, 4}, {1088, 20, false, 0}, {64, 4, false, 0}, {108, 8, false, 0}},   /* fast17: 856 is a logging-build read */
        {{1080, 16, false, 4}, {1064, 32, false, 5}, {1064, 24, false, 0}, {1064, 16, false, 0}}};   /* fast18: logging-build reads */
    uint8_t packet[MAX_BATCH];
    for (unsigned k = 0; k < 4u; ++k) {
        uint8_t p[2 + 16] = {0};
        put16(p, rq[part][k].address);
        if (rq[part][k].write) {
            if (rq[part][k].address == 840u) p[2] = 1u;
            enqueue(packet, instruction(packet, DEVICE_ID, 3, p, 2u + rq[part][k].size), false);
        } else {
            put16(p + 2, rq[part][k].size);
            enqueue(packet, instruction(packet, DEVICE_ID, 2, p, 4), false);
        }
    }
    run_foreground();
    CHECK(reply_count == 4u);
    for (unsigned k = 0; k < 4u; ++k)
        check_status(k, rq[part][k].error, rq[part][k].error || rq[part][k].write ? 0u : rq[part][k].size);
    if (part == 3u)   /* status words 108 (DAQ drops) and 112 (records queued | period << 16): no ring in the images */
        CHECK(get32(replies[3].bytes + 9) == 0u && get32(replies[3].bytes + 13) == (APP_PERIOD_US << 16));
}

/* fast17: write 1144 (set ID): unicast, OFF; the record is in flash before the reply, which leaves from the OLD ID; the
 * servo answers at the new ID right after (a ping to the old ID gets nothing); read 1144 = {9, source 2 (log), 1 used, 254
 * free, flags formatted}. */
static void set_id(void)
{
    uint8_t packet[MAX_BATCH], w[10] = {0}, r[4];
    put16(w, 1144); memcpy(w + 2, "SID1", 4); w[6] = 9;
    enqueue(packet, instruction(packet, DEVICE_ID, 3, w, sizeof w), false);
    enqueue(packet, instruction(packet, DEVICE_ID, 1, NULL, 0), false);          /* old ID: silent now */
    enqueue(packet, instruction(packet, 9, 1, NULL, 0), false);
    put16(r, 1144); put16(r + 2, 8);
    enqueue(packet, instruction(packet, 9, 2, r, sizeof r), false);
    run_foreground();
    CHECK(reply_count == 3u && idlog_erases == 1u && idlog_programs == 2u);
    check_status(0, 0, 0);                                                         /* from ID 3 */
    CHECK(replies[1].bytes[4] == 9u && replies[1].bytes[7] == 0x55 && replies[1].bytes[8] == 0);
    CHECK(replies[2].bytes[4] == 9u && replies[2].bytes[8] == 0 && replies[2].bytes[9] == 9u && replies[2].bytes[10] == 2u);
    CHECK(get32(replies[2].bytes + 11) == (1u | (254u << 16)) && replies[2].bytes[15] == 1u);
    CHECK(replies[2].bytes[16] == 0x80u);                                          /* fast18: reported (bit 7), no WRP area over page 27 */
    CHECK(idlog_page[8 + 1] == 9u && idlog_page[0] == 'X');
}

/* fast18: read 1144 byte 7 reports the log page's write protection, decoded once at boot from FLASH_WRP1AR /
 * WRP1BR (read-only: nothing else touches them). Area B over pages 20..31 -> bit 1; area A over 0..26 does not cover it. */
static void set_id_wrp(void)
{
    uint8_t packet[MAX_BATCH], r[4];
    mock_wrp[0] = 0u | 26u << 16; mock_wrp[1] = 20u | 31u << 16;
    put16(r, 1144); put16(r + 2, 8);
    enqueue(packet, instruction(packet, DEVICE_ID, 2, r, sizeof r), false);
    enqueue(packet, instruction(packet, DEVICE_ID, 2, r, sizeof r), false);
    run_foreground();
    CHECK(reply_count == 2u && replies[0].bytes[16] == 0x82u && replies[1].bytes[16] == 0x82u);
    CHECK(wrp_reads == 2u);                                                       /* both registers, once, at boot */
}

/* fast17: 1144 errors and guards: a broadcast write and a Sync Write row write nothing (no flash program); bad magic 4,
 * size 5; read 1144 on a blank page = {0xFF none, source 0 NV, 0 used, 255 free, not formatted}. */
static void set_id_guards(void)
{
    uint8_t packet[MAX_BATCH], w[10] = {0}, bad[10] = {0}, shortw[6] = {0}, r[4];
    put16(w, 1144); memcpy(w + 2, "SID1", 4); w[6] = 9;
    memcpy(bad, w, sizeof bad); bad[2] = 'X';
    put16(shortw, 1144); memcpy(shortw + 2, "SID1", 4);
    enqueue(packet, instruction(packet, 0xfe, 3, w, sizeof w), false);            /* broadcast: no reply, nothing written */
    enqueue(packet, instruction(packet, DEVICE_ID, 3, bad, sizeof bad), false);
    enqueue(packet, instruction(packet, DEVICE_ID, 3, shortw, sizeof shortw), false);
    put16(r, 1144); put16(r + 2, 8);
    enqueue(packet, instruction(packet, DEVICE_ID, 2, r, sizeof r), false);
    run_foreground();
    CHECK(reply_count == 3u && idlog_programs == 0u && idlog_erases == 0u);
    check_status(0, 4, 0); check_status(1, 5, 0); check_status(2, 0, 8);
    CHECK(replies[2].bytes[9] == 0xffu && replies[2].bytes[10] == 0u && get32(replies[2].bytes + 11) == (255u << 16) && replies[2].bytes[15] == 0u);
}

/* PING reports the servo's stock model from its NV journal (1200 in this fixture), firmware 231. */
static void ping_model(void)
{
    uint8_t packet[MAX_BATCH];
    enqueue(packet, instruction(packet, DEVICE_ID, 1, NULL, 0), false);
    run_foreground();
    check_status(0, 0, 3);
    CHECK(replies[0].bytes[9] == 0xb0 && replies[0].bytes[10] == 0x04 && replies[0].bytes[11] == 231);
}

/* ---- fast18: saved baud rate. Write 1148 {'S','E','T','1', kind 2, code, 0, 0}, read 1148 {saved code,
 * start-up code, source 0 default / 1 device block / 2 log, boot state}; 844 takes all seven stock rates; start-up
 * precedence log > device block > 1M; the 1 Mbaud rescue window (200 ms) held only by a PING to us or broadcast. */
static size_t w844(uint8_t *packet, uint32_t bps)
{
    uint8_t p[6];
    put16(p, 844); put32(p + 2, bps);
    return instruction(packet, DEVICE_ID, 3, p, sizeof p);
}
static size_t w1148(uint8_t *packet, uint8_t id, const char magic[4], uint8_t kind, uint8_t value, uint8_t pad, uint16_t size)
{
    uint8_t p[2 + 8] = {0};
    put16(p, 1148); memcpy(p + 2, magic, 4); p[6] = kind; p[7] = value; p[8] = pad;
    return instruction(packet, id, 3, p, 2u + size);
}
static size_t rd(uint8_t *packet, uint8_t id, uint16_t address, uint16_t size)
{
    uint8_t p[4];
    put16(p, address); put16(p + 2, size);
    return instruction(packet, id, 2, p, sizeof p);
}
static void check_1148(size_t row, uint8_t saved, uint8_t boot, uint8_t source, uint8_t state)
{
    check_status(row, 0, 4);
    const uint8_t *v = replies[row].bytes + 9;
    fprintf(stdout, "read 1148 = %u %u %u %u\n", v[0], v[1], v[2], v[3]);
    CHECK(v[0] == saved && v[1] == boot && v[2] == source && v[3] == state);
}
static uint8_t logged_baud(void) { idlog l; idlog_scan(&l); return l.value[IDLOG_TYPE_BAUD]; }
/* a valid device block (format 1, default ID) with start-up baud code `code` */
static void devcfg_block(uint8_t code)
{
    memset(test_devcfg, 0, sizeof test_devcfg);
    memcpy(test_devcfg, "XLDC", 4); test_devcfg[4] = 1; test_devcfg[5] = 0xff; test_devcfg[6] = code; test_devcfg[7] = 0xff;
    put16(test_devcfg + 28, dxl_crc(test_devcfg, 28)); test_devcfg[30] = test_devcfg[31] = 0xff;
}
/* the settings log page as an earlier boot left it: one type-2 record per code */
static void log_bauds(const uint8_t *codes, unsigned n)
{
    idlog l; idlog_scan(&l);
    for (unsigned i = 0; i < n; ++i) CHECK(idlog_write(&l, IDLOG_TYPE_BAUD, codes[i]) == 0);
    idlog_programs = idlog_erases = 0;
}
static void arm_now(void) { app.enabled = true; }
static void disarm_now(void) { CHECK(idlog_programs == 0u && idlog_erases == 0u); app.enabled = false; }
static void flash_fails(void) { idlog_fail = true; app.enabled = false; }
static void code_is_9600(void) { CHECK(app.nv.bytes[8] == 0u && baud.current == 9600u); }
static void slow_ticks(void) { tx_byte_us = 1042u; }

/* 844: every stock rate is accepted (each switch confirmed by the next frame); an unsupported one answers 4. Address 8
 * reports the stock code. */
static void baud_844_rates(void)
{
    static const uint32_t rates[8] = {9600u, 57600u, 115200u, 2000000u, 3000000u, 4000000u, 1000000u, 1234567u};
    uint8_t packet[MAX_BATCH];
    for (unsigned k = 0; k < 8u; ++k) enqueue_at(packet, w844(packet, rates[k]), 0, k == 1u ? code_is_9600 : NULL);
    run_foreground();
    CHECK(reply_count == 8u);
    for (unsigned k = 0; k < 7u; ++k) check_status(k, 0, 0);
    check_status(7, 4, 0);
    CHECK(uart_sets == 7u);
    for (unsigned k = 0; k < 7u; ++k) CHECK(uart_bps[k] == rates[k]);
    CHECK(baud.current == 1000000u && baud.state == BUS_BAUD_STABLE && app.nv.bytes[8] == 3u);
}

/* 844 -> 57600, then 1148 at the new rate (the save frame confirms the switch) saves code 1 to the log page */
static void commit_save(void)
{
    uint8_t packet[MAX_BATCH];
    enqueue(packet, w844(packet, 57600u), false);
    enqueue(packet, w1148(packet, DEVICE_ID, "SET1", 2, 1, 0, 8), false);
    enqueue(packet, rd(packet, DEVICE_ID, 1148, 4), false);
    run_foreground();
    CHECK(reply_count == 3u && uart_sets == 1u && uart_bps[0] == 57600u);
    check_status(0, 0, 0); check_status(1, 0, 0);
    check_1148(2, 1, 3, 0, 0);
    CHECK(logged_baud() == 1u && idlog_page[8] == 2u && idlog_page[9] == 1u && idlog_erases == 1u && idlog_programs == 2u);
}

/* 1148 errors: size 5; bad magic, unknown kind, value other than the current code or 0xFF, non-zero padding 4; armed, a
 * flash failure 7. Nothing is written. A switch pending or unconfirmed (7) cannot meet a 1148 frame in the loop (the UART
 * switches before the next frame is parsed; the save frame itself confirms), so set_write is called directly for it. */
static void commit_errors(void)
{
    uint8_t packet[MAX_BATCH];
    enqueue(packet, w1148(packet, DEVICE_ID, "SET1", 2, 3, 0, 7), false);
    enqueue(packet, w1148(packet, DEVICE_ID, "SET2", 2, 3, 0, 8), false);
    enqueue(packet, w1148(packet, DEVICE_ID, "SET1", 3, 3, 0, 8), false);
    enqueue(packet, w1148(packet, DEVICE_ID, "SET1", 2, 1, 0, 8), false);
    enqueue(packet, w1148(packet, DEVICE_ID, "SET1", 2, 3, 1, 8), false);
    enqueue_at(packet, w1148(packet, DEVICE_ID, "SET1", 2, 3, 0, 8), 0, arm_now);
    enqueue_at(packet, w1148(packet, DEVICE_ID, "SET1", 2, 3, 0, 8), 0, flash_fails);
    run_foreground();
    CHECK(reply_count == 7u);
    static const uint8_t want[7] = {5, 4, 4, 4, 4, 7, 7};
    for (unsigned k = 0; k < 7u; ++k) check_status(k, want[k], 0);
    CHECK(idlog_programs == 0u && idlog_erases == 0u);
    static const uint8_t good[8] = {'S', 'E', 'T', '1', 2, 3, 0, 0};
    idlog_fail = false; app.enabled = false;
    baud.state = BUS_BAUD_PENDING; CHECK(set_write(good, 8) == 7);
    baud.state = BUS_BAUD_UNCONFIRMED; CHECK(set_write(good, 8) == 7);
    baud.state = BUS_BAUD_STABLE; baud.boot_state = BUS_BOOT_WAITING; CHECK(set_write(good, 8) == 7);
    CHECK(idlog_programs == 0u && idlog_erases == 0u);
    baud.boot_state = BUS_BOOT_RESCUED; CHECK(set_write(good, 8) == 0 && logged_baud() == 3u);
}

/* 0xFF clears: a saved 57600 (code 1) over a device block at 3M; rescued at 1M, the clear writes a 0xFF record (the next
 * boot then uses the device block: boot-precedence-1) */
static void commit_clear(void)
{
    static const uint8_t saved[1] = {1};
    devcfg_block(5); log_bauds(saved, 1);
    uint8_t packet[MAX_BATCH];
    enqueue(packet, instruction(packet, DEVICE_ID, 1, NULL, 0), false);
    enqueue(packet, w1148(packet, DEVICE_ID, "SET1", 2, 0xff, 0, 8), false);
    enqueue(packet, rd(packet, DEVICE_ID, 1148, 4), false);
    run_foreground();
    CHECK(reply_count == 3u && uart_sets == 0u);
    check_status(1, 0, 0);
    check_1148(2, 0xff, 1, 2, BUS_BOOT_RESCUED);
    CHECK(logged_baud() == IDLOG_NONE && idlog_page[16] == 2u && idlog_page[17] == 0xffu);
}

/* a broadcast 1148 is refused (silently) by an armed servo and saved by an OFF one */
static void commit_broadcast_mixed(void)
{
    uint8_t packet[MAX_BATCH];
    enqueue_at(packet, w1148(packet, 0xfe, "SET1", 2, 3, 0, 8), 0, arm_now);
    enqueue_at(packet, w1148(packet, 0xfe, "SET1", 2, 3, 0, 8), 0, disarm_now);
    enqueue(packet, rd(packet, DEVICE_ID, 1148, 4), false);
    run_foreground();
    CHECK(reply_count == 1u);
    check_1148(0, 3, 3, 0, 0);
    CHECK(logged_baud() == 3u);
}

/* start-up precedence, read 1148 inside the window, then 250 ms of silence:
 *   0: log 1 + block 5 -> 57600 (source log);  1: log 1 then cleared + block 5 -> 3M (source block);
 *   2: neither -> 1M, no window;               3: log 3 (a saved 1M) + block 5 -> 1M, no window */
static void boot_precedence(unsigned part)
{
    static const uint8_t logs[4][2] = {{1, 0}, {1, 0xff}, {0, 0}, {3, 0}};
    static const unsigned nlog[4] = {1, 2, 0, 1};
    static const uint8_t boot[4] = {1, 5, 3, 3}, source[4] = {2, 1, 0, 2};
    static const uint32_t bps[4] = {57600u, 3000000u, 0u, 0u};
    if (part != 2u) devcfg_block(5);
    log_bauds(logs[part], nlog[part]);
    uint8_t packet[MAX_BATCH];
    const uint8_t junk = 0;
    enqueue(packet, rd(packet, DEVICE_ID, 1148, 4), false);
    enqueue_at(&junk, 1, 250000u, NULL);
    run_foreground();
    CHECK(reply_count == 1u);
    check_1148(0, nlog[part] ? logs[part][nlog[part] - 1u] : 0xffu, boot[part], source[part], bps[part] ? BUS_BOOT_WAITING : BUS_BOOT_NONE);
    if (bps[part]) CHECK(uart_sets == 1u && uart_bps[0] == bps[part] && baud.boot_state == BUS_BOOT_SWITCHED && app.nv.bytes[8] == boot[part]);
    else CHECK(uart_sets == 0u && baud.boot_state == BUS_BOOT_NONE && baud.current == 1000000u);
}

/* the 200 ms rescue window (saved 3M): 0 a read to our ID, 1 a PING to another ID and another servo's status packet
 * do not hold it; 2 a PING to our ID and 3 a broadcast PING keep 1 Mbaud for this power cycle */
static void rescue_ping_only(unsigned part)
{
    static const uint8_t saved[1] = {5};
    log_bauds(saved, 1);
    uint8_t packet[MAX_BATCH], status[1] = {0};
    const uint8_t junk = 0;
    if (part == 0u) enqueue(packet, rd(packet, DEVICE_ID, 1148, 4), false);
    if (part == 1u) { enqueue(packet, instruction(packet, 9, 1, NULL, 0), false); enqueue(packet, instruction(packet, 7, 0x55, status, 1), false); }
    if (part == 2u) enqueue(packet, instruction(packet, DEVICE_ID, 1, NULL, 0), false);
    if (part == 3u) enqueue(packet, instruction(packet, 0xfe, 1, NULL, 0), false);
    enqueue_at(&junk, 1, 250000u, NULL);
    run_foreground();
    if (part < 2u) CHECK(uart_sets == 1u && uart_bps[0] == 3000000u && baud.boot_state == BUS_BOOT_SWITCHED);
    else CHECK(uart_sets == 0u && baud.boot_state == BUS_BOOT_RESCUED && baud.current == 1000000u);
    CHECK(baud.boot_since_us + BUS_RESCUE_US <= mock_us);
}

/* during the window 1148 is refused (a switch is pending); rescued at 1M it saves code 3 (the next boot: 1M, no window,
 * boot-precedence-3) */
static void commit_while_rescued(void)
{
    static const uint8_t saved[1] = {5};
    log_bauds(saved, 1);
    uint8_t packet[MAX_BATCH];
    enqueue(packet, w1148(packet, DEVICE_ID, "SET1", 2, 3, 0, 8), false);
    enqueue(packet, instruction(packet, DEVICE_ID, 1, NULL, 0), false);
    enqueue(packet, w1148(packet, DEVICE_ID, "SET1", 2, 3, 0, 8), false);
    enqueue(packet, rd(packet, DEVICE_ID, 1148, 4), false);
    run_foreground();
    CHECK(reply_count == 4u && uart_sets == 0u);
    check_status(0, 7, 0); check_status(2, 0, 0);
    check_1148(3, 3, 5, 2, BUS_BOOT_RESCUED);
    CHECK(logged_baud() == 3u);
}

/* 9600: a 256 B read (267 B on the wire, ~278 ms) whose request arrives in two parts 4 ms apart: no frame-gap reset
 * (5 ms at 9600), and the reply's blocking transmit with the tick running does not trip the main-loop stall check */
static void slow_long_reply(void)
{
    uint8_t packet[MAX_BATCH];
    enqueue(packet, w844(packet, 9600u), false);
    size_t n = rd(packet, DEVICE_ID, 0, 256);
    enqueue_at(packet, 7, 0, slow_ticks);
    enqueue_at(packet + 7, n - 7u, 4000u, NULL);
    run_foreground();
    CHECK(uart_sets == 1u && uart_bps[0] == 9600u && reply_count == 2u);
    check_status(0, 0, 0); check_status(1, 0, 256);
    fprintf(stdout, "9600 reply %u B, %u ticks during it, gap resets %u\n", replies[1].count, tx_ticks, parse_gap_resets);
    CHECK(tx_ticks * APP_PERIOD_US > MAIN_STALL_US && parse_gap_resets == 0u && main_stall_allow_us == 0u && app.faults == 0u);
}

/* Release number and ABI */
static void release_19(void)
{
    uint8_t packet[MAX_BATCH];
    enqueue(packet, rd(packet, DEVICE_ID, 1120, 16), false);
    run_foreground();
    check_status(0, 0, 16);
    CHECK(get32(replies[0].bytes + 9) == (19u | ((uint32_t)FW231_VARIANT << 16) | (7u << 24)));   /* fast19: release 19 / ABI 7 */
}

/* ---- fast19 driver options: write/read 1156 ---- */
static unsigned tick_n;
static void ticks(unsigned n) { for (unsigned i = 0; i < n; ++i, ++tick_n) run_tick(1000u + tick_n * APP_PERIOD_US, 0, 8); }
static size_t w1156(uint8_t *packet, const uint8_t *value, uint16_t size)
{
    uint8_t p[2 + 2] = {0};
    put16(p, 1156); memcpy(p + 2, value, size);
    return instruction(packet, DEVICE_ID, 3, p, 2u + size);
}
/* Boot: read 1156 (all zero), write 3 (both on: brake to the bridge and the joint, PA12 configured once), a 2 B write (5),
 * unknown bit 2 (4; nothing changes). */
static void driver_options_1156(void)
{
    uint8_t packet[MAX_BATCH], three = 3u, four = 4u, two[2] = {1u, 0u};
    enqueue(packet, rd(packet, DEVICE_ID, 1156, 16), false);
    enqueue(packet, w1156(packet, &three, 1), false);
    enqueue(packet, w1156(packet, two, 2), false);
    enqueue(packet, w1156(packet, &four, 1), false);
    run_foreground();
    check_status(0, 0, 16);
    for (unsigned i = 0; i < 16u; ++i) CHECK(replies[0].bytes[9 + i] == 0u);
    check_status(1, 0, 0); check_status(2, 5, 0); check_status(3, 4, 0);
    CHECK(mock_brake && app.control.brake && fault_pin_inits == 1u);
    uint8_t r[16];
    CHECK(read_atomic(&app, 1156, 16, r) == 0 && get32(r) == 3u);
    CHECK(read_atomic(&app, 1156, 12, r) == 5);
}
/* ARMED: 7 and nothing changes; OFF again: bit 1 alone (no brake), then 0 (both off; the pin stays configured). */
static void driver_options_armed(void)
{
    uint8_t packet[MAX_BATCH], one = 1u, two = 2u, zero = 0u;
    enqueue_at(packet, w1156(packet, &one, 1), 0, arm_now);
    enqueue_at(packet, w1156(packet, &two, 1), 0, disarm_now);
    enqueue(packet, w1156(packet, &zero, 1), false);
    run_foreground();
    check_status(0, 7, 0); check_status(1, 0, 0); check_status(2, 0, 0);
    CHECK(!mock_brake && !app.control.brake && fault_pin_inits == 1u);
    uint8_t r[16];
    CHECK(read_atomic(&app, 1156, 16, r) == 0 && get32(r) == 0u);
}
/* Bit 1: a run of 51 gate-high ticks with PA12 low latches APP_FAULT_DRIVER; 50 does not; a high PA12 or a gate-low tick ends
 * the run (gate-low ticks are not counted). */
static void driver_check_trip(void)
{
    CHECK(app_init(&app, test_calibration, test_nv, true));
    next_tick_us = 1000;
    uint8_t two = 2u;
    CHECK(write_atomic(&app, 1156, 1, &two) == 0);
    CHECK(fault_pin_inits == 1u && !mock_brake && !app.control.brake);
    mock_fault_pins = 3u; ticks(50); CHECK(app.faults == 0u);
    mock_fault_pins = 1u; ticks(1);
    uint8_t r[16];
    CHECK(read_atomic(&app, 1156, 16, r) == 0);   /* run 0, longest 50 */
    CHECK(get32(r) == 2u && get32(r + 4) == 51u && get32(r + 8) == 50u && get32(r + 12) == (50u << 16));
    mock_fault_pins = 3u; ticks(50); CHECK(app.faults == 0u);
    mock_fault_pins = 2u; ticks(3);
    mock_fault_pins = 3u; ticks(50); CHECK(app.faults == 0u);
    ticks(1); CHECK(app.faults == APP_FAULT_DRIVER);
    CHECK(read_atomic(&app, 1156, 16, r) == 0);
    fprintf(stdout, "1156 = %u %u %u %#x\n", get32(r), get32(r + 4), get32(r + 8), get32(r + 12));
    CHECK(get32(r) == 2u && get32(r + 4) == 152u && get32(r + 8) == 151u && get32(r + 12) == (51u | (51u << 16)));
    CHECK(write_atomic(&app, 1156, 1, &two) == 0);   /* every write resets the counters */
    CHECK(read_atomic(&app, 1156, 16, r) == 0 && get32(r + 4) == 0u && get32(r + 8) == 0u && get32(r + 12) == 0u);
}
/* Bit 1 off (boot): nothing is counted or tripped, the pin is never configured (fast18). */
static void driver_check_off(void)
{
    CHECK(app_init(&app, test_calibration, test_nv, true));
    next_tick_us = 1000;
    mock_fault_pins = 3u; ticks(200);
    CHECK(app.faults == 0u && fault_pin_inits == 0u);
    uint8_t r[16];
    CHECK(read_atomic(&app, 1156, 16, r) == 0);
    for (unsigned i = 0; i < 16u; ++i) CHECK(r[i] == 0u);
}
/* Configure, ARM in PD hold and drive open-loop duty +100; 5 ticks at that duty. */
static void arm_duty_100(void)
{
    uint8_t b[48] = {0};
    put32(b, 1u); put32(b + 4, 229376u); put32(b + 8, 6554u); put32(b + 12, 845414u); put32(b + 16, 2u << 24);
    put32(b + 20, 737857423u); put32(b + 24, 69489982u); put32(b + 28, 3272216u); put32(b + 36, 16u << 20);
    put32(b + 40, 1u); put32(b + 44, JC_CONFIG_MAGIC);
    CHECK(write_atomic(&app, 320, 48, b) == 0);
    ticks(10);                                       /* estimator history after the configure */
    uint8_t m[16] = {0}, one = 1u;
    put32(m, 0x80000000u); CHECK(write_atomic(&app, 260, 4, m) == 0);
    put32(m, (uint32_t)app.position_counts); put32(m + 4, 1u); CHECK(write_atomic(&app, 256, 16, m) == 0);
    CHECK(write_atomic(&app, 64, 1, &one) == 0);
    ticks(5); CHECK(app.enabled && app.faults == 0u);
    put32(m, 100u); CHECK(write_atomic(&app, 260, 4, m) == 0);
    ticks(5); CHECK(applied_pwm == 100);
}
/* A trip while driving coasts in the SAME tick (the check runs before `if(app.faults)bridge_disable()`). */
static void driver_check_trip_armed(void)
{
    CHECK(app_init(&app, test_calibration, test_nv, true));
    next_tick_us = 1000;
    ticks(40);
    uint8_t two = 2u;
    CHECK(write_atomic(&app, 1156, 1, &two) == 0);
    mock_fault_pins = 1u;                            /* gate high, PA12 high while arming */
    arm_duty_100();
    mock_fault_pins = 3u; ticks(50);                 /* 50 lows: no trip, still driving */
    CHECK(app.enabled && app.faults == 0u && applied_pwm == 100);
    unsigned d = disables;
    ticks(1);                                        /* the 51st low */
    CHECK(app.faults == APP_FAULT_DRIVER && !app.enabled);
    CHECK(disables - d == 1u && applied_pwm == 0);   /* coasting before the tick ends */
}
/* Brake at zero through the real tick (open-loop duty 0 after a drive): with bit 0 every tick sets duty 0 on the bridge
 * (braking); without it the tick coasts (bridge_disable). OFF coasts either way. */
static void driver_brake_tick(bool brake)
{
    CHECK(app_init(&app, test_calibration, test_nv, true));
    next_tick_us = 1000;
    ticks(40);
    if (brake) {
        uint8_t one = 1u;
        CHECK(write_atomic(&app, 1156, 1, &one) == 0);
        CHECK(mock_brake && app.control.brake);
    }
    arm_duty_100();
    uint8_t m[16] = {0}, zero = 0u;
    put32(m, 0u); CHECK(write_atomic(&app, 260, 4, m) == 0);
    unsigned z = zero_sets, d = disables;
    ticks(20);
    fprintf(stdout, "brake=%d: zero duty sets %u, disables %u\n", brake, zero_sets - z, disables - d);
    CHECK(app.enabled && app.faults == 0u && applied_pwm == 0);
    if (brake) CHECK(zero_sets - z == 20u && disables == d);
    else CHECK(zero_sets == z && disables - d == 20u);
    CHECK(write_atomic(&app, 64, 1, &zero) == 0);
    z = zero_sets; d = disables;
    ticks(5);
    CHECK(!app.enabled && zero_sets == z && disables - d == 5u);
}

static void parser_recovery(bool loss, bool skip)
{
    uint8_t ping[MAX_BATCH];
    size_t ping_size = instruction(ping, DEVICE_ID, 1, NULL, 0);
    if (!loss) {
        enqueue(ping, 7, false);
        enqueue(ping + 7, ping_size - 7, false);
    } else {
        if (skip) {
            /* Beginning of a longer broadcast status, whose remaining bytes
             * were lost. The parser skips its unstuffed body. */
            const uint8_t prefix[] = {0xff, 0xff, 0xfd, 0, 0xfe, 0x10, 0x01, 0x55};
            enqueue(prefix, sizeof prefix, false);
        } else {
            uint8_t packet[MAX_BATCH], params[12] = {0};
            put16(params, 65);
            instruction(packet, DEVICE_ID, 3, params, sizeof params);
            enqueue(packet, 9, false);
        }
        enqueue(ping, ping_size, true);
    }
    run_foreground();
    CHECK(reply_count == 1);
    check_status(0, 0, 3);
    CHECK(replies[0].bytes[9] == 176 && replies[0].bytes[10] == 4);
    CHECK(replies[0].bytes[11] == APP_FIRMWARE_VERSION);
    CHECK(parse_gap_resets == 0);
    CHECK(parse_loss_resets == (APP_DIAG860 && loss && !skip ? 1u : 0u));   /* fast18: counted only by logging builds */
    CHECK(app.faults == 0);
}

static void goal_retry(unsigned pending, bool group, bool invalid, bool reference_race)
{
    const uint32_t target = 137;
    uint8_t packet[MAX_BATCH], params[21] = {0};
    size_t size;
    advance_after_capture = reference_race;
    pending_checks_left = pending;
    put16(params, GOAL);
    if (group) {
        put16(params + 2, 16);
        params[4] = DEVICE_ID;
        put32(params + 5, target);
        put32(params + 9, 1);
        size = instruction(packet, 0xfe, 0x83, params, sizeof params);
    } else {
        put32(params + 2, target);
        put32(params + 6, invalid ? 0u : 1u);
        size = instruction(packet, DEVICE_ID, 3, params, 18);
    }
    enqueue(packet, size, false);
    put16(params + 2, 16);
    size = instruction(packet, DEVICE_ID, 2, params, 4);
    enqueue(packet, size, false);
    run_foreground();

    const bool accepted = pending < 3 && !invalid;
    const unsigned attempts = invalid ? 1u : accepted ? pending + 1u + reference_race : 3u;
    const size_t read_row = group ? 0 : 1;
    CHECK(reply_count == read_row + 1);
    if (!group)
        check_status(0, accepted ? 0 : invalid ? 4 : 7, 0);
    check_status(read_row, 0, 16);
    CHECK(get32(replies[read_row].bytes + 9) == (accepted ? target : 0));
    CHECK(app.target_configured == accepted);
    CHECK(app.epoch == (accepted ? 1u : 0u));
    CHECK(captures == attempts);
    CHECK(pending_checks == (invalid ? 0u : attempts));
    if (reference_race)
        CHECK(!app.reference.active);
    CHECK(app.faults == 0);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    init_boot_data();
    idlog_blank();
    const char *test = argv[1];
    if (!strcmp(test, "deadline-51")) deadline_regression();
    else if (!strcmp(test, "deadline-threshold")) deadline_threshold();
    else if (!strcmp(test, "deadline-overrun")) deadline_overrun();
    else if (!strcmp(test, "parser-fragmented")) parser_recovery(false, false);
    else if (!strcmp(test, "parser-loss")) parser_recovery(true, false);
    else if (!strcmp(test, "parser-skip-loss")) parser_recovery(true, true);
    else if (!strcmp(test, "goal-unicast-pending")) goal_retry(1, false, false, false);
    else if (!strcmp(test, "goal-sync-pending")) goal_retry(2, true, false, false);
    else if (!strcmp(test, "goal-retry-ceiling")) goal_retry(3, false, false, false);
    else if (!strcmp(test, "goal-invalid")) goal_retry(0, false, true, false);
    else if (!strcmp(test, "goal-reference-race")) goal_retry(0, false, false, true);
    else if (!strcmp(test, "watchdog-main-loop-only")) watchdog_only_from_main_loop();
    else if (!strcmp(test, "loader-crc-cached")) loader_crc_cached();
    else if (!strcmp(test, "lease-renew-torque")) lease_renewal(true);
    else if (!strcmp(test, "lease-renew-other")) lease_renewal(false);
    else if (!strcmp(test, "torque-writes-masked")) torque_writes_masked();
    else if (!strcmp(test, "ping-model")) ping_model();
    else if (!strcmp(test, "set-id")) set_id();
    else if (!strcmp(test, "set-id-wrp")) set_id_wrp();
    else if (!strcmp(test, "set-id-guards")) set_id_guards();
    else if (!strcmp(test, "baud-844-rates")) baud_844_rates();
    else if (!strcmp(test, "commit-save")) commit_save();
    else if (!strcmp(test, "commit-errors")) commit_errors();
    else if (!strcmp(test, "commit-clear")) commit_clear();
    else if (!strcmp(test, "commit-broadcast-mixed")) commit_broadcast_mixed();
    else if (!strcmp(test, "commit-while-rescued")) commit_while_rescued();
    else if (!strcmp(test, "slow-long-reply")) slow_long_reply();
    else if (!strcmp(test, "release-19")) release_19();
    else if (!strcmp(test, "driver-options-1156")) driver_options_1156();
    else if (!strcmp(test, "driver-options-armed")) driver_options_armed();
    else if (!strcmp(test, "driver-check-trip")) driver_check_trip();
    else if (!strcmp(test, "driver-check-off")) driver_check_off();
    else if (!strcmp(test, "driver-check-trip-armed")) driver_check_trip_armed();
    else if (!strcmp(test, "driver-brake-on")) driver_brake_tick(true);
    else if (!strcmp(test, "driver-brake-off")) driver_brake_tick(false);
    else if (!strncmp(test, "boot-precedence-", 16) && test[16] >= '0' && test[16] <= '3' && !test[17])
        boot_precedence((unsigned)(test[16] - '0'));
    else if (!strncmp(test, "rescue-ping-only-", 17) && test[17] >= '0' && test[17] <= '3' && !test[18])
        rescue_ping_only((unsigned)(test[17] - '0'));
    else if (!strncmp(test, "trimmed-registers-", 18) && test[18] >= '0' && test[18] <= '4' && !test[19])
        trimmed_registers((unsigned)(test[18] - '0'));
    else CHECK(false);
    printf("PASS %s\n", test);
    return 0;
}
