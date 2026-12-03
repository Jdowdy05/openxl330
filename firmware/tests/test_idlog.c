/* fast17: ID log (firmware/idlog.c) against a simulated STM32G0 page: program only on erased double words (else the
 * write fails, like PROGERR), whole-page erase, torn programs, ECC errors on read, power loss between erase and rewrite.
 * fast18 (v1.1 Stage 6): typed settings log (type 1 ID, type 2 start-up baud), re-format keeps the other type, power loss
 * after every flash step, fast17 pages, future multi-slot records skipped. */
#include "idlog.h"
#include "protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static volatile uint8_t page[IDLOG_BYTES];
static unsigned erases, programs, fail_program_at = ~0u, torn_bytes, ecc_calls, ecc_slot = ~0u, flip_program_at = ~0u;
static bool fail_erase;
static void fill(uint8_t v) { for (unsigned i = 0; i < IDLOG_BYTES; i++) page[i] = v; }
static bool f_erase(void) { erases++; if (fail_erase) return false; fill(0xff); return true; }
static bool f_program(uint32_t off, const uint8_t r[8]) {
    assert(off % 8u == 0 && off < IDLOG_BYTES);
    for (unsigned i = 0; i < 8u; i++) if (page[off + i] != 0xffu) return false;      /* PROGERR: not erased */
    if (programs++ == fail_program_at) {                                              /* power cut mid-program */
        for (unsigned i = 0; i < torn_bytes; i++) page[off + i] = r[i];
        return false;
    }
    for (unsigned i = 0; i < 8u; i++) page[off + i] = r[i];
    if (programs - 1u == flip_program_at) page[off + 1] ^= 1u;                       /* reports success, lands a flipped bit */
    return true;
}
/* idlog_scan calls ecc_take() once to discard a stale latch, then after each slot it reads: call k (k >= 1) follows slot k-1 */
bool platform_idlog_ecc_take(void) { unsigned k = ecc_calls++; return ecc_slot != ~0u && k >= 1u && k - 1u == ecc_slot; }
bool platform_flash_idlog(uint32_t offset, const uint8_t record[8]) { return record ? f_program(offset, record) : f_erase(); }
const volatile uint8_t *platform_idlog_page(void) { return page; }
static idlog scan(void) { idlog l; ecc_calls = 0; idlog_scan(&l); return l; }
static uint8_t wrt(idlog *l, uint8_t type, uint8_t v) { ecc_calls = 1000; return idlog_write(l, type, v); }
static uint8_t wr(idlog *l, uint8_t id) { return wrt(l, IDLOG_TYPE_ID, id); }
#define ID(l) ((l).value[IDLOG_TYPE_ID])
#define BAUD(l) ((l).value[IDLOG_TYPE_BAUD])
static void put(unsigned slot, uint8_t a, uint8_t b, uint8_t c, uint8_t d, uint16_t seq)
{
    uint8_t r[8] = {a, b, c, d, (uint8_t)seq, (uint8_t)(seq >> 8), 0, 0}; uint16_t k = dxl_crc(r, 6); r[6] = (uint8_t)k; r[7] = (uint8_t)(k >> 8);
    for (unsigned i = 0; i < 8u; i++) page[8u * slot + i] = r[i];
}
static void header(void) { static const uint8_t h[8] = {'X', 'L', 'I', 'D', 1, 0, 0, 0}; uint8_t r[8]; memcpy(r, h, 8);
    uint16_t k = dxl_crc(r, 6); r[6] = (uint8_t)k; r[7] = (uint8_t)(k >> 8); for (unsigned i = 0; i < 8u; i++) page[i] = r[i]; }
/* fast18 cases (typed records) */
static void typed(void)
{
    fill(0xff); idlog l = scan(); assert(ID(l) == IDLOG_NONE && BAUD(l) == IDLOG_NONE);
    /* typed-newest-wins: each type's newest valid record */
    assert(wr(&l, 5) == 0 && wrt(&l, IDLOG_TYPE_BAUD, 1) == 0 && wr(&l, 7) == 0);
    assert(ID(l) == 7 && BAUD(l) == 1); l = scan(); assert(ID(l) == 7 && BAUD(l) == 1 && l.next == 4 && l.seq == 3);
    assert(wrt(&l, IDLOG_TYPE_BAUD, IDLOG_NONE) == 0); l = scan(); assert(ID(l) == 7 && BAUD(l) == IDLOG_NONE);
    /* range: baud 0..6, ID 0..252, 0xFF clears; unknown types refused, nothing written */
    unsigned p0 = programs, e0 = erases;
    assert(wrt(&l, IDLOG_TYPE_BAUD, 7) == 4 && wrt(&l, IDLOG_TYPE_ID, 253) == 4 && wrt(&l, 0, 1) == 4 && wrt(&l, 3, 1) == 4 && wrt(&l, 0xff, 1) == 4);
    assert(wrt(&l, 0, 0) == 4 && wrt(&l, 0, IDLOG_NONE) == 4 && wrt(&l, 3, IDLOG_NONE) == 4);
    assert(programs == p0 && erases == e0);
    for (uint8_t c = 0; c <= 6u; c++) { assert(wrt(&l, IDLOG_TYPE_BAUD, c) == 0); l = scan(); assert(BAUD(l) == c && ID(l) == 7); }
    /* a type-2 record out of range (valid CRC) is ignored by the scan */
    put(l.next, 2, 7, 7 ^ 0xff, 0, 99); l = scan(); assert(BAUD(l) == 6);
    puts("settings log: newest record per type, 0xFF clears, value ranges (ID 0..252, baud 0..6), unknown types refused PASS");

    /* fast17-page-compaction: a full page written by fast17 (header + type-1 records only); a baud write re-formats and
     * writes the ID back first */
    fill(0xff); header();
    for (unsigned s = 1; s < IDLOG_SLOTS; s++) put(s, 1, (uint8_t)(s % 200u), (uint8_t)((s % 200u) ^ 0xffu), 0, (uint16_t)s);
    l = scan(); assert(l.formatted && l.next == IDLOG_SLOTS && ID(l) == (IDLOG_SLOTS - 1u) % 200u && BAUD(l) == IDLOG_NONE);
    e0 = erases; assert(wrt(&l, IDLOG_TYPE_BAUD, 1) == 0 && erases == e0 + 1);
    l = scan(); assert(ID(l) == (IDLOG_SLOTS - 1u) % 200u && BAUD(l) == 1 && l.next == 3 && page[8] == 1 && page[16] == 2);
    puts("fast17 page: read unchanged; a full page re-formats with the logged ID written back before the new baud record PASS");

    /* power-loss-steps: a full page with ID 9 and baud 4; a baud-5 write re-formats: erase, header, ID 9 back, baud 5.
     * Cut power during each program (0..7 bytes landed) or fail the erase: every type reads old, none or new, nothing else. */
    for (unsigned step = 0; step <= 3u; step++)
        for (unsigned torn = 0; torn < 8u; torn++) {
            fill(0xff); header(); for (unsigned s = 1; s < IDLOG_SLOTS; s++) put(s, s & 1u ? 1 : 2, s & 1u ? 9 : 4, s & 1u ? 9 ^ 0xff : 4 ^ 0xff, 0, (uint16_t)s);
            l = scan(); assert(ID(l) == 9 && BAUD(l) == 4 && l.next == IDLOG_SLOTS);
            if (step == 0u) fail_erase = true; else { fail_program_at = programs + step - 1u; torn_bytes = torn; }
            assert(wrt(&l, IDLOG_TYPE_BAUD, 5) == 7);
            fail_erase = false; fail_program_at = ~0u;
            l = scan();
            assert(ID(l) == 9 || ID(l) == IDLOG_NONE); assert(BAUD(l) == 4 || BAUD(l) == 5 || BAUD(l) == IDLOG_NONE);
            if (step == 0u) assert(ID(l) == 9 && BAUD(l) == 4);                         /* erase refused: untouched */
            if (step == 1u) assert(!l.formatted && ID(l) == IDLOG_NONE && BAUD(l) == IDLOG_NONE);   /* torn header */
            if (step == 2u) assert(l.formatted && ID(l) == IDLOG_NONE && BAUD(l) == IDLOG_NONE);    /* torn ID write-back */
            if (step == 3u) assert(l.formatted && ID(l) == 9 && BAUD(l) == IDLOG_NONE);             /* torn new record */
            assert(wrt(&l, IDLOG_TYPE_BAUD, 5) == 0); l = scan(); assert(BAUD(l) == 5);   /* the next write recovers */
        }
    /* read-back: a write-back or new record that reports success but lands a flipped bit is caught (7); the next write
     * re-formats */
    for (unsigned step = 2; step <= 3u; step++) {
        fill(0xff); header(); for (unsigned s = 1; s < IDLOG_SLOTS; s++) put(s, s & 1u ? 1 : 2, s & 1u ? 9 : 4, s & 1u ? 9 ^ 0xff : 4 ^ 0xff, 0, (uint16_t)s);
        l = scan(); flip_program_at = programs + step - 1u;
        assert(wrt(&l, IDLOG_TYPE_BAUD, 5) == 7); flip_program_at = ~0u;
        e0 = erases; assert(wrt(&l, IDLOG_TYPE_BAUD, 5) == 0 && erases == e0 + 1); l = scan(); assert(BAUD(l) == 5);
    }
    puts("settings log power loss: erase refused, torn header / ID write-back / new record (0..7 bytes): old, none or new only; the next write recovers PASS");

    /* fast18 review P1-L1: a transient program failure during a re-format (no power cut, so the RAM state lives on), then a
     * retry: the retry must write back what the servo had, not what the half-written page shows. Each type, each program
     * step after the erase (header, write-back, new record), 0..7 bytes landed; also a failed append without a re-format. */
    for (unsigned type = IDLOG_TYPE_ID; type <= IDLOG_TYPE_BAUD; type++)
        for (unsigned step = 0; step <= 3u; step++)
            for (unsigned torn = 0; torn < 8u; torn++) {
                fill(0xff); header(); for (unsigned s = 1; s < IDLOG_SLOTS; s++) put(s, s & 1u ? 1 : 2, s & 1u ? 9 : 4, s & 1u ? 9 ^ 0xff : 4 ^ 0xff, 0, (uint16_t)s);
                l = scan(); assert(ID(l) == 9 && BAUD(l) == 4 && l.next == IDLOG_SLOTS);
                const uint8_t nv = type == IDLOG_TYPE_ID ? 11 : 5;
                if (step == 0u) fail_erase = true; else { fail_program_at = programs + step - 1u; torn_bytes = torn; }
                assert(wrt(&l, (uint8_t)type, nv) == 7);
                fail_erase = false; fail_program_at = ~0u;
                assert(ID(l) == 9 && BAUD(l) == 4 && !l.formatted);                           /* RAM keeps what the servo had */
                assert(wrt(&l, (uint8_t)type, nv) == 0); l = scan();
                assert(ID(l) == (type == IDLOG_TYPE_ID ? 11 : 9) && BAUD(l) == (type == IDLOG_TYPE_BAUD ? 5 : 4));
            }
    fill(0xff); l = scan(); assert(wr(&l, 9) == 0 && wrt(&l, IDLOG_TYPE_BAUD, 4) == 0);
    fail_program_at = programs; torn_bytes = 3; assert(wr(&l, 12) == 7); fail_program_at = ~0u;
    assert(ID(l) == 9 && BAUD(l) == 4);
    assert(wrt(&l, IDLOG_TYPE_BAUD, 6) == 0); l = scan(); assert(ID(l) == 9 && BAUD(l) == 6);
    puts("settings log transient failure (review P1-L1): a failed write keeps every value in RAM; the retry writes the other type back PASS");

    /* future-records-skipped: a future multi-slot record (byte 3 = continuation count, continuations start with 0x00) and
     * type-0 / unknown-type slots with valid CRCs never parse as an ID or a baud; records after them still count */
    fill(0xff); header();
    put(1, 1, 3, 3 ^ 0xff, 0, 1);
    put(2, 0x10, 0x55, 0xaa, 2, 2); put(3, 0, 1, 1 ^ 0xff, 0, 2); put(4, 0, 2, 2 ^ 0xff, 0, 2);   /* future type 0x10, 2 continuations */
    put(5, 2, 6, 6 ^ 0xff, 0, 3);
    put(6, 3, 1, 1 ^ 0xff, 0, 4);                                                                     /* unknown type 3 */
    put(7, 2, 5, 5 ^ 0xff, 1, 5);                                                                     /* baud with byte 3 set */
    put(8, 0, 0, 0xff, 0, 6); put(9, 0, IDLOG_NONE, 0, 0, 7);                                         /* type 0, values 0 / 0xFF */
    l = scan(); assert(ID(l) == 3 && BAUD(l) == 6 && l.next == 10 && l.formatted && l.seq == 3);
    puts("settings log: future multi-slot, type-0 continuation and unknown-type slots skipped; known records around them read PASS");

    /* ecc-boot-fallback: ECC on the newest baud record: the previous baud wins (never garbage); the next write re-formats and
     * keeps both values */
    fill(0xff); l = scan(); assert(wr(&l, 8) == 0 && wrt(&l, IDLOG_TYPE_BAUD, 1) == 0 && wrt(&l, IDLOG_TYPE_BAUD, 2) == 0);
    ecc_slot = 3; l = scan(); assert(l.ecc_seen && ID(l) == 8 && BAUD(l) == 1); ecc_slot = ~0u;
    e0 = erases; assert(wr(&l, 10) == 0 && erases == e0 + 1); l = scan(); assert(ID(l) == 10 && BAUD(l) == 1 && l.next == 3 && !l.ecc_seen);
    puts("settings log ECC: a bad newest baud record falls back to the previous one; the re-format keeps the other type PASS");
}


/* fast18 (owner 2026-12-01): read 1144 byte 7 = the write-protection state of the log page (page 27), decoded from FLASH_WRP1AR
 * / WRP1BR as loaded from the option bytes: bit 0 page 27 inside area A, bit 1 inside area B, bit 7 = reported (fast17: 0). STM32G030 fields: STRT bits
 * 4:0, END bits 20:16 (page numbers); an area protects STRT..END, none when STRT > END. Other bits are ignored. */
static void wrp(void)
{
    const uint32_t off = 0x1fu;                                   /* factory: STRT 31 > END 0, no area */
    assert(idlog_wrp(off, off) == 0x80u);
    assert(idlog_wrp(27u | 27u << 16, off) == 0x81u);                /* A is exactly page 27 */
    assert(idlog_wrp(off, 27u | 27u << 16) == 0x82u);                /* B is exactly page 27 */
    assert(idlog_wrp(0u | 31u << 16, 20u | 31u << 16) == 0x83u);     /* both cover it */
    assert(idlog_wrp(0u | 26u << 16, 28u | 31u << 16) == 0x80u);     /* pages 0..26 and 28..31: not page 27 */
    assert(idlog_wrp(28u | 27u << 16, off) == 0x80u);                /* STRT > END: no area */
    assert(idlog_wrp(0xffe0ffe0u | 27u | 27u << 16, 0xffe0ffe0u | off) == 0x81u);   /* bits outside the fields ignored */
    assert(idlog_wrp(0x1f001fu, 0u) == 0x80u);                       /* A = page 31 only; B = page 0 only */
    assert(idlog_wrp(0xffe00000u, 0xffe00000u | off) == 0x80u);      /* A = page 0 only, B none: the reserved bits above END do not count */
    puts("settings log WRP report: bit 7 reported, page 27 inside area A -> bit 0, area B -> bit 1, STRT > END = none, other bits ignored PASS");
}

int main(void)
{
    wrp();
    fill(0xff);
    /* blank page and a page of old program bytes: not formatted, no ID; the first write formats it (one erase) */
    idlog l = scan(); assert(!l.formatted && ID(l) == IDLOG_NONE);
    fill(0x00); l = scan(); assert(!l.formatted && ID(l) == IDLOG_NONE);
    erases = 0; assert(wr(&l, 7) == 0 && erases == 1 && ID(l) == 7 && l.next == 2);
    l = scan(); assert(l.formatted && ID(l) == 7 && l.next == 2 && l.seq == 1);
    /* appends without erasing; the last valid record wins; 0xFF = no override */
    assert(wr(&l, 9) == 0 && wr(&l, IDLOG_NONE) == 0 && wr(&l, 252) == 0 && erases == 1);
    l = scan(); assert(ID(l) == 252 && l.seq == 4 && l.next == 5);
    assert(wr(&l, IDLOG_NONE) == 0); l = scan(); assert(ID(l) == IDLOG_NONE && l.seq == 5);
    /* torn program (power cut after 1..7 bytes): the partial record fails its CRC, the previous one wins */
    assert(wr(&l, 3) == 0);
    for (unsigned t = 1; t < 8; t++) {
        fail_program_at = programs; torn_bytes = t;
        assert(wr(&l, 4) == 7);
        fail_program_at = ~0u;
        l = scan(); assert(ID(l) == 3 && l.formatted);
    }
    assert(wr(&l, 5) == 0); l = scan(); assert(ID(l) == 5);       /* writing goes on after the torn slots */
    /* fill the page (255 records); the next write erases and keeps only the new one */
    while (l.next < IDLOG_SLOTS) assert(wr(&l, (uint8_t)(l.next % 200u)) == 0);
    l = scan(); assert(l.next == IDLOG_SLOTS);
    unsigned e0 = erases; assert(wr(&l, 42) == 0 && erases == e0 + 1 && l.next == 2);
    l = scan(); assert(ID(l) == 42 && l.next == 2);
    /* power loss between erase and the header: the page is blank -> no ID (devcfg/NV fallback); the next write formats */
    fail_program_at = programs; torn_bytes = 0; l.next = IDLOG_SLOTS;
    assert(wr(&l, 43) == 7); fail_program_at = ~0u;
    l = scan(); assert(!l.formatted && ID(l) == IDLOG_NONE);
    assert(wr(&l, 44) == 0); l = scan(); assert(ID(l) == 44);
    /* erase failure: 7, the log is re-scanned and keeps its last record */
    fail_erase = true; l.formatted = false; assert(wr(&l, 45) == 7); fail_erase = false; l = scan(); assert(ID(l) == 44);
    /* a corrupted header (bit flip) = not formatted */
    page[2] ^= 1u; l = scan(); assert(!l.formatted && ID(l) == IDLOG_NONE); page[2] ^= 1u;
    /* a record with ID 253 is ignored even with a matching CRC; so is one with a bad complement */
    l = scan(); assert(ID(l) == 44 && l.next == 2);
    { uint8_t r[8] = {1, 253, 253 ^ 0xff, 0, 9, 0, 0, 0}; uint16_t c = dxl_crc(r, 6); r[6] = (uint8_t)c; r[7] = (uint8_t)(c >> 8);
      for (unsigned i = 0; i < 8u; i++) page[16 + i] = r[i]; }
    { uint8_t r[8] = {1, 12, 0x00, 0, 9, 0, 0, 0}; uint16_t c = dxl_crc(r, 6); r[6] = (uint8_t)c; r[7] = (uint8_t)(c >> 8);
      for (unsigned i = 0; i < 8u; i++) page[24 + i] = r[i]; }
    l = scan(); assert(ID(l) == 44 && l.next == 4);
    /* ECC error while reading a record: that slot is skipped (the last good one wins), the next write re-formats */
    assert(wr(&l, 46) == 0 && wr(&l, 47) == 0); l = scan(); assert(ID(l) == 47 && l.next == 6);
    ecc_slot = 5; l = scan(); assert(l.ecc_seen && ID(l) == 46 && l.formatted);
    ecc_slot = ~0u; e0 = erases; assert(wr(&l, 48) == 0 && erases == e0 + 1); l = scan(); assert(ID(l) == 48 && l.next == 2 && !l.ecc_seen);
    /* ECC error on the header: not formatted, no ID */
    ecc_slot = 0; l = scan(); assert(l.ecc_seen && !l.formatted && ID(l) == IDLOG_NONE); ecc_slot = ~0u;
    typed();
    puts("idlog: format on first write, append, last valid wins, torn records ignored, full page re-format, power loss between erase and rewrite, erase failure, header/record validation, ECC on record/header PASS");
    return 0;
}
