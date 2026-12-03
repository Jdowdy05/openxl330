#include "idlog.h"
#include "protocol.h"
#include <string.h>

static const uint8_t header[6] = {'X', 'L', 'I', 'D', 1, 0};
static void seal(uint8_t r[8]) { uint16_t c = dxl_crc(r, 6); r[6] = (uint8_t)c; r[7] = (uint8_t)(c >> 8); }
/* one slot into r; true when that read raised an ECC error */
static bool get(unsigned slot, uint8_t r[8])
{
    const volatile uint8_t *p = platform_idlog_page() + 8u * slot;
    for (unsigned i = 0; i < 8u; i++) r[i] = p[i];
    return platform_idlog_ecc_take();
}
static bool sealed(const uint8_t r[8]) { return dxl_crc(r, 6) == (uint16_t)(r[6] | (uint16_t)r[7] << 8); }
static bool blank(const uint8_t r[8]) { unsigned a = 0xffu; for (unsigned i = 0; i < 8u; i++) a &= r[i]; return a == 0xffu; }
static const uint8_t vmax[IDLOG_TYPES] = {0, 252, 6};
static bool known(uint8_t type, uint8_t v) { return type && type < IDLOG_TYPES && (v <= vmax[type] || v == IDLOG_NONE); }

void idlog_scan(idlog *l)
{
    *l = (idlog){.value = {IDLOG_NONE, IDLOG_NONE, IDLOG_NONE}};
    uint8_t r[8];
    (void)platform_idlog_ecc_take();                                   /* discard a stale latch */
    if (get(0, r)) { l->ecc_seen = true; return; }
    for (unsigned i = 0; i < 6u; i++) if (r[i] != header[i]) return;
    if (!sealed(r)) return;
    l->formatted = true; l->next = IDLOG_SLOTS;
    for (unsigned s = 1; s < IDLOG_SLOTS; s++) {
        if (get(s, r)) { l->ecc_seen = true; continue; }               /* skipped; the next write re-formats */
        if (blank(r)) { l->next = (uint16_t)s; break; }
        if (known(r[0], r[1]) && (uint8_t)(r[1] ^ r[2]) == 0xffu && !r[3] && sealed(r)) {
            l->value[r[0]] = r[1]; l->seq = (uint16_t)(r[4] | (uint16_t)r[5] << 8);
        }
    }
}

/* one record at l->next, programmed and read back */
static bool append(idlog *l, uint8_t type, uint8_t v)
{
    uint8_t r[8], back[8];
    const uint16_t seq = (uint16_t)(l->seq + 1u), slot = l->next;
    r[0] = type; r[1] = v; r[2] = (uint8_t)(v ^ 0xffu); r[3] = 0; r[4] = (uint8_t)seq; r[5] = (uint8_t)(seq >> 8); seal(r);
    if (!platform_flash_idlog(8u * slot, r) || get(slot, back)) return false;
    for (unsigned i = 0; i < 8u; i++) if (back[i] != r[i]) return false;
    l->next = (uint16_t)(slot + 1u); l->value[type] = v; l->seq = seq;
    return true;
}

uint8_t idlog_write(idlog *l, uint8_t type, uint8_t value)
{
    if (!known(type, value)) return 4;
    uint8_t keep[IDLOG_TYPES];                                         /* fast18 review P1-L1: what the servo has */
    memcpy(keep, l->value, sizeof keep);
    (void)platform_idlog_ecc_take();                                   /* review nit: a stale latch (A0 read) is not ours */
    if (!l->formatted || l->ecc_seen || l->next >= IDLOG_SLOTS) {
        uint8_t r[8];
        for (unsigned i = 0; i < 6u; i++) r[i] = header[i];
        seal(r);
        if (!platform_flash_idlog(0, 0) || !platform_flash_idlog(0, r)) goto fail;
        l->formatted = true; l->ecc_seen = false; l->next = 1;
        for (uint8_t t = 1; t < IDLOG_TYPES; t++)                      /* write back the other set types first */
            if (t != type && l->value[t] != IDLOG_NONE && !append(l, t, l->value[t])) goto fail;
    }
    if (append(l, type, value)) return 0;
fail:
    idlog_scan(l);
    memcpy(l->value, keep, sizeof keep);   /* P1-L1: an erased or half-written page must not drop a setting on the retry */
    l->formatted = false;   /* review F2: a slot that reads blank but will not program (interrupted erase) -> erase next time */
    return 7;
}

uint8_t idlog_wrp(uint32_t wrp1ar, uint32_t wrp1br)
{
    const uint32_t page = (IDLOG_ADDRESS - 0x08000000u) / IDLOG_BYTES, area[2] = {wrp1ar, wrp1br};
    uint8_t bits = 0x80u;   /* bit 7: reported (fast17 read 1144 byte 7 as 0) */
    for (unsigned i = 0; i < 2u; i++)
        if ((area[i] & 31u) <= page && ((area[i] >> 16) & 31u) >= page) bits |= (uint8_t)(1u << i);
    return bits;
}
