#ifndef IDLOG_H
#define IDLOG_H
/* fast17 (v1.1 Stage 2, owner 2026-11-24): the servo ID set over the bus (write 1144), kept in an append-only log in the
 * last program page, 0x0800D800..0x0800DFFF (never the loader, never the servo's own NVM at 0x0800E000..). Images end
 * below it (tests/check_image.py). fast18 (v1.1 Stage 6, owner 2026-12-01) generalises it to a typed settings log: the
 * start-up baud (write 1148 kind 2) shares the page. 8-byte records, one STM32G0 double word each:
 *   slot 0     header  'X' 'L' 'I' 'D', u16 format 1, u16 CRC-16 (dxl_crc) of the 6 bytes before
 *   slot 1..   record  u8 type, u8 value, u8 value^0xFF, u8 0, u16 seq, u16 CRC of the 6 before
 *              type 1 = ID (0..252), type 2 = start-up baud (stock code 0..6); value 0xFF = cleared (no override)
 * One sequence counter for all types; the last valid record of each type before the first erased slot wins. A slot that
 * is not a valid single-slot record of a known type is skipped, so a torn record (fails its CRC, or raised an ECC NMI
 * that platform.c turns into a flag for the log page) is ignored. Extension rule for later firmware (not parsed here):
 * byte 3 != 0 = a multi-slot record with byte 3 continuation slots, each starting with 0x00 (type 0 is never valid).
 * A page without a valid header, a full page, one that showed an ECC error, or one where a program or its read-back
 * failed (review F2) is erased and re-formatted by the next write: header, then the current value of every other set type,
 * then the new record. A failed write keeps the values it started with in RAM (fast18 review P1-L1), so the retry writes
 * back what the servo has, not what the erased or half-written page shows. A power cut between that erase and the write-back loses those values: the servo then answers at
 * its device-block / NV journal ID and rate (review F3; on a bus of factory servos that is ID 1 for all of them, so
 * re-apply the ID with that servo alone). fast17 pages (type 1 only) read unchanged. */
#include <stdbool.h>
#include <stdint.h>
enum { IDLOG_ADDRESS = 0x0800D800u, IDLOG_BYTES = 2048u, IDLOG_SLOTS = IDLOG_BYTES / 8u, IDLOG_NONE = 0xFFu,
       IDLOG_RECORDS = IDLOG_SLOTS - 1u, IDLOG_TYPE_ID = 1u, IDLOG_TYPE_BAUD = 2u, IDLOG_TYPES = 3u };
/* The flash access is platform.c's (the log page only): platform_flash_idlog(offset, record) programs one double word,
 * record NULL erases the page; platform_idlog_ecc_take() reports (once) an ECC error the NMI saw in the page;
 * platform_idlog_page() is the mapped page. Native tests provide their own. */
bool platform_flash_idlog(uint32_t offset, const uint8_t record[8]);
bool platform_idlog_ecc_take(void);
const volatile uint8_t *platform_idlog_page(void);
typedef struct {
    uint16_t next;       /* first free slot (IDLOG_SLOTS = full); 0 when not formatted */
    uint16_t seq;        /* sequence number of the newest valid record */
    uint8_t value[IDLOG_TYPES];   /* per type (index 0 unused): the newest valid record's value, IDLOG_NONE without one */
    bool formatted, ecc_seen;
} idlog;
/* Scan the page. */
void idlog_scan(idlog *l);
/* Append a record of `type` (IDLOG_TYPE_ID: 0..252, IDLOG_TYPE_BAUD: 0..6; IDLOG_NONE clears), re-formatting first when
 * needed. 0 = written and read back, 4 = unknown type or value out of range (nothing written), 7 = a flash operation
 * failed (the log is then re-scanned). */
uint8_t idlog_write(idlog *l, uint8_t type, uint8_t value);
/* fast18 (owner 2026-12-01): the log page's write protection from FLASH_WRP1AR / WRP1BR (option bytes as loaded at boot; read
 * only): bit 7 = reported (always 1; fast17 read 0), bit 0 = page 27 inside WRP area A, bit 1 = inside area B. STM32G030 fields STRT bits 4:0, END bits 20:16; an area
 * protects pages STRT..END (none when STRT > END). A protected page makes every 1144/1148 write answer 7. Read 1144 byte 7. */
uint8_t idlog_wrp(uint32_t wrp1ar, uint32_t wrp1br);
#endif
