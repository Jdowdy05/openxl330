#include "nv_read.h"
static uint16_t u16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0]|((uint16_t)p[1]<<8)); }
static uint32_t u32(const uint8_t *p) { return (uint32_t)u16(p)|((uint32_t)u16(p+2)<<16); }
static bool is_active(const uint8_t *p) { return u32(p)==0xABABu && u32(p+4)==0; }
bool xl330_nv_open(xl330_nv_snapshot *s,const uint8_t *p,size_t size) {
    if (!s) return false;
    *s=(xl330_nv_snapshot){0};
    return size>=4096 && xl330_nv_open_zeroed_page(s,p);
}

bool xl330_nv_open_zeroed_page(xl330_nv_snapshot *s, const uint8_t *p) {
    if (!p) return false;
    if (!is_active(p)) { if (!is_active(p+2048)) return false; s->bank=1; }
    p+=s->bank*2048u;
    const uint32_t generation=u32(p+8);
    if (generation>65535u || u32(p+12)!=0) return false;
    s->generation=(uint16_t)generation;
    for (unsigned offset=16;offset<2048;offset+=8) {
        const uint32_t word=u32(p+offset), upper=u32(p+offset+4);
        /* Every bit in both words must be set for the slot to be erased. */
        if ((word & upper)==UINT32_MAX) continue;
        /* Bits 0..5 are the key and bits 16..23 the value. All other bits
         * in a committed record, including its upper word, must be zero. */
        if ((word & UINT32_C(0xff00ffc0)) || upper!=0) return false;
        const unsigned key=(uint8_t)word;
        s->bytes[key]=(uint8_t)(word>>16);
        const uint32_t bit=UINT32_C(1)<<(key & 31u);
        if(key < 32u) s->present |= bit;
        else s->present |= (uint64_t)bit << 32;
    }
    s->ready=true;
    return true;
}
bool xl330_nv_get(const xl330_nv_snapshot *s,uint8_t key,uint8_t *value) {
    if (!s || !s->ready || key>=64 || !value) return false;
    *value=s->bytes[key];
    return true;
}
bool xl330_nv_config_read(const xl330_nv_snapshot *s,xl330_nv_config *c) {
    /* ID, baud, drive/operating mode, four homing bytes, and the two limits. */
    const uint64_t required = (UINT64_C(1) << 7) | (UINT64_C(1) << 8)
        | (UINT64_C(3) << 10) | (UINT64_C(15) << 20) | (UINT64_C(15) << 36);
    if (!s || !s->ready || !c || (~s->present & required) != 0) return false;
    const uint8_t mode=s->bytes[11],drive=s->bytes[10];
    if (s->bytes[7]>252 || s->bytes[8]>7 || (drive&~13u)!=0 ||
        !(mode==0 || mode==1 || mode==3 || mode==4 || mode==5 || mode==16)) return false;
    const uint32_t home=u32(s->bytes+20);
    const int32_t signed_home=home<=INT32_MAX ? (int32_t)home : -1-(int32_t)~home;
    *c=(xl330_nv_config){
        .homing_offset_raw=signed_home,.pwm_limit=u16(s->bytes+36),
        .current_limit=u16(s->bytes+38),.id=s->bytes[7],.baud_index=s->bytes[8],
        .drive_mode=drive,.operating_mode=mode};
    return true;
}
