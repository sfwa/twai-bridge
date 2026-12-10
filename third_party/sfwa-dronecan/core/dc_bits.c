/*
 * Bit-level I/O, transfer CRC and byte helpers shared by the interpreter, generated code and
 * the transport.  MIT licence.
 */
#include "dronecan_core.h"

static void put8(uint8_t* b, uint32_t bit, uint32_t v, unsigned n)
{
    const uint32_t i = bit >> 3;
    const unsigned off = (unsigned)(bit & 7U);
    const uint32_t w = (v & (((uint32_t)1U << n) - 1U)) << (16U - n - off);
    if (off == 0U) {
        b[i] = 0;
    }
    b[i] = (uint8_t)(b[i] | (uint8_t)(w >> 8));
    if ((off + n) > 8U) {
        b[i + 1U] = (uint8_t)w;
    }
}

static uint32_t get8(const uint8_t* b, uint32_t bit, unsigned n)
{
    const uint32_t i = bit >> 3;
    const unsigned off = (unsigned)(bit & 7U);
    uint32_t w = (uint32_t)b[i] << 8;
    if ((off + n) > 8U) {
        w |= b[i + 1U];
    }
    return (w >> (16U - off - n)) & (((uint32_t)1U << n) - 1U);
}

/* Chapter 3 layout: the value's bytes little-endian, the last partial byte holding the
 * remaining high bits, each byte's bits most significant first.  The 32-bit versions do the
 * work; 64-bit values are two 32-bit halves, since the layout goes a byte at a time from the
 * least significant end.  (On a Cortex-M0 every 64-bit shift is a library call.) */
/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-001, REQ-BOOT-HLR-001, REQ-BOOT-LLR-002, CON-CORE-001 */
void dc_wr_u32(uint8_t* b, int32_t bit, uint32_t v, unsigned n)
{
    uint32_t pos = (uint32_t)bit;
    uint32_t val = v;
    unsigned rem = n;
#if !DC_PROFILE_BOOTLOADER
    if ((pos & 7U) == 0U) {                 /* byte-aligned start: whole bytes, then the rest */
        uint8_t* p = &b[pos >> 3];
        while (rem >= 8U) {
            *p = (uint8_t)val;
            p++;
            val >>= 8;
            rem -= 8U;
        }
        if (rem > 0U) {
            *p = (uint8_t)((val & (((uint32_t)1U << rem) - 1U)) << (8U - rem));
        }
        return;
    }
#endif
    while (rem > 0U) {
        const unsigned chunk = (rem >= 8U) ? 8U : rem;
        put8(b, pos, val & 0xFFU, chunk);
        val >>= 8;
        pos += chunk;
        rem -= chunk;
    }
}

/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-002 */
uint32_t dc_rd_u32(const uint8_t* b, int32_t bit, unsigned n)
{
    uint32_t pos = (uint32_t)bit;
    uint32_t v = 0U;
    unsigned shift = 0U;
    unsigned rem = n;
    while (rem > 0U) {
        const unsigned chunk = (rem >= 8U) ? 8U : rem;
        v |= get8(b, pos, chunk) << shift;
        shift += 8U;
        pos += chunk;
        rem -= chunk;
    }
    return v;
}

#if DC_FEATURE_WIDE
/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-003 */
void dc_wr(uint8_t* b, int32_t bit, dc_raw_t v, unsigned n)
{
    if (n <= 32U) {
        dc_wr_u32(b, bit, (uint32_t)v, n);
        return;
    }
    dc_wr_u32(b, bit, (uint32_t)v, 32U);
    dc_wr_u32(b, bit + 32, (uint32_t)(v >> 32), n - 32U);
}

dc_raw_t dc_rd(const uint8_t* b, int32_t bit, unsigned n)
{
    if (n <= 32U) {
        return dc_rd_u32(b, bit, n);
    }
    return (dc_raw_t)dc_rd_u32(b, bit, 32U) | ((dc_raw_t)dc_rd_u32(b, bit + 32, n - 32U) << 32);
}
#endif

/* CRC-16-CCITT-FALSE.  The full profile goes four bits at a time from a 32-byte table (a
 * quarter of the bitwise loop's work); the bootloader profile keeps the smaller bitwise loop. */
#if DC_PROFILE_BOOTLOADER
/* @implements REQ-CORE-HLR-002, REQ-BOOT-HLR-001, REQ-BOOT-LLR-003 */
uint16_t dc_crc16(uint16_t crc, const uint8_t* data, size_t n)
{
    uint32_t c = crc;
    for (size_t i = 0U; i < n; i++) {
        c ^= (uint32_t)data[i] << 8;
        for (unsigned k = 0U; k < 8U; k++) {
            c = ((c & 0x8000U) != 0U) ? ((c << 1) ^ 0x1021U) : (c << 1);
        }
        c &= 0xFFFFU;
    }
    return (uint16_t)c;
}
#else
/* @implements REQ-CORE-HLR-002, REQ-CORE-LLR-005 */
uint16_t dc_crc16(uint16_t crc, const uint8_t* data, size_t n)
{
    static const uint16_t nibble[16] = {0x0000U, 0x1021U, 0x2042U, 0x3063U, 0x4084U, 0x50A5U, 0x60C6U, 0x70E7U,
                                        0x8108U, 0x9129U, 0xA14AU, 0xB16BU, 0xC18CU, 0xD1ADU, 0xE1CEU, 0xF1EFU};
    uint32_t c = crc;
    for (size_t i = 0U; i < n; i++) {
        const uint32_t d = data[i];
        c = ((c << 4) ^ nibble[((c >> 12) ^ (d >> 4)) & 0xFU]) & 0xFFFFU;
        c = ((c << 4) ^ nibble[((c >> 12) ^ d) & 0xFU]) & 0xFFFFU;
    }
    return (uint16_t)c;
}
#endif

#if DC_PROFILE_BOOTLOADER
/* The empty asm stops GCC and Clang recognising these loops and calling memcpy/memset. */
#if defined(__GNUC__)
#define DC_LOOP_BARRIER() __asm__ volatile("" ::: "memory")
#else
#define DC_LOOP_BARRIER() ((void)0)
#endif

/* @implements REQ-BOOT-HLR-001, REQ-BOOT-LLR-001 */
void dc_copy(void* dst, const void* src, size_t n)
{
    uint8_t* d = (uint8_t*)dst;
    const uint8_t* s = (const uint8_t*)src;
    for (size_t i = 0U; i < n; i++) {
        d[i] = s[i];
        DC_LOOP_BARRIER();
    }
}

void dc_zero(void* dst, size_t n)
{
    uint8_t* d = (uint8_t*)dst;
    for (size_t i = 0U; i < n; i++) {
        d[i] = 0U;
        DC_LOOP_BARRIER();
    }
}
#endif
