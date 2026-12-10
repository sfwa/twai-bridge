/*
 * float16 conversion with integer operations only.  MIT licence.
 *
 * Rounding is to nearest with ties away from zero, matching pydronecan, libcanard and
 * libuavcan (Phase 0).  Overflow is judged after rounding: values that round to the largest
 * float16 stay finite.  Saturated fields clamp finite overflow to +/-65504; infinities and
 * NaN pass through in both cast modes.
 */
#include "dronecan_core.h"

#if DC_FEATURE_FLOAT16

/* @implements REQ-CORE-HLR-003, REQ-CORE-LLR-006, REQ-CORE-LLR-007, CON-CORE-001 */
uint16_t dc_float_to_half(float value, bool saturate)
{
    const uint32_t bits = dc_f32_bits(value);
    const uint32_t sign = (bits >> 16) & 0x8000U;
    const uint32_t exp_u = (bits >> 23) & 0xFFU;
    const int32_t exp = (int32_t)exp_u;
    const uint32_t mant = bits & 0x7FFFFFU;
    const uint16_t overflow = (uint16_t)(sign | (saturate ? 0x7BFFU : 0x7C00U));

    if (exp == 255) {
        return (uint16_t)(sign | 0x7C00U | ((mant != 0U) ? (0x200U | (mant >> 13)) : 0U));
    }
    if (exp == 0) {
        return (uint16_t)sign;   /* zero, or a float32 subnormal far below the float16 range */
    }
    int32_t hexp = exp - 112;
    if (hexp >= 31) {
        return overflow;
    }
    if (hexp >= 1) {
        uint32_t m = mant >> 13;
        if ((mant & 0x1FFFU) >= 0x1000U) {
            m++;
            if (m == 0x400U) {
                m = 0U;
                hexp++;
                if (hexp >= 31) {
                    return overflow;
                }
            }
        }
        return (uint16_t)(sign | ((uint32_t)hexp << 10) | m);
    }
    /* float16 subnormal: units of 2^-24. */
    const uint32_t full = mant | 0x800000U;
    const int32_t shift_s = 14 - hexp;
    const uint32_t shift = (uint32_t)shift_s;
    if (shift > 24U) {
        return (uint16_t)sign;
    }
    const uint32_t q = (full >> shift) + ((full >> (shift - 1U)) & 1U);
    return (uint16_t)(sign | q);
}

/* @implements REQ-CORE-HLR-003, REQ-CORE-LLR-008 */
float dc_half_to_float(uint16_t half)
{
    const uint32_t h = (uint32_t)half;
    const uint32_t sign = (h & 0x8000U) << 16;
    uint32_t exp = (h >> 10) & 0x1FU;
    uint32_t mant = h & 0x3FFU;
    uint32_t bits;
    if (exp == 31U) {
        bits = sign | 0x7F800000U | (mant << 13);
    } else if (exp == 0U) {
        if (mant == 0U) {
            bits = sign;
        } else {
            uint32_t e = 113U;
            while ((mant & 0x400U) == 0U) {
                mant <<= 1;
                e--;
            }
            bits = sign | (e << 23) | ((mant & 0x3FFU) << 13);
        }
    } else {
        bits = sign | ((exp + 112U) << 23) | (mant << 13);
    }
    return dc_f32_from_bits(bits);
}
#endif
