/* libcanard + dronecan_dsdlc-compatible reflective codec over DCSB v4 schema.
 *
 * Uses upstream libcanard's real canardEncodeScalar, canardDecodeScalar,
 * canardConvertNativeFloatToFloat16, and canardConvertFloat16ToNativeFloat
 * primitives while faithfully matching dronecan_dsdlc's wire traversal rules.
 */
#ifndef TWAI_CANARD_CODEC_H
#define TWAI_CANARD_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "dronecan_core.h"

int32_t canard_codec_encode_values_bits(const dc_schema_t* s, uint16_t type, dc_part_t part,
                                        const dc_value_t* values, size_t count,
                                        uint8_t* out, size_t capacity, bool tao, size_t* out_bits);

int32_t canard_codec_decode_values_bits(const dc_schema_t* s, uint16_t type, dc_part_t part,
                                        const uint8_t* in, size_t length,
                                        dc_value_t* values, size_t capacity, size_t* out_count,
                                        bool tao, size_t* out_bits);

#endif /* TWAI_CANARD_CODEC_H */
