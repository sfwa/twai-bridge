/* libcanard + dronecan_dsdlc-compatible reflective codec over DCSB v4 schema.
 *
 * Executes upstream libcanard scalar/float16 wire primitives with dronecan_dsdlc
 * rules (masked integers, non-saturating float16, clamped over-max arrays on
 * encode, no TAO on last element of struct arrays, exact classic CAN byte-length
 * check, and unsigned (payload_len*8 - 7) TAO struct-array loop bound).
 */
#include "canard_codec.h"

#include <string.h>

#include "canard.h"
#include "dc_internal.h"

typedef struct {
    const dc_schema_t* schema;
    const dc_value_t* values;
    size_t count;
    size_t pos;
    uint8_t* out;
    size_t capacity;
    uint32_t bit_ofs;
    unsigned depth;
} canard_enc_t;

typedef struct {
    const dc_schema_t* schema;
    const CanardRxTransfer* transfer;
    dc_value_t* values;
    size_t capacity;
    size_t pos;
    uint32_t bit_ofs;
    unsigned depth;
} canard_dec_t;

static int skip_value_tree(const dc_schema_t* s, const dc_value_t* values, size_t count,
                           size_t* pos, uint8_t code, uint16_t nested, unsigned depth);

static int skip_part_values(const dc_schema_t* s, uint16_t type, dc_part_t part,
                            const dc_value_t* values, size_t count, size_t* pos, unsigned depth)
{
    if (depth >= DC_MAX_DEPTH) {
        return DC_ERR_DEPTH;
    }
    const uint8_t* te = dc_type_entry(s, type);
    const uint32_t first = dc_rd16(&te[DC_T_FIRST]) + ((part == DC_PART_RESPONSE) ? (uint32_t)te[DC_T_COUNT] : 0U);
    const uint8_t fcount = te[DC_T_COUNT + (unsigned)part];
    const bool is_union = ((te[DC_T_UNION] >> (unsigned)part) & 1U) != 0U;

    if (is_union) {
        if (*pos >= count || values[*pos].kind != DC_VALUE_TAG) {
            return DC_ERR_VALUE;
        }
        const uint64_t tag = values[(*pos)++].v.u;
        if (tag >= fcount) {
            return DC_ERR_UNION_TAG;
        }
        const uint8_t* fe = dc_field_entry(s, first + (uint32_t)tag);
        const uint8_t flags = fe[2];
        if ((flags & (DC_FF_STATIC | DC_FF_DYNAMIC)) != 0U) {
            uint32_t n = dc_rd16(&fe[4]);
            if ((flags & DC_FF_DYNAMIC) != 0U) {
                if (*pos >= count || values[*pos].kind != DC_VALUE_COUNT) {
                    return DC_ERR_VALUE;
                }
                n = (uint32_t)values[(*pos)++].v.u;
            }
            for (uint32_t k = 0U; k < n; k++) {
                int r = skip_value_tree(s, values, count, pos, fe[0], dc_rd16(&fe[6]), depth + 1U);
                if (r < 0) {
                    return r;
                }
            }
            return DC_OK;
        }
        return skip_value_tree(s, values, count, pos, fe[0], dc_rd16(&fe[6]), depth + 1U);
    }

    for (uint32_t i = 0U; i < fcount; i++) {
        const uint8_t* fe = dc_field_entry(s, first + i);
        const uint8_t code = fe[0];
        if (code == DC_CODE_VOID) {
            continue;
        }
        const uint8_t flags = fe[2];
        if ((flags & (DC_FF_STATIC | DC_FF_DYNAMIC)) != 0U) {
            uint32_t n = dc_rd16(&fe[4]);
            if ((flags & DC_FF_DYNAMIC) != 0U) {
                if (*pos >= count || values[*pos].kind != DC_VALUE_COUNT) {
                    return DC_ERR_VALUE;
                }
                n = (uint32_t)values[(*pos)++].v.u;
            }
            for (uint32_t k = 0U; k < n; k++) {
                int r = skip_value_tree(s, values, count, pos, code, dc_rd16(&fe[6]), depth + 1U);
                if (r < 0) {
                    return r;
                }
            }
        } else {
            int r = skip_value_tree(s, values, count, pos, code, dc_rd16(&fe[6]), depth + 1U);
            if (r < 0) {
                return r;
            }
        }
    }
    return DC_OK;
}

static int skip_value_tree(const dc_schema_t* s, const dc_value_t* values, size_t count,
                           size_t* pos, uint8_t code, uint16_t nested, unsigned depth)
{
    if (code == DC_CODE_STRUCT) {
        return skip_part_values(s, nested, DC_PART_MESSAGE, values, count, pos, depth + 1U);
    }
    if (*pos >= count) {
        return DC_ERR_VALUE;
    }
    (*pos)++;
    return DC_OK;
}

static int enc_scalar(canard_enc_t* e, uint8_t code, uint8_t bits)
{
    if (e->pos >= e->count) {
        return DC_ERR_VALUE;
    }
    if (((size_t)(e->bit_ofs + bits) + 7U) / 8U > e->capacity) {
        return DC_ERR_BUFFER;
    }
    const dc_value_t v = e->values[e->pos++];

    if (code == DC_CODE_BOOL) {
        uint8_t b = 0U;
        if (v.kind == DC_VALUE_BOOL || v.kind == DC_VALUE_UINT) {
            b = (v.v.u != 0ULL) ? 1U : 0U;
        } else if (v.kind == DC_VALUE_INT) {
            b = (v.v.i != 0LL) ? 1U : 0U;
        } else {
            return DC_ERR_VALUE;
        }
        canardEncodeScalar(e->out, e->bit_ofs, 1U, &b);
        e->bit_ofs += 1U;
        return DC_OK;
    }

    if (code == DC_CODE_UINT || code == DC_CODE_INT) {
        uint64_t raw = 0ULL;
        if (v.kind == DC_VALUE_UINT || v.kind == DC_VALUE_BOOL) {
            raw = v.v.u;
        } else if (v.kind == DC_VALUE_INT) {
            raw = (uint64_t)v.v.i;
        } else {
            return DC_ERR_VALUE;
        }
        if (bits <= 8U) {
            uint8_t x = (uint8_t)raw;
            canardEncodeScalar(e->out, e->bit_ofs, bits, &x);
        } else if (bits <= 16U) {
            uint16_t x = (uint16_t)raw;
            canardEncodeScalar(e->out, e->bit_ofs, bits, &x);
        } else if (bits <= 32U) {
            uint32_t x = (uint32_t)raw;
            canardEncodeScalar(e->out, e->bit_ofs, bits, &x);
        } else {
            uint64_t x = raw;
            canardEncodeScalar(e->out, e->bit_ofs, bits, &x);
        }
        e->bit_ofs += bits;
        return DC_OK;
    }

    if (code == DC_CODE_FLOAT) {
        double fv = 0.0;
        if (v.kind == DC_VALUE_FLOAT) {
            fv = v.v.f;
        } else if (v.kind == DC_VALUE_INT) {
            fv = (double)v.v.i;
        } else if (v.kind == DC_VALUE_UINT) {
            fv = (double)v.v.u;
        } else {
            return DC_ERR_VALUE;
        }
        if (bits == 16U) {
            uint16_t h = canardConvertNativeFloatToFloat16((float)fv);
            canardEncodeScalar(e->out, e->bit_ofs, 16U, &h);
        } else if (bits == 32U) {
            float f = (float)fv;
            canardEncodeScalar(e->out, e->bit_ofs, 32U, &f);
        } else {
            double d = fv;
            canardEncodeScalar(e->out, e->bit_ofs, 64U, &d);
        }
        e->bit_ofs += bits;
        return DC_OK;
    }

    return DC_ERR_SCHEMA;
}

static int enc_part(canard_enc_t* e, uint16_t type, dc_part_t part, bool tao);

static int enc_field(canard_enc_t* e, const uint8_t* fe, bool tao)
{
    const uint8_t code = fe[0];
    const uint8_t bits = fe[1];
    const uint8_t flags = fe[2];
    const uint8_t lbits = fe[3];
    const uint16_t amax = dc_rd16(&fe[4]);
    const uint16_t nested = dc_rd16(&fe[6]);

    if (code == DC_CODE_VOID) {
        if (((size_t)(e->bit_ofs + bits) + 7U) / 8U > e->capacity) {
            return DC_ERR_BUFFER;
        }
        e->bit_ofs += bits;
        return DC_OK;
    }

    if ((flags & DC_FF_STATIC) != 0U) {
        for (uint16_t k = 0U; k < amax; k++) {
            int r = (code == DC_CODE_STRUCT) ? enc_part(e, nested, DC_PART_MESSAGE, false) : enc_scalar(e, code, bits);
            if (r < 0) {
                return r;
            }
        }
        return DC_OK;
    }

    if ((flags & DC_FF_DYNAMIC) != 0U) {
        if (e->pos >= e->count || e->values[e->pos].kind != DC_VALUE_COUNT) {
            return DC_ERR_VALUE;
        }
        const uint64_t supplied = e->values[e->pos++].v.u;
        /* dronecan_dsdlc clamps dynamic array lengths to max instead of returning an error. */
        const uint16_t clamped = (supplied > amax) ? amax : (uint16_t)supplied;
        const bool use_tao = tao && ((flags & DC_FF_TAO_ELIGIBLE) != 0U);
        if (!use_tao) {
            if (((size_t)(e->bit_ofs + lbits) + 7U) / 8U > e->capacity) {
                return DC_ERR_BUFFER;
            }
            if (lbits <= 8U) {
                uint8_t lv = (uint8_t)clamped;
                canardEncodeScalar(e->out, e->bit_ofs, lbits, &lv);
            } else {
                uint16_t lv = clamped;
                canardEncodeScalar(e->out, e->bit_ofs, lbits, &lv);
            }
            e->bit_ofs += lbits;
        }
        for (uint16_t k = 0U; k < clamped; k++) {
            /* dronecan_dsdlc passes tao=false even for the final element of a struct array. */
            int r = (code == DC_CODE_STRUCT) ? enc_part(e, nested, DC_PART_MESSAGE, false) : enc_scalar(e, code, bits);
            if (r < 0) {
                return r;
            }
        }
        for (uint64_t k = clamped; k < supplied; k++) {
            int r = skip_value_tree(e->schema, e->values, e->count, &e->pos, code, nested, e->depth + 1U);
            if (r < 0) {
                return r;
            }
        }
        return DC_OK;
    }

    if (code == DC_CODE_STRUCT) {
        return enc_part(e, nested, DC_PART_MESSAGE, tao);
    }
    return enc_scalar(e, code, bits);
}

static int enc_part(canard_enc_t* e, uint16_t type, dc_part_t part, bool tao)
{
    if (e->depth >= DC_MAX_DEPTH) {
        return DC_ERR_DEPTH;
    }
    e->depth++;

    const uint8_t* te = dc_type_entry(e->schema, type);
    const uint32_t first = dc_rd16(&te[DC_T_FIRST]) + ((part == DC_PART_RESPONSE) ? (uint32_t)te[DC_T_COUNT] : 0U);
    const uint8_t fcount = te[DC_T_COUNT + (unsigned)part];
    const bool is_union = ((te[DC_T_UNION] >> (unsigned)part) & 1U) != 0U;

    int rc = DC_OK;
    if (is_union) {
        if (e->pos >= e->count || e->values[e->pos].kind != DC_VALUE_TAG) {
            rc = DC_ERR_VALUE;
        } else {
            const uint64_t tag = e->values[e->pos++].v.u;
            const uint8_t tag_bits = (part == DC_PART_RESPONSE) ? (uint8_t)(te[DC_T_TAGS] >> 4) : (uint8_t)(te[DC_T_TAGS] & 0x0FU);
            if (tag >= fcount) {
                rc = DC_ERR_UNION_TAG;
            } else if (((size_t)(e->bit_ofs + tag_bits) + 7U) / 8U > e->capacity) {
                rc = DC_ERR_BUFFER;
            } else {
                uint8_t t8 = (uint8_t)tag;
                canardEncodeScalar(e->out, e->bit_ofs, tag_bits, &t8);
                e->bit_ofs += tag_bits;
                rc = enc_field(e, dc_field_entry(e->schema, first + (uint32_t)tag), tao);
            }
        }
    } else {
        for (uint32_t i = 0U; i < fcount; i++) {
            const bool field_tao = tao && (i + 1U == fcount);
            rc = enc_field(e, dc_field_entry(e->schema, first + i), field_tao);
            if (rc < 0) {
                break;
            }
        }
    }

    e->depth--;
    return rc;
}

int32_t canard_codec_encode_values_bits(const dc_schema_t* s, uint16_t type, dc_part_t part,
                                        const dc_value_t* values, size_t count,
                                        uint8_t* out, size_t capacity, bool tao, size_t* out_bits)
{
    if (s == NULL || s->blob == NULL || type >= dc_type_count(s)) {
        return DC_ERR_ARGUMENT;
    }
    const uint32_t max_bytes = dc_type_max_size(s, type, part);
    const size_t clear_len = (max_bytes < capacity) ? (size_t)max_bytes : capacity;
    if (out != NULL && clear_len > 0U) {
        memset(out, 0, clear_len);
    }

    canard_enc_t e;
    e.schema = s;
    e.values = values;
    e.count = count;
    e.pos = 0U;
    e.out = out;
    e.capacity = capacity;
    e.bit_ofs = 0U;
    e.depth = 0U;

    int rc = enc_part(&e, type, part, tao);
    if (rc < 0) {
        return rc;
    }
    if (e.pos != e.count) {
        return DC_ERR_VALUE;
    }
    if (out_bits != NULL) {
        *out_bits = (size_t)e.bit_ofs;
    }
    return (int32_t)((e.bit_ofs + 7U) / 8U);
}

static int dec_scalar(canard_dec_t* d, uint8_t code, uint8_t bits)
{
    if (d->pos >= d->capacity) {
        return DC_ERR_BUFFER;
    }
    if (d->bit_ofs + bits > (uint32_t)d->transfer->payload_len * 8U) {
        return DC_ERR_SHORT;
    }

    dc_value_t* dst = &d->values[d->pos++];
    if (code == DC_CODE_BOOL) {
        bool b = false;
        if (canardDecodeScalar(d->transfer, d->bit_ofs, 1U, false, &b) < 0) {
            return DC_ERR_SHORT;
        }
        dst->kind = DC_VALUE_BOOL;
        dst->v.u = b ? 1ULL : 0ULL;
        d->bit_ofs += 1U;
        return DC_OK;
    }

    if (code == DC_CODE_UINT) {
        dst->kind = DC_VALUE_UINT;
        if (bits <= 8U) {
            uint8_t x = 0U;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, bits, false, &x) < 0) return DC_ERR_SHORT;
            dst->v.u = x;
        } else if (bits <= 16U) {
            uint16_t x = 0U;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, bits, false, &x) < 0) return DC_ERR_SHORT;
            dst->v.u = x;
        } else if (bits <= 32U) {
            uint32_t x = 0U;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, bits, false, &x) < 0) return DC_ERR_SHORT;
            dst->v.u = x;
        } else {
            uint64_t x = 0ULL;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, bits, false, &x) < 0) return DC_ERR_SHORT;
            dst->v.u = x;
        }
        d->bit_ofs += bits;
        return DC_OK;
    }

    if (code == DC_CODE_INT) {
        dst->kind = DC_VALUE_INT;
        if (bits <= 8U) {
            int8_t x = 0;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, bits, true, &x) < 0) return DC_ERR_SHORT;
            dst->v.i = x;
        } else if (bits <= 16U) {
            int16_t x = 0;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, bits, true, &x) < 0) return DC_ERR_SHORT;
            dst->v.i = x;
        } else if (bits <= 32U) {
            int32_t x = 0;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, bits, true, &x) < 0) return DC_ERR_SHORT;
            dst->v.i = x;
        } else {
            int64_t x = 0;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, bits, true, &x) < 0) return DC_ERR_SHORT;
            dst->v.i = x;
        }
        d->bit_ofs += bits;
        return DC_OK;
    }

    if (code == DC_CODE_FLOAT) {
        dst->kind = DC_VALUE_FLOAT;
        if (bits == 16U) {
            uint16_t h = 0U;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, 16U, false, &h) < 0) return DC_ERR_SHORT;
            dst->v.f = (double)canardConvertFloat16ToNativeFloat(h);
        } else if (bits == 32U) {
            float f = 0.0f;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, 32U, false, &f) < 0) return DC_ERR_SHORT;
            dst->v.f = (double)f;
        } else {
            double dv = 0.0;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, 64U, false, &dv) < 0) return DC_ERR_SHORT;
            dst->v.f = dv;
        }
        d->bit_ofs += bits;
        return DC_OK;
    }

    return DC_ERR_SCHEMA;
}

static int dec_part(canard_dec_t* d, uint16_t type, dc_part_t part, bool tao);

static int dec_field(canard_dec_t* d, const uint8_t* fe, bool tao)
{
    const uint8_t code = fe[0];
    const uint8_t bits = fe[1];
    const uint8_t flags = fe[2];
    const uint8_t lbits = fe[3];
    const uint16_t amax = dc_rd16(&fe[4]);
    const uint16_t nested = dc_rd16(&fe[6]);

    if (code == DC_CODE_VOID) {
        d->bit_ofs += bits;
        return DC_OK;
    }

    if ((flags & DC_FF_STATIC) != 0U) {
        for (uint16_t k = 0U; k < amax; k++) {
            int r = (code == DC_CODE_STRUCT) ? dec_part(d, nested, DC_PART_MESSAGE, false) : dec_scalar(d, code, bits);
            if (r < 0) {
                return r;
            }
        }
        return DC_OK;
    }

    if ((flags & DC_FF_DYNAMIC) != 0U) {
        if (d->pos >= d->capacity) {
            return DC_ERR_BUFFER;
        }
        const size_t count_slot = d->pos++;
        d->values[count_slot].kind = DC_VALUE_COUNT;
        d->values[count_slot].v.u = 0ULL;

        const bool use_tao = tao && ((flags & DC_FF_TAO_ELIGIBLE) != 0U);
        const uint32_t total_bits = (uint32_t)d->transfer->payload_len * 8U;

        if (!use_tao) {
            if (d->bit_ofs + lbits > total_bits) {
                return DC_ERR_SHORT;
            }
            uint16_t len = 0U;
            if (lbits <= 8U) {
                uint8_t lv = 0U;
                if (canardDecodeScalar(d->transfer, d->bit_ofs, lbits, false, &lv) < 0) return DC_ERR_SHORT;
                len = lv;
            } else {
                if (canardDecodeScalar(d->transfer, d->bit_ofs, lbits, false, &len) < 0) return DC_ERR_SHORT;
            }
            d->bit_ofs += lbits;
            if (len > amax) {
                return DC_ERR_ARRAY_LENGTH;
            }
            d->values[count_slot].v.u = len;
            for (uint16_t k = 0U; k < len; k++) {
                int r = (code == DC_CODE_STRUCT) ? dec_part(d, nested, DC_PART_MESSAGE, false) : dec_scalar(d, code, bits);
                if (r < 0) {
                    return r;
                }
            }
            return DC_OK;
        }

        if (code == DC_CODE_STRUCT) {
            /* Faithful dronecan_dsdlc TAO struct-array decode:
             * uint32_t max_bits = (payload_len * 8U) - 7U;
             * When payload_len == 0, unsigned subtraction underflows and dronecan_dsdlc
             * rejects empty TAO struct arrays. */
            if (d->transfer->payload_len == 0U) {
                return DC_ERR_SHORT;
            }
            const uint32_t max_bits = total_bits - 7U;
            uint16_t len = 0U;
            while (max_bits > d->bit_ofs) {
                if (len >= amax) {
                    return DC_ERR_ARRAY_LENGTH;
                }
                int r = dec_part(d, nested, DC_PART_MESSAGE, false);
                if (r < 0) {
                    return r;
                }
                len++;
            }
            d->values[count_slot].v.u = len;
            return DC_OK;
        }

        /* TAO primitive array: ((payload_len * 8) - bit_ofs) / bits */
        if (d->bit_ofs > total_bits) {
            return DC_ERR_SHORT;
        }
        const uint32_t len = (total_bits - d->bit_ofs) / (uint32_t)bits;
        if (len > amax) {
            return DC_ERR_ARRAY_LENGTH;
        }
        d->values[count_slot].v.u = len;
        for (uint32_t k = 0U; k < len; k++) {
            int r = dec_scalar(d, code, bits);
            if (r < 0) {
                return r;
            }
        }
        return DC_OK;
    }

    if (code == DC_CODE_STRUCT) {
        return dec_part(d, nested, DC_PART_MESSAGE, tao);
    }
    return dec_scalar(d, code, bits);
}

static int dec_part(canard_dec_t* d, uint16_t type, dc_part_t part, bool tao)
{
    if (d->depth >= DC_MAX_DEPTH) {
        return DC_ERR_DEPTH;
    }
    d->depth++;

    const uint8_t* te = dc_type_entry(d->schema, type);
    const uint32_t first = dc_rd16(&te[DC_T_FIRST]) + ((part == DC_PART_RESPONSE) ? (uint32_t)te[DC_T_COUNT] : 0U);
    const uint8_t fcount = te[DC_T_COUNT + (unsigned)part];
    const bool is_union = ((te[DC_T_UNION] >> (unsigned)part) & 1U) != 0U;

    int rc = DC_OK;
    if (is_union) {
        const uint8_t tag_bits = (part == DC_PART_RESPONSE) ? (uint8_t)(te[DC_T_TAGS] >> 4) : (uint8_t)(te[DC_T_TAGS] & 0x0FU);
        if (d->pos >= d->capacity) {
            rc = DC_ERR_BUFFER;
        } else if (d->bit_ofs + tag_bits > (uint32_t)d->transfer->payload_len * 8U) {
            rc = DC_ERR_SHORT;
        } else {
            uint8_t tag = 0U;
            if (canardDecodeScalar(d->transfer, d->bit_ofs, tag_bits, false, &tag) < 0) {
                rc = DC_ERR_SHORT;
            } else if (tag >= fcount) {
                rc = DC_ERR_UNION_TAG;
            } else {
                d->bit_ofs += tag_bits;
                d->values[d->pos].kind = DC_VALUE_TAG;
                d->values[d->pos].v.u = tag;
                d->pos++;
                rc = dec_field(d, dc_field_entry(d->schema, first + (uint32_t)tag), tao);
            }
        }
    } else {
        for (uint32_t i = 0U; i < fcount; i++) {
            const bool field_tao = tao && (i + 1U == fcount);
            rc = dec_field(d, dc_field_entry(d->schema, first + i), field_tao);
            if (rc < 0) {
                break;
            }
        }
    }

    d->depth--;
    return rc;
}

int32_t canard_codec_decode_values_bits(const dc_schema_t* s, uint16_t type, dc_part_t part,
                                        const uint8_t* in, size_t length,
                                        dc_value_t* values, size_t capacity, size_t* out_count,
                                        bool tao, size_t* out_bits)
{
    if (s == NULL || s->blob == NULL || type >= dc_type_count(s)) {
        return DC_ERR_ARGUMENT;
    }
    const uint32_t max_bytes = dc_type_max_size(s, type, part);
    if (tao && length > max_bytes) {
        return DC_ERR_ARRAY_LENGTH;
    }

    static const uint8_t empty_byte = 0U;
    CanardRxTransfer transfer;
    memset(&transfer, 0, sizeof(transfer));
    transfer.payload_head = (in != NULL) ? in : &empty_byte;
    transfer.payload_middle = NULL;
    transfer.payload_tail = NULL;
    transfer.payload_len = (uint16_t)length;
    transfer.tao = tao;

    canard_dec_t d;
    d.schema = s;
    d.transfer = &transfer;
    d.values = values;
    d.capacity = capacity;
    d.pos = 0U;
    d.bit_ofs = 0U;
    d.depth = 0U;

    int rc = dec_part(&d, type, part, tao);
    if (rc < 0) {
        return rc;
    }

    const uint32_t byte_len = (d.bit_ofs + 7U) / 8U;
    if (!tao) {
        if (byte_len > length) {
            return DC_ERR_SHORT;
        }
    } else {
        /* dronecan_dsdlc rejects trailing bytes on classic CAN. */
        if (byte_len != length) {
            return DC_ERR_SHORT;
        }
    }

    if (out_count != NULL) {
        *out_count = d.pos;
    }
    if (out_bits != NULL) {
        *out_bits = (size_t)d.bit_ofs;
    }
    return (int32_t)byte_len;
}
