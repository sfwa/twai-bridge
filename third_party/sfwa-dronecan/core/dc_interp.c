/*
 * Table-driven encoder and decoder.  MIT licence.
 *
 * One iterative walk over the schema serves all four operations (encode or decode, struct
 * tier or value list).  The walk keeps an explicit stack of at most DC_MAX_DEPTH frames: a
 * PART frame per structure being visited and an ARRAY frame per array of structures.
 *
 * Wire rules (design doc, "Wire semantics"): scalar bit layout from chapter 3; TAO rules 1-5;
 * saturated and truncated casts; float16 rounding ties away from zero.
 * Receive policy: trailing bytes are accepted, a TAO array ending in a partial item keeps
 * its complete items, and anything that cannot be stored faithfully is an error.
 *
 * DC_FEATURE_* switches (set by the generated header from the configured types) remove the
 * code for features none of those types use.
 */
#include "dronecan_core.h"
#include "dc_internal.h"

#if DC_FEATURE_WIDE
typedef int64_t dc_sraw_t;
#else
typedef int32_t dc_sraw_t;
#endif

enum { FRAME_PART = 0, FRAME_ARRAY = 1 };

typedef struct {
    uint8_t kind;
    uint8_t tao;        /* PART: TAO state of this part. ARRAY: TAO state for the last element. */
    uint8_t open;       /* ARRAY: decoding a TAO array whose length comes from the payload */
    uint8_t stop;       /* ARRAY: a partial element was dropped; finish now */
    uint8_t probe;      /* ARRAY: full, and trial-decoding one more element (stores nothing) */
    uint8_t len_size;   /* ARRAY: bytes of the struct's len field (struct tier, open arrays) */
    uint16_t type;      /* PART: the type. ARRAY: the element type. */
    uint16_t next;      /* PART: next field to visit */
    uint16_t end;       /* PART: one past the last field to visit */
    uint16_t max;       /* ARRAY: maximum number of items */
    uint32_t first;     /* PART: first field entry */
    const dc_field_layout_t* lay;   /* PART: layout of the first field (struct tier) */
    uint8_t* base;      /* PART: the struct. ARRAY: the first element. */
    uint8_t* len_ptr;   /* ARRAY: struct tier len field for open arrays */
    uint32_t idx;
    uint32_t count;
    uint32_t stride;
    size_t count_slot;  /* ARRAY: value-list index of the COUNT for open arrays */
    size_t restart_bit;
    size_t restart_value;
} frame_t;

typedef struct ctx ctx_t;

struct ctx {
    const dc_schema_t* s;
    bool encode;
    bool values;
#if DC_FEATURE_VALUES
    int (*venc)(ctx_t* c, const uint8_t* f);
    int (*vdec)(ctx_t* c, const uint8_t* f, dc_raw_t raw);
    const dc_value_t* vin;
    size_t vin_count;
    dc_value_t* vout;
    size_t vout_cap;
#endif
    uint8_t* out;
    size_t cap_bits;
    const uint8_t* in;
    size_t in_bits;
    size_t bit;
    size_t vpos;
    unsigned sp;
    bool probing;       /* decoding without storing (an open TAO array's trial element) */
    frame_t stack[DC_MAX_DEPTH];
};

/* ---- Bit I/O ------------------------------------------------------------------------------- */

static int put(ctx_t* c, dc_raw_t v, unsigned n)
{
    if (n > (c->cap_bits - c->bit)) {
        return DC_ERR_BUFFER;
    }
    dc_wr(c->out, (int32_t)c->bit, v, n);
    c->bit += n;
    return DC_OK;
}

static int get(ctx_t* c, unsigned n, dc_raw_t* out)
{
    if (n > (c->in_bits - c->bit)) {
        return DC_ERR_SHORT;
    }
    *out = dc_rd(c->in, (int32_t)c->bit, n);
    c->bit += n;
    return DC_OK;
}

/* ---- Native storage --------------------------------------------------------------------------- */

static unsigned storage_size(uint8_t bits)
{
    return (bits <= 8U) ? 1U : ((bits <= 16U) ? 2U : ((bits <= 32U) ? 4U : 8U));
}

static dc_raw_t load_u(const uint8_t* p, unsigned size)
{
    if (size == 1U) { uint8_t v; dc_copy(&v, p, 1); return v; }
    if (size == 2U) { uint16_t v; dc_copy(&v, p, 2); return v; }
#if DC_FEATURE_WIDE
    if (size == 4U) { uint32_t v; dc_copy(&v, p, 4); return v; }
    uint64_t v;
    dc_copy(&v, p, 8);
    return v;
#else
    uint32_t v;
    dc_copy(&v, p, 4);
    return v;
#endif
}

#if DC_FEATURE_ENCODE
static dc_sraw_t load_i(const uint8_t* p, unsigned size)
{
    if (size == 1U) { int8_t v; dc_copy(&v, p, 1); return v; }
    if (size == 2U) { int16_t v; dc_copy(&v, p, 2); return v; }
#if DC_FEATURE_WIDE
    if (size == 4U) { int32_t v; dc_copy(&v, p, 4); return v; }
    int64_t v;
    dc_copy(&v, p, 8);
    return v;
#else
    int32_t v;
    dc_copy(&v, p, 4);
    return v;
#endif
}
#endif

static void store_u(uint8_t* p, unsigned size, dc_raw_t x)
{
    if (size == 1U) { uint8_t v = (uint8_t)x; dc_copy(p, &v, 1); return; }
    if (size == 2U) { uint16_t v = (uint16_t)x; dc_copy(p, &v, 2); return; }
#if DC_FEATURE_WIDE
    if (size == 4U) { uint32_t v = (uint32_t)x; dc_copy(p, &v, 4); return; }
    dc_copy(p, &x, 8);
#else
    uint32_t v = (uint32_t)x;
    dc_copy(p, &v, 4);
#endif
}

static unsigned len_size(unsigned length_bits) { return (length_bits <= 8U) ? 1U : 2U; }

/* ---- Casts ---------------------------------------------------------------------------------- */

#if DC_FEATURE_ENCODE
static dc_raw_t cast_int(uint8_t code, unsigned bits, bool truncated, bool is_signed, dc_raw_t u, dc_sraw_t i)
{
    const dc_raw_t mask = (bits >= (sizeof(dc_raw_t) * 8U)) ? (~(dc_raw_t)0U) : ((((dc_raw_t)1U) << bits) - 1U);
    if (code == DC_CODE_BOOL) {
        return (is_signed || (u != 0U)) ? 1U : 0U;
    }
    if (truncated) {
        return (is_signed ? (dc_raw_t)i : u) & mask;
    }
    if (code == DC_CODE_UINT) {
        if (is_signed) {
            return 0;
        }
        return (u > mask) ? mask : u;
    }
    const dc_raw_t half_mask = mask >> 1U;
    const dc_sraw_t max = (dc_sraw_t)half_mask;
    const dc_sraw_t min = -max - 1;
    dc_sraw_t x;
    if (is_signed) {
        x = (i < min) ? min : ((i > max) ? max : i);
    } else {
        x = (u > (dc_raw_t)max) ? max : (dc_sraw_t)u;
    }
    return ((dc_raw_t)x) & mask;
}
#endif

#if DC_FEATURE_DECODE
static dc_raw_t sign_extend(dc_raw_t raw, unsigned bits)
{
    dc_raw_t result = raw;
    const unsigned sign_bit = bits - 1U;
    if ((bits < (sizeof(dc_raw_t) * 8U)) && (((result >> sign_bit) & 1U) != 0U)) {
        result |= (~(dc_raw_t)0U) << bits;
    }
    return result;
}
#endif

/* Struct tier scalars: no double arithmetic, so firmware that never uses the value-list tier
 * does not link a soft-float double library. */
#if DC_FEATURE_ENCODE
/* @implements REQ-CODEC-HLR-002, REQ-CODEC-LLR-006, CON-CORE-001 */
static int enc_scalar(ctx_t* c, const uint8_t* f, const uint8_t* p)
{
#if DC_FEATURE_VALUES
    if (c->values) {
        return c->venc(c, f);
    }
#endif
    const uint8_t code = f[0];
    const uint8_t bits = f[1];
    const bool truncated = (f[2] & DC_FF_TRUNCATED) != 0U;
    if (code == DC_CODE_FLOAT) {
#if DC_FEATURE_WIDE
        if (bits == 64U) {
            uint64_t raw;
            dc_copy(&raw, p, 8);
            return put(c, raw, bits);
        }
#endif
        uint32_t u32;
        dc_copy(&u32, p, 4);
#if DC_FEATURE_FLOAT16
        if (bits == 16U) {
            return put(c, dc_float_to_half(dc_f32_from_bits(u32), !truncated), bits);
        }
#endif
        return put(c, u32, bits);
    }
    if (code == DC_CODE_BOOL) {
        bool b;
        dc_copy(&b, p, sizeof b);
        return put(c, b ? 1U : 0U, 1);
    }
    if (code == DC_CODE_UINT) {
        return put(c, cast_int(code, bits, truncated, false, load_u(p, storage_size(bits)), 0), bits);
    }
    return put(c, cast_int(code, bits, truncated, true, 0, load_i(p, storage_size(bits))), bits);
}
#endif

#if DC_FEATURE_DECODE
static int dec_scalar(ctx_t* c, const uint8_t* f, uint8_t* p)
{
    const uint8_t code = f[0];
    const uint8_t bits = f[1];
    dc_raw_t raw;
    const int r = get(c, bits, &raw);
    if ((r != DC_OK) || c->probing) {
        return r;
    }
#if DC_FEATURE_VALUES
    if (c->values) {
        return c->vdec(c, f, raw);
    }
#endif
    if (code == DC_CODE_BOOL) {
        const bool b = (raw & 1U) != 0U;
        dc_copy(p, &b, sizeof b);
        return DC_OK;
    }
    if (code == DC_CODE_UINT) {
        store_u(p, storage_size(bits), raw);
        return DC_OK;
    }
    if (code == DC_CODE_INT) {
        store_u(p, storage_size(bits), sign_extend(raw, bits));
        return DC_OK;
    }
#if DC_FEATURE_WIDE
    if (bits == 64U) {
        dc_copy(p, &raw, 8);
        return DC_OK;
    }
#endif
#if DC_FEATURE_FLOAT16
    const float fl = (bits == 16U) ? dc_half_to_float((uint16_t)raw) : dc_f32_from_bits((uint32_t)raw);
#else
    const float fl = dc_f32_from_bits((uint32_t)raw);
#endif
    dc_copy(p, &fl, 4);
    return DC_OK;
}
#endif

/* ---- Value list ------------------------------------------------------------------------------- */

#if DC_FEATURE_VALUES
static const dc_value_t* next_value(ctx_t* c)
{
    if (c->vpos >= c->vin_count) {
        return NULL;
    }
    const size_t idx = c->vpos;
    c->vpos++;
    return &c->vin[idx];
}

static int push_value(ctx_t* c, uint8_t kind, uint64_t bits)
{
    if (c->vpos >= c->vout_cap) {
        return DC_ERR_BUFFER;
    }
    dc_value_t* v = &c->vout[c->vpos];
    c->vpos++;
    v->kind = kind;
    v->v.u = bits;
    return DC_OK;
}

#if DC_FEATURE_DECODE
static int push_float(ctx_t* c, double d)
{
    if (c->vpos >= c->vout_cap) {
        return DC_ERR_BUFFER;
    }
    dc_value_t* v = &c->vout[c->vpos];
    c->vpos++;
    v->kind = (uint8_t)DC_VALUE_FLOAT;
    v->v.f = d;
    return DC_OK;
}

/* double -> float as chapter 3 casts it.  Only the value-list tier converts from double. */
#endif

#if DC_FEATURE_ENCODE
static float f32_from_double(double d, bool truncated)
{
    /* FLT_MAX plus half an ulp, built from its bits: a literal would become a float under
     * -fsingle-precision-constant (ArduPilot builds with it). */
    const double threshold = dc_f64_from_bits(0x47EFFFFFF0000000ULL);
    if (d != d) {
        return dc_f32_from_bits(0x7FC00000U);
    }
    if ((d >= threshold) || (d <= -threshold)) {
        const bool inf = (d - d) != 0.0;      /* inf - inf is NaN; finite - itself is 0 */
        const uint32_t sign = (d < 0.0) ? 0x80000000U : 0U;
        return dc_f32_from_bits(sign | ((inf || truncated) ? 0x7F800000U : 0x7F7FFFFFU));
    }
    return (float)d;
}

/* Value-list tier scalars, reached only through ctx_t.venc / ctx_t.vdec. */
static int enc_scalar_value(ctx_t* c, const uint8_t* f)
{
    const uint8_t code = f[0];
    const uint8_t bits = f[1];
    const bool truncated = (f[2] & DC_FF_TRUNCATED) != 0U;
    const dc_value_t* v = next_value(c);
    if (v == NULL) {
        return DC_ERR_VALUE;
    }
    if (code == DC_CODE_FLOAT) {
        double d;
        if (v->kind == (uint8_t)DC_VALUE_FLOAT) {
            d = v->v.f;
        } else if (v->kind == (uint8_t)DC_VALUE_INT) {
            d = (double)v->v.i;
        } else if (v->kind == (uint8_t)DC_VALUE_UINT) {
            d = (double)v->v.u;
        } else {
            return DC_ERR_VALUE;
        }
#if DC_FEATURE_WIDE
        if (bits == 64U) {
            return put(c, dc_f64_bits(d), bits);
        }
#endif
        const float fl = f32_from_double(d, truncated && (bits == 32U));
#if DC_FEATURE_FLOAT16
        if (bits == 16U) {
            return put(c, dc_float_to_half(fl, !truncated), bits);
        }
#endif
        return put(c, dc_f32_bits(fl), bits);
    }
    /* A non-negative INT is the same number as a UINT: cast it from the unsigned side, so a
     * narrow build does not clamp it to the signed range first. */
    if ((v->kind == (uint8_t)DC_VALUE_UINT) || (v->kind == (uint8_t)DC_VALUE_BOOL) ||
        ((v->kind == (uint8_t)DC_VALUE_INT) && (v->v.i >= 0))) {
        const uint64_t u = (v->kind == (uint8_t)DC_VALUE_INT) ? (uint64_t)v->v.i : v->v.u;
#if !DC_FEATURE_WIDE
        if (u > 0xFFFFFFFFU) {
            /* Clamping to 32 bits first gives the same saturated result; truncation keeps low bits. */
            return put(c, cast_int(code, bits, truncated, false, truncated ? (dc_raw_t)u : 0xFFFFFFFFU, 0), bits);
        }
#endif
        return put(c, cast_int(code, bits, truncated, false, (dc_raw_t)u, 0), bits);
    }
    if (v->kind == (uint8_t)DC_VALUE_INT) {
#if !DC_FEATURE_WIDE
        if ((!truncated) && ((v->v.i > INT32_MAX) || (v->v.i < INT32_MIN))) {
            return put(c, cast_int(code, bits, false, true, 0, (v->v.i < 0) ? INT32_MIN : INT32_MAX), bits);
        }
#endif
        return put(c, cast_int(code, bits, truncated, true, 0, (dc_sraw_t)v->v.i), bits);
    }
    return DC_ERR_VALUE;
}

#endif

#if DC_FEATURE_DECODE
static int dec_scalar_value(ctx_t* c, const uint8_t* f, dc_raw_t raw)
{
    const uint8_t code = f[0];
    const uint8_t bits = f[1];
    switch (code) {
    case DC_CODE_BOOL: return push_value(c, (uint8_t)DC_VALUE_BOOL, raw & 1U);
    case DC_CODE_UINT: return push_value(c, (uint8_t)DC_VALUE_UINT, raw);
    case DC_CODE_INT: return push_value(c, (uint8_t)DC_VALUE_INT, (uint64_t)(int64_t)(dc_sraw_t)sign_extend(raw, bits));
    default:
#if DC_FEATURE_WIDE
        if (bits == 64U) {
            return push_float(c, dc_f64_from_bits(raw));
        }
#endif
#if DC_FEATURE_FLOAT16
        if (bits == 16U) {
            return push_float(c, (double)dc_half_to_float((uint16_t)raw));
        }
#endif
        return push_float(c, (double)dc_f32_from_bits((uint32_t)raw));
    }
}
#endif
#endif /* DC_FEATURE_VALUES */

static int scalar(ctx_t* c, const uint8_t* f, uint8_t* p)
{
#if DC_FEATURE_ENCODE && DC_FEATURE_DECODE
    return c->encode ? enc_scalar(c, f, p) : dec_scalar(c, f, p);
#elif DC_FEATURE_ENCODE
    return enc_scalar(c, f, p);
#elif DC_FEATURE_DECODE
    return dec_scalar(c, f, p);
#else
    (void)c;          /* a transport-only build: no type is encoded or decoded */
    (void)f;
    (void)p;
    return DC_ERR_SCHEMA;
#endif
}

/* ---- Walk ----------------------------------------------------------------------------------- */

static int push_part(ctx_t* c, uint16_t type, unsigned part, bool tao, uint8_t* base)
{
    if (c->sp >= (unsigned)DC_MAX_DEPTH) {
        return DC_ERR_DEPTH;
    }
    const uint8_t* e = dc_type_entry(c->s, type);
    frame_t* fr = &c->stack[c->sp];
    c->sp++;
    fr->kind = FRAME_PART;
    fr->tao = tao ? 1U : 0U;
    fr->type = type;
    fr->first = (uint32_t)dc_rd16(&e[DC_T_FIRST]) + ((part != 0U) ? (uint32_t)e[DC_T_COUNT] : 0U);
    fr->end = e[DC_T_COUNT + part];
    fr->next = 0;
    fr->base = base;
    fr->lay = c->values ? NULL : &c->s->fields[fr->first];
    if ((e[DC_T_UNION] & (1U << part)) == 0U) {
        return DC_OK;
    }
#if DC_FEATURE_UNION
    const unsigned tag_bits = (e[DC_T_TAGS] >> (4U * part)) & 0xFU;
    dc_raw_t tag;
    int r;
    if (c->encode) {
#if DC_FEATURE_VALUES
        if (c->values) {
            const dc_value_t* v = next_value(c);
            if ((v == NULL) || (v->kind != (uint8_t)DC_VALUE_TAG)) {
                return DC_ERR_VALUE;
            }
            if (v->v.u >= fr->end) {
                return DC_ERR_UNION_TAG;
            }
            tag = (dc_raw_t)v->v.u;
        } else
#endif
        {
            tag = load_u(base, c->s->tag_size);
        }
        if (tag >= fr->end) {
            return DC_ERR_UNION_TAG;
        }
        r = put(c, tag, tag_bits);
    } else {
        r = get(c, tag_bits, &tag);
        if (r != DC_OK) {
            return r;
        }
        if (tag >= fr->end) {
            return DC_ERR_UNION_TAG;
        }
        if (c->probing) {
            /* trial element: do not store tag */
        } else {
#if DC_FEATURE_VALUES
            if (c->values) {
                r = push_value(c, (uint8_t)DC_VALUE_TAG, tag);
            } else
#endif
            {
                store_u(base, c->s->tag_size, tag);
            }
        }
    }
    fr->next = (uint16_t)tag;
    fr->end = (uint16_t)(tag + 1U);
    return r;
#else
    return DC_ERR_SCHEMA;
#endif
}

/* @implements REQ-CODEC-HLR-002, REQ-CODEC-LLR-007, REQ-CODEC-LLR-008, REQ-CODEC-LLR-009 */
static int do_field(ctx_t* c, frame_t* fr, uint16_t fi)
{
    const uint8_t* f = dc_field_entry(c->s, fr->first + fi);
    const uint8_t code = f[0];
    const uint8_t bits = f[1];
    const uint8_t flags = f[2];
    const uint8_t lbits = f[3];
    const bool ftao = (fr->tao != 0U) && ((uint16_t)(fi + 1U) == fr->end);
    const dc_field_layout_t* fl = (fr->lay != NULL) ? &fr->lay[fi] : NULL;
    uint8_t* p = (fl != NULL) ? &fr->base[fl->offset] : NULL;
    int r;

    if (code == DC_CODE_VOID) {
        if (c->encode) {
            return put(c, 0, bits);
        }
        if (bits > (c->in_bits - c->bit)) {
            return DC_ERR_SHORT;
        }
        c->bit += bits;
        return DC_OK;
    }
    if ((flags & (DC_FF_STATIC | DC_FF_DYNAMIC)) == 0U) {
        if (code == DC_CODE_STRUCT) {
            return push_part(c, dc_rd16(&f[6]), 0, ftao, p);
        }
        return scalar(c, f, p);
    }

    const uint16_t max = dc_rd16(&f[4]);
    const bool dynamic = (flags & DC_FF_DYNAMIC) != 0U;
    const bool tao_applies = dynamic && ((flags & DC_FF_TAO_ELIGIBLE) != 0U) && ftao;
    const bool open = (!c->encode) && tao_applies && (code == DC_CODE_STRUCT);
    uint8_t* data = (p != NULL) ? &p[dynamic ? fl->data_offset : 0U] : NULL;
    const uint32_t stride = (fl != NULL) ? fl->stride : 0U;
    uint32_t count = max;

    if (dynamic) {
        if (c->encode) {
#if DC_FEATURE_VALUES
            if (c->values) {
                const dc_value_t* v = next_value(c);
                if ((v == NULL) || (v->kind != (uint8_t)DC_VALUE_COUNT)) {
                    return DC_ERR_VALUE;
                }
                if (v->v.u > max) {
                    return DC_ERR_ARRAY_LENGTH;
                }
                count = (uint32_t)v->v.u;
            } else
#endif
            {
                const dc_raw_t n = load_u(p, len_size(lbits));
                if (n > max) {
                    return DC_ERR_ARRAY_LENGTH;
                }
                count = (uint32_t)n;
            }
            if (!tao_applies) {
                r = put(c, count, lbits);
                if (r != DC_OK) {
                    return r;
                }
            }
        } else if (!open) {
            if (!tao_applies) {
                dc_raw_t n;
                r = get(c, lbits, &n);
                if (r != DC_OK) {
                    return r;
                }
                if (n > max) {
                    return DC_ERR_ARRAY_LENGTH;
                }
                count = (uint32_t)n;
            } else {
                /* TAO array of scalars: whole items only; a partial last item is dropped. */
                const size_t n = (c->in_bits - c->bit) / bits;
                if (n > max) {
                    return DC_ERR_ARRAY_LENGTH;
                }
                count = (uint32_t)n;
            }
            if (c->probing) {
                /* trial element: do not store array length */
            } else {
#if DC_FEATURE_VALUES
                if (c->values) {
                    r = push_value(c, (uint8_t)DC_VALUE_COUNT, count);
                    if (r != DC_OK) {
                        return r;
                    }
                } else
#endif
                {
                    store_u(p, len_size(lbits), count);
                }
            }
        } else {
            /* open TAO array of structures: length is determined while decoding */
        }
    }

    if (code != DC_CODE_STRUCT) {
        /* Struct tier, 8-bit integers stored a byte each at a byte boundary (strings, byte
         * blobs): copy the run whole.  Only UINT/INT have bits == 8 (BOOL is 1, FLOAT is 16/32/64);
         * 8-bit storage holds the field's range, so no cast applies. */
        if ((data != NULL) && (bits == 8U) && (stride == 1U) && ((c->bit & 7U) == 0U)) {
            const size_t n = (size_t)count * 8U;
            if (c->encode) {
                if (n > (c->cap_bits - c->bit)) {
                    return DC_ERR_BUFFER;
                }
                dc_copy(&c->out[c->bit >> 3], data, count);
            } else {
                if (n > (c->in_bits - c->bit)) {
                    return DC_ERR_SHORT;
                }
                if (!c->probing) {
                    dc_copy(data, &c->in[c->bit >> 3], count);
                }
            }
            c->bit += n;
            return DC_OK;
        }
        for (uint32_t i = 0; i < count; i++) {
            r = scalar(c, f, (data != NULL) ? &data[i * stride] : NULL);
            if (r != DC_OK) {
                return r;
            }
        }
        return DC_OK;
    }

#if DC_FEATURE_STRUCT_ARRAYS
    if (c->sp >= (unsigned)DC_MAX_DEPTH) {
        return DC_ERR_DEPTH;
    }
    frame_t* a = &c->stack[c->sp];
    c->sp++;
    a->kind = FRAME_ARRAY;
    a->type = dc_rd16(&f[6]);
    a->tao = (tao_applies ? false : ftao) ? 1U : 0U;
    a->open = open ? 1U : 0U;
    a->stop = 0;
    a->probe = 0;
    a->idx = 0;
    a->count = count;
    a->max = max;
    a->stride = stride;
    a->base = data;
    a->len_ptr = p;
    a->len_size = (uint8_t)len_size(lbits);
#if DC_FEATURE_VALUES
    if (open && c->values) {
        a->count_slot = c->vpos;
        r = push_value(c, (uint8_t)DC_VALUE_COUNT, 0);
        if (r != DC_OK) {
            return r;
        }
    }
#endif
    return DC_OK;
#else
    return DC_ERR_SCHEMA;
#endif
}

#if DC_FEATURE_STRUCT_ARRAYS
static int step_array(ctx_t* c, frame_t* a)
{
#if DC_FEATURE_TAO_OPEN
    if (a->open != 0U) {
        /* Back from a trial element that decoded completely: there are too many items. */
        if (a->probe != 0U) {
            return DC_ERR_ARRAY_LENGTH;
        }
        if ((a->stop != 0U) || ((c->in_bits - c->bit) < 8U)) {
#if DC_FEATURE_VALUES
            if (c->values) {
                c->vout[a->count_slot].v.u = a->idx;
            } else
#endif
            {
                store_u(a->len_ptr, a->len_size, a->idx);
            }
            c->sp--;
            return DC_OK;
        }
        a->restart_bit = c->bit;
        a->restart_value = c->vpos;
        if (a->idx >= a->max) {
            /* Full: decode one more element without storing it.  A short payload inside it
             * makes it a partial item to drop (recover_short); a complete one is too many. */
            a->probe = 1;
            c->probing = true;
            a->idx++;
            return push_part(c, a->type, 0, false, a->base);
        }
        const uint32_t i = a->idx;
        a->idx++;
        return push_part(c, a->type, 0, false, (a->base != NULL) ? &a->base[i * a->stride] : NULL);
    }
#endif
    if (a->idx >= a->count) {
        c->sp--;
        return DC_OK;
    }
    const uint32_t i = a->idx;
    a->idx++;
    return push_part(c, a->type, 0, (a->tao != 0U) && ((i + 1U) == a->count),
                     (a->base != NULL) ? &a->base[i * a->stride] : NULL);
}
#endif

/* A short payload inside an open TAO array drops the partial element (receive policy). */
static int recover_short(ctx_t* c)
{
#if DC_FEATURE_TAO_OPEN
    unsigned k = c->sp;
    while (k > 0U) {
        k--;
        frame_t* a = &c->stack[k];
        if ((a->kind == FRAME_ARRAY) && (a->open != 0U)) {
            c->sp = k + 1U;
            a->idx--;
            a->stop = 1;
            a->probe = 0;
            c->probing = false;
            c->bit = a->restart_bit;
            c->vpos = a->restart_value;
            return DC_OK;
        }
    }
#else
    (void)c;
#endif
    return DC_ERR_SHORT;
}

static int32_t run(ctx_t* c, uint16_t type, dc_part_t part, bool tao, uint8_t* base)
{
    if ((c->s == NULL) || (c->s->blob == NULL) || (type >= dc_type_count(c->s))) {
        return DC_ERR_ARGUMENT;
    }
    if ((part != DC_PART_REQUEST) &&
        ((part != DC_PART_RESPONSE) || (dc_type_kind(c->s, type) != DC_KIND_SERVICE))) {
        return DC_ERR_ARGUMENT;
    }
    if ((!c->values) && (c->s->fields == NULL)) {
        return DC_ERR_NO_LAYOUT;
    }
    int r = push_part(c, type, (unsigned)part, tao, base);
    if (r == DC_ERR_SHORT) {
        r = recover_short(c);
    }
    while ((r == DC_OK) && (c->sp > 0U)) {
        frame_t* fr = &c->stack[c->sp - 1U];
#if DC_FEATURE_STRUCT_ARRAYS
        if (fr->kind == FRAME_ARRAY) {
            r = step_array(c, fr);
        } else
#endif
        if (fr->next >= fr->end) {
            c->sp--;
        } else {
            const uint16_t fi = fr->next;
            fr->next++;
            r = do_field(c, fr, fi);
        }
        if (r == DC_ERR_SHORT) {
            r = recover_short(c);
        }
    }
    if (r != DC_OK) {
        return r;
    }
#if DC_FEATURE_VALUES
    if (c->encode && c->values && (c->vpos != c->vin_count)) {
        return DC_ERR_VALUE;
    }
#endif
    const size_t nbytes = (c->bit + 7U) / 8U;
    return (int32_t)nbytes;
}

static size_t to_bits(size_t bytes) { return (bytes > (SIZE_MAX >> 3U)) ? (SIZE_MAX & (~(size_t)7U)) : (bytes << 3U); }

#if DC_FEATURE_ENCODE
/* @implements REQ-CODEC-HLR-002, REQ-CODEC-LLR-010 */
int32_t dc_encode(const dc_schema_t* s, uint16_t type, dc_part_t part, const void* msg,
                  uint8_t* out, size_t capacity, bool tao)
{
    ctx_t c;
    dc_zero(&c, sizeof c);
    if ((msg == NULL) || ((out == NULL) && (capacity != 0U))) {
        return DC_ERR_ARGUMENT;
    }
    c.s = s;
    c.encode = true;
    c.out = out;
    c.cap_bits = to_bits(capacity);
    return run(&c, type, part, tao, (uint8_t*)(uintptr_t)msg);
}
#endif

#if DC_FEATURE_DECODE
int32_t dc_decode(const dc_schema_t* s, uint16_t type, dc_part_t part, const uint8_t* in, size_t length,
                  void* msg, bool tao)
{
    ctx_t c;
    dc_zero(&c, sizeof c);
    if ((msg == NULL) || ((in == NULL) && (length != 0U))) {
        return DC_ERR_ARGUMENT;
    }
    c.s = s;
    c.in = in;
    c.in_bits = to_bits(length);
    return run(&c, type, part, tao, (uint8_t*)msg);
}
#endif

#if DC_FEATURE_VALUES
#if DC_FEATURE_ENCODE
/* @implements REQ-CODEC-HLR-003, REQ-CODEC-LLR-011, REQ-CODEC-LLR-012 */
int32_t dc_encode_values_bits(const dc_schema_t* s, uint16_t type, dc_part_t part,
                              const dc_value_t* values, size_t count,
                              uint8_t* out, size_t capacity, bool tao, size_t* bits)
{
    ctx_t c;
    dc_zero(&c, sizeof c);
    if (((values == NULL) && (count != 0U)) || ((out == NULL) && (capacity != 0U))) {
        return DC_ERR_ARGUMENT;
    }
    c.s = s;
    c.encode = true;
    c.values = true;
    c.venc = enc_scalar_value;
    c.vin = values;
    c.vin_count = count;
    c.out = out;
    c.cap_bits = to_bits(capacity);
    const int32_t r = run(&c, type, part, tao, NULL);
    if (bits != NULL) {
        *bits = (r >= 0) ? c.bit : 0U;
    }
    return r;
}

int32_t dc_encode_values(const dc_schema_t* s, uint16_t type, dc_part_t part,
                         const dc_value_t* values, size_t count,
                         uint8_t* out, size_t capacity, bool tao)
{
    return dc_encode_values_bits(s, type, part, values, count, out, capacity, tao, NULL);
}
#endif

#if DC_FEATURE_DECODE
int32_t dc_decode_values_bits(const dc_schema_t* s, uint16_t type, dc_part_t part,
                              const uint8_t* in, size_t length,
                              dc_value_t* values, size_t capacity, size_t* out_count, bool tao, size_t* bits)
{
    ctx_t c;
    dc_zero(&c, sizeof c);
    if (((in == NULL) && (length != 0U)) || ((values == NULL) && (capacity != 0U))) {
        return DC_ERR_ARGUMENT;
    }
    c.s = s;
    c.values = true;
    c.vdec = dec_scalar_value;
    c.in = in;
    c.in_bits = to_bits(length);
    c.vout = values;
    c.vout_cap = capacity;
    const int32_t r = run(&c, type, part, tao, NULL);
    if (out_count != NULL) {
        *out_count = (r >= 0) ? c.vpos : 0U;
    }
    if (bits != NULL) {
        *bits = (r >= 0) ? c.bit : 0U;
    }
    return r;
}

int32_t dc_decode_values(const dc_schema_t* s, uint16_t type, dc_part_t part,
                         const uint8_t* in, size_t length,
                         dc_value_t* values, size_t capacity, size_t* out_count, bool tao)
{
    return dc_decode_values_bits(s, type, part, in, length, values, capacity, out_count, tao, NULL);
}
#endif
#endif
