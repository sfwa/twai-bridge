/* Internal definitions shared by the core's source files.  MIT licence.
 * @implements REQ-CODEC-HLR-001, REQ-CODEC-LLR-001, REQ-CODEC-LLR-002, REQ-CODEC-LLR-003, REQ-CODEC-LLR-004, REQ-CODEC-LLR-005, CON-CORE-001
 */
#ifndef DC_INTERNAL_H
#define DC_INTERNAL_H

#include "dronecan_core.h"

#define DC_HDR_SIZE 64U
#define DC_HDR_VERSION 4U
#define DC_HDR_FLAGS 6U
#define DC_HDR_TOTAL 8U
#define DC_HDR_TYPE_COUNT 12U
#define DC_HDR_MAX_DEPTH 14U
#define DC_HDR_HASH 16U
#define DC_HDR_MAX_PAYLOAD 24U
#define DC_HDR_TYPES 28U
#define DC_HDR_INDEX 32U
#define DC_HDR_INDEX_COUNT 36U
#define DC_HDR_FIELDS 40U
#define DC_HDR_FIELD_COUNT 44U
#define DC_HDR_META 48U
#define DC_HDR_STRINGS_SIZE 52U
#define DC_HDR_DESCS 56U
#define DC_HDR_DESC_COUNT 60U

#define DC_FORMAT_VERSION 4U
#define DC_FLAG_METADATA 0x0001U
#define DC_FLAG_WIDE_INDEX 0x0002U   /* field indices are u16 (more than 256 descriptors) */
#define DC_TYPE_SIZE 16U
#define DC_FIELD_SIZE 8U
#define DC_INDEX_SIZE 6U
#define DC_TYPE_META_SIZE 12U
#define DC_FIELD_META_SIZE 4U

/* Type entry offsets */
#define DC_T_ID 0U
#define DC_T_SEED 2U
#define DC_T_FIRST 4U
#define DC_T_COUNT 6U        /* u8 request, u8 response */
#define DC_T_MAX 8U          /* u16 request, u16 response */
#define DC_T_KIND 12U
#define DC_T_UNION 13U       /* flags: bit 0 request union, bit 1 response union, bit 2 DC_TF_NO_ID */
#define DC_TF_NO_ID 0x04U    /* the type has no data type ID (every 16-bit value is a valid ID) */
#define DC_T_TAGS 14U        /* tag bits: low nibble request, high nibble response */
#define DC_T_DEPTH 15U

#define DC_CODE_BOOL 1U
#define DC_CODE_UINT 2U
#define DC_CODE_INT 3U
#define DC_CODE_FLOAT 4U
#define DC_CODE_VOID 5U
#define DC_CODE_STRUCT 6U

#define DC_FF_TRUNCATED 0x01U
#define DC_FF_STATIC 0x02U
#define DC_FF_DYNAMIC 0x04U
#define DC_FF_TAO_ELIGIBLE 0x08U

uint16_t dc_rd16(const uint8_t* p);
uint32_t dc_rd32(const uint8_t* p);
uint64_t dc_rd64(const uint8_t* p);
const uint8_t* dc_type_entry(const dc_schema_t* s, uint16_t type);
const uint8_t* dc_field_entry(const dc_schema_t* s, uint32_t index);

#endif
