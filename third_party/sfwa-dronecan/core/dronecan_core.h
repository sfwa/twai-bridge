/*
 * sfwa-dronecan core API.  MIT licence.
 *
 * This header is copied verbatim into every generated dronecan.h.  It needs only
 * <stdint.h>, <stdbool.h> and <stddef.h>.  The full profile also uses memcpy and memset;
 * the bootloader profile uses no C library functions at all.
 *
 * The generated dronecan.h defines the DC_PROFILE_*, DC_FRAME_* and DC_FEATURE_* switches
 * below from the configured message types before this header; the defaults here turn
 * everything on.
 */
#ifndef DRONECAN_CORE_H
#define DRONECAN_CORE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef DC_PROFILE_BOOTLOADER
#define DC_PROFILE_BOOTLOADER 0      /* minimal transport, no interpreter, no C library */
#endif
#if !DC_PROFILE_BOOTLOADER
#include <string.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define DC_VERSION_MAJOR 0
#define DC_VERSION_MINOR 1

/* ---- Build switches ---------------------------------------------------------------------- */

#ifndef DC_FRAME_CLASSIC
#define DC_FRAME_CLASSIC 1           /* classic CAN frames (TAO on) */
#endif
#ifndef DC_FRAME_FD
#define DC_FRAME_FD 1                /* CAN FD frames (TAO off) */
#endif
#ifndef DC_FEATURE_INTERPRETER
#define DC_FEATURE_INTERPRETER (!DC_PROFILE_BOOTLOADER)
#endif
#ifndef DC_FEATURE_VALUES
#define DC_FEATURE_VALUES DC_FEATURE_INTERPRETER   /* value-list tier */
#endif
#ifndef DC_FEATURE_ENCODE
#define DC_FEATURE_ENCODE 1
#endif
#ifndef DC_FEATURE_DECODE
#define DC_FEATURE_DECODE 1
#endif
#ifndef DC_FEATURE_WIDE
#define DC_FEATURE_WIDE 1            /* fields wider than 32 bits */
#endif
#ifndef DC_FEATURE_FLOAT16
#define DC_FEATURE_FLOAT16 1
#endif
#ifndef DC_FEATURE_UNION
#define DC_FEATURE_UNION 1
#endif
#ifndef DC_FEATURE_STRUCT_ARRAYS
#define DC_FEATURE_STRUCT_ARRAYS 1   /* arrays whose items are structures */
#endif
#ifndef DC_FEATURE_DYNAMIC
#define DC_FEATURE_DYNAMIC 1         /* the transport's accept hook and shared block pool (the libcanard shim) */
#endif
#ifndef DC_FEATURE_TAO_OPEN
#define DC_FEATURE_TAO_OPEN 1        /* decoding TAO arrays of structures */
#endif

/* Width of the schema's per-field descriptor numbers: 1 or 2 fixes it at build time (the
 * generator does, from its blob); 0 reads it from each blob (runtime-loaded schemas). */
#ifndef DC_SCHEMA_INDEX_BYTES
#define DC_SCHEMA_INDEX_BYTES 0
#endif

/* Interpreter stack depth.  A schema deeper than this is rejected by dc_schema_check(). */
#ifndef DC_MAX_DEPTH
#define DC_MAX_DEPTH 16
#endif

/* Results.  Functions that produce a length return it (>= 0) or one of these (< 0). */
#define DC_OK                 0
#define DC_ERR_ARGUMENT     (-1)   /* bad argument, e.g. unknown type index */
#define DC_ERR_SCHEMA       (-2)   /* schema blob is malformed or needs a feature this build left out */
#define DC_ERR_SHORT        (-3)   /* payload ended before the message did */
#define DC_ERR_UNION_TAG    (-4)   /* union tag out of range */
#define DC_ERR_ARRAY_LENGTH (-5)   /* array length above its maximum */
#define DC_ERR_BUFFER       (-6)   /* output buffer or value list too small */
#define DC_ERR_VALUE        (-7)   /* value list does not match the type */
#define DC_ERR_DEPTH        (-8)   /* nesting deeper than DC_MAX_DEPTH */
#define DC_ERR_NO_LAYOUT    (-9)   /* struct tier used with a schema that has no layout */

/* ---- Helpers shared by generated code ------------------------------------------------------ */

#if DC_FEATURE_WIDE
typedef uint64_t dc_raw_t;
#else
typedef uint32_t dc_raw_t;
#endif

/* Write or read n bits (1..64, or 1..32 without DC_FEATURE_WIDE) at a bit offset, using the
 * chapter 3 scalar layout.  Writing clears each byte it enters, so output needs no clearing. */
void dc_wr_u32(uint8_t* buffer, int32_t bit, uint32_t value, unsigned n);      /* n 1..32 */
uint32_t dc_rd_u32(const uint8_t* buffer, int32_t bit, unsigned n);
#if DC_FEATURE_WIDE
void dc_wr(uint8_t* buffer, int32_t bit, dc_raw_t value, unsigned n);
dc_raw_t dc_rd(const uint8_t* buffer, int32_t bit, unsigned n);
#else
static inline void dc_wr(uint8_t* buffer, int32_t bit, dc_raw_t value, unsigned n)
{
    dc_wr_u32(buffer, bit, value, n);
}
static inline dc_raw_t dc_rd(const uint8_t* buffer, int32_t bit, unsigned n)
{
    return dc_rd_u32(buffer, bit, n);
}
#endif

#if DC_PROFILE_BOOTLOADER
/* Byte loops instead of the C library; the bootloader links no libc. */
void dc_copy(void* dst, const void* src, size_t n);
void dc_zero(void* dst, size_t n);
#elif defined(__GNUC__)
/* The builtins let small constant-size copies inline even under -ffreestanding/-fno-builtin. */
static inline __attribute__((always_inline)) void dc_copy(void* dst, const void* src, size_t n)
{
    (void)__builtin_memcpy(dst, src, n);
}
static inline __attribute__((always_inline)) void dc_zero(void* dst, size_t n)
{
    (void)__builtin_memset(dst, 0, n);
}
#else
static inline void dc_copy(void* dst, const void* src, size_t n) { (void)memcpy(dst, src, n); }
static inline void dc_zero(void* dst, size_t n) { (void)memset(dst, 0, n); }
#endif

/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-004, CON-CORE-001, CON-CORE-002 */
static inline int32_t dc_sext32(uint32_t v, unsigned n)
{
    const uint32_t m = ((uint32_t)1U) << (n - 1U);
    const uint32_t s = (v ^ m) - m;
    return (int32_t)s;
}
static inline int64_t dc_sext64(uint64_t v, unsigned n)
{
    const unsigned shift = n - 1U;
    const uint64_t m = 1ULL << shift;
    const uint64_t s = (v ^ m) - m;
    return (int64_t)s;
}
/* @implements REQ-CORE-HLR-001, REQ-CORE-LLR-004 */
static inline uint32_t dc_f32_bits(float f)
{
    uint32_t u = 0U;
    dc_copy(&u, &f, sizeof(u));
    return u;
}
static inline float dc_f32_from_bits(uint32_t u)
{
    float f = 0.0f;
    dc_copy(&f, &u, sizeof(f));
    return f;
}
static inline uint64_t dc_f64_bits(double d)
{
    uint64_t u = 0ULL;
    dc_copy(&u, &d, sizeof(u));
    return u;
}
static inline double dc_f64_from_bits(uint64_t u)
{
    double d = 0.0;
    dc_copy(&d, &u, sizeof(d));
    return d;
}

#if DC_FEATURE_FLOAT16
/* float16 conversions (round to nearest, ties away from zero; saturate or overflow to inf). */
uint16_t dc_float_to_half(float value, bool saturate);
float dc_half_to_float(uint16_t half);
#endif

/* Transfer CRC (CRC-16-CCITT-FALSE), resumable: start from a type's CRC seed. */
uint16_t dc_crc16(uint16_t crc, const uint8_t* data, size_t n);

#if DC_FEATURE_INTERPRETER
typedef enum { DC_KIND_MESSAGE = 0, DC_KIND_SERVICE = 1 } dc_kind_t;
typedef enum { DC_PART_MESSAGE = 0, DC_PART_REQUEST = 0, DC_PART_RESPONSE = 1 } dc_part_t;

/* ---- Memory layout of generated structs (struct tier) ------------------------------------ */

/* Where one schema field lives in its generated struct.  The table is indexed by the schema's
 * global field number (voids included) and generated from offsetof(), so it matches whatever
 * ABI compiles it; structs are asserted at build time to be under 64 KiB.  A union's
 * union_tag is always the struct's first member. */
typedef struct {
    uint16_t offset;       /* offsetof() of the field in its struct */
    uint16_t data_offset;  /* dynamic arrays: offset of .data from the field start */
    uint16_t stride;       /* arrays: sizeof one element */
} dc_field_layout_t;

/* ---- Schema ------------------------------------------------------------------------------ */

typedef struct {
    const uint8_t* blob;                 /* schema blob, usable in place from flash */
    uint32_t size;
    const dc_field_layout_t* fields;     /* struct tier: one entry per schema field; NULL if none */
    uint8_t tag_size;                    /* sizeof every generated union_tag enum */
} dc_schema_t;

/* Full structural check of an untrusted blob (bounds, indices, depth, content hash, and the
 * features this build includes). */
int dc_schema_check(const uint8_t* blob, size_t size);

uint16_t dc_type_count(const dc_schema_t* s);
/* Type index for (kind, data type ID), or DC_ERR_ARGUMENT if the schema has no such type. */
int32_t dc_type_find(const dc_schema_t* s, dc_kind_t kind, uint16_t data_type_id);
/* Data type signature, or 0 if the blob carries no metadata (the default for firmware; the
 * generated _SIGNATURE macros are always there). */
uint64_t dc_type_signature(const dc_schema_t* s, uint16_t type);
/* Transfer CRC state after feeding the signature; a multi-frame transfer's CRC resumes from it. */
uint16_t dc_type_crc_seed(const dc_schema_t* s, uint16_t type);
/* Default data type ID, or -1 if the type has none. */
int32_t dc_type_id(const dc_schema_t* s, uint16_t type);
dc_kind_t dc_type_kind(const dc_schema_t* s, uint16_t type);
/* Largest encoded size of one part in bytes (TAO off, which is never smaller than TAO on). */
uint32_t dc_type_max_size(const dc_schema_t* s, uint16_t type, dc_part_t part);
/* Full name, or NULL if the blob carries no metadata. */
const char* dc_type_name(const dc_schema_t* s, uint16_t type);

/* ---- Struct tier ------------------------------------------------------------------------- */

/* Encode a generated struct.  `tao` is true on classic CAN and false on CAN FD.
 * Returns the payload length in bytes, or a negative DC_ERR_*.  Never emits a spec violation:
 * saturated fields are clamped, and over-long arrays or bad union tags are errors. */
int32_t dc_encode(const dc_schema_t* s, uint16_t type, dc_part_t part, const void* msg,
                  uint8_t* out, size_t capacity, bool tao);

/* Decode into a generated struct.  Returns the number of payload bytes the message used
 * (trailing bytes are accepted), or a negative DC_ERR_*.  A TAO array ending in a partial
 * item keeps its complete items. */
int32_t dc_decode(const dc_schema_t* s, uint16_t type, dc_part_t part, const uint8_t* in, size_t length,
                  void* msg, bool tao);

#if DC_FEATURE_VALUES
/* ---- Reflective tier --------------------------------------------------------------------- */

/* A message as a flat list of values in schema order: each primitive field gives one value,
 * each dynamic array gives a DC_VALUE_COUNT followed by its items, each union gives a
 * DC_VALUE_TAG followed by the selected field.  Void fields give nothing. */
typedef enum {
    DC_VALUE_BOOL = 1,
    DC_VALUE_UINT = 2,
    DC_VALUE_INT = 3,
    DC_VALUE_FLOAT = 4,
    DC_VALUE_COUNT = 5,
    DC_VALUE_TAG = 6
} dc_value_kind_t;

typedef struct {
    uint8_t kind;          /* dc_value_kind_t */
    union {
        uint64_t u;        /* BOOL, UINT, COUNT, TAG */
        int64_t i;         /* INT */
        double f;          /* FLOAT */
    } v;
} dc_value_t;

#if DC_FEATURE_ENCODE
/* Encode from a value list.  Integer values of either sign are accepted for integer fields
 * and cast as the field's cast mode says. */
int32_t dc_encode_values(const dc_schema_t* s, uint16_t type, dc_part_t part,
                         const dc_value_t* values, size_t count,
                         uint8_t* out, size_t capacity, bool tao);
/* As above, also giving the exact number of bits written (tools that show bit layouts). */
int32_t dc_encode_values_bits(const dc_schema_t* s, uint16_t type, dc_part_t part,
                              const dc_value_t* values, size_t count,
                              uint8_t* out, size_t capacity, bool tao, size_t* bits);
#endif
#if DC_FEATURE_DECODE
/* Decode to a value list.  Returns payload bytes used; *out_count receives the values written. */
int32_t dc_decode_values(const dc_schema_t* s, uint16_t type, dc_part_t part,
                         const uint8_t* in, size_t length,
                         dc_value_t* values, size_t capacity, size_t* out_count, bool tao);
/* As above, also giving the exact number of bits read. */
int32_t dc_decode_values_bits(const dc_schema_t* s, uint16_t type, dc_part_t part,
                              const uint8_t* in, size_t length,
                              dc_value_t* values, size_t capacity, size_t* out_count, bool tao, size_t* bits);
#endif
#endif /* DC_FEATURE_VALUES */
#endif /* DC_FEATURE_INTERPRETER */

/* ---- Frames and transfers (both profiles) -------------------------------------------------- */

#if DC_FRAME_FD
#define DC_FRAME_MAX 64U
#define DC_RX_FD_PAD 63U
#else
#define DC_FRAME_MAX 8U
#define DC_RX_FD_PAD 0U
#endif

enum { DC_TRANSFER_RESPONSE = 0, DC_TRANSFER_REQUEST = 1, DC_TRANSFER_MESSAGE = 2 };

#define DC_FRAME_FLAG_FD 0x01U          /* CAN FD frame (receive: as seen on the bus; send: send as FD) */
#define DC_FRAME_FLAG_ANONYMOUS 0x02U   /* anonymous transfer: the driver may abort it on a bus error */

typedef struct {
    uint32_t id;                     /* 29-bit extended CAN ID */
    uint8_t len;                     /* data bytes, tail byte included */
    uint8_t iface;                   /* received: interface index; to send: mask of interfaces */
    uint8_t flags;                   /* DC_FRAME_FLAG_* */
    uint8_t reserved;                /* keeps data word-aligned (free: the struct is padded anyway) */
    uint8_t data[DC_FRAME_MAX];
#if !DC_PROFILE_BOOTLOADER
    uint64_t deadline_us;            /* to send: drop after this time; 0 means never */
#endif
} dc_frame_t;

#if DC_PROFILE_BOOTLOADER
/* ---- Bootloader transport -----------------------------------------------------------------
 * One transfer reassembled at a time, frames handed straight to the driver, one frame
 * format, a fixed accept list, 16-bit CRC seeds.  Not re-entrant. */

#ifndef DC_TINY_TIMEOUT_MS
#define DC_TINY_TIMEOUT_MS 2000U     /* transfer ID timeout, chapter 4.1 */
#endif

/* One accepted (transfer kind, data type ID) pair; generated from the configured types. */
typedef struct {
    uint16_t data_type_id;
    uint16_t crc_seed;
    uint8_t transfer;                /* DC_TRANSFER_* */
} dc_accept_t;

extern const dc_accept_t dc_accept_table[];
extern const uint8_t dc_accept_count;

/* Provided by the application: transmit one frame (block until a mailbox is free). */
void dc_frame_send(const dc_frame_t* frame);

typedef struct {
    uint8_t* buffer;                 /* multi-frame reassembly, at least DC_TINY_BUFFER_SIZE bytes */
    uint16_t capacity;
    uint8_t node_id;                 /* 0 while anonymous */
    uint8_t active;
    uint8_t toggle;
    uint8_t tid;
    uint16_t length;
    uint16_t crc;
    uint16_t expected;
    uint32_t key;
    uint32_t started;
    uint32_t last_key;               /* last completed transfer, to drop repeats */
    uint32_t last_time;
    uint8_t last_tid;
    uint8_t last_valid;
    uint8_t fd_seen;                 /* a frame of the active transfer was CAN FD (CAN FD builds) */
} dc_tiny_t;

typedef struct {
    const uint8_t* payload;          /* frame data (single frame) or the reassembly buffer */
    uint16_t length;                 /* may include CAN FD padding */
    uint16_t data_type_id;
    uint8_t transfer;
    uint8_t source;
    uint8_t transfer_id;
    uint8_t priority;
} dc_transfer_t;

void dc_tiny_init(dc_tiny_t* t, uint8_t node_id, uint8_t* buffer, uint16_t capacity);
/* Feed one received frame.  Returns true and fills *out when a transfer completes; a single-frame
 * transfer's payload points into `frame`, so use it before the frame is overwritten. */
bool dc_tiny_receive(dc_tiny_t* t, const dc_frame_t* frame, uint32_t now_ms, dc_transfer_t* out);
/* Send a transfer as frames through dc_frame_send.  Anonymous when the node ID is 0, and then
 * only single-frame messages with data type ID 0..3 are sent (4.1); anything else is dropped, as is
 * a transfer kind other than DC_TRANSFER_MESSAGE, _REQUEST or _RESPONSE, and a service with a data
 * type ID above 255 or a destination outside 1..127. */
void dc_tiny_send(const dc_tiny_t* t, uint8_t transfer, uint16_t data_type_id, uint16_t crc_seed,
                  uint8_t destination, uint8_t priority, uint8_t transfer_id,
                  const uint8_t* payload, uint16_t length);

#else /* !DC_PROFILE_BOOTLOADER */
/* ---- Transport (chapter 4.1, CAN FD per 4.4) ------------------------------------------------
 * A pure state machine: the application feeds in received frames with timestamps, drains the
 * transmit queue per interface, and calls dc_node_tick() about every 10 ms.  No I/O, no clock,
 * no malloc: everything lives in one arena sized from the configuration.  Not re-entrant: one
 * node per thread, or the caller holds a lock. */

#ifndef DC_MAX_IFACES
#define DC_MAX_IFACES 3U                 /* redundant interfaces (a node takes at most 8: 8-bit masks) */
#endif
#define DC_IFACE_ALL 0xFFU
#define DC_TID_TIMEOUT_US 2000000U       /* transfer ID timeout and session idle time (4.1) */
#ifndef DC_TX_TIMEOUT_US
#define DC_TX_TIMEOUT_US 1000000U        /* default transmit deadline (4.1) */
#endif
#define DC_DEADLINE_NEVER UINT64_MAX     /* a transmit deadline that never passes */
#ifndef DC_REQUEST_TIMEOUT_US
#define DC_REQUEST_TIMEOUT_US 1000000U   /* default service response timeout */
#endif

/* dc_rx_frame() results: delivered, accepted, or why the frame was not used. */
#define DC_RX_DELIVERED       1
#define DC_RX_ACCEPTED        0
#define DC_RX_NOT_WANTED    (-20)   /* no subscription and the accept hook declined */
#define DC_RX_WRONG_ADDRESS (-21)   /* service transfer for another node */
#define DC_RX_BAD_FRAME     (-22)   /* malformed frame or ID */
#define DC_RX_MISSED_START  (-23)   /* middle of a transfer we did not see start */
#define DC_RX_WRONG_TOGGLE  (-24)
#define DC_RX_UNEXPECTED_TID (-25)  /* includes repeats of a transfer already delivered */
#define DC_RX_BAD_CRC       (-26)
#define DC_RX_NO_MEMORY     (-27)   /* no free session or reassembly buffer */
#define DC_RX_TOO_LONG      (-28)   /* transfer longer than the subscription's buffer */
#define DC_RX_OTHER_IFACE   (-29)   /* redundant copy from another interface (normal) */

#define DC_ERR_FULL         (-10)   /* transmit queue or table full */
#define DC_ERR_ANONYMOUS    (-11)   /* not allowed while the node ID is 0 */
#define DC_ERR_ARENA        (-12)   /* arena too small for the configuration */

typedef struct dc_node dc_node_t;

typedef struct {
    const uint8_t* payload;          /* frame data (single frame) or reassembly buffer; NULL on timeout */
    uint16_t length;                 /* may include CAN FD padding */
    uint16_t data_type_id;
    uint8_t transfer;
    uint8_t source;
    uint8_t transfer_id;
    uint8_t priority;
    uint8_t destination;             /* services: this node; messages: 0 */
    uint8_t iface;                   /* interface the transfer arrived on */
    bool canfd;                      /* any frame was CAN FD: decode with TAO off */
    bool mixed_formats;              /* CAN FD and classic frames both: TAO may be on or off */
    bool timed_out;                  /* a request's response did not arrive in time */
    uint64_t timestamp_us;           /* first frame */
} dc_transfer_t;

/* Called with a completed transfer.  The payload is valid only during the call. */
typedef void (*dc_handler_t)(dc_node_t* node, const dc_transfer_t* transfer, void* user);

/* One received (transfer kind, data type ID).  Memory for `senders` concurrent multi-frame
 * transfers of up to `max_payload` bytes is reserved at initialisation. */
typedef struct {
    uint8_t transfer;                /* DC_TRANSFER_MESSAGE, _REQUEST or _RESPONSE */
    uint16_t data_type_id;
    uint16_t crc_seed;               /* the type's _CRC_SEED */
    uint16_t max_payload;            /* the part's _MAX_SIZE; at most 65472 in CAN FD builds */
    uint8_t senders;                 /* sender sessions; 0 means 1 */
    dc_handler_t handler;
    void* user;
} dc_subscription_t;

/* Dynamic acceptance (used by the libcanard shim): a transfer no subscription names is offered
 * here at each start frame; return true and set *crc_seed to receive it into the shared pool. */
typedef bool (*dc_accept_fn_t)(dc_node_t* node, uint8_t transfer, uint16_t data_type_id, uint8_t source,
                               uint16_t* crc_seed);

typedef struct {
    const dc_subscription_t* subscriptions;
    uint16_t subscription_count;
    uint8_t node_id;                 /* 0: anonymous */
    uint8_t interfaces;              /* redundant interfaces, 1..DC_MAX_IFACES and at most 8; 0 means 1 */
    bool fd;                         /* send CAN FD frames (TAO off); a one-format build sends its format */
    uint16_t tx_capacity;            /* frames in the transmit queue */
    uint8_t tid_slots;               /* outgoing transfer IDs kept by dc_publish/dc_request */
    uint8_t pending_requests;        /* outstanding dc_request calls */
    /* Dynamic acceptance (the libcanard shim).  Transfers no subscription names are offered to
     * `accept`; their sessions and reassembly come from `dynamic_blocks` more blocks of the
     * node's block pool, which the transmit queue shares, and a completed multi-frame transfer
     * is gathered into one buffer of `dynamic_buffer_size` bytes (the longest receivable). */
    dc_accept_fn_t accept;
    dc_handler_t accept_handler;
    void* accept_user;
    uint16_t dynamic_blocks;
    uint16_t dynamic_buffer_size;
    /* Also receive service transfers addressed to other nodes (bus monitors, tools).  They go
     * only to the accept hook, never to subscriptions or pending requests. */
    bool promiscuous;
} dc_node_config_t;

typedef struct {
    uint32_t rx_frames;
    uint32_t rx_transfers;
    uint32_t rx_errors;
    uint32_t rx_no_memory;
    uint32_t rx_too_long;
    uint32_t tx_frames;
    uint32_t tx_full;
    uint32_t tx_expired;
    uint32_t responses_unmatched;
    uint32_t request_timeouts;
} dc_node_stats_t;

/* Internal state, in the arena.  Declared here only so dc_node_t has a size. */
#ifndef DC_DYNAMIC_BUCKETS
#define DC_DYNAMIC_BUCKETS 16U           /* hash buckets for dynamic sessions; a power of two */
#endif
typedef struct {
    uint64_t ts_us;                  /* first frame of the current transfer */
    uint32_t prev_ts;                /* low 32 bits of the previous transfer's ts_us */
    uint32_t key;                    /* transfer << 24 | data type ID << 8 | source; 0: free */
    uint32_t interval_us;            /* transfer interval estimate: the iface switch delay */
    uint16_t crc;
    uint16_t expected_crc;
    uint16_t length;
    uint16_t seed;
    uint16_t head;                   /* dynamic sessions: reassembly chain, hash bucket chain */
    uint16_t tail;
    uint16_t next;
    uint8_t tid;
    uint8_t toggle;
    uint8_t iface;
    uint8_t state;
} dc_session_t;
typedef struct {
    dc_session_t* sessions;
    uint8_t* buffers;
    uint16_t count;
    uint16_t buffer_size;
} dc_pool_t;
typedef struct {
    dc_frame_t frame;
    uint16_t next;
} dc_tx_entry_t;
typedef struct {
    uint64_t used_us;
    uint32_t key;
    uint8_t tid;
} dc_tid_slot_t;
typedef struct {
    uint64_t deadline_us;
    dc_handler_t handler;
    void* user;
    uint16_t data_type_id;
    uint8_t server;
    uint8_t transfer_id;
    uint8_t priority;
    uint8_t used;
} dc_pending_t;

struct dc_node {
    uint8_t node_id;                 /* first: the libcanard shim overlays CanardInstance.node_id here */
    dc_node_config_t cfg;
    dc_pool_t* pools;                /* one per subscription */
    uint8_t* blocks;                 /* the block pool: transmit entries, dynamic sessions, reassembly */
    uint16_t* buckets;               /* dynamic session hash: first block of each bucket's chain */
    uint8_t* delivery;               /* dynamic transfers are gathered here before delivery */
    dc_tid_slot_t* tids;
    dc_pending_t* pending;
    uint16_t block_size;
    uint16_t block_count;
    uint16_t free_head;
    uint16_t free_count;
    uint16_t peak_used;
    uint16_t tx_head;
    uint16_t tx_used;
    uint16_t tx_seq;                 /* changes whenever the transmit queue does */
    dc_node_stats_t stats;
};

/* Compile-time subscription helpers and arena sizing matching dc_node_arena_size() byte-for-byte.
 * All arena macros expand to size_t integer constant expressions suitable for
 * static _Alignas(8) uint8_t arena[...].
 *
 * Preferred single-source-of-truth form (using generated DC_XFER_<TYPE> descriptors):
 *   #define APP_SUBS(X) \
 *       X(DC_XFER_UAVCAN_EQUIPMENT_ESC_RAWCOMMAND, 2U, on_raw_command, NULL)
 *   static const dc_subscription_t subs[] = { APP_SUBS(DC_SUB_ENTRY) };
 *   static _Alignas(8) uint8_t arena[DC_ARENA_SIZE(APP_SUBS, 16U, 4U, 0U)];
 *
 * Pass DC_NO_SUBS for a node with no application subscriptions.  Low-level primitives
 * (DC_SUB_BUFFER_SIZE, DC_NODE_ARENA_SIZE, DC_NODE_ARENA_SIZE_DYNAMIC) are also exposed.
 * A configuration with all parameters 0 evaluates to 0 and may pass NULL, 0 to dc_node_init(). */
#define DC_ALIGN8(n) ((((size_t)(n)) + (size_t)7U) & (~(size_t)7U))
#define DC_SUB_BUFFER_SIZE(max_payload, senders_n) \
    ((((size_t)(max_payload)) + (size_t)DC_RX_FD_PAD) * \
     ((((size_t)(senders_n)) != (size_t)0U) ? ((size_t)(senders_n)) : (size_t)1U))
#define DC_DYN_BLOCK_SIZE \
    DC_ALIGN8((sizeof(dc_session_t) > sizeof(dc_tx_entry_t)) \
                  ? sizeof(dc_session_t) \
                  : sizeof(dc_tx_entry_t))
#define DC_NODE_ARENA_SIZE(sub_count, total_senders, rx_buffers, tx_capacity, tid_slots, pending_requests) \
    (DC_ALIGN8(sizeof(dc_pool_t) * ((size_t)(sub_count))) + \
     DC_ALIGN8(sizeof(dc_session_t) * ((size_t)(total_senders))) + \
     DC_ALIGN8((size_t)(rx_buffers)) + \
     DC_ALIGN8(DC_ALIGN8(sizeof(dc_tx_entry_t)) * ((size_t)(tx_capacity))) + \
     DC_ALIGN8(sizeof(dc_tid_slot_t) * ((size_t)(tid_slots))) + \
     DC_ALIGN8(sizeof(dc_pending_t) * ((size_t)(pending_requests))))
#define DC_NODE_ARENA_SIZE_DYNAMIC(sub_count, total_senders, rx_buffers, tx_capacity, \
                                   dynamic_blocks, dynamic_buffer_size, tid_slots, pending_requests) \
    (DC_ALIGN8(sizeof(dc_pool_t) * ((size_t)(sub_count))) + \
     DC_ALIGN8(sizeof(dc_session_t) * ((size_t)(total_senders))) + \
     DC_ALIGN8((size_t)(rx_buffers)) + \
     DC_ALIGN8(DC_DYN_BLOCK_SIZE * (((size_t)(tx_capacity)) + ((size_t)(dynamic_blocks)))) + \
     DC_ALIGN8(sizeof(uint16_t) * ((size_t)DC_DYNAMIC_BUCKETS)) + \
     DC_ALIGN8((size_t)(dynamic_buffer_size)) + \
     DC_ALIGN8(sizeof(dc_tid_slot_t) * ((size_t)(tid_slots))) + \
     DC_ALIGN8(sizeof(dc_pending_t) * ((size_t)(pending_requests))))

/* Declarative subscription helpers: expand a 4-tuple transfer descriptor (transfer, dtid,
 * crc_seed, max_payload -- emitted as DC_XFER_<TYPE> / DC_XFER_<TYPE>_AT(dtid) in dronecan.h)
 * into both dc_subscription_t initializers and compile-time arena sizes without manual math. */
#define DC_NO_SUBS(X)
#define DC_SUB_INIT_(tr, id, seed, max_sz, senders_n, fn, ctx) \
    {(tr), (id), (seed), (max_sz), (senders_n), (fn), (ctx)}
#define DC_SUB(xfer, senders_n, fn, ctx) \
    DC_SUB_INIT_(xfer, (senders_n), (fn), (ctx))
#define DC_SUB_ENTRY(xfer, senders_n, fn, ctx) \
    DC_SUB_INIT_(xfer, (senders_n), (fn), (ctx)),
#define DC_SUB_COUNT_ENTRY_(xfer, senders_n, fn, ctx) + (size_t)1U
#define DC_SUB_SENDERS_ENTRY_(xfer, senders_n, fn, ctx) \
    + ((((size_t)(senders_n)) != (size_t)0U) ? ((size_t)(senders_n)) : (size_t)1U)
#define DC_SUB_RX_TERM_(tr, id, seed, max_sz, senders_n) \
    + DC_SUB_BUFFER_SIZE((max_sz), (senders_n))
#define DC_SUB_RX_ENTRY_(xfer, senders_n, fn, ctx) \
    DC_SUB_RX_TERM_(xfer, (senders_n))
#define DC_SUB_APPLY_(sub_list, entry_macro) sub_list(entry_macro)
#define DC_ARENA_SIZE(sub_list, tx_capacity, tid_slots, pending_requests) \
    DC_NODE_ARENA_SIZE( \
        ((size_t)0U DC_SUB_APPLY_(sub_list, DC_SUB_COUNT_ENTRY_)), \
        ((size_t)0U DC_SUB_APPLY_(sub_list, DC_SUB_SENDERS_ENTRY_)), \
        ((size_t)0U DC_SUB_APPLY_(sub_list, DC_SUB_RX_ENTRY_)), \
        (tx_capacity), (tid_slots), (pending_requests))
#define DC_ARENA_SIZE_DYNAMIC(sub_list, tx_capacity, dynamic_blocks, dynamic_buffer_size, \
                              tid_slots, pending_requests) \
    DC_NODE_ARENA_SIZE_DYNAMIC( \
        ((size_t)0U DC_SUB_APPLY_(sub_list, DC_SUB_COUNT_ENTRY_)), \
        ((size_t)0U DC_SUB_APPLY_(sub_list, DC_SUB_SENDERS_ENTRY_)), \
        ((size_t)0U DC_SUB_APPLY_(sub_list, DC_SUB_RX_ENTRY_)), \
        (tx_capacity), (dynamic_blocks), (dynamic_buffer_size), (tid_slots), (pending_requests))

/* Arena bytes the configuration needs (8-byte aligned arena); SIZE_MAX when it cannot fit the
 * address space, which dc_node_init refuses with DC_ERR_ARENA. */
size_t dc_node_arena_size(const dc_node_config_t* config);
int dc_node_init(dc_node_t* node, const dc_node_config_t* config, void* arena, size_t arena_size);
void dc_node_set_id(dc_node_t* node, uint8_t node_id);
/* Expire requests, stale reassembly and transmit deadlines. */
void dc_node_tick(dc_node_t* node, uint64_t now_us);

/* Feed one received frame (frame->iface = interface index).  Returns DC_RX_*. */
int dc_rx_frame(dc_node_t* node, const dc_frame_t* frame, uint64_t now_us);

/* Highest-priority frame waiting for an interface (or DC_IFACE_ALL), dropping expired frames
 * when now_us is not 0; NULL if none.  frame->iface holds the interface mask. */
const dc_frame_t* dc_tx_peek(dc_node_t* node, uint8_t iface, uint64_t now_us);
/* Remove the frame dc_tx_peek returned for this interface (DC_IFACE_ALL: for all of them). */
void dc_tx_pop(dc_node_t* node, uint8_t iface);

typedef struct {
    uint8_t transfer;                /* DC_TRANSFER_* */
    uint16_t data_type_id;
    uint16_t crc_seed;
    uint8_t destination;             /* services */
    uint8_t priority;                /* 0 (highest) to 31 */
    uint8_t transfer_id;
    bool fd;                         /* CAN FD frames; DC_ERR_ARGUMENT for a format the build leaves out */
    uint8_t iface_mask;              /* 0: every interface; DC_ERR_ARGUMENT if it names none */
    uint64_t deadline_us;            /* 0: now + DC_TX_TIMEOUT_US; DC_DEADLINE_NEVER: none */
    const uint8_t* payload;
    uint16_t length;
} dc_tx_t;

/* Queue a transfer with an explicit transfer ID.  Returns frames queued or DC_ERR_*.
 * All frames are queued or none.  While anonymous, only single-frame messages with data type
 * ID 0..3 can be sent (DC_ERR_ANONYMOUS, DC_ERR_ARGUMENT). */
int32_t dc_send(dc_node_t* node, const dc_tx_t* tx, uint64_t now_us);
/* The frame format dc_publish and dc_request send in: CAN FD when true.  That is cfg.fd in a build
 * with both formats, else the build's only one; encode their payloads for it (TAO on classic). */
bool dc_node_sends_fd(const dc_node_t* node);
/* Broadcast with the node's own transfer ID for this message type. */
int32_t dc_publish(dc_node_t* node, uint16_t data_type_id, uint16_t crc_seed, uint8_t priority,
                   const uint8_t* payload, uint16_t length, uint64_t now_us);
/* Send a request; the handler gets the response, or a transfer with timed_out set after
 * DC_REQUEST_TIMEOUT_US.  Needs a DC_TRANSFER_RESPONSE subscription for the type (for
 * reassembly); a reply to a waiting request that finds none of its sessions free takes over a
 * finished one, so one session serves requests to several servers in turn.  Returns the transfer ID or DC_ERR_*: DC_ERR_FULL also when 32 requests to the
 * same service and server are still waiting, so the next transfer ID is still in use. */
int32_t dc_request(dc_node_t* node, uint8_t server, uint16_t data_type_id, uint16_t crc_seed, uint8_t priority,
                   const uint8_t* payload, uint16_t length, uint64_t now_us, dc_handler_t handler, void* user);
/* Answer a request with its transfer ID and priority. */
int32_t dc_respond(dc_node_t* node, const dc_transfer_t* request, uint16_t crc_seed,
                   const uint8_t* payload, uint16_t length, uint64_t now_us);
#endif /* DC_PROFILE_BOOTLOADER */

#ifdef __cplusplus
}
#endif

#endif /* DRONECAN_CORE_H */
