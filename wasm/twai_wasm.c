/* Standalone zero-import WebAssembly core for SFWA TWAI-Bridge Web GUI.
 *
 * Compiles unmodified sfwa-dronecan C11 core + DCSB v4 standard DSDL schema
 * into one freestanding wasm32 module with DroneCAN Chapter 4.2 UDP framing.
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "dc_internal.h"
#include "dronecan_core.h"
#include "schema_blob.h"

#define WASM_EXPORT __attribute__((visibility("default")))

#define TWAI_UDP_MAGIC 0x2934U
#define TWAI_BRIDGE_TS_MAGIC 0x2935U
#define TWAI_UDP_FLAG_CANFD 0x0001U

#define TWAI_IO_BUF_SIZE 4096U
#define TWAI_MAX_VALUES 4096U
#define TWAI_MAX_PAYLOAD 2048U
#define TWAI_RX_RING_CAP 64U
#define TWAI_TX_RING_CAP 128U
#define TWAI_CUSTOM_SCHEMA_CAP (128U * 1024U)

/* Fixed-layout structs shared across the WASM linear-memory ABI. */
typedef struct {
    uint64_t timestamp_us;
    uint32_t can_id;
    uint8_t extended;
    uint8_t canfd;
    uint8_t dir;       /* 0 = rx, 1 = tx */
    uint8_t iface;
    uint16_t data_len;
    uint16_t udp_len;
    uint8_t data[64];
    uint8_t udp[80];
} twai_frame_info_t;

_Static_assert(offsetof(twai_frame_info_t, can_id) == 8U, "can_id offset");
_Static_assert(offsetof(twai_frame_info_t, data_len) == 16U, "data_len offset");
_Static_assert(offsetof(twai_frame_info_t, data) == 20U, "data offset");
_Static_assert(offsetof(twai_frame_info_t, udp) == 84U, "udp offset");

typedef struct {
    uint64_t timestamp_us;
    uint16_t data_type_id;
    uint16_t payload_len;
    uint8_t transfer_kind;  /* DC_TRANSFER_RESPONSE=0, REQUEST=1, MESSAGE=2 */
    uint8_t source;
    uint8_t destination;
    uint8_t transfer_id;
    uint8_t priority;
    uint8_t canfd;
    uint8_t mixed_formats;
    uint8_t reserved;
    uint8_t payload[TWAI_MAX_PAYLOAD];
} twai_transfer_out_t;

_Static_assert(offsetof(twai_transfer_out_t, data_type_id) == 8U, "dtid offset");
_Static_assert(offsetof(twai_transfer_out_t, transfer_kind) == 12U, "transfer_kind offset");
_Static_assert(offsetof(twai_transfer_out_t, payload) == 20U, "payload offset");

typedef struct {
    uint32_t rx_frames;
    uint32_t rx_transfers;
    uint32_t rx_errors;
    uint32_t tx_frames;
} twai_stats_t;

/* ---- Static state & arena (zero heap) ----------------------------------------------------- */

static dc_schema_t g_schema;
static uint8_t g_custom_schema[TWAI_CUSTOM_SCHEMA_CAP];

static uint8_t g_io_buf[TWAI_IO_BUF_SIZE];
static uint8_t g_aux_buf[TWAI_IO_BUF_SIZE];
static dc_value_t g_values[TWAI_MAX_VALUES];
static uint32_t g_out_meta[4]; /* [0]=val_count, [1]=bit_len, [2..3]=reserved */

static twai_frame_info_t g_rx_frame_info;
static twai_transfer_out_t g_rx_ring[TWAI_RX_RING_CAP];
static uint32_t g_rx_head = 0U;
static uint32_t g_rx_tail = 0U;

static twai_frame_info_t g_tx_ring[TWAI_TX_RING_CAP];
static uint32_t g_tx_head = 0U;
static uint32_t g_tx_tail = 0U;

static twai_stats_t g_stats;
static uint8_t g_local_node_id = 127U;

/* sfwa-dronecan transport instance (promiscuous + generous dynamic pool). */
#define SFWA_TX_CAP 128U
#define SFWA_DYN_BLOCKS 512U
#define SFWA_DYN_BUF_SIZE TWAI_MAX_PAYLOAD
#define SFWA_TID_SLOTS 32U
#define SFWA_PENDING_REQS 16U

static dc_node_t g_node;
static _Alignas(8) uint8_t g_node_arena[DC_NODE_ARENA_SIZE_DYNAMIC(
    0U, 0U, 0U, SFWA_TX_CAP, SFWA_DYN_BLOCKS, SFWA_DYN_BUF_SIZE, SFWA_TID_SLOTS, SFWA_PENDING_REQS)];

/* ---- Ring helpers ------------------------------------------------------------------------- */

static void push_rx_transfer(const twai_transfer_out_t* t)
{
    uint32_t next = (g_rx_head + 1U) % TWAI_RX_RING_CAP;
    if (next == g_rx_tail) {
        g_rx_tail = (g_rx_tail + 1U) % TWAI_RX_RING_CAP;
    }
    memcpy(&g_rx_ring[g_rx_head], t, sizeof(*t));
    g_rx_head = next;
}

static void push_tx_frame(const twai_frame_info_t* f)
{
    uint32_t next = (g_tx_head + 1U) % TWAI_TX_RING_CAP;
    if (next == g_tx_tail) {
        g_tx_tail = (g_tx_tail + 1U) % TWAI_TX_RING_CAP;
    }
    memcpy(&g_tx_ring[g_tx_head], f, sizeof(*f));
    g_tx_head = next;
}

static int32_t pack_udp_internal(uint32_t can_id, bool extended, bool canfd,
                                 const uint8_t* data, uint32_t data_len,
                                 uint8_t* out, uint32_t out_cap)
{
    const uint32_t max_len = canfd ? 64U : 8U;
    if (data_len > max_len || out_cap < 10U + data_len) {
        return DC_ERR_BUFFER;
    }
    const uint16_t flags = canfd ? TWAI_UDP_FLAG_CANFD : 0U;
    const uint32_t msg_id = (can_id & 0x1FFFFFFFU) | (extended ? (1U << 31) : 0U);

    out[4] = (uint8_t)(flags & 0xFFU);
    out[5] = (uint8_t)((flags >> 8) & 0xFFU);
    out[6] = (uint8_t)(msg_id & 0xFFU);
    out[7] = (uint8_t)((msg_id >> 8) & 0xFFU);
    out[8] = (uint8_t)((msg_id >> 16) & 0xFFU);
    out[9] = (uint8_t)((msg_id >> 24) & 0xFFU);
    if (data_len > 0U && data != NULL) {
        memcpy(&out[10], data, data_len);
    }

    const uint16_t crc = dc_crc16(0xFFFFU, &out[4], (size_t)(6U + data_len));
    out[0] = (uint8_t)(TWAI_UDP_MAGIC & 0xFFU);
    out[1] = (uint8_t)((TWAI_UDP_MAGIC >> 8) & 0xFFU);
    out[2] = (uint8_t)(crc & 0xFFU);
    out[3] = (uint8_t)((crc >> 8) & 0xFFU);
    return (int32_t)(10U + data_len);
}

/* ---- sfwa-dronecan transport callbacks ---------------------------------------------------- */

static bool sfwa_accept_cb(dc_node_t* node, uint8_t transfer, uint16_t data_type_id,
                           uint8_t source, uint16_t* crc_seed)
{
    (void)node;
    (void)source;
    const dc_kind_t kind = (transfer == DC_TRANSFER_MESSAGE) ? DC_KIND_MESSAGE : DC_KIND_SERVICE;
    const int32_t idx = dc_type_find(&g_schema, kind, data_type_id);
    if (idx >= 0) {
        *crc_seed = dc_type_crc_seed(&g_schema, (uint16_t)idx);
    } else {
        *crc_seed = 0xFFFFU;
    }
    return true;
}

static void sfwa_transfer_cb(dc_node_t* node, const dc_transfer_t* transfer, void* user)
{
    (void)node;
    (void)user;
    if (transfer == NULL || transfer->timed_out) {
        return;
    }
    twai_transfer_out_t out;
    memset(&out, 0, sizeof(out));
    out.timestamp_us = transfer->timestamp_us;
    out.data_type_id = transfer->data_type_id;
    out.payload_len = (transfer->length <= TWAI_MAX_PAYLOAD) ? transfer->length : (uint16_t)TWAI_MAX_PAYLOAD;
    out.transfer_kind = transfer->transfer;
    out.source = transfer->source;
    out.destination = transfer->destination;
    out.transfer_id = transfer->transfer_id;
    out.priority = transfer->priority;
    out.canfd = transfer->canfd ? 1U : 0U;
    out.mixed_formats = transfer->mixed_formats ? 1U : 0U;
    if (out.payload_len > 0U && transfer->payload != NULL) {
        memcpy(out.payload, transfer->payload, out.payload_len);
    }
    g_stats.rx_transfers++;
    push_rx_transfer(&out);
}

/* ---- Exported initialization & memory-buffer accessors ------------------------------------ */

static void init_transport(void)
{
    dc_node_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.subscriptions = NULL;
    cfg.subscription_count = 0U;
    cfg.node_id = g_local_node_id;
    cfg.interfaces = 1U;
    cfg.fd = false;
    cfg.tx_capacity = SFWA_TX_CAP;
    cfg.tid_slots = SFWA_TID_SLOTS;
    cfg.pending_requests = SFWA_PENDING_REQS;
    cfg.accept = sfwa_accept_cb;
    cfg.accept_handler = sfwa_transfer_cb;
    cfg.accept_user = NULL;
    cfg.dynamic_blocks = SFWA_DYN_BLOCKS;
    cfg.dynamic_buffer_size = SFWA_DYN_BUF_SIZE;
    cfg.promiscuous = true;
    (void)dc_node_init(&g_node, &cfg, g_node_arena, sizeof(g_node_arena));

    g_rx_head = 0U;
    g_rx_tail = 0U;
    g_tx_head = 0U;
    g_tx_tail = 0U;
    memset(&g_stats, 0, sizeof(g_stats));
}

WASM_EXPORT int32_t twai_init(void)
{
    int rc = dc_schema_check(twai_default_schema_blob, sizeof(twai_default_schema_blob));
    if (rc != DC_OK) {
        return rc;
    }
    g_schema.blob = twai_default_schema_blob;
    g_schema.size = (uint32_t)sizeof(twai_default_schema_blob);
    g_schema.fields = NULL;
    g_schema.tag_size = 0U;
    init_transport();
    return DC_OK;
}

WASM_EXPORT void twai_reset_transport(void)
{
    init_transport();
}

WASM_EXPORT void twai_set_node_id(uint32_t node_id)
{
    g_local_node_id = (uint8_t)(node_id & 0x7FU);
    dc_node_set_id(&g_node, g_local_node_id);
}

WASM_EXPORT void twai_tick(uint64_t now_us)
{
    dc_node_tick(&g_node, now_us);
}

WASM_EXPORT uint32_t twai_io_buf_ptr(void) { return (uint32_t)(uintptr_t)g_io_buf; }
WASM_EXPORT uint32_t twai_io_buf_size(void) { return TWAI_IO_BUF_SIZE; }
WASM_EXPORT uint32_t twai_aux_buf_ptr(void) { return (uint32_t)(uintptr_t)g_aux_buf; }
WASM_EXPORT uint32_t twai_aux_buf_size(void) { return TWAI_IO_BUF_SIZE; }
WASM_EXPORT uint32_t twai_values_ptr(void) { return (uint32_t)(uintptr_t)g_values; }
WASM_EXPORT uint32_t twai_values_cap(void) { return TWAI_MAX_VALUES; }
WASM_EXPORT uint32_t twai_value_sizeof(void) { return (uint32_t)sizeof(dc_value_t); }
WASM_EXPORT uint32_t twai_value_v_offset(void) { return (uint32_t)offsetof(dc_value_t, v); }
WASM_EXPORT uint32_t twai_out_meta_ptr(void) { return (uint32_t)(uintptr_t)g_out_meta; }
WASM_EXPORT uint32_t twai_frame_info_ptr(void) { return (uint32_t)(uintptr_t)&g_rx_frame_info; }
WASM_EXPORT uint32_t twai_stats_ptr(void) { return (uint32_t)(uintptr_t)&g_stats; }

WASM_EXPORT uint32_t twai_schema_ptr(void) { return (uint32_t)(uintptr_t)g_schema.blob; }
WASM_EXPORT uint32_t twai_schema_size(void) { return g_schema.size; }
WASM_EXPORT uint32_t twai_custom_schema_buf_ptr(void) { return (uint32_t)(uintptr_t)g_custom_schema; }
WASM_EXPORT uint32_t twai_custom_schema_buf_cap(void) { return TWAI_CUSTOM_SCHEMA_CAP; }

WASM_EXPORT int32_t twai_load_custom_schema(uint32_t size)
{
    if (size == 0U || size > TWAI_CUSTOM_SCHEMA_CAP) {
        return DC_ERR_ARGUMENT;
    }
    int rc = dc_schema_check(g_custom_schema, (size_t)size);
    if (rc != DC_OK) {
        return rc;
    }
    g_schema.blob = g_custom_schema;
    g_schema.size = size;
    g_schema.fields = NULL;
    g_schema.tag_size = 0U;
    return DC_OK;
}

WASM_EXPORT int32_t twai_type_find(uint32_t kind, uint32_t dtid)
{
    return dc_type_find(&g_schema, (kind == 0U) ? DC_KIND_MESSAGE : DC_KIND_SERVICE, (uint16_t)dtid);
}

WASM_EXPORT uint32_t twai_crc16(uint32_t seed, uint32_t ptr, uint32_t len)
{
    return (uint32_t)dc_crc16((uint16_t)seed, (const uint8_t*)(uintptr_t)ptr, (size_t)len);
}

static int32_t unpack_udp_slice(const uint8_t* u, uint32_t udp_len, twai_frame_info_t* out)
{
    if (u == NULL || udp_len < 10U || udp_len > 74U) {
        return DC_ERR_ARGUMENT;
    }
    const uint16_t magic = dc_rd16(&u[0]);
    const uint16_t crc = dc_rd16(&u[2]);
    const uint16_t flags = dc_rd16(&u[4]);
    const uint32_t message_id = dc_rd32(&u[6]);

    if (magic != TWAI_UDP_MAGIC) {
        return DC_ERR_ARGUMENT;
    }
    const uint16_t calc = dc_crc16(0xFFFFU, &u[4], (size_t)(udp_len - 4U));
    if (crc != calc) {
        return DC_RX_BAD_CRC;
    }
    const bool extended = (message_id & (1U << 31)) != 0U;
    const bool canfd = (flags & TWAI_UDP_FLAG_CANFD) != 0U;
    const uint32_t data_len = udp_len - 10U;
    if (data_len > (canfd ? 64U : 8U)) {
        return DC_RX_BAD_FRAME;
    }
    if ((message_id & 0x60000000U) != 0U || (!extended && (message_id & 0x1FFFFFFFU) > 0x7FFU)) {
        return DC_RX_BAD_FRAME;
    }

    out->can_id = message_id & 0x1FFFFFFFU;
    out->extended = extended ? 1U : 0U;
    out->canfd = canfd ? 1U : 0U;
    out->data_len = (uint16_t)data_len;
    out->udp_len = (uint16_t)udp_len;
    if (data_len > 0U) {
        memcpy(out->data, &u[10], data_len);
    }
    memcpy(out->udp, u, udp_len);
    return (int32_t)data_len;
}

/* ---- DroneCAN Chapter 4.2 UDP framing (native UDP multicast) ------------------------------ */

WASM_EXPORT int32_t twai_udp_pack(uint32_t can_id, uint32_t extended, uint32_t canfd,
                                  uint32_t data_ptr, uint32_t data_len,
                                  uint32_t out_ptr, uint32_t out_cap)
{
    return pack_udp_internal(can_id, extended != 0U, canfd != 0U,
                             (const uint8_t*)(uintptr_t)data_ptr, data_len,
                             (uint8_t*)(uintptr_t)out_ptr, out_cap);
}

WASM_EXPORT int32_t twai_udp_unpack(uint32_t pkt_ptr, uint32_t pkt_len)
{
    const uint8_t* p = (const uint8_t*)(uintptr_t)pkt_ptr;
    if (p == NULL || pkt_len < 10U) {
        return DC_ERR_SHORT;
    }
    memset(&g_rx_frame_info, 0, sizeof(g_rx_frame_info));
    return unpack_udp_slice(p, pkt_len, &g_rx_frame_info);
}

/* ---- WebSocket binary envelope framing (0x2935 header + inner 0x2934 UDP packet) ---------- */

WASM_EXPORT int32_t twai_ws_pack(uint32_t can_id, uint32_t extended, uint32_t canfd,
                                 uint32_t dir, uint32_t iface, uint64_t ts_us,
                                 uint32_t data_ptr, uint32_t data_len,
                                 uint32_t out_ptr, uint32_t out_cap)
{
    uint8_t* out = (uint8_t*)(uintptr_t)out_ptr;
    if (out == NULL || out_cap < 22U) {
        return DC_ERR_BUFFER;
    }
    int32_t ulen = pack_udp_internal(can_id, extended != 0U, canfd != 0U,
                                     (const uint8_t*)(uintptr_t)data_ptr, data_len,
                                     &out[12], out_cap - 12U);
    if (ulen < 0) {
        return ulen;
    }
    out[0] = (uint8_t)(TWAI_BRIDGE_TS_MAGIC & 0xFFU);
    out[1] = (uint8_t)((TWAI_BRIDGE_TS_MAGIC >> 8) & 0xFFU);
    out[2] = (uint8_t)(((dir != 0U) ? 0x80U : 0x00U) | (iface & 0x7FU));
    out[3] = 0U;
    for (uint32_t i = 0U; i < 8U; i++) {
        out[4U + i] = (uint8_t)((ts_us >> (8U * i)) & 0xFFU);
    }
    return 12 + ulen;
}

WASM_EXPORT int32_t twai_ws_unpack(uint32_t env_ptr, uint32_t env_len)
{
    const uint8_t* p = (const uint8_t*)(uintptr_t)env_ptr;
    if (p == NULL || env_len < 22U) {
        return DC_ERR_SHORT;
    }
    if (dc_rd16(p) != TWAI_BRIDGE_TS_MAGIC) {
        return DC_ERR_ARGUMENT;
    }
    memset(&g_rx_frame_info, 0, sizeof(g_rx_frame_info));
    const uint8_t meta = p[2];
    g_rx_frame_info.dir = (uint8_t)((meta >> 7) & 1U);
    g_rx_frame_info.iface = (uint8_t)(meta & 0x7FU);
    g_rx_frame_info.timestamp_us = dc_rd64(&p[4]);
    return unpack_udp_slice(&p[12], env_len - 12U, &g_rx_frame_info);
}

/* ---- RX frame ingestion ------------------------------------------------------------------- */

WASM_EXPORT int32_t twai_rx_frame(uint32_t can_id, uint32_t extended, uint32_t canfd,
                                  uint32_t iface, uint32_t data_ptr, uint32_t data_len,
                                  uint64_t ts_us)
{
    const uint8_t* data = (const uint8_t*)(uintptr_t)data_ptr;
    const uint32_t max_len = (canfd != 0U) ? 64U : 8U;
    if (data_len > max_len) {
        return DC_RX_BAD_FRAME;
    }

    dc_frame_t f;
    memset(&f, 0, sizeof(f));
    f.id = can_id & 0x1FFFFFFFU;
    f.len = (uint8_t)data_len;
    f.iface = (uint8_t)iface;
    f.flags = (canfd != 0U) ? DC_FRAME_FLAG_FD : 0U;
    if (data_len > 0U && data != NULL) {
        memcpy(f.data, data, data_len);
    }
    g_stats.rx_frames++;
    int rc = (extended != 0U) ? dc_rx_frame(&g_node, &f, ts_us) : DC_RX_BAD_FRAME;
    if (rc < 0 && rc != DC_RX_NOT_WANTED && rc != DC_RX_OTHER_IFACE) {
        g_stats.rx_errors++;
    }
    return rc;
}

WASM_EXPORT uint32_t twai_rx_transfer_count(void)
{
    return (g_rx_head + TWAI_RX_RING_CAP - g_rx_tail) % TWAI_RX_RING_CAP;
}

WASM_EXPORT uint32_t twai_rx_transfer_peek(void)
{
    if (g_rx_head == g_rx_tail) {
        return 0U;
    }
    return (uint32_t)(uintptr_t)&g_rx_ring[g_rx_tail];
}

WASM_EXPORT void twai_rx_transfer_pop(void)
{
    if (g_rx_head != g_rx_tail) {
        g_rx_tail = (g_rx_tail + 1U) % TWAI_RX_RING_CAP;
    }
}

/* ---- DSDL encode / decode (sfwa-dronecan interpreter) ------------------------------------- */

WASM_EXPORT int32_t twai_encode(uint32_t type_idx, uint32_t part, uint32_t val_count,
                                uint32_t out_ptr, uint32_t out_cap, uint32_t tao)
{
    size_t bits = 0U;
    const dc_part_t p = (part == 0U) ? DC_PART_REQUEST : DC_PART_RESPONSE;
    uint8_t* out = (uint8_t*)(uintptr_t)out_ptr;
    int32_t rc = dc_encode_values_bits(&g_schema, (uint16_t)type_idx, p, g_values, (size_t)val_count,
                                       out, (size_t)out_cap, tao != 0U, &bits);
    g_out_meta[0] = val_count;
    g_out_meta[1] = (uint32_t)bits;
    return rc;
}

WASM_EXPORT int32_t twai_decode(uint32_t type_idx, uint32_t part, uint32_t in_ptr,
                                uint32_t in_len, uint32_t tao)
{
    size_t out_count = 0U;
    size_t bits = 0U;
    const dc_part_t p = (part == 0U) ? DC_PART_REQUEST : DC_PART_RESPONSE;
    const uint8_t* in = (const uint8_t*)(uintptr_t)in_ptr;
    int32_t rc = dc_decode_values_bits(&g_schema, (uint16_t)type_idx, p, in, (size_t)in_len,
                                       g_values, TWAI_MAX_VALUES, &out_count, tao != 0U, &bits);
    g_out_meta[0] = (uint32_t)out_count;
    g_out_meta[1] = (uint32_t)bits;
    return rc;
}

/* ---- TX transfer segmentation ------------------------------------------------------------- */

WASM_EXPORT int32_t twai_tx_transfer(uint32_t transfer_kind, uint32_t dtid, uint32_t crc_seed,
                                     uint32_t src_node_id, uint32_t dst_node_id,
                                     uint32_t priority, uint32_t transfer_id,
                                     uint32_t canfd, uint32_t payload_ptr, uint32_t payload_len,
                                     uint64_t now_us)
{
    const uint8_t* payload = (const uint8_t*)(uintptr_t)payload_ptr;
    const uint8_t saved_id = g_local_node_id;

    dc_node_set_id(&g_node, (uint8_t)(src_node_id & 0x7FU));
    dc_tx_t tx;
    memset(&tx, 0, sizeof(tx));
    tx.transfer = (uint8_t)transfer_kind;
    tx.data_type_id = (uint16_t)dtid;
    tx.crc_seed = (uint16_t)crc_seed;
    tx.destination = (uint8_t)(dst_node_id & 0x7FU);
    tx.priority = (uint8_t)(priority & 0x1FU);
    tx.transfer_id = (uint8_t)(transfer_id & 0x1FU);
    tx.fd = (canfd != 0U);
    tx.iface_mask = 0U;
    tx.deadline_us = DC_DEADLINE_NEVER;
    tx.payload = payload;
    tx.length = (uint16_t)payload_len;

    int32_t queued = dc_send(&g_node, &tx, now_us);
    dc_node_set_id(&g_node, saved_id);
    if (queued < 0) {
        return queued;
    }

    const dc_frame_t* f = NULL;
    while ((f = dc_tx_peek(&g_node, DC_IFACE_ALL, 0U)) != NULL) {
        twai_frame_info_t info;
        memset(&info, 0, sizeof(info));
        info.timestamp_us = now_us;
        info.can_id = f->id;
        info.extended = 1U;
        info.canfd = ((f->flags & DC_FRAME_FLAG_FD) != 0U) ? 1U : 0U;
        info.dir = 1U;
        info.iface = 0U;
        info.data_len = f->len;
        if (f->len > 0U) {
            memcpy(info.data, f->data, f->len);
        }
        int32_t ulen = pack_udp_internal(info.can_id, true, info.canfd != 0U,
                                         info.data, info.data_len, info.udp, sizeof(info.udp));
        if (ulen > 0) {
            info.udp_len = (uint16_t)ulen;
        }
        push_tx_frame(&info);
        g_stats.tx_frames++;
        dc_tx_pop(&g_node, DC_IFACE_ALL);
    }
    return queued;
}

WASM_EXPORT uint32_t twai_tx_frame_count(void)
{
    return (g_tx_head + TWAI_TX_RING_CAP - g_tx_tail) % TWAI_TX_RING_CAP;
}

WASM_EXPORT uint32_t twai_tx_frame_peek(void)
{
    if (g_tx_head == g_tx_tail) {
        return 0U;
    }
    return (uint32_t)(uintptr_t)&g_tx_ring[g_tx_tail];
}

WASM_EXPORT void twai_tx_frame_pop(void)
{
    if (g_tx_head != g_tx_tail) {
        g_tx_tail = (g_tx_tail + 1U) % TWAI_TX_RING_CAP;
    }
}
