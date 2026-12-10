/*
 * Transport: frames to transfers and back (spec chapter 4.1; CAN FD per 4.4).  MIT licence.
 *
 * Reception follows the 4.1 state machine (as libuavcan implements it): per sender session,
 * restart on a transfer ID timeout, on a new transfer ID from the same interface, or on a newer
 * one from another interface once the iface-switch delay (an estimate of the transfer interval)
 * has passed; then validate toggle and transfer ID and accumulate.  Single-frame transfers go
 * through the same state, so a repeat is dropped.  Anonymous transfers carry no state.
 *
 * Memory, all carved from one arena at initialisation:
 *   - subscription i owns `senders` sessions and as many contiguous reassembly buffers, so the
 *     configured traffic can never run out of memory;
 *   - a pool of equal blocks holds the transmit queue and, for transfers the accept hook takes
 *     (the libcanard shim), sessions found through a small hash and reassembly chains, which
 *     are gathered into one delivery buffer when a transfer completes.
 */
#include "dronecan_core.h"

#if !DC_PROFILE_BOOTLOADER

#define ST_INIT 0x01U
#define ST_ACTIVE 0x02U       /* multi-frame transfer in progress */
#define ST_FD 0x04U           /* a frame of the current transfer was CAN FD */
#define ST_PREV 0x08U         /* prev_ts holds a previous transfer's start */
#define ST_CLASSIC 0x10U      /* a frame of the current transfer was classic */
#define NONE 0xFFFFU
#define INTERVAL_DEFAULT_US 1000000U   /* libuavcan's defaults: 1 s, clamped to 1 ms .. 10 s */
#define INTERVAL_MIN_US 1000U
#define INTERVAL_MAX_US 10000000U

/* ---- Arena layout ---------------------------------------------------------------------- */

static size_t align8(size_t n) { return (n + 7U) & ~(size_t)7U; }

static uint16_t buffer_size(uint16_t max_payload)
{
    /* CAN FD pads the last frame by up to 63 bytes, and the padding is received too. */
#if DC_FRAME_FD
    return (uint16_t)(max_payload + 63U);
#else
    return max_payload;
#endif
}

static uint16_t senders(const dc_subscription_t* s) { return (s->senders != 0U) ? s->senders : 1U; }

#if DC_FEATURE_DYNAMIC
#define DYN(c) ((c)->accept != NULL)
#else
#define DYN(c) (false)
#endif

enum {
    DC_DYN_BLK_MIN = (sizeof(dc_session_t) > sizeof(dc_tx_entry_t)) ? sizeof(dc_session_t) : sizeof(dc_tx_entry_t)
};

static uint16_t pool_block_size(const dc_node_config_t* c)
{
#if DC_FEATURE_DYNAMIC
    return (uint16_t)align8(DYN(c) ? DC_DYN_BLK_MIN : sizeof(dc_tx_entry_t));
#else
    (void)c;
    return (uint16_t)align8(sizeof(dc_tx_entry_t));
#endif
}

typedef struct {
    size_t pools;
    size_t sessions;
    size_t buffers;
    size_t blocks;
    size_t buckets;
    size_t delivery;
    size_t tids;
    size_t pending;
    size_t total;
} layout_t;

/* Place n bytes, rounded up to 8, at *at; false when the total would exceed limit (limit >= 8). */
static bool reserve(size_t* at, size_t n, size_t limit)
{
    if (n > (limit - 7U)) {
        return false;
    }
    const size_t aligned = align8(n);
    if (aligned > (limit - *at)) {
        return false;
    }
    *at += aligned;
    return true;
}

/* The arena layout; total is SIZE_MAX when the configuration cannot fit the address space (on a
 * 32-bit target 258 subscriptions of 255 senders with 64 KB buffers need more than 4 GiB, and
 * unchecked sums would wrap to a small arena that the buffers then overrun). */
static layout_t plan_with_limit(const dc_node_config_t* c, size_t limit)
{
    layout_t l;
    dc_zero(&l, sizeof l);
    size_t at = 0;
    size_t sessions = 0;
    size_t buffers = 0;
    const bool dyn = DYN(c);
    const uint16_t subs = (c->subscriptions != NULL) ? c->subscription_count : 0U;
    for (uint16_t i = 0; i < subs; i++) {
        const size_t k = senders(&c->subscriptions[i]);                       /* at most 255 */
        const size_t b = k * (size_t)buffer_size(c->subscriptions[i].max_payload);   /* below 2^24 */
        sessions += k;                                                        /* below 2^24 */
        if (b > (limit - buffers)) {
            l.total = SIZE_MAX;
            return l;
        }
        buffers += b;
    }
    const size_t sizes[8] = {
        sizeof(dc_pool_t) * subs,
        sizeof(dc_session_t) * sessions,
        buffers,
        (size_t)pool_block_size(c) * ((size_t)c->tx_capacity + (dyn ? (size_t)c->dynamic_blocks : 0U)),
        dyn ? (sizeof(uint16_t) * DC_DYNAMIC_BUCKETS) : 0U,
        dyn ? (size_t)c->dynamic_buffer_size : 0U,
        sizeof(dc_tid_slot_t) * c->tid_slots,
        sizeof(dc_pending_t) * c->pending_requests,
    };
    size_t offsets[8];
    for (unsigned i = 0U; i < 8U; i++) {
        offsets[i] = at;
        if (!reserve(&at, sizes[i], limit)) {
            l.total = SIZE_MAX;
            return l;
        }
    }
    l.pools = offsets[0];
    l.sessions = offsets[1];
    l.buffers = offsets[2];
    l.blocks = offsets[3];
    l.buckets = offsets[4];
    l.delivery = offsets[5];
    l.tids = offsets[6];
    l.pending = offsets[7];
    l.total = at;
    return l;
}

#ifndef DC_ENABLE_TEST_HOOKS
#define DC_ENABLE_TEST_HOOKS 0
#endif

static layout_t plan(const dc_node_config_t* c) { return plan_with_limit(c, SIZE_MAX); }

/* @implements REQ-XPORT-HLR-001, REQ-XPORT-LLR-001, CON-CORE-001 */
size_t dc_node_arena_size(const dc_node_config_t* config) { return (config != NULL) ? plan(config).total : 0U; }

/* ---- Block pool ------------------------------------------------------------------------ */

/* Blocks are 8-byte aligned (aligned arena, sizes rounded to 8): saying so lets the compiler use
 * word accesses for the free list's links instead of byte copies. */
#if defined(__GNUC__)
#define ALIGNED8(p) ((uint8_t*)__builtin_assume_aligned((p), 8))
#else
#define ALIGNED8(p) (p)
#endif
static uint8_t* block(const dc_node_t* n, uint16_t i) { return ALIGNED8(&n->blocks[(size_t)i * n->block_size]); }
static dc_tx_entry_t* tx_entry(const dc_node_t* n, uint16_t i) { return (dc_tx_entry_t*)(void*)block(n, i); }
#if DC_FEATURE_DYNAMIC
static dc_session_t* dyn_session(const dc_node_t* n, uint16_t i) { return (dc_session_t*)(void*)block(n, i); }
#endif

static uint16_t block_next(const dc_node_t* n, uint16_t i)
{
    uint16_t v;
    dc_copy(&v, block(n, i), sizeof v);
    return v;
}

static void block_set_next(dc_node_t* n, uint16_t i, uint16_t v) { dc_copy(block(n, i), &v, sizeof v); }

static uint16_t block_alloc(dc_node_t* n)
{
    const uint16_t i = n->free_head;
    if (i == NONE) {
        return NONE;
    }
    n->free_head = block_next(n, i);
    n->free_count--;
    const uint16_t used = (uint16_t)(n->block_count - n->free_count);
    if (used > n->peak_used) {
        n->peak_used = used;
    }
    return i;
}

static void block_free(dc_node_t* n, uint16_t i)
{
    block_set_next(n, i, n->free_head);
    n->free_head = i;
    n->free_count++;
}

/* A region of the arena.  A configuration that needs no arena may pass NULL: every offset is then 0,
 * and NULL + 0 is still undefined in C, so it is not computed. */
static uint8_t* region(uint8_t* a, size_t offset) { return (a != NULL) ? &a[offset] : NULL; }

static int node_init_with_limit(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size, size_t limit)
{
    if ((n == NULL) || (c == NULL) || ((arena == NULL) && (arena_size != 0U))) {
        return DC_ERR_ARGUMENT;
    }
    /* Interface sets are 8-bit masks, whatever DC_MAX_IFACES is set to. */
    enum { NODE_MAX_IFACES = (DC_MAX_IFACES < 8U) ? DC_MAX_IFACES : 8U };
    if ((c->interfaces > NODE_MAX_IFACES) || (c->node_id > 127U) || (((uintptr_t)arena & 7U) != 0U)) {
        return DC_ERR_ARGUMENT;
    }
#if !DC_FEATURE_DYNAMIC
    if (c->accept != NULL) {
        return DC_ERR_ARGUMENT;                            /* built without it */
    }
#endif
    if ((c->subscription_count != 0U) && (c->subscriptions == NULL)) {
        return DC_ERR_ARGUMENT;
    }
    const bool dyn = DYN(c);
    if (((uint32_t)c->tx_capacity + (dyn ? (uint32_t)c->dynamic_blocks : 0U)) >= NONE) {
        return DC_ERR_ARGUMENT;
    }
#if DC_FRAME_FD
    for (uint16_t i = 0; i < c->subscription_count; i++) {
        /* The receive buffer, CAN FD padding included, must fit its 16-bit size. */
        if (c->subscriptions[i].max_payload > (NONE - 63U)) {
            return DC_ERR_ARGUMENT;
        }
    }
#endif
    const layout_t l = plan_with_limit(c, limit);
    if ((l.total == SIZE_MAX) || (l.total > arena_size)) {
        return DC_ERR_ARENA;
    }
    uint8_t* a = (uint8_t*)arena;
    dc_zero(n, sizeof *n);
    if (l.total != 0U) {
        dc_zero(a, l.total);
    }
    n->cfg = *c;
    if (n->cfg.interfaces == 0U) {
        n->cfg.interfaces = 1U;
    }
    n->node_id = c->node_id;
    n->pools = (dc_pool_t*)(void*)region(a, l.pools);
    dc_session_t* sess = (dc_session_t*)(void*)region(a, l.sessions);
    uint8_t* buf = region(a, l.buffers);
    size_t sess_idx = 0;
    size_t buf_off = 0;
    for (uint16_t i = 0; i < c->subscription_count; i++) {
        dc_pool_t* p = &n->pools[i];
        p->sessions = &sess[sess_idx];
        p->buffers = &buf[buf_off];
        p->count = senders(&c->subscriptions[i]);
        p->buffer_size = buffer_size(c->subscriptions[i].max_payload);
        sess_idx += p->count;
        buf_off += (size_t)p->count * p->buffer_size;
    }
    n->blocks = region(a, l.blocks);
    n->block_size = pool_block_size(c);
    n->block_count = (uint16_t)(c->tx_capacity + (dyn ? c->dynamic_blocks : 0U));
    n->free_head = NONE;
    uint16_t blk = n->block_count;
    while (blk > 0U) {
        blk--;
        block_free(n, blk);
    }
    n->peak_used = 0;
    if (dyn) {
        n->buckets = (uint16_t*)(void*)region(a, l.buckets);
        for (unsigned i = 0; i < DC_DYNAMIC_BUCKETS; i++) {
            n->buckets[i] = NONE;
        }
        n->delivery = region(a, l.delivery);
    }
    n->tids = (dc_tid_slot_t*)(void*)region(a, l.tids);
    n->pending = (dc_pending_t*)(void*)region(a, l.pending);
    n->tx_head = NONE;
    return DC_OK;
}

/* @implements REQ-XPORT-HLR-001, REQ-XPORT-LLR-002, CON-CORE-002, CON-CORE-003 */
int dc_node_init(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size)
{
    return node_init_with_limit(n, c, arena, arena_size, SIZE_MAX);
}

#if DC_ENABLE_TEST_HOOKS
size_t dc_test_node_arena_size_limit(const dc_node_config_t* config, size_t limit);
int dc_test_node_init_limit(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size, size_t limit);
size_t dc_test_node_arena_size_limit(const dc_node_config_t* config, size_t limit)
{
    return plan_with_limit(config, limit).total;
}
int dc_test_node_init_limit(dc_node_t* n, const dc_node_config_t* c, void* arena, size_t arena_size, size_t limit)
{
    return node_init_with_limit(n, c, arena, arena_size, limit);
}
#endif

void dc_node_set_id(dc_node_t* n, uint8_t node_id) { n->node_id = (node_id <= 127U) ? node_id : 0U; }

/* ---- Sessions -------------------------------------------------------------------------- */

#if DC_FRAME_FD
/* The frame length CAN FD can carry at or above `len` (0..8, 12, 16, 20, 24, 32, 48, 64). */
static uint8_t fd_round(uint8_t len)
{
    static const uint8_t lengths[] = {12, 16, 20, 24, 32, 48};
    if (len <= 8U) {
        return len;
    }
    for (unsigned i = 0; i < sizeof lengths; i++) {
        if (lengths[i] >= len) {
            return lengths[i];
        }
    }
    return 64U;
}
#endif

static uint8_t tid_distance(uint8_t from, uint8_t to) { return (uint8_t)((to - from) & 31U); }

#if DC_FEATURE_DYNAMIC
static unsigned bucket_of(uint32_t key)
{
    return (unsigned)((key ^ (key >> 7) ^ (key >> 13) ^ (key >> 24)) & (DC_DYNAMIC_BUCKETS - 1U));
}

static void free_chain(dc_node_t* n, dc_session_t* s)
{
    uint16_t i = s->head;
    while (i != NONE) {
        const uint16_t next = block_next(n, i);
        block_free(n, i);
        i = next;
    }
    s->head = NONE;
    s->tail = NONE;
}

#else
static void free_chain(dc_node_t* n, dc_session_t* s) { (void)n; (void)s; }
#endif

static void end_reassembly(dc_node_t* n, bool dynamic, dc_session_t* s)
{
    if (dynamic) {
        free_chain(n, s);
    }
    s->state &= (uint8_t)~(ST_ACTIVE | ST_FD | ST_CLASSIC);
}

static void init_session(dc_session_t* s, uint32_t key)
{
    dc_zero(s, sizeof *s);
    s->key = key;
    s->head = NONE;
    s->tail = NONE;
    s->next = NONE;
    s->interval_us = INTERVAL_DEFAULT_US;
}

/* Idle for longer than `timeout` at `now`.  A frame stamped before `since` (delayed, or from
 * another interface's clock) says nothing about idleness: without the first test the unsigned
 * subtraction wraps and an active session or descriptor looks idle. */
static bool idle_past(uint64_t now, uint64_t since, uint64_t timeout)
{
    return (now >= since) && ((now - since) > timeout);
}

static dc_session_t* static_session(dc_pool_t* p, uint32_t key, uint64_t now, bool create)
{
    dc_session_t* spare = NULL;
    for (uint16_t i = 0; i < p->count; i++) {
        dc_session_t* s = &p->sessions[i];
        if (s->key == key) {
            return s;
        }
        if ((spare == NULL) && ((s->key == 0U) || idle_past(now, s->ts_us, DC_TID_TIMEOUT_US))) {
            spare = s;
        }
    }
    if ((!create) || (spare == NULL)) {
        return NULL;
    }
    init_session(spare, key);         /* an idle sender may be evicted after 2 s (4.1) */
    return spare;
}

/* For a response to one of this node's pending requests when no session is free: the finished
 * session (never one mid-reassembly) idle longest.  Its sender loses only the repeat detection of
 * a transfer already delivered; a late copy of a reply would reach the subscription's handler
 * unmatched, its request being gone.  Without this, the 2 s each sender keeps its session (4.1)
 * held a node asking several servers in turn to one reply per 2 s on a one-session
 * subscription, and replies after the first were lost until retries outlasted it. */
static dc_session_t* finished_session(dc_pool_t* p, uint32_t key)
{
    dc_session_t* oldest = NULL;
    for (uint16_t i = 0; i < p->count; i++) {
        dc_session_t* s = &p->sessions[i];
        if (((s->state & ST_ACTIVE) == 0U) && ((oldest == NULL) || (s->ts_us < oldest->ts_us))) {
            oldest = s;
        }
    }
    if (oldest != NULL) {
        init_session(oldest, key);
    }
    return oldest;
}

#if DC_FEATURE_DYNAMIC
/* Free dynamic sessions idle past the transfer ID timeout; with `one`, stop after the first. */
static unsigned reap_dynamic(dc_node_t* n, uint64_t now, bool one)
{
    unsigned freed = 0;
    for (unsigned b = 0; b < DC_DYNAMIC_BUCKETS; b++) {
        uint16_t* link = &n->buckets[b];
        while (*link != NONE) {
            const uint16_t i = *link;
            dc_session_t* s = dyn_session(n, i);
            if (idle_past(now, s->ts_us, DC_TID_TIMEOUT_US)) {
                *link = s->next;
                free_chain(n, s);
                block_free(n, i);
                freed++;
                if (one) {
                    return freed;
                }
            } else {
                link = &s->next;
            }
        }
    }
    return freed;
}

static dc_session_t* dynamic_session(dc_node_t* n, uint32_t key, uint64_t now, bool create)
{
    uint16_t* bucket = &n->buckets[bucket_of(key)];
    for (uint16_t i = *bucket; i != NONE; i = dyn_session(n, i)->next) {
        if (dyn_session(n, i)->key == key) {
            return dyn_session(n, i);
        }
    }
    if (!create) {
        return NULL;
    }
    uint16_t i = block_alloc(n);
    if ((i == NONE) && (reap_dynamic(n, now, true) > 0U)) {
        i = block_alloc(n);
    }
    if (i == NONE) {
        return NULL;
    }
    dc_session_t* s = dyn_session(n, i);
    init_session(s, key);
    s->next = *bucket;
    *bucket = i;
    return s;
}

#else
static dc_session_t* dynamic_session(dc_node_t* n, uint32_t key, uint64_t now, bool create)
{
    (void)n; (void)key; (void)now; (void)create;
    return NULL;
}
#endif

static void update_timings(dc_session_t* s)
{
    /* interval = (7 * interval + latest) / 8, in microseconds: no division, no 64-bit multiply. */
    const uint32_t start = (uint32_t)s->ts_us;
    if ((s->state & ST_PREV) != 0U) {
        const uint32_t d = start - s->prev_ts;
        const uint32_t latest = (d < INTERVAL_MIN_US)
                                    ? INTERVAL_MIN_US
                                    : ((d > INTERVAL_MAX_US) ? INTERVAL_MAX_US : d);
        s->interval_us = (s->interval_us - (s->interval_us >> 3)) + (latest >> 3);
    }
    s->prev_ts = start;
    s->state |= ST_PREV;
}

static void next_transfer(dc_node_t* n, bool dynamic, dc_session_t* s)
{
    s->tid = (uint8_t)((s->tid + 1U) & 31U);
    s->toggle = 0;
    s->length = 0;
    end_reassembly(n, dynamic, s);
}

/* Append received bytes to the session's reassembly: DC_OK, DC_RX_NO_MEMORY or DC_RX_TOO_LONG. */
static int append(dc_node_t* n, dc_pool_t* p, dc_session_t* s, const uint8_t* data, uint16_t len)
{
    if (p != NULL) {                                    /* static: one contiguous buffer */
        if (((uint32_t)s->length + len) > p->buffer_size) {
            return DC_RX_TOO_LONG;
        }
        const ptrdiff_t slot = s - p->sessions;
        const size_t off = ((size_t)slot * p->buffer_size) + s->length;
        dc_copy(&p->buffers[off], data, len);
        s->length = (uint16_t)(s->length + len);
        return DC_OK;
    }
#if DC_FEATURE_DYNAMIC
    if (((uint32_t)s->length + len) > n->cfg.dynamic_buffer_size) {
        return DC_RX_TOO_LONG;
    }
    const uint16_t cap = (uint16_t)(n->block_size - 2U);
    uint16_t src_off = 0U;
    uint16_t left = len;
    while (left > 0U) {
        const uint16_t off = (uint16_t)(s->length % cap);
        if (off == 0U) {                                 /* the tail block is full, or there is none */
            const uint16_t i = block_alloc(n);
            if (i == NONE) {
                return DC_RX_NO_MEMORY;
            }
            block_set_next(n, i, NONE);
            if (s->tail == NONE) {
                s->head = i;
            } else {
                block_set_next(n, s->tail, i);
            }
            s->tail = i;
        }
        const uint16_t rem = (uint16_t)(cap - off);
        const uint16_t chunk = (left < rem) ? left : rem;
        uint8_t* blk = block(n, s->tail);
        dc_copy(&blk[2U + off], &data[src_off], chunk);
        src_off = (uint16_t)(src_off + chunk);
        left = (uint16_t)(left - chunk);
        s->length = (uint16_t)(s->length + chunk);
    }
    return DC_OK;
#else
    (void)n;
    return DC_RX_NO_MEMORY;
#endif
}

#if DC_FEATURE_DYNAMIC
static const uint8_t* gather(dc_node_t* n, const dc_session_t* s)
{
    const uint16_t cap = (uint16_t)(n->block_size - 2U);
    uint16_t left = s->length;
    uint16_t at = 0;
    for (uint16_t i = s->head; i != NONE; i = block_next(n, i)) {
        const uint16_t chunk = (left < cap) ? left : cap;
        const uint8_t* blk = block(n, i);
        dc_copy(&n->delivery[at], &blk[2], chunk);
        at = (uint16_t)(at + chunk);
        left = (uint16_t)(left - chunk);
    }
    return n->delivery;
}
#else
static const uint8_t* gather(dc_node_t* n, const dc_session_t* s) { (void)s; return n->delivery; }
#endif

/* ---- Reception ------------------------------------------------------------------------- */

static dc_handler_t match_pending(dc_node_t* n, const dc_transfer_t* t, void** user)
{
    for (uint8_t i = 0; i < n->cfg.pending_requests; i++) {
        dc_pending_t* q = &n->pending[i];
        if ((q->used != 0U) && (q->server == t->source) && (q->data_type_id == t->data_type_id) &&
            (q->transfer_id == t->transfer_id)) {
            q->used = 0;
            *user = q->user;
            return q->handler;
        }
    }
    n->stats.responses_unmatched++;
    return NULL;
}

typedef struct {        /* what a frame's ID and tail byte say, decoded once */
    uint32_t id;
    uint16_t dtid;
    uint8_t transfer;
    uint8_t source;
    uint8_t destination;
    uint8_t tid;
    uint8_t iface;
    bool fd;
} rx_meta_t;

/* Whether a response answers a request still waiting (without matching it yet). */
static bool pending_wants(const dc_node_t* n, const rx_meta_t* m)
{
    for (uint8_t i = 0; i < n->cfg.pending_requests; i++) {
        const dc_pending_t* q = &n->pending[i];
        if ((q->used != 0U) && (q->server == m->source) && (q->data_type_id == m->dtid) &&
            (q->transfer_id == m->tid)) {
            return true;
        }
    }
    return false;
}

/* The transfer descriptor is built here, only when something is delivered. */
static int deliver(dc_node_t* n, const rx_meta_t* m, const uint8_t* payload, uint16_t length, bool canfd,
                   bool mixed, uint64_t ts, dc_handler_t h, void* user)
{
    dc_transfer_t t;
    t.payload = payload;
    t.length = length;
    t.data_type_id = m->dtid;
    t.transfer = m->transfer;
    t.source = m->source;
    t.transfer_id = m->tid;
    t.priority = (uint8_t)((m->id >> 24) & 0x1FU);
    t.destination = m->destination;
    t.iface = m->iface;
    t.canfd = canfd;
    t.mixed_formats = mixed;
    t.timed_out = false;
    t.timestamp_us = ts;
    n->stats.rx_transfers++;
    dc_handler_t fn = h;
    void* ctx = user;
    if ((t.transfer == DC_TRANSFER_RESPONSE) && (n->node_id != 0U) && (t.destination == n->node_id)) {
        void* pu = NULL;
        const dc_handler_t ph = match_pending(n, &t, &pu);
        if (ph != NULL) {
            fn = ph;
            ctx = pu;
        }
    }
    if (fn != NULL) {
        fn(n, &t, ctx);
    }
    return DC_RX_DELIVERED;
}

static int rx_error(dc_node_t* n, int code)
{
    n->stats.rx_errors++;
    return code;
}

/* @implements REQ-XPORT-HLR-003, REQ-XPORT-LLR-007, REQ-XPORT-LLR-008, REQ-XPORT-LLR-009, REQ-XPORT-LLR-010 */
int dc_rx_frame(dc_node_t* n, const dc_frame_t* f, uint64_t now)
{
    n->stats.rx_frames++;
    if ((f->len == 0U) || (f->len > DC_FRAME_MAX) || ((f->id & (~0x1FFFFFFFUL)) != 0U)) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
#if DC_FRAME_FD
    /* A length no CAN FD DLC gives (9..11, 13..15, ...) never came off a bus: drivers that carry
     * frames over UDP or MAVLink could pass one, and its padding would not be the wire's. */
    if (fd_round(f->len) != f->len) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
    /* No classic frame carries more than 8 bytes: one marked classic is malformed, and taking it
     * as CAN FD would decode it under the TAO rule its caller said it does not have. */
    if ((f->len > 8U) && ((f->flags & DC_FRAME_FLAG_FD) == 0U)) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
#endif
    /* An interface the node does not have: recorded in a session, it would make the transfer's
     * real continuation look like another interface's. */
    if (f->iface >= n->cfg.interfaces) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
    rx_meta_t m;
    m.id = f->id;
    m.source = (uint8_t)(m.id & 0x7FU);
    m.destination = 0;
    m.iface = f->iface;
    bool foreign = false;            /* a service transfer for another node, seen promiscuously */
    if ((m.id & 0x80U) != 0U) {
        m.destination = (uint8_t)((m.id >> 8) & 0x7FU);
        if ((n->node_id == 0U) || (m.destination != n->node_id)) {
            const bool dyn = DYN(&n->cfg);
            if ((!n->cfg.promiscuous) || (!dyn)) {
                return DC_RX_WRONG_ADDRESS;
            }
            /* Node 0 is no service endpoint: no call produced a frame addressed to it. */
            if (m.destination == 0U) {
                return rx_error(n, DC_RX_BAD_FRAME);
            }
            foreign = true;
        }
        if (m.source == 0U) {
            return rx_error(n, DC_RX_BAD_FRAME);
        }
        m.transfer = ((m.id & 0x8000U) != 0U) ? DC_TRANSFER_REQUEST : DC_TRANSFER_RESPONSE;
        m.dtid = (uint16_t)((m.id >> 16) & 0xFFU);
    } else {
        m.transfer = DC_TRANSFER_MESSAGE;
        m.dtid = (uint16_t)((m.id >> 8) & ((m.source != 0U) ? 0xFFFFU : 0x3U));
    }
    const uint8_t tail = f->data[f->len - 1U];
    m.tid = tail & 0x1FU;
    const bool sot = (tail & 0x80U) != 0U;
    const bool eot = (tail & 0x40U) != 0U;
    const uint8_t toggle = (uint8_t)((tail >> 5) & 1U);
    m.fd = (f->flags & DC_FRAME_FLAG_FD) != 0U;
    /* A build without a frame format has codecs fixed to the other one's TAO rule: a frame in the
     * missing format would be decoded (and answered) with the wrong one. */
#if !DC_FRAME_FD
    if (m.fd) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
#endif
#if !DC_FRAME_CLASSIC
    if (!m.fd) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
#endif

    /* Subscription, or the accept hook. */
    dc_pool_t* p = NULL;
    dc_handler_t h = NULL;
    void* user = NULL;
    uint16_t seed = 0;
    for (uint16_t i = 0; i < (foreign ? 0U : n->cfg.subscription_count); i++) {
        const dc_subscription_t* sub = &n->cfg.subscriptions[i];
        if ((sub->transfer == m.transfer) && (sub->data_type_id == m.dtid)) {
            p = &n->pools[i];
            h = sub->handler;
            user = sub->user;
            seed = sub->crc_seed;
            break;
        }
    }
    /* Services carry the destination too (their IDs are 8 bits), so promiscuous sessions for
     * different servers stay apart. */
    const uint32_t key = ((uint32_t)m.transfer << 24) | ((uint32_t)m.destination << 16) | ((uint32_t)m.dtid << 8) |
                         m.source;
    const bool dynamic = p == NULL;
    dc_session_t* s = NULL;
    if (dynamic) {
        if (!DYN(&n->cfg)) {
            return DC_RX_NOT_WANTED;
        }
        h = n->cfg.accept_handler;
        user = n->cfg.accept_user;
        if ((!sot) && (m.source != 0U)) {
            s = dynamic_session(n, key, now, false);
            if (s == NULL) {
                return DC_RX_NOT_WANTED;
            }
            seed = s->seed;
        } else if (!n->cfg.accept(n, m.transfer, m.dtid, m.source, &seed)) {
            return DC_RX_NOT_WANTED;
        } else {
            /* accepted by dynamic hook */
        }
    }

    if (m.source == 0U) {     /* anonymous: single frame only, no state (4.1) */
        if ((!sot) || (!eot) || (toggle != 0U)) {
            return rx_error(n, DC_RX_BAD_FRAME);
        }
        return deliver(n, &m, f->data, (uint16_t)(f->len - 1U), m.fd, false, now, h, user);
    }

    if (s == NULL) {
        s = dynamic ? dynamic_session(n, key, now, sot) : static_session(p, key, now, sot);
        if ((s == NULL) && (!dynamic) && sot && (m.transfer == DC_TRANSFER_RESPONSE) && pending_wants(n, &m)) {
            s = finished_session(p, key);
        }
        if (s == NULL) {
            if (!sot) {
                return DC_RX_MISSED_START;
            }
            n->stats.rx_no_memory++;
            return DC_RX_NO_MEMORY;
        }
    }
    s->seed = seed;

    /* 4.1 state machine. */
    if (((s->state & ST_INIT) != 0U) && (now < s->ts_us)) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
    const bool not_init = (s->state & ST_INIT) == 0U;
    const uint64_t since = now - s->ts_us;
    const bool timed_out = since > DC_TID_TIMEOUT_US;
    const bool same_iface = m.iface == s->iface;
    const bool non_wrapped = tid_distance(s->tid, m.tid) < 16U;
    const bool not_previous = tid_distance(m.tid, s->tid) > 1U;
    const bool switch_allowed = since > s->interval_us;
    /* Chapter 4.1's rule, as written: on the same interface any start frame but a repeat of the
     * previous transfer ID restarts the session, so a sender that restarts its counter is followed
     * at once.  CAN keeps one interface's frames in order; a link that reorders them (UDP
     * multicast) can therefore have a late, older transfer delivered. */
    if (not_init || timed_out || (same_iface && sot && not_previous) || (switch_allowed && sot && non_wrapped)) {
        end_reassembly(n, dynamic, s);
        s->state = (uint8_t)(ST_INIT | (s->state & ST_PREV));
        s->iface = m.iface;
        s->tid = m.tid;
        s->toggle = 0;
        s->length = 0;
        if (!sot) {
            s->tid = (uint8_t)((m.tid + 1U) & 31U);
            return rx_error(n, DC_RX_MISSED_START);
        }
    }
    if (m.iface != s->iface) {
        return DC_RX_OTHER_IFACE;
    }
    if (sot && (!eot) && (f->len < 3U)) {
        return rx_error(n, DC_RX_BAD_FRAME);
    }
    /* Every frame carries the expected toggle (4.1), so a delayed copy of a start frame cannot
     * reset a transfer in progress; a start frame also has toggle 0.  A start frame that does
     * line up restarts the transfer from scratch (below). */
    if ((toggle != s->toggle) || (sot && (toggle != 0U))) {
        return rx_error(n, DC_RX_WRONG_TOGGLE);
    }
    if (m.tid != s->tid) {
        return rx_error(n, DC_RX_UNEXPECTED_TID);
    }
    if ((!sot) && ((s->state & ST_ACTIVE) == 0U)) {
        return rx_error(n, DC_RX_MISSED_START);
    }

    if (sot) {
        s->ts_us = now;
    }
    if (sot && eot) {
        update_timings(s);
        next_transfer(n, dynamic, s);
        return deliver(n, &m, f->data, (uint16_t)(f->len - 1U), m.fd, false, now, h, user);
    }
    const uint8_t* chunk = sot ? &f->data[2] : f->data;
    const uint16_t len = (uint16_t)(f->len - (sot ? 3U : 1U));
    if (sot) {
        end_reassembly(n, dynamic, s);      /* a restart drops everything received so far */
        s->expected_crc = (uint16_t)(f->data[0] | ((uint16_t)f->data[1] << 8U));
        s->crc = seed;
        s->length = 0;
        s->toggle = 0;
        s->state |= ST_ACTIVE;
    }
    const int r = append(n, dynamic ? NULL : p, s, chunk, len);
    if (r != DC_OK) {
        if (r == DC_RX_NO_MEMORY) {
            n->stats.rx_no_memory++;
        } else {
            n->stats.rx_too_long++;
        }
        next_transfer(n, dynamic, s);
        return (r == DC_RX_NO_MEMORY) ? r : rx_error(n, r);
    }
    s->crc = dc_crc16(s->crc, chunk, len);
    s->toggle ^= 1U;
#if DC_FRAME_FD
    s->state |= m.fd ? ST_FD : ST_CLASSIC;
#endif
    if (!eot) {
        return DC_RX_ACCEPTED;
    }

    update_timings(s);
    const bool crc_ok = s->crc == s->expected_crc;
#if DC_FRAME_FD
    const bool canfd = (s->state & ST_FD) != 0U;
    const bool mixed = canfd && ((s->state & ST_CLASSIC) != 0U);
#else
    const bool canfd = false;
    const bool mixed = false;
#endif
    const uint16_t length = s->length;
    const uint64_t ts = s->ts_us;
    const uint8_t* payload = NULL;
    if (crc_ok) {
        if (dynamic) {
            payload = gather(n, s);
        } else {
            const ptrdiff_t slot = s - p->sessions;
            const size_t off = (size_t)slot * p->buffer_size;
            payload = &p->buffers[off];
        }
    }
    /* A dynamic transfer's blocks go back to the pool before the callback, which may send. */
    next_transfer(n, dynamic, s);
    if (!crc_ok) {
        return rx_error(n, DC_RX_BAD_CRC);
    }
    return deliver(n, &m, payload, length, canfd, mixed, ts, h, user);
}

/* ---- Transmission ---------------------------------------------------------------------- */


static void tx_changed(dc_node_t* n) { n->tx_seq++; }

/* Where a frame with this ID goes: after every queued frame with an ID no greater. */
static uint16_t* tx_insert_point(dc_node_t* n, uint32_t id)
{
    uint16_t* link = &n->tx_head;
    while ((*link != NONE) && (tx_entry(n, *link)->frame.id <= id)) {
        link = &tx_entry(n, *link)->next;
    }
    return link;
}

static void tx_release(dc_node_t* n, uint16_t* link)
{
    const uint16_t e = *link;
    *link = tx_entry(n, e)->next;
    block_free(n, e);
    n->tx_used--;
    tx_changed(n);
}

/* The node's choice when the build has both formats, else the build's only one (its codecs encode
 * for that one whatever `fd` says). */
/* @implements REQ-XPORT-HLR-001, REQ-XPORT-LLR-002 */
bool dc_node_sends_fd(const dc_node_t* n)
{
#if DC_FRAME_CLASSIC && DC_FRAME_FD
    return n->cfg.fd;
#elif DC_FRAME_FD
    (void)n;
    return true;
#else
    (void)n;
    return false;
#endif
}

/* @implements REQ-XPORT-HLR-002, REQ-XPORT-LLR-003, REQ-XPORT-LLR-004 */
int32_t dc_send(dc_node_t* n, const dc_tx_t* x, uint64_t now)
{
    if ((n == NULL) || (x == NULL) || ((x->payload == NULL) && (x->length != 0U)) || (x->priority > 31U)) {
        return DC_ERR_ARGUMENT;
    }
    if (x->transfer > DC_TRANSFER_MESSAGE) {
        return DC_ERR_ARGUMENT;      /* not message, request or response */
    }
    /* A frame format the build leaves out: its codecs encoded the payload for the other one (TAO
     * on classic CAN only), so frames in the requested format would be misread. */
#if !DC_FRAME_FD
    if (x->fd) {
        return DC_ERR_ARGUMENT;
    }
#endif
#if !DC_FRAME_CLASSIC
    if (!x->fd) {
        return DC_ERR_ARGUMENT;
    }
#endif
#if DC_FRAME_FD
    const bool fd = x->fd;
    const uint8_t cap = (uint8_t)((fd ? 64U : 8U) - 1U);
    uint8_t flags = fd ? DC_FRAME_FLAG_FD : 0U;
#else
    const uint8_t cap = 7U;
    uint8_t flags = 0U;
#endif
    uint32_t id = ((uint32_t)x->priority << 24) | n->node_id;
    if (x->transfer == DC_TRANSFER_MESSAGE) {
        if (n->node_id != 0U) {
            id |= (uint32_t)x->data_type_id << 8;
        } else {      /* anonymous: single frame, discriminator from the payload CRC (4.1) */
            if (x->length > cap) {
                return DC_ERR_ANONYMOUS;
            }
            if (x->data_type_id > 3U) {
                return DC_ERR_ARGUMENT;   /* the ID carries only 2 type bits */
            }
            id |= ((uint32_t)(dc_crc16(0xFFFFU, x->payload, x->length) & 0x3FFFU) << 10) |
                  ((uint32_t)(x->data_type_id & 3U) << 8);
            flags |= DC_FRAME_FLAG_ANONYMOUS;
        }
    } else {
        if (n->node_id == 0U) {
            return DC_ERR_ANONYMOUS;
        }
        if ((x->data_type_id > 255U) || (x->destination == 0U) || (x->destination > 127U)) {
            return DC_ERR_ARGUMENT;
        }
        id |= ((uint32_t)x->data_type_id << 16) | ((x->transfer == DC_TRANSFER_REQUEST) ? 0x8000U : 0U) |
              ((uint32_t)x->destination << 8) | 0x80U;
    }
    const uint8_t all = (uint8_t)((1U << n->cfg.interfaces) - 1U);
    const uint8_t mask = (x->iface_mask != 0U) ? (uint8_t)(x->iface_mask & all) : all;
    if (mask == 0U) {
        return DC_ERR_ARGUMENT;      /* names only interfaces the node does not have */
    }
    /* The default deadline is relative to now, time zero included (a deadline of 0 never expires);
     * a caller with no clock passes now = 0 throughout, and frames expire only when peeked with a
     * time past their deadline. */
    const uint64_t deadline = (x->deadline_us != 0U)
                                  ? x->deadline_us
                                  : ((now <= (UINT64_MAX - DC_TX_TIMEOUT_US)) ? (now + DC_TX_TIMEOUT_US) : UINT64_MAX);
    const uint8_t tid = x->transfer_id & 0x1FU;

    /* The frames carry a stream: CRC (multi-frame only), payload, last-frame CAN FD padding. */
    const bool multi = x->length > cap;
    const uint32_t stream = (uint32_t)x->length + (multi ? 2U : 0U);
    uint32_t last = stream;
    uint32_t frames = 1;
    while (last > cap) {          /* no division: Cortex-M0 */
        last -= cap;
        frames++;
    }
#if DC_FRAME_FD
    const uint32_t pad = fd ? (((uint32_t)fd_round((uint8_t)(last + 1U)) - 1U) - last) : 0U;
#endif
    if (frames > n->free_count) {
        n->stats.tx_full++;
        return DC_ERR_FULL;
    }
    uint16_t crc = 0;
    if (multi) {
        crc = dc_crc16(x->crc_seed, x->payload, x->length);
#if DC_FRAME_FD
        for (uint32_t k = 0; k < pad; k++) {
            const uint8_t zero = 0;
            crc = dc_crc16(crc, &zero, 1);
        }
#endif
    }
    /* One walk finds the place; the transfer's frames then follow each other in order. */
    uint16_t* link = tx_insert_point(n, id);
    const uint8_t* const src = x->payload;
    uint32_t src_off = 0U;
    uint32_t left = x->length;                   /* payload bytes still to place */
    uint8_t toggle = 0;
    for (uint32_t k = 0; k < frames; k++) {
        const uint16_t e = block_alloc(n);
        dc_tx_entry_t* te = tx_entry(n, e);
        dc_frame_t* f = &te->frame;
        uint8_t at = 0;
        if (multi && (k == 0U)) {                /* the CRC leads the first frame */
            f->data[0] = (uint8_t)crc;
            f->data[1] = (uint8_t)(crc >> 8);
            at = 2;
        }
        const uint8_t room8 = (uint8_t)(cap - at);
        const uint32_t room = room8;
        const uint32_t take = (left < room) ? left : room;
        if (take != 0U) {                        /* an empty transfer may pass payload == NULL */
            dc_copy(&f->data[at], &src[src_off], take);
            src_off += take;
            left -= take;
            at = (uint8_t)(at + take);
        }
#if DC_FRAME_FD
        if (((k + 1U) == frames) && fd) {        /* CAN FD: pad the last frame to a valid length */
            const uint8_t padded = (uint8_t)(fd_round((uint8_t)(at + 1U)) - 1U);
            const uint8_t pad_len = (uint8_t)(padded - at);
            dc_zero(&f->data[at], pad_len);
            at = padded;
        }
#endif
        f->data[at] = (uint8_t)(((k == 0U) ? 0x80U : 0U) | (((k + 1U) == frames) ? 0x40U : 0U) |
                                ((uint32_t)toggle << 5) | tid);
        f->len = (uint8_t)(at + 1U);
        f->id = id;
        f->iface = mask;
        f->flags = flags;
        f->deadline_us = deadline;
        te->next = *link;
        *link = e;
        link = &te->next;
        n->tx_used++;
        toggle ^= 1U;
    }
    n->stats.tx_frames += frames;
    tx_changed(n);
    return (int32_t)frames;
}

static uint16_t* tx_find(dc_node_t* n, uint8_t iface, uint64_t now)
{
    uint16_t* link = &n->tx_head;
    while (*link != NONE) {
        dc_tx_entry_t* e = tx_entry(n, *link);
        if ((now != 0U) && (now > e->frame.deadline_us)) {
            n->stats.tx_expired++;
            tx_release(n, link);
            continue;
        }
        if ((iface == DC_IFACE_ALL) || ((iface < 8U) && ((e->frame.iface & (1U << iface)) != 0U))) {
            return link;
        }
        link = &e->next;
    }
    return NULL;
}

/* @implements REQ-XPORT-HLR-002, REQ-XPORT-LLR-005 */
const dc_frame_t* dc_tx_peek(dc_node_t* n, uint8_t iface, uint64_t now)
{
    uint16_t* link = tx_find(n, iface, now);
    return (link != NULL) ? &tx_entry(n, *link)->frame : NULL;
}

void dc_tx_pop(dc_node_t* n, uint8_t iface)
{
    uint16_t* link = tx_find(n, iface, 0);
    if (link == NULL) {
        return;
    }
    dc_frame_t* f = &tx_entry(n, *link)->frame;
    if (iface != DC_IFACE_ALL) {
        f->iface &= (uint8_t)~(1U << iface);
    }
    if ((iface == DC_IFACE_ALL) || (f->iface == 0U)) {
        tx_release(n, link);
    }
}

/* ---- Transfer IDs, publish, request, respond ------------------------------------------- */

/* The descriptor for `key`, installed (or refreshed) at `now`; *undo keeps the slot as it was,
 * for the caller to put back if the send then fails: a transfer that never left must neither
 * take a slot from another stream nor make a new one look busy. */
static dc_tid_slot_t* next_tid(dc_node_t* n, uint32_t key, uint64_t now, dc_tid_slot_t* undo)
{
    dc_tid_slot_t* pick = NULL;
    for (uint8_t i = 0; i < n->cfg.tid_slots; i++) {
        dc_tid_slot_t* s = &n->tids[i];
        if (s->key == key) {
            *undo = *s;
            s->used_us = now;
            return s;
        }
        /* Prefer a free slot, then the least recently used one. */
        if ((pick == NULL) || ((pick->key != 0U) && ((s->key == 0U) || (s->used_us < pick->used_us)))) {
            pick = s;
        }
    }
    if (pick == NULL) {
        return NULL;
    }
    /* Evicting a descriptor restarts its transfer ID at 0, which receivers accept only once it
     * has been idle for the transfer ID timeout (4.1): a busier one is never evicted, and the
     * caller gets DC_ERR_FULL (size tid_slots for the streams the node sends). */
    if ((pick->key != 0U) && ((now < pick->used_us) || ((now - pick->used_us) < DC_TID_TIMEOUT_US))) {
        return NULL;
    }
    *undo = *pick;
    pick->key = key;
    pick->tid = 0;
    pick->used_us = now;
    return pick;
}

/* @implements REQ-XPORT-HLR-002, REQ-XPORT-LLR-006 */
int32_t dc_publish(dc_node_t* n, uint16_t dtid, uint16_t seed, uint8_t priority, const uint8_t* payload,
                   uint16_t length, uint64_t now)
{
    dc_tid_slot_t undo;
    dc_tid_slot_t* slot = next_tid(n, ((uint32_t)DC_TRANSFER_MESSAGE << 24) | ((uint32_t)dtid << 8) | 0x80U, now,
                                   &undo);
    if (slot == NULL) {
        return DC_ERR_FULL;
    }
    dc_tx_t x;
    dc_zero(&x, sizeof x);
    x.transfer = DC_TRANSFER_MESSAGE;
    x.data_type_id = dtid;
    x.crc_seed = seed;
    x.priority = priority;
    x.transfer_id = slot->tid;
    x.fd = dc_node_sends_fd(n);
    x.payload = payload;
    x.length = length;
    const int32_t r = dc_send(n, &x, now);
    if (r > 0) {
        slot->tid = (uint8_t)((slot->tid + 1U) & 31U);
    } else {
        *slot = undo;
    }
    return r;
}

/* @implements REQ-XPORT-HLR-004, REQ-XPORT-LLR-011, REQ-XPORT-LLR-012 */
int32_t dc_request(dc_node_t* n, uint8_t server, uint16_t dtid, uint16_t seed, uint8_t priority,
                   const uint8_t* payload, uint16_t length, uint64_t now, dc_handler_t handler, void* user)
{
    dc_pending_t* q = NULL;
    for (uint8_t i = 0; (i < n->cfg.pending_requests) && (q == NULL); i++) {
        if (n->pending[i].used == 0U) {
            q = &n->pending[i];
        }
    }
    if (q == NULL) {
        return DC_ERR_FULL;
    }
    dc_tid_slot_t undo;
    dc_tid_slot_t* slot = next_tid(n, ((uint32_t)DC_TRANSFER_REQUEST << 24) | ((uint32_t)dtid << 8) | server, now,
                                   &undo);
    if (slot == NULL) {
        return DC_ERR_FULL;
    }
    /* 32 transfer IDs per (service, server): once they wrap, a request still waiting on this ID
     * would share its response with the new one, so the new one is refused until it completes. */
    for (uint8_t i = 0; i < n->cfg.pending_requests; i++) {
        const dc_pending_t* p = &n->pending[i];
        if ((p->used != 0U) && (p->server == server) && (p->data_type_id == dtid) && (p->transfer_id == slot->tid)) {
            *slot = undo;
            return DC_ERR_FULL;
        }
    }
    dc_tx_t x;
    dc_zero(&x, sizeof x);
    x.transfer = DC_TRANSFER_REQUEST;
    x.data_type_id = dtid;
    x.crc_seed = seed;
    x.destination = server;
    x.priority = priority;
    x.transfer_id = slot->tid;
    x.fd = dc_node_sends_fd(n);
    x.payload = payload;
    x.length = length;
    const int32_t r = dc_send(n, &x, now);
    if (r < 0) {
        *slot = undo;
        return r;
    }
    q->used = 1;
    q->server = server;
    q->data_type_id = dtid;
    q->transfer_id = slot->tid;
    q->priority = priority;
    q->handler = handler;
    q->user = user;
    q->deadline_us = now + DC_REQUEST_TIMEOUT_US;
    const int32_t sent = slot->tid;
    slot->tid = (uint8_t)((slot->tid + 1U) & 31U);
    return sent;
}

/* @implements REQ-XPORT-HLR-004, REQ-XPORT-LLR-013 */
int32_t dc_respond(dc_node_t* n, const dc_transfer_t* req, uint16_t seed, const uint8_t* payload, uint16_t length,
                   uint64_t now)
{
    if ((req == NULL) || (req->transfer != DC_TRANSFER_REQUEST)) {
        return DC_ERR_ARGUMENT;
    }
    dc_tx_t x;
    dc_zero(&x, sizeof x);
    x.transfer = DC_TRANSFER_RESPONSE;
    x.data_type_id = req->data_type_id;
    x.crc_seed = seed;
    x.destination = req->source;
    x.priority = req->priority;
    x.transfer_id = req->transfer_id;
    x.fd = req->canfd;
    x.payload = payload;
    x.length = length;
    return dc_send(n, &x, now);
}

void dc_node_tick(dc_node_t* n, uint64_t now)
{
    for (uint8_t i = 0; i < n->cfg.pending_requests; i++) {
        dc_pending_t* q = &n->pending[i];
        if ((q->used != 0U) && (now > q->deadline_us)) {
            q->used = 0;
            n->stats.request_timeouts++;
            dc_transfer_t t;
            dc_zero(&t, sizeof t);
            t.transfer = DC_TRANSFER_RESPONSE;
            t.data_type_id = q->data_type_id;
            t.source = q->server;
            t.destination = n->node_id;
            t.transfer_id = q->transfer_id;
            t.priority = q->priority;
            t.timed_out = true;
            t.timestamp_us = now;
            if (q->handler != NULL) {
                q->handler(n, &t, q->user);
            }
        }
    }
    /* Dynamic sessions idle past the transfer ID timeout give their blocks back. */
#if DC_FEATURE_DYNAMIC
    if (n->buckets != NULL) {
        (void)reap_dynamic(n, now, false);
    }
#endif
    (void)tx_find(n, 0xFEU, now);     /* matches no interface: only drops expired frames */
}

#endif /* !DC_PROFILE_BOOTLOADER */
