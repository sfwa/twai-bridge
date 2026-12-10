#include "dronecan_node.hpp"

#include <cstring>

namespace twai_bridge {

namespace {

constexpr uint32_t kAutobaudRates[4] = {1000000U, 500000U, 250000U, 125000U};
constexpr uint64_t kAutobaudDwellUs = 250000ULL;
constexpr uint64_t kNodeStatusPeriodUs = 1000000ULL;
constexpr uint64_t kAllocStageTimeoutUs = 500000ULL;
constexpr uint64_t kAllocMinReqIntervalUs = 600000ULL;
constexpr uint64_t kAllocMaxReqIntervalUs = 1000000ULL;
constexpr uint64_t kAllocFollowupDelayUs = 100000ULL;
constexpr const char kNodeName[] = "org.sfwa.twai_bridge";

inline void store_le16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
}

inline void store_le32(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFU);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFU);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFFU);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFFU);
}

}  // namespace

void DroneCanBridgeNode::on_get_node_info_trampoline(dc_node_t*,
                                                     const dc_transfer_t* xfer,
                                                     void* user) {
  auto* self = static_cast<DroneCanBridgeNode*>(user);
  if (self != nullptr && xfer != nullptr) {
    self->handle_get_node_info(xfer, xfer->timestamp_us);
  }
}

void DroneCanBridgeNode::on_allocation_trampoline(dc_node_t*,
                                                  const dc_transfer_t* xfer,
                                                  void* user) {
  auto* self = static_cast<DroneCanBridgeNode*>(user);
  if (self != nullptr && xfer != nullptr) {
    self->handle_allocation(xfer, xfer->timestamp_us);
  }
}

bool DroneCanBridgeNode::init(mucore::hal::CanBus& can,
                              const uint8_t chip_mac[6],
                              const BridgeConfig& cfg, uint64_t now_us) {
  can_ = &can;
  cfg_ = cfg;
  cfg_.clamp();
  boot_us_ = now_us;
  last_status_us_ = now_us;
  alloc_count_ = 0U;
  srv_stage_len_ = 0U;
  cli_uid_offset_ = 0U;

  // Build deterministic 16-byte DroneCAN hardware unique_id from ASCII prefix +
  // 48-bit factory ESP32-C3 eFuse MAC.
  static constexpr uint8_t kUidPrefix[10] = {
      'S', 'F', 'W', 'A', 'T', 'W', 'A', 'I', 0x00U, 0xC3U};
  std::memcpy(uid16_, kUidPrefix, 10U);
  if (chip_mac != nullptr) {
    std::memcpy(uid16_ + 10U, chip_mac, 6U);
    cli_rng_ ^= (static_cast<uint32_t>(chip_mac[3]) << 16) |
                (static_cast<uint32_t>(chip_mac[4]) << 8) | chip_mac[5];
  }

  subs_[0] = dc_subscription_t{
      DC_TRANSFER_REQUEST, kDtidGetNodeInfo, kSeedGetNodeInfo, 8U, 2U,
      on_get_node_info_trampoline, this,
  };
  subs_[1] = dc_subscription_t{
      DC_TRANSFER_MESSAGE, kDtidAllocation, kSeedAllocation, 20U, 4U,
      on_allocation_trampoline, this,
  };

  dc_node_config_t dcfg{};
  dcfg.subscriptions = subs_;
  dcfg.subscription_count = 2U;
  dcfg.node_id = (cfg_.mode() == NodeMode::dynamic_client) ? 0U
                                                           : cfg_.static_node_id;
  dcfg.interfaces = 1U;
  dcfg.fd = false;
  dcfg.tx_capacity = 32U;
  dcfg.tid_slots = 8U;
  dcfg.pending_requests = 2U;

  if (dc_node_init(&node_, &dcfg, dc_arena_, sizeof(dc_arena_)) != DC_OK) {
    return false;
  }

  if (cfg_.mode() == NodeMode::allocator) {
    record_allocation(cfg_.static_node_id, uid16_);
  }

  cli_next_req_us_ = now_us + kAllocMinReqIntervalUs;
  open_can_for_config(now_us);
  return true;
}

void DroneCanBridgeNode::open_can_for_config(uint64_t now_us) {
  if (can_ == nullptr) return;
  if (cfg_.can_bitrate == 0U && cfg_.mode() != NodeMode::allocator) {
    autobaud_active_ = true;
    autobaud_idx_ = 0U;
    autobaud_good_frames_ = 0U;
    autobaud_step_us_ = now_us;
    active_bitrate_ = 0U;
    (void)can_->open(kAutobaudRates[0], mucore::hal::CanMode::listen_only);
    (void)can_->take_bus_error();
  } else {
    autobaud_active_ = false;
    active_bitrate_ = cfg_.can_bitrate != 0U ? cfg_.can_bitrate : 1000000U;
    (void)can_->open(active_bitrate_, mucore::hal::CanMode::normal);
  }
}

void DroneCanBridgeNode::apply_config(const BridgeConfig& cfg, bool reopen_can,
                                      uint64_t now_us) {
  cfg_ = cfg;
  cfg_.clamp();
  if (cfg_.mode() == NodeMode::dynamic_client) {
    dc_node_set_id(&node_, 0U);
    cli_uid_offset_ = 0U;
    cli_next_req_us_ = now_us + kAllocMinReqIntervalUs;
  } else {
    dc_node_set_id(&node_, cfg_.static_node_id);
    if (cfg_.mode() == NodeMode::allocator) {
      record_allocation(cfg_.static_node_id, uid16_);
    }
  }
  if (reopen_can) {
    open_can_for_config(now_us);
  }
}

void DroneCanBridgeNode::step_autobaud(uint64_t now_us) {
  if (!autobaud_active_ || can_ == nullptr) return;
  const bool bus_err = can_->take_bus_error();
  if (bus_err) {
    autobaud_good_frames_ = 0U;
  }
  if (autobaud_good_frames_ >= 2U && !bus_err) {
    const uint32_t locked = kAutobaudRates[autobaud_idx_];
    autobaud_active_ = false;
    active_bitrate_ = locked;
    (void)can_->open(locked, mucore::hal::CanMode::normal);
    return;
  }
  if ((now_us - autobaud_step_us_) >= kAutobaudDwellUs ||
      (bus_err && (now_us - autobaud_step_us_) >= 40000ULL)) {
    autobaud_idx_ = static_cast<uint8_t>((autobaud_idx_ + 1U) % 4U);
    autobaud_good_frames_ = 0U;
    autobaud_step_us_ = now_us;
    (void)can_->open(kAutobaudRates[autobaud_idx_],
                     mucore::hal::CanMode::listen_only);
    (void)can_->take_bus_error();
  }
}

void DroneCanBridgeNode::on_rx_frame(const mucore::hal::CanFrame& frame,
                                     uint64_t now_us) {
  if (autobaud_active_) {
    if (frame.extended && frame.len <= 8U) {
      autobaud_good_frames_++;
    }
  }
  if (!frame.extended || frame.remote || frame.len > 8U) return;

  dc_frame_t df{};
  df.id = frame.id & 0x1FFFFFFFU;
  df.len = frame.len;
  df.flags = 0U;
  df.iface = 0U;
  std::memcpy(df.data, frame.data, frame.len);
  (void)dc_rx_frame(&node_, &df, now_us);
}

void DroneCanBridgeNode::fill_node_status_bytes(uint8_t out[7],
                                                uint64_t now_us) const {
  const uint32_t uptime =
      static_cast<uint32_t>((now_us - boot_us_) / 1000000ULL);
  const uint8_t health =
      (can_ != nullptr && can_->error_warning()) ? 1U : 0U;
  const uint8_t mode = autobaud_active_ ? 1U /* INITIALIZATION */ : 0U;
  const uint8_t sub_mode = 0U;
  const uint16_t vssc = static_cast<uint16_t>(cfg_.node_mode);

  store_le32(out + 0U, uptime);
  out[4] = static_cast<uint8_t>(((health & 0x03U) << 6) |
                                ((mode & 0x07U) << 3) | (sub_mode & 0x07U));
  store_le16(out + 5U, vssc);
}

void DroneCanBridgeNode::send_node_status(uint64_t now_us) {
  if (node_.node_id == 0U || autobaud_active_) return;
  uint8_t payload[7]{};
  fill_node_status_bytes(payload, now_us);
  (void)dc_publish(&node_, kDtidNodeStatus, kSeedNodeStatus, 24U, payload,
                   sizeof(payload), now_us);
}

void DroneCanBridgeNode::handle_get_node_info(const dc_transfer_t* xfer,
                                              uint64_t now_us) {
  if (node_.node_id == 0U || autobaud_active_) return;
  uint8_t resp[96]{};
  fill_node_status_bytes(resp + 0U, now_us);
  // SoftwareVersion (15 B): major=0, minor=1, optional_flags=0, vcs=0, crc=0
  resp[7] = 0U;
  resp[8] = 1U;
  resp[9] = 0U;
  // HardwareVersion (19 B): major=1, minor=0, uid16, cert_len=0
  resp[22] = 1U;
  resp[23] = 0U;
  std::memcpy(resp + 24U, uid16_, 16U);
  resp[40] = 0U;  // certificate_of_authenticity length = 0
  // Name (TAO ASCII)
  const size_t name_len = sizeof(kNodeName) - 1U;
  std::memcpy(resp + 41U, kNodeName, name_len);
  const uint16_t total = static_cast<uint16_t>(41U + name_len);
  (void)dc_respond(&node_, xfer, kSeedGetNodeInfo, resp, total, now_us);
}

void DroneCanBridgeNode::record_allocation(uint8_t node_id,
                                           const uint8_t uid[16]) {
  if (node_id < 1U || node_id > 127U || uid == nullptr) return;
  for (size_t i = 0; i < alloc_count_; i++) {
    if (std::memcmp(allocs_[i].unique_id, uid, 16U) == 0) {
      allocs_[i].node_id = node_id;
      return;
    }
  }
  for (size_t i = 0; i < alloc_count_; i++) {
    if (allocs_[i].node_id == node_id) {
      std::memcpy(allocs_[i].unique_id, uid, 16U);
      return;
    }
  }
  if (alloc_count_ < kMaxAllocations) {
    allocs_[alloc_count_].node_id = node_id;
    std::memcpy(allocs_[alloc_count_].unique_id, uid, 16U);
    alloc_count_++;
  }
}

bool DroneCanBridgeNode::node_id_in_use(uint8_t nid) const {
  if (nid == node_.node_id) return true;
  for (size_t i = 0; i < alloc_count_; i++) {
    if (allocs_[i].node_id == nid) return true;
  }
  return false;
}

uint8_t DroneCanBridgeNode::find_or_assign_node_id(const uint8_t uid[16],
                                                   uint8_t preferred_id) {
  for (size_t i = 0; i < alloc_count_; i++) {
    if (std::memcmp(allocs_[i].unique_id, uid, 16U) == 0) {
      return allocs_[i].node_id;
    }
  }
  if (preferred_id >= cfg_.allocator_min_id &&
      preferred_id <= cfg_.allocator_max_id && !node_id_in_use(preferred_id)) {
    record_allocation(preferred_id, uid);
    return preferred_id;
  }
  // DroneCAN dynamic_node_id allocation searches downward from max (or upward
  // from preferred) within configured pool.
  for (int nid = static_cast<int>(cfg_.allocator_max_id);
       nid >= static_cast<int>(cfg_.allocator_min_id); nid--) {
    const auto cand = static_cast<uint8_t>(nid);
    if (!node_id_in_use(cand)) {
      record_allocation(cand, uid);
      return cand;
    }
  }
  return 0U;
}

void DroneCanBridgeNode::handle_allocator_server(const dc_transfer_t* xfer,
                                                 uint64_t now_us) {
  if (xfer->length < 2U || xfer->source != 0U) return;
  const uint8_t req_nid = static_cast<uint8_t>((xfer->payload[0] >> 1) & 0x7FU);
  const bool first_part = (xfer->payload[0] & 0x01U) != 0U;
  const uint8_t* chunk = xfer->payload + 1U;
  const size_t chunk_len = xfer->length - 1U;

  if (srv_stage_len_ > 0U && (now_us - srv_stage_ts_us_) > kAllocStageTimeoutUs) {
    srv_stage_len_ = 0U;
  }

  if (first_part) {
    // Stage 1: first 6 bytes of unique ID.
    const size_t take = chunk_len > 6U ? 6U : chunk_len;
    std::memcpy(srv_stage_uid_, chunk, take);
    srv_stage_len_ = static_cast<uint8_t>(take);
    srv_stage_ts_us_ = now_us;

    uint8_t resp[17]{};
    resp[0] = 0x00U;  // node_id = 0 (not complete yet), first_part = 0
    std::memcpy(resp + 1U, srv_stage_uid_, srv_stage_len_);
    (void)dc_publish(&node_, kDtidAllocation, kSeedAllocation, 28U, resp,
                     static_cast<uint16_t>(1U + srv_stage_len_), now_us);
    return;
  }

  if (srv_stage_len_ == 6U && chunk_len > 0U) {
    // Stage 2: next 6 bytes (total 12 bytes).
    const size_t take = chunk_len > 6U ? 6U : chunk_len;
    std::memcpy(srv_stage_uid_ + 6U, chunk, take);
    srv_stage_len_ = static_cast<uint8_t>(6U + take);
    srv_stage_ts_us_ = now_us;

    uint8_t resp[17]{};
    resp[0] = 0x00U;
    std::memcpy(resp + 1U, srv_stage_uid_, srv_stage_len_);
    (void)dc_publish(&node_, kDtidAllocation, kSeedAllocation, 28U, resp,
                     static_cast<uint16_t>(1U + srv_stage_len_), now_us);
    return;
  }

  if (srv_stage_len_ == 12U && chunk_len >= 4U) {
    // Stage 3: final 4 bytes -> full 16-byte UID -> grant node ID!
    std::memcpy(srv_stage_uid_ + 12U, chunk, 4U);
    srv_stage_len_ = 0U;

    const uint8_t granted = find_or_assign_node_id(srv_stage_uid_, req_nid);
    if (granted != 0U) {
      uint8_t resp[17]{};
      resp[0] = static_cast<uint8_t>((granted & 0x7FU) << 1);
      std::memcpy(resp + 1U, srv_stage_uid_, 16U);
      (void)dc_publish(&node_, kDtidAllocation, kSeedAllocation, 28U, resp,
                       sizeof(resp), now_us);
    }
  }
}

void DroneCanBridgeNode::handle_allocator_client(const dc_transfer_t* xfer,
                                                 uint64_t now_us) {
  if (node_.node_id != 0U || xfer->source == 0U || xfer->length < 2U) return;
  const uint8_t granted_nid =
      static_cast<uint8_t>((xfer->payload[0] >> 1) & 0x7FU);
  const uint8_t* uid = xfer->payload + 1U;
  const size_t uid_len = xfer->length - 1U;

  if (uid_len == 16U && granted_nid != 0U &&
      std::memcmp(uid, uid16_, 16U) == 0) {
    // Allocation granted!
    dc_node_set_id(&node_, granted_nid);
    cli_uid_offset_ = 0U;
    record_allocation(granted_nid, uid16_);
    return;
  }

  if ((uid_len == 6U || uid_len == 12U) &&
      std::memcmp(uid, uid16_, uid_len) == 0) {
    // Allocator acknowledged stage 1 (6 B) or stage 2 (12 B); schedule follow-up.
    cli_uid_offset_ = static_cast<uint8_t>(uid_len);
    cli_next_req_us_ = now_us + kAllocFollowupDelayUs;
    cli_followup_deadline_us_ = now_us + kAllocStageTimeoutUs;
  }
}

void DroneCanBridgeNode::handle_allocation(const dc_transfer_t* xfer,
                                           uint64_t now_us) {
  if (xfer->length == 17U && xfer->source != 0U) {
    const uint8_t granted = static_cast<uint8_t>((xfer->payload[0] >> 1) & 0x7FU);
    if (granted != 0U) {
      record_allocation(granted, xfer->payload + 1U);
    }
  }

  if (cfg_.mode() == NodeMode::allocator) {
    handle_allocator_server(xfer, now_us);
  } else if (cfg_.mode() == NodeMode::dynamic_client) {
    handle_allocator_client(xfer, now_us);
  }
}

void DroneCanBridgeNode::send_client_alloc_request(uint64_t now_us) {
  if (cfg_.mode() != NodeMode::dynamic_client || node_.node_id != 0U ||
      autobaud_active_) {
    return;
  }
  if (cli_uid_offset_ > 0U && now_us > cli_followup_deadline_us_) {
    cli_uid_offset_ = 0U;
  }
  if (now_us < cli_next_req_us_) return;

  uint8_t payload[7]{};
  const bool first = (cli_uid_offset_ == 0U);
  const size_t rem = 16U - cli_uid_offset_;
  const size_t take = rem > 6U ? 6U : rem;
  payload[0] = static_cast<uint8_t>(((cfg_.preferred_node_id & 0x7FU) << 1) |
                                    (first ? 0x01U : 0x00U));
  std::memcpy(payload + 1U, uid16_ + cli_uid_offset_, take);

  (void)dc_publish(&node_, kDtidAllocation, kSeedAllocation, 28U, payload,
                   static_cast<uint16_t>(1U + take), now_us);

  // Jitter next Stage-1 request interval in [600ms, 1000ms] per DroneCAN spec.
  cli_rng_ = cli_rng_ * 1664525U + 1013904223U;
  const uint64_t jitter =
      cli_rng_ % (kAllocMaxReqIntervalUs - kAllocMinReqIntervalUs);
  cli_next_req_us_ = now_us + kAllocMinReqIntervalUs + jitter;
  if (!first) {
    cli_uid_offset_ = 0U;
  }
}

void DroneCanBridgeNode::drain_tx_queue(uint64_t now_us, TxFrameHook tx_hook,
                                        void* hook_ctx) {
  if (can_ == nullptr || autobaud_active_) return;
  for (int i = 0; i < 8; i++) {
    const dc_frame_t* df = dc_tx_peek(&node_, 0U, now_us);
    if (df == nullptr) break;
    mucore::hal::CanFrame cf{};
    cf.id = df->id;
    cf.len = df->len > 8U ? 8U : df->len;
    cf.extended = true;
    cf.remote = false;
    cf.ts_us = now_us;
    if (cf.len > 0U) {
      std::memcpy(cf.data, df->data, cf.len);
    }
    if (!can_->send(cf, false)) {
      break;
    }
    dc_tx_pop(&node_, 0U);
    if (tx_hook != nullptr) {
      tx_hook(cf, hook_ctx);
    }
  }
}

void DroneCanBridgeNode::poll(uint64_t now_us, TxFrameHook tx_hook,
                              void* hook_ctx) {
  if (autobaud_active_) {
    step_autobaud(now_us);
    return;
  }

  dc_node_tick(&node_, now_us);

  if (cfg_.mode() == NodeMode::dynamic_client && node_.node_id == 0U) {
    send_client_alloc_request(now_us);
  } else if ((now_us - last_status_us_) >= kNodeStatusPeriodUs) {
    last_status_us_ = now_us;
    send_node_status(now_us);
  }

  drain_tx_queue(now_us, tx_hook, hook_ctx);
}

}  // namespace twai_bridge
