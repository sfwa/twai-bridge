#include "dronecan_node.hpp"

#include <cstring>

#include "version.hpp"

namespace twai_bridge {

namespace {

constexpr uint32_t kAutobaudRates[4] = {1000000U, 500000U, 250000U, 125000U};
constexpr uint64_t kAutobaudDwellUs = 250000ULL;
constexpr uint8_t kAutobaudMinFrames = 3U;
constexpr uint64_t kNodeStatusPeriodUs = 1000000ULL;
constexpr uint64_t kAllocStageTimeoutUs = 500000ULL;
constexpr uint64_t kAllocMinReqIntervalUs = 600000ULL;
constexpr uint64_t kAllocMaxReqIntervalUs = 1000000ULL;
constexpr uint64_t kAllocMaxFollowupDelayUs = 400000ULL;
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

void DroneCanBridgeNode::on_node_status_trampoline(dc_node_t*,
                                                   const dc_transfer_t* xfer,
                                                   void* user) {
  auto* self = static_cast<DroneCanBridgeNode*>(user);
  if (self != nullptr && xfer != nullptr) {
    self->handle_node_status(xfer, xfer->timestamp_us);
  }
}

void DroneCanBridgeNode::on_get_node_info_resp_trampoline(
    dc_node_t*, const dc_transfer_t* xfer, void* user) {
  auto* self = static_cast<DroneCanBridgeNode*>(user);
  if (self != nullptr && xfer != nullptr) {
    self->handle_get_node_info_resp(xfer);
  }
}

uint32_t DroneCanBridgeNode::next_rng() {
  cli_rng_ = cli_rng_ * 1664525U + 1013904223U;
  return cli_rng_;
}

void DroneCanBridgeNode::mark_node_occupied(uint8_t node_id) {
  if (node_id < 1U || node_id > 127U) return;
  if (node_id < 64U) {
    occupied_lo_ |= (1ULL << node_id);
  } else {
    occupied_hi_ |= (1ULL << (node_id - 64U));
  }
}

bool DroneCanBridgeNode::is_node_occupied(uint8_t node_id) const {
  if (node_id < 1U || node_id > 127U) return false;
  if (node_id < 64U) {
    return (occupied_lo_ & (1ULL << node_id)) != 0ULL;
  }
  return (occupied_hi_ & (1ULL << (node_id - 64U))) != 0ULL;
}

bool DroneCanBridgeNode::has_uid_for_node(uint8_t nid) const {
  for (size_t i = 0; i < alloc_count_; i++) {
    if (allocs_[i].node_id == nid) return true;
  }
  return false;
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
  occupied_lo_ = 0ULL;
  occupied_hi_ = 0ULL;
  queried_lo_ = 0ULL;
  queried_hi_ = 0ULL;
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
  subs_[2] = dc_subscription_t{
      DC_TRANSFER_MESSAGE, kDtidNodeStatus, kSeedNodeStatus, 8U, 8U,
      on_node_status_trampoline, this,
  };
  subs_[3] = dc_subscription_t{
      DC_TRANSFER_RESPONSE, kDtidGetNodeInfo, kSeedGetNodeInfo, 128U, 2U,
      on_get_node_info_resp_trampoline, this,
  };

  dc_node_config_t dcfg{};
  dcfg.subscriptions = subs_;
  dcfg.subscription_count = 4U;
  dcfg.node_id = (cfg_.mode() == NodeMode::dynamic_client) ? 0U
                                                           : cfg_.static_node_id;
  dcfg.interfaces = 1U;
  dcfg.fd = false;
  dcfg.tx_capacity = 32U;
  dcfg.tid_slots = 12U;
  dcfg.pending_requests = 4U;

  if (dc_node_init(&node_, &dcfg, dc_arena_, sizeof(dc_arena_)) != DC_OK) {
    return false;
  }

  if (cfg_.mode() == NodeMode::allocator) {
    (void)record_allocation(cfg_.static_node_id, uid16_);
  }
  if (node_.node_id != 0U) {
    mark_node_occupied(node_.node_id);
  }

  const uint64_t jitter =
      next_rng() % (kAllocMaxReqIntervalUs - kAllocMinReqIntervalUs);
  cli_next_req_us_ = now_us + kAllocMinReqIntervalUs + jitter;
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
    const uint64_t jitter =
        next_rng() % (kAllocMaxReqIntervalUs - kAllocMinReqIntervalUs);
    cli_next_req_us_ = now_us + kAllocMinReqIntervalUs + jitter;
  } else {
    dc_node_set_id(&node_, cfg_.static_node_id);
    mark_node_occupied(cfg_.static_node_id);
    if (cfg_.mode() == NodeMode::allocator) {
      (void)record_allocation(cfg_.static_node_id, uid16_);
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
  if (autobaud_good_frames_ >= kAutobaudMinFrames && !bus_err) {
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
                                     uint64_t now_us, bool from_bus) {
  if (autobaud_active_) {
    // Only count genuine physical CAN bus frames toward autobaud lock; never
    // allow injected WebSocket/Serial/UDP frames to lock autobaud!
    if (from_bus) {
      if (frame.extended && !frame.remote && frame.len <= 8U) {
        autobaud_good_frames_++;
      }
    } else {
      // Allow local GetNodeInfo queries addressed to our own node ID even while
      // autobaud is scanning so the bridge always resolves in Online Nodes.
      const bool is_local_gni =
          frame.extended && !frame.remote && ((frame.id & 0x80U) != 0U) &&
          ((frame.id & 0x8000U) != 0U) &&
          (((frame.id >> 16) & 0xFFU) == kDtidGetNodeInfo) &&
          node_.node_id != 0U &&
          (((frame.id >> 8) & 0x7FU) == node_.node_id);
      if (!is_local_gni) return;
    }
  }
  if (!frame.extended || frame.remote || frame.len > 8U) return;

  // Track every non-anonymous sender on the bus as occupied (even before a
  // full NodeStatus transfer arrives, e.g. for static nodes).
  const uint8_t src_nid = static_cast<uint8_t>(frame.id & 0x7FU);
  if (from_bus && src_nid != 0U) {
    mark_node_occupied(src_nid);
  }

  dc_frame_t df{};
  df.id = frame.id & 0x1FFFFFFFU;
  df.len = frame.len;
  df.flags = 0U;
  df.iface = 0U;
  std::memcpy(df.data, frame.data, frame.len);
  rx_from_bus_ = from_bus;
  (void)dc_rx_frame(&node_, &df, now_us);
  rx_from_bus_ = true;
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

void DroneCanBridgeNode::handle_node_status(const dc_transfer_t* xfer,
                                            uint64_t now_us) {
  if (xfer->source < 1U || xfer->source > 127U) return;
  mark_node_occupied(xfer->source);

  // In allocator mode, query GetNodeInfo once per newly discovered node so its
  // hardware unique_id is populated in the allocation table.
  if (cfg_.mode() != NodeMode::allocator || node_.node_id == 0U ||
      autobaud_active_ || xfer->source == node_.node_id ||
      has_uid_for_node(xfer->source)) {
    return;
  }
  const uint8_t nid = xfer->source;
  const bool already_queried = (nid < 64U)
                                   ? ((queried_lo_ & (1ULL << nid)) != 0ULL)
                                   : ((queried_hi_ & (1ULL << (nid - 64U))) != 0ULL);
  if (already_queried) return;
  if (nid < 64U) {
    queried_lo_ |= (1ULL << nid);
  } else {
    queried_hi_ |= (1ULL << (nid - 64U));
  }
  (void)dc_request(&node_, nid, kDtidGetNodeInfo, kSeedGetNodeInfo, 24U,
                   nullptr, 0U, now_us, on_get_node_info_resp_trampoline,
                   this);
}

void DroneCanBridgeNode::handle_get_node_info_resp(const dc_transfer_t* xfer) {
  if (xfer->source < 1U || xfer->source > 127U) return;
  mark_node_occupied(xfer->source);
  // GetNodeInfo response layout: NodeStatus(7) + SoftwareVersion(15) +
  // HardwareVersion.major/minor(2) + unique_id[16] at bytes 24..39.
  if (xfer->length >= 40U) {
    const uint8_t* uid = xfer->payload + 24U;
    bool non_zero = false;
    for (size_t i = 0; i < 16U; i++) {
      if (uid[i] != 0U) {
        non_zero = true;
        break;
      }
    }
    if (non_zero) {
      (void)record_allocation(xfer->source, uid);
    }
  }
}

void DroneCanBridgeNode::handle_get_node_info(const dc_transfer_t* xfer,
                                              uint64_t now_us) {
  if (node_.node_id == 0U) return;
  if (autobaud_active_ && rx_from_bus_) return;
  uint8_t resp[96]{};
  fill_node_status_bytes(resp + 0U, now_us);
  // SoftwareVersion (15 B): major, minor, optional_flags=0, vcs=0, crc=0
  resp[7] = static_cast<uint8_t>(TWAI_BRIDGE_VERSION_MAJOR);
  resp[8] = static_cast<uint8_t>(TWAI_BRIDGE_VERSION_MINOR);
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

bool DroneCanBridgeNode::record_allocation(uint8_t node_id,
                                           const uint8_t uid[16]) {
  if (node_id < 1U || node_id > 127U || uid == nullptr) return false;
  mark_node_occupied(node_id);
  for (size_t i = 0; i < alloc_count_; i++) {
    if (std::memcmp(allocs_[i].unique_id, uid, 16U) == 0) {
      allocs_[i].node_id = node_id;
      return true;
    }
  }
  for (size_t i = 0; i < alloc_count_; i++) {
    if (allocs_[i].node_id == node_id) {
      std::memcpy(allocs_[i].unique_id, uid, 16U);
      return true;
    }
  }
  if (alloc_count_ < kMaxAllocations) {
    allocs_[alloc_count_].node_id = node_id;
    std::memcpy(allocs_[alloc_count_].unique_id, uid, 16U);
    alloc_count_++;
    return true;
  }
  return false;
}

bool DroneCanBridgeNode::node_id_in_use(uint8_t nid) const {
  if (nid < 1U || nid > 127U) return true;
  if (nid == node_.node_id) return true;
  if (is_node_occupied(nid)) return true;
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
  // Refuse to issue unrecorded grants once the allocation table is full
  // (prevents duplicate node ID grants).
  if (alloc_count_ >= kMaxAllocations) {
    return 0U;
  }
  const int lo = static_cast<int>(cfg_.allocator_min_id);
  const int hi = static_cast<int>(cfg_.allocator_max_id);
  if (preferred_id >= cfg_.allocator_min_id &&
      preferred_id <= cfg_.allocator_max_id && !node_id_in_use(preferred_id)) {
    if (record_allocation(preferred_id, uid)) return preferred_id;
    return 0U;
  }
  // DroneCAN dynamic node ID allocation search order:
  //   - If a non-zero preferred_id was requested, search upward from preferred
  //     to max, then downward from preferred-1 to min.
  //   - If preferred_id == 0 (any), search downward from max to min.
  if (preferred_id > 0U) {
    const int start_up =
        (static_cast<int>(preferred_id) > lo) ? static_cast<int>(preferred_id) : lo;
    for (int nid = start_up; nid <= hi; nid++) {
      const auto cand = static_cast<uint8_t>(nid);
      if (!node_id_in_use(cand)) {
        return record_allocation(cand, uid) ? cand : 0U;
      }
    }
    const int start_dn =
        (static_cast<int>(preferred_id) - 1 < hi) ? (static_cast<int>(preferred_id) - 1) : hi;
    for (int nid = start_dn; nid >= lo; nid--) {
      const auto cand = static_cast<uint8_t>(nid);
      if (!node_id_in_use(cand)) {
        return record_allocation(cand, uid) ? cand : 0U;
      }
    }
    return 0U;
  }
  for (int nid = hi; nid >= lo; nid--) {
    const auto cand = static_cast<uint8_t>(nid);
    if (!node_id_in_use(cand)) {
      return record_allocation(cand, uid) ? cand : 0U;
    }
  }
  return 0U;
}

void DroneCanBridgeNode::handle_allocator_server(const dc_transfer_t* xfer,
                                                 uint64_t now_us) {
  if (!rx_from_bus_ || xfer->length < 2U || xfer->source != 0U) return;
  const uint8_t req_nid = static_cast<uint8_t>((xfer->payload[0] >> 1) & 0x7FU);
  const bool first_part = (xfer->payload[0] & 0x01U) != 0U;
  const uint8_t* chunk = xfer->payload + 1U;
  const size_t chunk_len = xfer->length - 1U;

  if (srv_stage_len_ > 0U && (now_us - srv_stage_ts_us_) > kAllocStageTimeoutUs) {
    srv_stage_len_ = 0U;
  }

  if (first_part) {
    // Stage 1: strictly 6 bytes of unique ID.
    if (chunk_len != 6U) return;
    std::memcpy(srv_stage_uid_, chunk, 6U);
    srv_stage_len_ = 6U;
    srv_stage_ts_us_ = now_us;

    uint8_t resp[17]{};
    resp[0] = 0x00U;  // node_id = 0 (not complete yet), first_part = 0
    std::memcpy(resp + 1U, srv_stage_uid_, 6U);
    (void)dc_publish(&node_, kDtidAllocation, kSeedAllocation, 28U, resp, 7U,
                     now_us);
    return;
  }

  if (srv_stage_len_ == 6U && chunk_len == 6U) {
    // Stage 2: strictly next 6 bytes (total 12 bytes).
    std::memcpy(srv_stage_uid_ + 6U, chunk, 6U);
    srv_stage_len_ = 12U;
    srv_stage_ts_us_ = now_us;

    uint8_t resp[17]{};
    resp[0] = 0x00U;
    std::memcpy(resp + 1U, srv_stage_uid_, 12U);
    (void)dc_publish(&node_, kDtidAllocation, kSeedAllocation, 28U, resp, 13U,
                     now_us);
    return;
  }

  if (srv_stage_len_ == 12U && chunk_len == 4U) {
    // Stage 3: strictly final 4 bytes -> full 16-byte UID -> grant node ID!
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
  if (node_.node_id != 0U || xfer->length < 2U) return;

  // Rule A/D: On any Allocation traffic on the bus, reset stage and re-arm the
  // randomized request timer unless this is a matching allocator follow-up.
  const uint64_t req_backoff =
      kAllocMinReqIntervalUs +
      (next_rng() % (kAllocMaxReqIntervalUs - kAllocMinReqIntervalUs));
  if (xfer->source == 0U) {
    cli_uid_offset_ = 0U;
    cli_next_req_us_ = now_us + req_backoff;
    return;
  }

  const uint8_t granted_nid =
      static_cast<uint8_t>((xfer->payload[0] >> 1) & 0x7FU);
  const uint8_t* uid = xfer->payload + 1U;
  const size_t uid_len = xfer->length - 1U;

  if (uid_len == 16U && granted_nid != 0U &&
      std::memcmp(uid, uid16_, 16U) == 0) {
    // Allocation granted!
    dc_node_set_id(&node_, granted_nid);
    cli_uid_offset_ = 0U;
    (void)record_allocation(granted_nid, uid16_);
    return;
  }

  if ((uid_len == 6U || uid_len == 12U) &&
      std::memcmp(uid, uid16_, uid_len) == 0) {
    // Rule C: Allocator acknowledged stage 1 (6 B) or stage 2 (12 B); schedule
    // randomized follow-up in [0, 400ms].
    cli_uid_offset_ = static_cast<uint8_t>(uid_len);
    const uint64_t fdelay = next_rng() % kAllocMaxFollowupDelayUs;
    cli_next_req_us_ = now_us + fdelay;
    cli_followup_deadline_us_ = now_us + kAllocStageTimeoutUs;
    return;
  }

  // Non-matching allocator response for another allocatee (Rule A/D).
  cli_uid_offset_ = 0U;
  cli_next_req_us_ = now_us + req_backoff;
}

void DroneCanBridgeNode::handle_allocation(const dc_transfer_t* xfer,
                                           uint64_t now_us) {
  // Only passively record completed allocations observed from the bus when not
  // acting as the authoritative allocator (prevents spoofed/injected Allocation
  // messages from overwriting the allocator's table).
  if (rx_from_bus_ && cfg_.mode() != NodeMode::allocator &&
      xfer->length == 17U && xfer->source != 0U) {
    const uint8_t granted = static_cast<uint8_t>((xfer->payload[0] >> 1) & 0x7FU);
    if (granted != 0U) {
      (void)record_allocation(granted, xfer->payload + 1U);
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
  const uint64_t jitter =
      next_rng() % (kAllocMaxReqIntervalUs - kAllocMinReqIntervalUs);
  cli_next_req_us_ = now_us + kAllocMinReqIntervalUs + jitter;
  if (!first) {
    cli_uid_offset_ = 0U;
  }
}

void DroneCanBridgeNode::drain_tx_queue(uint64_t now_us, TxFrameHook tx_hook,
                                        void* hook_ctx) {
  if (can_ == nullptr) return;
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
    const bool sent_hw = !autobaud_active_ && can_->send(cf, false);
    if (!sent_hw) {
      // Still deliver local GetNodeInfo responses to WS/Serial listeners when
      // TWAI is listen-only or unACKed on a transceiver-less bench.
      const bool is_gni_resp = ((cf.id & 0x80U) != 0U) &&
                               ((cf.id & 0x8000U) == 0U) &&
                               (((cf.id >> 16) & 0xFFU) == kDtidGetNodeInfo);
      if (is_gni_resp && tx_hook != nullptr) {
        dc_tx_pop(&node_, 0U);
        tx_hook(cf, hook_ctx);
        continue;
      }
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
    dc_node_tick(&node_, now_us);
    drain_tx_queue(now_us, tx_hook, hook_ctx);
    return;
  }

  dc_node_tick(&node_, now_us);

  if (cfg_.mode() == NodeMode::dynamic_client && node_.node_id == 0U) {
    send_client_alloc_request(now_us);
  } else if ((now_us - last_status_us_) >= kNodeStatusPeriodUs) {
    // Advance on a fixed 1.000 Hz grid (catch up only if >2s behind).
    if ((now_us - last_status_us_) >= 2U * kNodeStatusPeriodUs) {
      last_status_us_ = now_us;
    } else {
      last_status_us_ += kNodeStatusPeriodUs;
    }
    send_node_status(now_us);
  }

  drain_tx_queue(now_us, tx_hook, hook_ctx);
}

}  // namespace twai_bridge
