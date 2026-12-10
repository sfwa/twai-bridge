// Native DroneCAN bridge node using sfwa-dronecan C11 core:
//   - Broadcasts uavcan.protocol.NodeStatus (1 Hz)
//   - Responds to uavcan.protocol.GetNodeInfo
//   - Runtime-selectable Node ID Allocation (Allocator Server / Static / Dynamic Client)
//   - Tracks bus-wide NodeStatus occupancy + queries GetNodeInfo in Allocator mode
//   - Passive listen-only TWAI autobaud (1000k / 500k / 250k / 125k) when
//     can_bitrate == 0 and node_mode != allocator
#pragma once

#include <cstddef>
#include <cstdint>

#include "bridge_config.hpp"
#include "dronecan_core.h"
#include "mucore/hal/interfaces.hpp"

namespace twai_bridge {

class DroneCanBridgeNode {
 public:
  static constexpr size_t kMaxAllocations = 32U;

  using TxFrameHook = void (*)(const mucore::hal::CanFrame& frame, void* ctx);

  bool init(mucore::hal::CanBus& can, const uint8_t chip_mac[6],
            const BridgeConfig& cfg, uint64_t now_us);

  void apply_config(const BridgeConfig& cfg, bool reopen_can, uint64_t now_us);

  // Feed an incoming CAN frame into our local DroneCAN node.
  // Set `from_bus = true` ONLY for frames received from the physical TWAI
  // controller (autobaud only counts real bus frames, never local injections).
  void on_rx_frame(const mucore::hal::CanFrame& frame, uint64_t now_us,
                   bool from_bus = true);

  // Periodic housekeeping: autobaud probing, 1 Hz NodeStatus, dynamic client
  // allocation requests, sfwa-dronecan tick, and TX queue drain onto TWAI.
  // Any frame transmitted by our local DroneCAN node is also passed to `tx_hook`
  // so it can be mirrored to UDP multicast / WebSocket / USB Serial.
  void poll(uint64_t now_us, TxFrameHook tx_hook, void* hook_ctx);

  bool is_autobaud_locked() const { return !autobaud_active_; }
  uint32_t active_bitrate() const { return active_bitrate_; }
  uint8_t active_node_id() const { return node_.node_id; }
  const uint8_t* unique_id_16() const { return uid16_; }
  const AllocationEntry* allocations() const { return allocs_; }
  size_t allocation_count() const { return alloc_count_; }

  // Record an externally observed completed allocation (for Allocation table).
  bool record_allocation(uint8_t node_id, const uint8_t uid[16]);

  // Mark a node ID as occupied on the bus (e.g. from observed NodeStatus).
  void mark_node_occupied(uint8_t node_id);
  bool is_node_occupied(uint8_t node_id) const;

 private:
  static void on_get_node_info_trampoline(dc_node_t* node,
                                          const dc_transfer_t* xfer,
                                          void* user);
  static void on_allocation_trampoline(dc_node_t* node,
                                       const dc_transfer_t* xfer, void* user);
  static void on_node_status_trampoline(dc_node_t* node,
                                        const dc_transfer_t* xfer, void* user);
  static void on_get_node_info_resp_trampoline(dc_node_t* node,
                                               const dc_transfer_t* xfer,
                                               void* user);

  void handle_get_node_info(const dc_transfer_t* xfer, uint64_t now_us);
  void handle_get_node_info_resp(const dc_transfer_t* xfer);
  void handle_node_status(const dc_transfer_t* xfer, uint64_t now_us);
  void handle_allocation(const dc_transfer_t* xfer, uint64_t now_us);
  void handle_allocator_server(const dc_transfer_t* xfer, uint64_t now_us);
  void handle_allocator_client(const dc_transfer_t* xfer, uint64_t now_us);

  void open_can_for_config(uint64_t now_us);
  void step_autobaud(uint64_t now_us);
  void send_node_status(uint64_t now_us);
  void send_client_alloc_request(uint64_t now_us);
  void drain_tx_queue(uint64_t now_us, TxFrameHook tx_hook, void* hook_ctx);
  uint32_t next_rng();

  uint8_t find_or_assign_node_id(const uint8_t uid[16], uint8_t preferred_id);
  bool node_id_in_use(uint8_t nid) const;
  bool has_uid_for_node(uint8_t nid) const;
  void fill_node_status_bytes(uint8_t out[7], uint64_t now_us) const;

  mucore::hal::CanBus* can_ = nullptr;
  BridgeConfig cfg_{};
  uint8_t uid16_[16]{};

  // Static sfwa-dronecan node & arena (zero heap).
  static constexpr uint16_t kDtidGetNodeInfo = 1U;
  static constexpr uint16_t kDtidAllocation = 1U;
  static constexpr uint16_t kDtidNodeStatus = 341U;
  static constexpr uint16_t kSeedGetNodeInfo = 0xD9A7U;
  static constexpr uint16_t kSeedAllocation = 0xF258U;
  static constexpr uint16_t kSeedNodeStatus = 0xBE5FU;

  dc_node_t node_{};
  dc_subscription_t subs_[4]{};
  alignas(8) uint8_t dc_arena_[DC_NODE_ARENA_SIZE(
      4U, 16U,
      DC_SUB_BUFFER_SIZE(8U, 2U) + DC_SUB_BUFFER_SIZE(20U, 4U) +
          DC_SUB_BUFFER_SIZE(8U, 8U) + DC_SUB_BUFFER_SIZE(128U, 2U),
      32U, 12U, 4U)]{};

  uint64_t boot_us_ = 0ULL;
  uint64_t last_status_us_ = 0ULL;
  bool rx_from_bus_ = true;

  // Autobaud state (active only when cfg_.can_bitrate == 0 and mode != allocator)
  bool autobaud_active_ = false;
  uint8_t autobaud_idx_ = 0U;
  uint64_t autobaud_step_us_ = 0ULL;
  uint8_t autobaud_good_frames_ = 0U;
  uint32_t active_bitrate_ = 1000000U;

  // Dynamic Node ID Allocator server table, 128-bit bus occupancy bitmask,
  // GetNodeInfo probe tracking, and partial stage accumulator.
  AllocationEntry allocs_[kMaxAllocations]{};
  size_t alloc_count_ = 0U;
  uint64_t occupied_lo_ = 0ULL;   // node IDs 0..63
  uint64_t occupied_hi_ = 0ULL;   // node IDs 64..127
  uint64_t queried_lo_ = 0ULL;    // GetNodeInfo already requested (0..63)
  uint64_t queried_hi_ = 0ULL;    // GetNodeInfo already requested (64..127)
  uint8_t srv_stage_uid_[16]{};
  uint8_t srv_stage_len_ = 0U;
  uint64_t srv_stage_ts_us_ = 0ULL;

  // Dynamic Node ID Client state.
  uint8_t cli_uid_offset_ = 0U;
  uint64_t cli_next_req_us_ = 0ULL;
  uint64_t cli_followup_deadline_us_ = 0ULL;
  uint32_t cli_rng_ = 0x54574149U;
};

}  // namespace twai_bridge
