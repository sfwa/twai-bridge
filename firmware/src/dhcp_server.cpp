#include "dhcp_server.hpp"

#include <cstring>

namespace twai_bridge {

namespace {

constexpr size_t kDhcpMinPacket = 240U;
constexpr uint8_t kMagicCookie[4] = {99U, 130U, 83U, 99U};

constexpr uint8_t kMsgDiscover = 1U;
constexpr uint8_t kMsgOffer = 2U;
constexpr uint8_t kMsgRequest = 3U;
constexpr uint8_t kMsgDecline = 4U;
constexpr uint8_t kMsgAck = 5U;
constexpr uint8_t kMsgNak = 6U;
constexpr uint8_t kMsgRelease = 7U;
constexpr uint8_t kMsgInform = 8U;

constexpr uint8_t kOptSubnetMask = 1U;
constexpr uint8_t kOptRouter = 3U;
constexpr uint8_t kOptDns = 6U;
constexpr uint8_t kOptRequestedIp = 50U;
constexpr uint8_t kOptLeaseTime = 51U;
constexpr uint8_t kOptMsgType = 53U;
constexpr uint8_t kOptServerId = 54U;
constexpr uint8_t kOptEnd = 255U;

}  // namespace

void DhcpServerCore::init(const uint8_t server_ip[4], const uint8_t netmask[4],
                          uint8_t pool_start_octet, uint8_t pool_end_octet) {
  std::memcpy(server_ip_, server_ip, 4U);
  std::memcpy(netmask_, netmask, 4U);
  pool_start_ = pool_start_octet;
  pool_end_ =
      pool_end_octet >= pool_start_octet ? pool_end_octet : pool_start_octet;
  for (auto& l : leases_) l = Lease{};
}

size_t DhcpServerCore::active_lease_count(uint32_t now_sec) const {
  size_t n = 0U;
  for (const auto& l : leases_) {
    if (l.used && !l.declined && l.expiry_sec > now_sec) n++;
  }
  return n;
}

int DhcpServerCore::find_lease_by_mac(const uint8_t mac[6]) const {
  for (size_t i = 0; i < kMaxLeases; i++) {
    if (leases_[i].used && !leases_[i].declined &&
        std::memcmp(leases_[i].mac, mac, 6U) == 0) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int DhcpServerCore::find_lease_by_octet(uint8_t octet, uint32_t now_sec) const {
  for (size_t i = 0; i < kMaxLeases; i++) {
    if (leases_[i].used && leases_[i].octet == octet &&
        leases_[i].expiry_sec > now_sec) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

uint8_t DhcpServerCore::allocate_octet(const uint8_t mac[6],
                                       uint8_t requested_octet,
                                       uint32_t now_sec) {
  // NET-11: Reuse existing lease for this MAC ONLY if it is still active OR
  // nobody else currently holds or declined that octet.
  const int existing = find_lease_by_mac(mac);
  if (existing >= 0) {
    const uint8_t prev = leases_[existing].octet;
    const int holder = find_lease_by_octet(prev, now_sec);
    if (holder < 0 || holder == existing) {
      return prev;
    }
  } else {
    // Ensure a free or expired lease table slot exists before offering an IP
    // so DISCOVER never offers an address that REQUEST would have to NAK.
    bool has_slot = false;
    for (size_t i = 0; i < kMaxLeases; i++) {
      if (!leases_[i].used || leases_[i].expiry_sec <= now_sec) {
        has_slot = true;
        break;
      }
    }
    if (!has_slot) return 0U;
  }
  // Honor requested IP if it is inside [pool_start_, pool_end_] and free.
  if (requested_octet >= pool_start_ && requested_octet <= pool_end_ &&
      find_lease_by_octet(requested_octet, now_sec) < 0) {
    return requested_octet;
  }
  // Deterministic starting offset hashed from client MAC, scanning full pool.
  const uint32_t span = static_cast<uint32_t>(pool_end_ - pool_start_) + 1U;
  const uint32_t start_off =
      (static_cast<uint32_t>(mac[4]) * 31U + mac[5]) % span;
  for (uint32_t i = 0; i < span; i++) {
    const uint8_t cand =
        static_cast<uint8_t>(pool_start_ + ((start_off + i) % span));
    if (find_lease_by_octet(cand, now_sec) < 0) {
      return cand;
    }
  }
  return 0U;
}

bool DhcpServerCore::assign_lease(const uint8_t mac[6], uint8_t octet,
                                  uint32_t now_sec) {
  if (octet < pool_start_ || octet > pool_end_) return false;
  // Never double-assign an octet held by another active client or quarantined.
  const int holder = find_lease_by_octet(octet, now_sec);
  int slot = find_lease_by_mac(mac);
  if (holder >= 0 && holder != slot) {
    return false;
  }
  if (slot < 0) {
    // NET-11: Only use free or expired slots — never evict an active lease!
    for (size_t i = 0; i < kMaxLeases; i++) {
      if (!leases_[i].used || leases_[i].expiry_sec <= now_sec) {
        slot = static_cast<int>(i);
        break;
      }
    }
    if (slot < 0) return false;
  }
  leases_[slot].used = true;
  leases_[slot].declined = false;
  std::memcpy(leases_[slot].mac, mac, 6U);
  leases_[slot].octet = octet;
  leases_[slot].expiry_sec = now_sec + kDefaultLeaseSec;
  return true;
}

void DhcpServerCore::record_decline(uint8_t octet, uint32_t now_sec) {
  if (octet < pool_start_ || octet > pool_end_) return;
  // Reuse an existing record for this octet or an empty/expired slot.
  int slot = -1;
  for (size_t i = 0; i < kMaxLeases; i++) {
    if (leases_[i].used && leases_[i].octet == octet) {
      slot = static_cast<int>(i);
      break;
    }
    if (slot < 0 && (!leases_[i].used || leases_[i].expiry_sec <= now_sec)) {
      slot = static_cast<int>(i);
    }
  }
  if (slot < 0) return;
  leases_[slot] = Lease{};
  leases_[slot].used = true;
  leases_[slot].declined = true;
  leases_[slot].octet = octet;
  leases_[slot].expiry_sec = now_sec + kDeclineHoldSec;
}

size_t DhcpServerCore::process_packet(const uint8_t* req, size_t req_len,
                                      uint32_t now_sec, uint8_t* out,
                                      size_t out_cap) {
  if (req == nullptr || out == nullptr || req_len < kDhcpMinPacket ||
      out_cap < 300U) {
    return 0U;
  }
  // op == 1 (BOOTREQUEST), htype == 1 (Ethernet), hlen == 6.
  if (req[0] != 1U || req[1] != 1U || req[2] != 6U) return 0U;
  if (std::memcmp(req + 236U, kMagicCookie, 4U) != 0) return 0U;

  const uint8_t* chaddr = req + 28U;
  uint8_t msg_type = 0U;
  bool has_req_ip = false;
  uint8_t req_ip[4]{};
  bool has_srv_id = false;
  uint8_t srv_id[4]{};

  size_t pos = 240U;
  while (pos < req_len) {
    const uint8_t opt = req[pos++];
    if (opt == 0U) continue;
    if (opt == kOptEnd) break;
    if (pos >= req_len) break;
    const uint8_t olen = req[pos++];
    if (pos + olen > req_len) break;
    if (opt == kOptMsgType && olen == 1U) {
      msg_type = req[pos];
    } else if (opt == kOptRequestedIp && olen == 4U) {
      std::memcpy(req_ip, req + pos, 4U);
      has_req_ip = true;
    } else if (opt == kOptServerId && olen == 4U) {
      std::memcpy(srv_id, req + pos, 4U);
      has_srv_id = true;
    }
    pos += olen;
  }

  if (has_srv_id && std::memcmp(srv_id, server_ip_, 4U) != 0) {
    return 0U;  // Intended for another DHCP server.
  }

  if (msg_type == kMsgRelease) {
    const int idx = find_lease_by_mac(chaddr);
    if (idx >= 0) leases_[idx] = Lease{};
    return 0U;
  }

  // NET-13: On DHCPDECLINE, quarantine the declined IP instead of re-offering.
  if (msg_type == kMsgDecline) {
    uint8_t dec_octet = 0U;
    if (has_req_ip && req_ip[0] == server_ip_[0] &&
        req_ip[1] == server_ip_[1] && req_ip[2] == server_ip_[2]) {
      dec_octet = req_ip[3];
    }
    const int idx = find_lease_by_mac(chaddr);
    if (idx >= 0) {
      if (dec_octet == 0U) dec_octet = leases_[idx].octet;
      leases_[idx] = Lease{};
    }
    if (dec_octet != 0U) {
      record_decline(dec_octet, now_sec);
    }
    return 0U;
  }

  if (msg_type != kMsgDiscover && msg_type != kMsgRequest &&
      msg_type != kMsgInform) {
    return 0U;
  }

  // Check if client supplied ciaddr (renewing / informing).
  const bool has_ciaddr =
      (req[12] != 0U || req[13] != 0U || req[14] != 0U || req[15] != 0U);
  if (!has_req_ip && has_ciaddr) {
    std::memcpy(req_ip, req + 12U, 4U);
    has_req_ip = true;
  }

  uint8_t req_octet = 0U;
  bool req_in_subnet = false;
  if (has_req_ip && req_ip[0] == server_ip_[0] && req_ip[1] == server_ip_[1] &&
      req_ip[2] == server_ip_[2]) {
    req_in_subnet = true;
    req_octet = req_ip[3];
  }

  uint8_t reply_type = 0U;
  uint8_t offer_octet = 0U;
  bool is_inform = false;

  if (msg_type == kMsgInform) {
    is_inform = true;
    reply_type = kMsgAck;
  } else if (msg_type == kMsgDiscover) {
    offer_octet =
        allocate_octet(chaddr, req_in_subnet ? req_octet : 0U, now_sec);
    if (offer_octet == 0U) return 0U;
    reply_type = kMsgOffer;
  } else {
    // DHCPREQUEST
    if (has_req_ip && !req_in_subnet) {
      reply_type = kMsgNak;
    } else {
      offer_octet =
          allocate_octet(chaddr, req_in_subnet ? req_octet : 0U, now_sec);
      if (offer_octet == 0U || (has_req_ip && offer_octet != req_octet)) {
        reply_type = kMsgNak;
      } else if (!assign_lease(chaddr, offer_octet, now_sec)) {
        reply_type = kMsgNak;
      } else {
        reply_type = kMsgAck;
      }
    }
  }

  std::memset(out, 0, 300U);
  out[0] = 2U;  // BOOTREPLY
  out[1] = 1U;  // Ethernet
  out[2] = 6U;  // MAC len
  std::memcpy(out + 4U, req + 4U, 4U);    // xid
  std::memcpy(out + 10U, req + 10U, 2U);  // flags
  if (reply_type == kMsgAck) {
    std::memcpy(out + 12U, req + 12U, 4U);  // ciaddr (renewing/inform clients)
  }
  if (reply_type != kMsgNak && !is_inform) {
    out[16] = server_ip_[0];
    out[17] = server_ip_[1];
    out[18] = server_ip_[2];
    out[19] = offer_octet;
  }
  // RFC 2131 Table 3: siaddr must be 0 in DHCPNAK (NET-17).
  if (reply_type != kMsgNak) {
    std::memcpy(out + 20U, server_ip_, 4U);  // siaddr
  }
  std::memcpy(out + 28U, chaddr, 6U);      // chaddr
  std::memcpy(out + 236U, kMagicCookie, 4U);

  size_t w = 240U;
  auto put_opt = [&](uint8_t code, const uint8_t* data, uint8_t dlen) {
    if (w + 2U + dlen + 1U > out_cap) return;
    out[w++] = code;
    out[w++] = dlen;
    std::memcpy(out + w, data, dlen);
    w += dlen;
  };

  put_opt(kOptMsgType, &reply_type, 1U);
  put_opt(kOptServerId, server_ip_, 4U);
  if (reply_type != kMsgNak) {
    const uint8_t bcast_ip[4] = {
        static_cast<uint8_t>((server_ip_[0] & netmask_[0]) | ~netmask_[0]),
        static_cast<uint8_t>((server_ip_[1] & netmask_[1]) | ~netmask_[1]),
        static_cast<uint8_t>((server_ip_[2] & netmask_[2]) | ~netmask_[2]),
        static_cast<uint8_t>((server_ip_[3] & netmask_[3]) | ~netmask_[3]),
    };
    if (!is_inform) {
      const uint8_t lease_be[4] = {
          static_cast<uint8_t>((kDefaultLeaseSec >> 24) & 0xFFU),
          static_cast<uint8_t>((kDefaultLeaseSec >> 16) & 0xFFU),
          static_cast<uint8_t>((kDefaultLeaseSec >> 8) & 0xFFU),
          static_cast<uint8_t>(kDefaultLeaseSec & 0xFFU),
      };
      const uint32_t t1_sec = kDefaultLeaseSec / 2U;
      const uint8_t t1_be[4] = {
          static_cast<uint8_t>((t1_sec >> 24) & 0xFFU),
          static_cast<uint8_t>((t1_sec >> 16) & 0xFFU),
          static_cast<uint8_t>((t1_sec >> 8) & 0xFFU),
          static_cast<uint8_t>(t1_sec & 0xFFU),
      };
      const uint32_t t2_sec = (kDefaultLeaseSec * 7U) / 8U;
      const uint8_t t2_be[4] = {
          static_cast<uint8_t>((t2_sec >> 24) & 0xFFU),
          static_cast<uint8_t>((t2_sec >> 16) & 0xFFU),
          static_cast<uint8_t>((t2_sec >> 8) & 0xFFU),
          static_cast<uint8_t>(t2_sec & 0xFFU),
      };
      put_opt(kOptLeaseTime, lease_be, 4U);
      put_opt(58U /* Renewal T1 */, t1_be, 4U);
      put_opt(59U /* Rebinding T2 */, t2_be, 4U);
    }
    put_opt(kOptSubnetMask, netmask_, 4U);
    put_opt(28U /* Broadcast Address */, bcast_ip, 4U);
    put_opt(kOptRouter, server_ip_, 4U);
    put_opt(kOptDns, server_ip_, 4U);
  }
  out[w++] = kOptEnd;
  return w < 300U ? 300U : w;
}

}  // namespace twai_bridge
