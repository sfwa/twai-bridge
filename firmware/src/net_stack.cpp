#include "net_stack.hpp"

#include <cstring>

#include "lwip/etharp.h"
#include "lwip/init.h"
#include "lwip/pbuf.h"
#include "lwip/timeouts.h"
#include "netif/ethernet.h"

namespace twai_bridge {

err_t NetStack::netif_igmp_mac_filter(struct netif*, const ip4_addr_t*,
                                      enum netif_mac_filter_action) {
  // WifiAp receives all ToDS multicast frames addressed to clients / AP; no
  // extra hardware multicast hash filter programming is needed.
  return ERR_OK;
}

err_t NetStack::netif_linkoutput_cb(struct netif* nif, struct pbuf* p) {
  auto* self = static_cast<NetStack*>(nif->state);
  if (self == nullptr || self->ap_ == nullptr || p == nullptr) return ERR_IF;
  if (p->tot_len > sizeof(self->tx_eth_scratch_)) return ERR_MEM;

  const u16_t n = pbuf_copy_partial(p, self->tx_eth_scratch_, p->tot_len, 0U);
  if (n != p->tot_len) return ERR_BUF;
  return self->ap_->send_eth(self->tx_eth_scratch_, n) ? ERR_OK : ERR_MEM;
}

err_t NetStack::netif_output_cb(struct netif* nif, struct pbuf* p,
                                const ip4_addr_t* ipaddr) {
  auto* self = static_cast<NetStack*>(nif->state);
  if (self != nullptr && self->has_tx_dst_mac_override_) {
    struct eth_addr dst{};
    std::memcpy(dst.addr, self->tx_dst_mac_override_, 6U);
    return ethernet_output(
        nif, p, reinterpret_cast<const struct eth_addr*>(nif->hwaddr), &dst,
        ETHTYPE_IP);
  }
  return etharp_output(nif, p, ipaddr);
}

err_t NetStack::netif_init_cb(struct netif* nif) {
  auto* self = static_cast<NetStack*>(nif->state);
  nif->name[0] = 't';
  nif->name[1] = 'w';
  nif->mtu = 1500U;
  nif->hwaddr_len = 6U;
  if (self != nullptr && self->ap_ != nullptr) {
    std::memcpy(nif->hwaddr, self->ap_->mac_addr(), 6U);
  }
  nif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_IGMP |
               NETIF_FLAG_LINK_UP;
  nif->output = netif_output_cb;
  nif->linkoutput = netif_linkoutput_cb;
  nif->igmp_mac_filter = netif_igmp_mac_filter;
  return ERR_OK;
}

void NetStack::on_dhcp_udp_recv(void* arg, struct udp_pcb* pcb, struct pbuf* p,
                                const ip_addr_t*, u16_t) {
  auto* self = static_cast<NetStack*>(arg);
  if (p == nullptr) return;
  if (self == nullptr || pcb == nullptr) {
    pbuf_free(p);
    return;
  }

  self->dhcp_rx_count_++;

  uint8_t req[576]{};
  const u16_t take = p->tot_len < sizeof(req) ? p->tot_len
                                              : static_cast<u16_t>(sizeof(req));
  const u16_t copied = pbuf_copy_partial(p, req, take, 0U);
  pbuf_free(p);

  const uint32_t now_sec = static_cast<uint32_t>(self->now_us_ / 1000000ULL);
  const size_t rlen = self->dhcp_core_.process_packet(
      req, copied, now_sec, self->dhcp_reply_buf_, sizeof(self->dhcp_reply_buf_));
  if (rlen == 0U) return;

  struct pbuf* out_p =
      pbuf_alloc(PBUF_TRANSPORT, static_cast<u16_t>(rlen), PBUF_RAM);
  if (out_p == nullptr) return;
  std::memcpy(out_p->payload, self->dhcp_reply_buf_, rlen);

  // RFC 2131 §4.1 reply addressing:
  //   - DHCPNAK or client Broadcast flag (0x8000): L2+L3 broadcast.
  //   - Otherwise (DHCPOFFER/DHCPACK with broadcast bit clear): unicast L2 to
  //     chaddr (PTK + 802.11 ACK) and L3 to ciaddr (if renewing) or yiaddr.
  const uint8_t reply_type = (rlen > 242U) ? self->dhcp_reply_buf_[242] : 0U;
  const bool bcast_flag = (copied >= 12U) && ((req[10] & 0x80U) != 0U);
  const uint8_t* chaddr = self->dhcp_reply_buf_ + 28U;
  const bool can_unicast =
      (reply_type != 6U /* NAK */) && !bcast_flag && self->ap_ != nullptr &&
      self->ap_->has_authorized_client(chaddr);

  err_t send_err = ERR_OK;
  if (can_unicast) {
    const bool has_ciaddr =
        (copied >= 16U) &&
        (req[12] != 0U || req[13] != 0U || req[14] != 0U || req[15] != 0U);
    const uint8_t* dst4 = has_ciaddr ? (req + 12U) : (self->dhcp_reply_buf_ + 16U);
    ip_addr_t dst_ip{};
    IP_ADDR4(&dst_ip, dst4[0], dst4[1], dst4[2], dst4[3]);

    std::memcpy(self->tx_dst_mac_override_, chaddr, 6U);
    self->has_tx_dst_mac_override_ = true;
    send_err = udp_sendto_if(pcb, out_p, &dst_ip, 68U, &self->netif_);
    self->has_tx_dst_mac_override_ = false;
  } else {
    send_err = udp_sendto_if(pcb, out_p, IP_ADDR_BROADCAST, 68U, &self->netif_);
  }
  if (send_err == ERR_OK) {
    self->dhcp_tx_count_++;
  }
  pbuf_free(out_p);
}

bool NetStack::init(WifiAp& ap, const uint8_t ap_ip[4],
                    const uint8_t netmask[4], uint8_t dhcp_start,
                    uint8_t dhcp_end, uint8_t mcast_bus, uint16_t udp_port,
                    uint16_t http_port, const Callbacks& cb) {
  ap_ = &ap;
  lwip_init();

  ip4_addr_t ip{};
  ip4_addr_t mask{};
  ip4_addr_t gw{};
  IP4_ADDR(&ip, ap_ip[0], ap_ip[1], ap_ip[2], ap_ip[3]);
  IP4_ADDR(&mask, netmask[0], netmask[1], netmask[2], netmask[3]);
  IP4_ADDR(&gw, ap_ip[0], ap_ip[1], ap_ip[2], ap_ip[3]);

  if (netif_add(&netif_, &ip, &mask, &gw, this, netif_init_cb,
                ethernet_input) == nullptr) {
    return false;
  }
  netif_set_default(&netif_);
  netif_set_up(&netif_);
  netif_set_link_up(&netif_);

  // DHCP server on UDP port 67 (leases ap_ip[0..2].dhcp_start .. dhcp_end).
  dhcp_core_.init(ap_ip, netmask, dhcp_start, dhcp_end);
  dhcp_pcb_ = udp_new_ip_type(IPADDR_TYPE_V4);
  if (dhcp_pcb_ == nullptr) return false;
  ip_set_option(dhcp_pcb_, SOF_BROADCAST | SOF_REUSEADDR);
  if (udp_bind(dhcp_pcb_, IP_ADDR_ANY, 67U) != ERR_OK) {
    udp_remove(dhcp_pcb_);
    dhcp_pcb_ = nullptr;
    return false;
  }
  udp_recv(dhcp_pcb_, on_dhcp_udp_recv, this);

  // HTTP/1.1 + WebSocket server on TCP port 80.
  HttpWsServer::Callbacks hcb{};
  hcb.format_status = cb.format_status;
  hcb.apply_config = cb.apply_config;
  hcb.on_can_envelope = cb.on_ws_can_envelope;
  hcb.ctx = cb.ctx;
  if (!http_ws_.start(http_port, ap_ip, hcb)) return false;

  // DroneCAN Chapter 4.2 UDP multicast bridge on 239.65.82.<bus>:57732.
  mcast_group_ip_[0] = 239U;
  mcast_group_ip_[1] = 65U;
  mcast_group_ip_[2] = 82U;
  mcast_group_ip_[3] = mcast_bus;
  mcast_sub_until_us_ = 0ULL;
  last_igmp_query_us_ = 0ULL;
  if (!udp_bridge_.start(&netif_, mcast_bus, udp_port, cb.on_udp_can, cb.ctx)) {
    return false;
  }
  return true;
}

bool NetStack::send_udp_dronecan(const uint8_t* udp_pkt, size_t udp_len) {
  // Only encrypt and transmit 239.65.82.<bus> UDP multicast over Wi-Fi when at
  // least one associated station has joined the group via IGMP (or transmitted
  // on UDP 57732), preventing 600+ FPS multicast from saturating the AP radio
  // when only browser WebSocket clients are attached.
  if (!has_mcast_subscriber()) return false;
  return udp_bridge_.send_udp_packet(udp_pkt, udp_len);
}

void NetStack::snoop_igmp(const uint8_t* eth, size_t len, uint64_t now_us) {
  // Ethernet(14) + IPv4(>=20) + IGMP(>=8) = 42 bytes minimum.
  if (eth == nullptr || len < 42U) return;
  if (eth[12] != 0x08U || eth[13] != 0x00U) return;  // IPv4 only
  const uint8_t* ip = eth + 14U;
  if ((ip[0] >> 4) != 4U) return;
  const size_t ihl = static_cast<size_t>(ip[0] & 0x0FU) * 4U;
  if (ihl < 20U || 14U + ihl + 8U > len) return;
  if (ip[9] != 2U) return;  // IGMP (IP protocol 2)

  const uint8_t* igmp = ip + ihl;
  const size_t igmp_len = len - 14U - ihl;
  const uint8_t type = igmp[0];

  if (type == 0x12U || type == 0x16U) {  // IGMPv1 / IGMPv2 Membership Report
    if (igmp_len >= 8U && std::memcmp(igmp + 4U, mcast_group_ip_, 4U) == 0) {
      mcast_sub_until_us_ = now_us + kMcastSubLeaseUs;
    }
  } else if (type == 0x17U) {  // IGMPv2 Leave Group
    if (igmp_len >= 8U && std::memcmp(igmp + 4U, mcast_group_ip_, 4U) == 0) {
      if (mcast_sub_until_us_ > now_us + 2000000ULL) {
        mcast_sub_until_us_ = now_us + 2000000ULL;
      }
      send_igmp_general_query();
    }
  } else if (type == 0x22U && igmp_len >= 8U) {  // IGMPv3 Membership Report
    const uint16_t num_recs =
        static_cast<uint16_t>((static_cast<uint16_t>(igmp[6]) << 8) | igmp[7]);
    size_t pos = 8U;
    for (uint16_t r = 0; r < num_recs && pos + 8U <= igmp_len; r++) {
      const uint8_t rec_type = igmp[pos];
      const uint8_t aux_words = igmp[pos + 1U];
      const uint16_t num_srcs = static_cast<uint16_t>(
          (static_cast<uint16_t>(igmp[pos + 2U]) << 8) | igmp[pos + 3U]);
      const uint8_t* grp = igmp + pos + 4U;
      const size_t rec_bytes =
          8U + static_cast<size_t>(num_srcs) * 4U +
          static_cast<size_t>(aux_words) * 4U;
      if (pos + rec_bytes > igmp_len) break;
      if (std::memcmp(grp, mcast_group_ip_, 4U) == 0) {
        if (rec_type == 2U /* IS_EX */ || rec_type == 4U /* TO_EX */ ||
            rec_type == 5U /* ALLOW */ ||
            ((rec_type == 1U /* IS_IN */ || rec_type == 3U /* TO_IN */) &&
             num_srcs > 0U)) {
          mcast_sub_until_us_ = now_us + kMcastSubLeaseUs;
        } else if (rec_type == 3U /* TO_IN */ && num_srcs == 0U) {
          if (mcast_sub_until_us_ > now_us + 2000000ULL) {
            mcast_sub_until_us_ = now_us + 2000000ULL;
          }
          send_igmp_general_query();
        }
      }
      pos += rec_bytes;
    }
  }
}

void NetStack::send_igmp_general_query() {
  if (ap_ == nullptr || ap_->authorized_client_count() == 0U) return;
  // Build Ethernet(14) + IPv4(24, w/ Router Alert opt) + IGMPv2 Query(8) = 46 B
  uint8_t frame[46]{};
  // Multicast MAC for 224.0.0.1 -> 01:00:5E:00:00:01
  frame[0] = 0x01U;
  frame[1] = 0x00U;
  frame[2] = 0x5EU;
  frame[3] = 0x00U;
  frame[4] = 0x00U;
  frame[5] = 0x01U;
  std::memcpy(frame + 6U, ap_->mac_addr(), 6U);
  frame[12] = 0x08U;
  frame[13] = 0x00U;

  uint8_t* ip = frame + 14U;
  ip[0] = 0x46U;  // IPv4, IHL=6 (24 B with Router Alert)
  ip[2] = 0x00U;
  ip[3] = 32U;    // Total length = 24 + 8
  ip[8] = 1U;     // TTL = 1
  ip[9] = 2U;     // IGMP
  const uint32_t src_addr = ip4_addr_get_u32(netif_ip4_addr(&netif_));
  std::memcpy(ip + 12U, &src_addr, 4U);
  ip[16] = 224U;
  ip[17] = 0U;
  ip[18] = 0U;
  ip[19] = 1U;
  // Router Alert option (RFC 2113): 0x94 0x04 0x00 0x00
  ip[20] = 0x94U;
  ip[21] = 0x04U;
  auto csum16 = [](const uint8_t* d, size_t n) -> uint16_t {
    uint32_t s = 0U;
    for (size_t i = 0; i + 1U < n; i += 2U) {
      s += (static_cast<uint32_t>(d[i]) << 8) | d[i + 1U];
    }
    while ((s >> 16) != 0U) s = (s & 0xFFFFU) + (s >> 16);
    return static_cast<uint16_t>(~s & 0xFFFFU);
  };
  const uint16_t ip_cs = csum16(ip, 24U);
  ip[10] = static_cast<uint8_t>((ip_cs >> 8) & 0xFFU);
  ip[11] = static_cast<uint8_t>(ip_cs & 0xFFU);

  uint8_t* igmp = ip + 24U;
  igmp[0] = 0x11U;  // Membership Query
  igmp[1] = 10U;    // Max Resp Time = 1.0 s (10 * 100 ms)
  const uint16_t igmp_cs = csum16(igmp, 8U);
  igmp[2] = static_cast<uint8_t>((igmp_cs >> 8) & 0xFFU);
  igmp[3] = static_cast<uint8_t>(igmp_cs & 0xFFU);

  (void)ap_->send_eth(frame, sizeof(frame));
  last_igmp_query_us_ = now_us_;
}

void NetStack::poll(uint64_t now_us) {
  now_us_ = now_us;
  if (ap_ == nullptr) return;

  // Run up to two RX-drain passes so bursty client ACKs / PS wakeups don't
  // sit behind outgoing lwIP transmissions in WifiMac's RX ring.
  for (int pass = 0; pass < 2; pass++) {
    ap_->poll(now_us);

    size_t delivered = 0U;
    for (int i = 0; i < static_cast<int>(WifiAp::kEthRxQueueDepth); i++) {
      const size_t n =
          ap_->recv_eth(rx_eth_scratch_, sizeof(rx_eth_scratch_));
      if (n == 0U) break;
      delivered++;
      snoop_igmp(rx_eth_scratch_, n, now_us);
      struct pbuf* p = pbuf_alloc(PBUF_RAW, static_cast<u16_t>(n), PBUF_POOL);
      if (p == nullptr) break;
      if (pbuf_take(p, rx_eth_scratch_, static_cast<u16_t>(n)) != ERR_OK ||
          netif_.input(p, &netif_) != ERR_OK) {
        pbuf_free(p);
      }
    }
    if (delivered == 0U) break;
  }

  // Expire multicast subscription when all Wi-Fi STAs disconnect, and refresh
  // active listeners via IGMPv2 General Query every 30 s.
  if (ap_->authorized_client_count() == 0U) {
    mcast_sub_until_us_ = 0ULL;
  } else if (mcast_sub_until_us_ > now_us &&
             (last_igmp_query_us_ == 0ULL ||
              (now_us - last_igmp_query_us_) >= kIgmpQueryIntervalUs)) {
    send_igmp_general_query();
  }

  // Flush any pending coalesced WebSocket CAN batches whose 12 ms window hit.
  http_ws_.flush_ws_batches(now_us, false);

  sys_check_timeouts();
}

}  // namespace twai_bridge
