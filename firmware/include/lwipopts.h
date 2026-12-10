// Bare-metal lwIP 2.2.0 configuration for SFWA TWAI-Bridge on ESP32-C3:
//   - NO_SYS=1 (raw callback API, zero OS/FreeRTOS, deterministic memory)
//   - IPv4 + ARP + ICMP + IGMP (DroneCAN 239.65.82.0 multicast) + UDP + TCP
//   - Tuned for ESP32-C3 304 KiB DRAM budget (~45 KiB total lwIP footprint)
#ifndef TWAI_LWIPOPTS_H
#define TWAI_LWIPOPTS_H

#define NO_SYS 1
#define SYS_LIGHTWEIGHT_PROT 0
#define LWIP_NETCONN 0
#define LWIP_SOCKET 0
#define LWIP_NETIF_API 0
#define LWIP_CALLBACK_API 1

// Protocol selection
#define LWIP_IPV4 1
#define LWIP_IPV6 0
#define LWIP_ARP 1
#define LWIP_ETHERNET 1
#define LWIP_ICMP 1
#define LWIP_IGMP 1
#define LWIP_UDP 1
#define LWIP_TCP 1
#define LWIP_RAW 0
#define LWIP_DHCP 0
// Accept DHCP server requests (src 0.0.0.0 -> UDP port 67) in ip4_input()
// without pulling in lwIP's DHCP client (enables IP_ACCEPT_LINK_LAYER_ADDRESSING).
#define LWIP_IP_ACCEPT_UDP_PORT(dst_port) ((dst_port) == PP_NTOHS(67))
#define LWIP_AUTOIP 0
#define LWIP_DNS 0
#define LWIP_SNMP 0
#define LWIP_PPP_SUPPORT 0

#define LWIP_MULTICAST_TX_OPTIONS 1
#define IP_SOF_BROADCAST 1
#define IP_SOF_BROADCAST_RECV 1
#define SO_REUSE 1
#define LWIP_NETIF_HOSTNAME 0
#define LWIP_NETIF_STATUS_CALLBACK 0
#define LWIP_NETIF_LINK_CALLBACK 0
#define LWIP_CHECKSUM_ON_COPY 1
#define LWIP_STATS 0
// Note: lwIP tests `#ifdef LWIP_DEBUG`, so leave LWIP_DEBUG undefined.
#define IP_REASSEMBLY 0
#define IP_FRAG 0
#define LWIP_PROVIDE_ERRNO 1

// Memory sizing (static pools, zero heap outside lwIP's fixed mem_ram arena)
#if defined(__LP64__) || defined(_WIN64) || defined(__x86_64__) || defined(__aarch64__)
#define MEM_ALIGNMENT 8
#else
#define MEM_ALIGNMENT 4
#endif
#define MEM_SIZE (28 * 1024)
#define MEMP_NUM_PBUF 40
#define MEMP_NUM_UDP_PCB 6
#define MEMP_NUM_TCP_PCB 10
#define MEMP_NUM_TCP_PCB_LISTEN 2
#define MEMP_NUM_TCP_SEG 36
#define MEMP_NUM_IGMP_GROUP 4
#define MEMP_NUM_SYS_TIMEOUT 12
#define ARP_TABLE_SIZE 8

#define PBUF_POOL_SIZE 16
#define PBUF_POOL_BUFSIZE 1536

// TCP tuning for fast zero-copy flash streaming of 112 KiB gzipped Web GUI
#define TCP_MSS 1460
#define TCP_WND (4 * TCP_MSS)
#define TCP_SND_BUF (6 * TCP_MSS)
#define TCP_SND_QUEUELEN 32
#define TCP_LISTEN_BACKLOG 1
#define TCP_DEFAULT_LISTEN_BACKLOG 6

// Avoid double-precision or stdio hooks in lwIP
#define LWIP_NOASSERT 1

#endif /* TWAI_LWIPOPTS_H */
