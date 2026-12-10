// Configurable ESP32-C3 board pinout and flash layout for SFWA TWAI-Bridge.
// Defaults match the Seeed Studio XIAO ESP32-C3 + TJA1051T/3 bring-up in
// thiemar/mucore, and every pin/offset can be overridden via CMake -D flags or
// by passing -DTWAI_BOARD_CONFIG_HEADER=\"path/to/custom_board.hpp\".
#pragma once

#include <cstdint>

#if defined(TWAI_BOARD_CONFIG_HEADER)
#include TWAI_BOARD_CONFIG_HEADER
#endif

namespace twai_bridge::board {

// TWAI (CAN 2.0B) transceiver pins (XIAO ESP32-C3 defaults: D4=GPIO6, D5=GPIO7,
// D3=GPIO5 for TJA1051T/3 silent pin; avoids strapping pins GPIO2/8/9 & flash).
#ifndef TWAI_PIN_CAN_TX
#define TWAI_PIN_CAN_TX 6U
#endif
#ifndef TWAI_PIN_CAN_RX
#define TWAI_PIN_CAN_RX 7U
#endif
#ifndef TWAI_PIN_CAN_SILENT
#define TWAI_PIN_CAN_SILENT 5U
#endif
#ifndef TWAI_CAN_SILENT_ACTIVE_HIGH
#define TWAI_CAN_SILENT_ACTIVE_HIGH 1
#endif
#ifndef TWAI_HAS_CAN_SILENT_PIN
#define TWAI_HAS_CAN_SILENT_PIN 1
#endif

// Optional board status LED (0xFF = none).
#ifndef TWAI_PIN_STATUS_LED
#define TWAI_PIN_STATUS_LED 0xFFU
#endif
#ifndef TWAI_STATUS_LED_ACTIVE_HIGH
#define TWAI_STATUS_LED_ACTIVE_HIGH 1
#endif

// Wi-Fi TX power cap in quarter-dBm (72 = 18 dBm safe for USB-powered boards).
#ifndef TWAI_WIFI_MAX_TX_POWER_QDBM
#define TWAI_WIFI_MAX_TX_POWER_QDBM 72
#endif

// Top-of-4-MiB-flash non-volatile storage regions (matches mucore 3968 KiB
// firmware flash window 0x000000..0x3DFFFF; 0x3F0000..0x3F2FFF reserved):
//   0x3F0000..0x3F1FFF : 2 x 4 KiB ping-pong BridgeConfig sectors
//   0x3F2000..0x3F2FFF : 1 x 4 KiB ESP32-C3 libphy RF calibration cache
#ifndef TWAI_CONFIG_FLASH_OFFSET
#define TWAI_CONFIG_FLASH_OFFSET 0x3F0000U
#endif
#ifndef TWAI_PHY_CAL_FLASH_OFFSET
#define TWAI_PHY_CAL_FLASH_OFFSET 0x3F2000U
#endif

// Default SoftAP IPv4 subnet and DroneCAN UDP multicast group.
#ifndef TWAI_AP_IP_0
#define TWAI_AP_IP_0 10U
#define TWAI_AP_IP_1 65U
#define TWAI_AP_IP_2 82U
#define TWAI_AP_IP_3 1U
#endif
#ifndef TWAI_DHCP_START_OCTET
#define TWAI_DHCP_START_OCTET 128U
#endif
#ifndef TWAI_DHCP_END_OCTET
#define TWAI_DHCP_END_OCTET 192U
#endif
#ifndef TWAI_DRONECAN_MCAST_BUS
#define TWAI_DRONECAN_MCAST_BUS 0U
#endif

inline constexpr uint8_t kCanTxGpio = TWAI_PIN_CAN_TX;
inline constexpr uint8_t kCanRxGpio = TWAI_PIN_CAN_RX;
inline constexpr uint8_t kCanSilentGpio = TWAI_PIN_CAN_SILENT;
inline constexpr bool kHasCanSilentPin = (TWAI_HAS_CAN_SILENT_PIN != 0);
inline constexpr bool kCanSilentActiveHigh = (TWAI_CAN_SILENT_ACTIVE_HIGH != 0);
inline constexpr uint8_t kStatusLedGpio = TWAI_PIN_STATUS_LED;
inline constexpr bool kStatusLedActiveHigh = (TWAI_STATUS_LED_ACTIVE_HIGH != 0);
inline constexpr int8_t kWifiMaxTxPowerQdbm = TWAI_WIFI_MAX_TX_POWER_QDBM;
inline constexpr uint32_t kConfigFlashOffset = TWAI_CONFIG_FLASH_OFFSET;
inline constexpr uint32_t kPhyCalFlashOffset = TWAI_PHY_CAL_FLASH_OFFSET;

inline constexpr uint8_t kApIp[4] = {TWAI_AP_IP_0, TWAI_AP_IP_1, TWAI_AP_IP_2,
                                     TWAI_AP_IP_3};
inline constexpr uint8_t kApNetmask[4] = {255U, 255U, 255U, 0U};
inline constexpr uint8_t kDhcpPoolStart = TWAI_DHCP_START_OCTET;
inline constexpr uint8_t kDhcpPoolEnd = TWAI_DHCP_END_OCTET;
inline constexpr uint8_t kDroneCanMcastBus = TWAI_DRONECAN_MCAST_BUS;
inline constexpr uint16_t kDroneCanUdpPort = 57732U;
inline constexpr uint16_t kHttpPort = 80U;

}  // namespace twai_bridge::board
