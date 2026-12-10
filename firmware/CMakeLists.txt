cmake_minimum_required(VERSION 3.22)
include("${CMAKE_CURRENT_LIST_DIR}/cmake/ReadVersion.cmake")
read_version("${CMAKE_CURRENT_LIST_DIR}/include/version.hpp" TWAI_BRIDGE twai_bridge_version twai_bridge_version_prerelease)
project(twai_bridge_firmware VERSION ${twai_bridge_version} LANGUAGES C CXX ASM)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

get_filename_component(TWAI_REPO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

# Locate thiemar/mucore (override via -DMUCORE_DIR=... or use sibling checkout)
set(MUCORE_DIR "" CACHE PATH "Path to thiemar/mucore repository (feat/esp32c3-hal-and-wifi)")
if(NOT MUCORE_DIR)
    foreach(_cand
        "${TWAI_REPO_ROOT}/third_party/mucore"
        "${TWAI_REPO_ROOT}/../mucore"
    )
        if(EXISTS "${_cand}/CMakeLists.txt")
            set(MUCORE_DIR "${_cand}")
            break()
        endif()
    endforeach()
endif()
if(NOT EXISTS "${MUCORE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "Could not locate thiemar/mucore; pass -DMUCORE_DIR=/path/to/mucore")
endif()

# Locate lwIP 2.2.x sources (override via -DLWIP_DIR=... or use local checkout)
set(LWIP_DIR "" CACHE PATH "Path to lwIP 2.2.x source tree")
if(NOT LWIP_DIR)
    foreach(_cand
        "${TWAI_REPO_ROOT}/third_party/lwip"
        "${TWAI_REPO_ROOT}/../ardupilot/modules/lwip"
    )
        if(EXISTS "${_cand}/src/core/init.c")
            set(LWIP_DIR "${_cand}")
            break()
        endif()
    endforeach()
endif()
if(NOT EXISTS "${LWIP_DIR}/src/core/init.c")
    message(FATAL_ERROR "Could not locate lwIP; pass -DLWIP_DIR=/path/to/lwip")
endif()

set(SFWA_DRONECAN_DIR "${TWAI_REPO_ROOT}/third_party/sfwa-dronecan/core")
set(WEB_ASSETS_DIR "${TWAI_REPO_ROOT}/dist")
if(NOT EXISTS "${WEB_ASSETS_DIR}/web_assets.h")
    message(FATAL_ERROR "Missing ${WEB_ASSETS_DIR}/web_assets.h — run tools/build_web.py first")
endif()

# Configurable board pinout (defaults match XIAO ESP32-C3 + TJA1051T/3)
set(TWAI_BOARD "xiao-esp32c3" CACHE STRING "Target ESP32-C3 board name")
set(TWAI_PIN_CAN_TX "6" CACHE STRING "TWAI TX GPIO")
set(TWAI_PIN_CAN_RX "7" CACHE STRING "TWAI RX GPIO")
set(TWAI_PIN_CAN_SILENT "5" CACHE STRING "CAN transceiver silent GPIO")
set(TWAI_HAS_CAN_SILENT_PIN "1" CACHE STRING "Set 0 if board has no transceiver silent pin")
set(TWAI_CAN_SILENT_ACTIVE_HIGH "1" CACHE STRING "1 if silent pin is active-HIGH")
set(TWAI_BOARD_CONFIG_HEADER "" CACHE STRING "Optional custom board config header path")

add_subdirectory("${MUCORE_DIR}" "${CMAKE_BINARY_DIR}/mucore")

# Minimal lwIP 2.2.x static library (NO_SYS=1, IPv4 + ARP + ICMP + IGMP + UDP + TCP)
set(LWIP_BRIDGE_SRCS
    "${LWIP_DIR}/src/core/init.c"
    "${LWIP_DIR}/src/core/def.c"
    "${LWIP_DIR}/src/core/inet_chksum.c"
    "${LWIP_DIR}/src/core/ip.c"
    "${LWIP_DIR}/src/core/mem.c"
    "${LWIP_DIR}/src/core/memp.c"
    "${LWIP_DIR}/src/core/netif.c"
    "${LWIP_DIR}/src/core/pbuf.c"
    "${LWIP_DIR}/src/core/sys.c"
    "${LWIP_DIR}/src/core/tcp.c"
    "${LWIP_DIR}/src/core/tcp_in.c"
    "${LWIP_DIR}/src/core/tcp_out.c"
    "${LWIP_DIR}/src/core/timeouts.c"
    "${LWIP_DIR}/src/core/udp.c"
    "${LWIP_DIR}/src/core/ipv4/etharp.c"
    "${LWIP_DIR}/src/core/ipv4/icmp.c"
    "${LWIP_DIR}/src/core/ipv4/igmp.c"
    "${LWIP_DIR}/src/core/ipv4/ip4.c"
    "${LWIP_DIR}/src/core/ipv4/ip4_addr.c"
    "${LWIP_DIR}/src/core/ipv4/ip4_frag.c"
    "${LWIP_DIR}/src/netif/ethernet.c"
)

add_library(twai_lwip STATIC ${LWIP_BRIDGE_SRCS})
target_include_directories(twai_lwip SYSTEM PUBLIC
    "${LWIP_DIR}/src/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

# sfwa-dronecan C11 core transport (classic CAN, zero-heap static arena)
add_library(twai_dronecan STATIC
    "${SFWA_DRONECAN_DIR}/dc_bits.c"
    "${SFWA_DRONECAN_DIR}/dc_node.c"
)
target_include_directories(twai_dronecan PUBLIC "${SFWA_DRONECAN_DIR}")
target_compile_definitions(twai_dronecan PUBLIC
    DC_FRAME_CLASSIC=1
    DC_FRAME_FD=0
    DC_FEATURE_INTERPRETER=0
    DC_FEATURE_VALUES=0
    DC_FEATURE_FLOAT16=0
    DC_FEATURE_WIDE=0
    DC_FEATURE_DYNAMIC=0
)

set(TWAI_BOARD_DEFINES
    TWAI_PIN_CAN_TX=${TWAI_PIN_CAN_TX}U
    TWAI_PIN_CAN_RX=${TWAI_PIN_CAN_RX}U
    TWAI_PIN_CAN_SILENT=${TWAI_PIN_CAN_SILENT}U
    TWAI_HAS_CAN_SILENT_PIN=${TWAI_HAS_CAN_SILENT_PIN}
    TWAI_CAN_SILENT_ACTIVE_HIGH=${TWAI_CAN_SILENT_ACTIVE_HIGH}
)
if(TWAI_BOARD_CONFIG_HEADER)
    list(APPEND TWAI_BOARD_DEFINES "TWAI_BOARD_CONFIG_HEADER=\"${TWAI_BOARD_CONFIG_HEADER}\"")
endif()

# Detect 8-char hex git commit hash for mucore's firmware descriptor.
set(TWAI_GIT_SHORT "00000001")
find_package(Git QUIET)
if(Git_FOUND)
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" -C "${TWAI_REPO_ROOT}" rev-parse --short=8 HEAD
        OUTPUT_VARIABLE _git_short
        OUTPUT_STRIP_TRAILING_WHITESPACE
        ERROR_QUIET
    )
    if(_git_short MATCHES "^[0-9a-fA-F]{8}$")
        set(TWAI_GIT_SHORT "${_git_short}")
    endif()
endif()

mucore_add_firmware(
    TARGET twai_bridge
    OUTPUT_NAME "twai_bridge"
    BOARD "${TWAI_BOARD}"
    BOARD_DIR "${CMAKE_CURRENT_SOURCE_DIR}/include"
    BOOTLOADER "esp"
    CHIP "esp32c3"
    DEVICE "ESP32C3"
    BOARD_NAME "org.sfwa.twai_bridge"
    BOARD_ID 3210
    VERSION_MAJOR ${TWAI_BRIDGE_MAJOR}
    VERSION_MINOR ${TWAI_BRIDGE_MINOR}
    GIT_SHORT "${TWAI_GIT_SHORT}"
    MIN_STACK 12K
    HAS_WIFI
    SOURCES
        "${CMAKE_CURRENT_SOURCE_DIR}/src/bridge_config.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/wire_protocol.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/wifi_ap.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/dhcp_server.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/dronecan_node.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/http_ws_codec.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/http_ws_server.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/udp_dronecan.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/serial_bridge.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/net_stack.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/lwip_sys.cpp"
        "${CMAKE_CURRENT_SOURCE_DIR}/src/main.cpp"
    INCLUDE_DIRS
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/src"
        "${WEB_ASSETS_DIR}"
    DEFINES
        ${TWAI_BOARD_DEFINES}
    LIBRARIES
        twai_lwip
        twai_dronecan
)
