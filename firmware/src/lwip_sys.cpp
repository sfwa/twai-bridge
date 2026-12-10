#include <cstdint>

#include "lwip/sys.h"
#include "mucore/hal/platform.hpp"

extern "C" {

u32_t sys_now(void) {
  return static_cast<u32_t>(mucore::platform::time_us() / 1000ULL);
}

uint32_t twai_lwip_rand(void) {
  static uint32_t s = 0x2935A55AU;
  s ^= static_cast<uint32_t>(mucore::platform::time_us());
  s ^= (s << 13);
  s ^= (s >> 17);
  s ^= (s << 5);
  return s;
}

}  // extern "C"
