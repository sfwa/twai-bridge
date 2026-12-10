// lwIP 2.2.0 compiler & architecture glue for bare-metal RV32IMC (ESP32-C3)
// under thiemar/mucore (NO_SYS=1, zero FreeRTOS).
#ifndef TWAI_LWIP_ARCH_CC_H
#define TWAI_LWIP_ARCH_CC_H

#include <inttypes.h>
#include <stddef.h>
#include <stdint.h>

#ifndef BYTE_ORDER
#define BYTE_ORDER LITTLE_ENDIAN
#endif

#define LWIP_NO_STDDEF_H 0
#define LWIP_NO_STDINT_H 0
#define LWIP_NO_INTTYPES_H 0
#define LWIP_NO_LIMITS_H 0

#define PACK_STRUCT_FIELD(x) x
#define PACK_STRUCT_STRUCT __attribute__((packed))
#define PACK_STRUCT_BEGIN
#define PACK_STRUCT_END

#define LWIP_PLATFORM_DIAG(x) do { } while (0)
#define LWIP_PLATFORM_ASSERT(x) do { } while (0)

#ifdef __cplusplus
extern "C" {
#endif
uint32_t twai_lwip_rand(void);
#ifdef __cplusplus
}
#endif

#define LWIP_RAND() twai_lwip_rand()

#endif /* TWAI_LWIP_ARCH_CC_H */
