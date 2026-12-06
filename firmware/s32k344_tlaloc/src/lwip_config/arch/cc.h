#ifndef TLALOC_LWIP_ARCH_CC_H
#define TLALOC_LWIP_ARCH_CC_H
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#define BYTE_ORDER LITTLE_ENDIAN
#define LWIP_PLATFORM_DIAG(x) do { } while (0)
/* Avoid stdio/abort dependency on embedded target; halt on invalid assert. */
void Tlaloc_LwipAssert(const char *reason);
#define LWIP_PLATFORM_ASSERT(x) Tlaloc_LwipAssert(x)
#define PACK_STRUCT_FIELD(x) x
#define PACK_STRUCT_STRUCT __attribute__((packed))
#define PACK_STRUCT_BEGIN
#define PACK_STRUCT_END
#define LWIP_RAND() ((uint32_t)0x12345678U) /* Not for cryptography; unused for ping */
#endif
