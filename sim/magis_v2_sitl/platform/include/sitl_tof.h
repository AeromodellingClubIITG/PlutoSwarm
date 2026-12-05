#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Driver-boundary telemetry supplied by the Gazebo ToF shim. */
uint16_t plutoTofRangeMm(void);
uint32_t plutoTofSampleSequence(void);

#ifdef __cplusplus
}
#endif
