/*
 * SITL target header.
 *
 * platform.h includes "target.h"; this include directory is searched first, so
 * this file is used. It pulls in the REAL Primus V5 target definition
 * unchanged, then adjusts only what cannot exist on a host.
 */
#pragma once

#include "target/PRIMUS_V5/target.h"

#ifdef __cplusplus
extern "C" {
#endif

/* No USB VCP, no on-board CLI on the host build (both already off in PRIMUS_V5). */

#ifdef __cplusplus
}
#endif
