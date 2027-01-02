/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* SM8150 Venus 4.x Probe Driver & Runtime Transport Hooks. */
#ifndef NABU_VIDEO_PROBE_H
#define NABU_VIDEO_PROBE_H

#include <stdbool.h>
#include <stdint.h>
#include "NabuVenusHfi.h"

#ifdef __cplusplus
extern "C" {
#endif

void nabu_video_probe_init(void);

/* Phase 3 runtime hooks exported once HFI SYS_INIT succeeds (nabu-video=3). */
bool nabu_venus_is_ready(void);
nabu_venus_hfi_t *nabu_venus_get_hfi(void);
void nabu_venus_ring_doorbell(void);
uint32_t nabu_venus_ack_irq(void);
void nabu_venus_drain_dbg(void);

/* Scattered 4KB-page SMMU mapping + 4KB-aligned IOVA allocator in 0x25900000..0xd0000000. */
bool nabu_venus_smmu_map_pages(uint64_t iova, const uint64_t *phys_pages,
                               uint32_t page_count, bool rw);
bool nabu_venus_smmu_unmap(uint64_t iova, uint64_t size);
uint32_t nabu_venus_iova_alloc(uint32_t size);
void nabu_venus_iova_free(uint32_t iova, uint32_t size);

/* Called by NabuVideoProbe once HFI is live to start the Venus Media / VideoToolbox stack. */
bool nabu_venus_media_init(void);
int vt_paravirt_attach(void);

#ifdef __cplusplus
}
#endif

#endif /* NABU_VIDEO_PROBE_H */
