/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Shared lightweight IOLock-backed hardware concurrency locks for SM8150 nabu drivers.
 *
 * Critical 900E safety invariant:
 *   SM8150 apps_rsc DRV2 has only 2 ACTIVE TCSes (TCS 0 = GPU, TCS 1 = Modem/Wi-Fi/Video);
 *   TCS 2 is a SLEEP TCS and must NEVER be touched by active voters.
 *   All non-GPU active RPMh voters serialize on TCS 1 via nabu_rpmh_tcs1_lock().
 */
#ifndef NABU_HW_LOCKS_H
#define NABU_HW_LOCKS_H

#ifdef __cplusplus
extern "C" {
#endif

void nabu_rpmh_tcs1_lock(void);
void nabu_rpmh_tcs1_unlock(void);

void nabu_scm_lock(void);
void nabu_scm_unlock(void);

void nabu_apps_smmu_lock(void);
void nabu_apps_smmu_unlock(void);

#ifdef __cplusplus
}
#endif

#endif /* NABU_HW_LOCKS_H */
