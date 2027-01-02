// SPDX-License-Identifier: BSD-2-Clause-Patent
// Shared lazy-initialized IOLock concurrency primitives for SM8150 nabu hardware.
// No global C++ constructors (zero __DATA,__mod_init_func).

#include "NabuHwLocks.h"

#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>

namespace {

static IOLock *gRpmhTcs1Lock = nullptr;
static IOLock *gScmLock      = nullptr;
static IOLock *gAppsSmmuLock = nullptr;

static IOLock *getOrCreateLock(IOLock **slot) {
    IOLock *lk = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
    if (lk) {
        return lk;
    }
    IOLock *created = IOLockAlloc();
    if (!created) {
        return nullptr;
    }
    IOLock *expected = nullptr;
    if (__atomic_compare_exchange_n(slot, &expected, created, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return created;
    }
    IOLockFree(created);
    return expected;
}

static void lockSlot(IOLock **slot) {
    IOLock *lk = getOrCreateLock(slot);
    if (lk) {
        IOLockLock(lk);
    }
}

static void unlockSlot(IOLock **slot) {
    IOLock *lk = __atomic_load_n(slot, __ATOMIC_ACQUIRE);
    if (lk) {
        IOLockUnlock(lk);
    }
}

}  // namespace

extern "C" {

void nabu_rpmh_tcs1_lock(void) {
    lockSlot(&gRpmhTcs1Lock);
}

void nabu_rpmh_tcs1_unlock(void) {
    unlockSlot(&gRpmhTcs1Lock);
}

void nabu_scm_lock(void) {
    lockSlot(&gScmLock);
}

void nabu_scm_unlock(void) {
    unlockSlot(&gScmLock);
}

void nabu_apps_smmu_lock(void) {
    lockSlot(&gAppsSmmuLock);
}

void nabu_apps_smmu_unlock(void) {
    unlockSlot(&gAppsSmmuLock);
}

}  // extern "C"
