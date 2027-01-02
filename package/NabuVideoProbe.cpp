// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8150 Venus 4.x Hardware Video Decoder — Phase 2 Bring-Up
//
// Strictly gated by boot-arg `nabu-video=<mode>` (default 0: zero hardware touches):
//   1: Steps 1-4 only (fw + RPMh + Sm8150VideoCc + WRAPPER_HW_VERSION), then stop cleanly.
//   2: Steps 1-7a (+ apps_smmu + HFI DMA map + PAS_AUTH_AND_RESET(9)), stop before VIDEO_VAR / HFI.
//   3: Full Phase 2 (+ QCOM_SCM_MP_VIDEO_VAR + SET_REMOTE_STATE + VIDC_CTRL_INIT + HFI SYS_INIT).
// When enabled:
//   1. Waits for gpuaddon + `/private/var/ngpu/fw/venus.mbn` (so mount-phase-2 +
//      GPU enableCx are already settled before touching RPMh/SMMU/TZ).
//   2. Votes `mmcx.lvl` (and optional `MM3`/`MM2` BCMs) via apps_rsc DRV2 TCS 1
//      under nabu_rpmh_tcs1_lock() (NEVER TCS 2 sleep TCS, NEVER TCS 0 GPU).
//   3. Enables GCC video clocks + VIDEOCC PLL0 / IRIS RCG / VENUS_GDSC / VCODEC0_GDSC.
//   4. Allocates a free apps_smmu (0x15000000) context bank under nabu_apps_smmu_lock()
//      for SM8150 V2 (nabu) Venus non-secure SID 0x2300 mask 0x60 (mnoc_sf_0_tbu)
//      with a full 3-level 4KB ARMv8 LPAE page table (L1 -> L2 -> L3) + TLB invalidation.
//   5. Allocates a 1 MiB physically contiguous HFI DMA buffer (SHARED_QSIZE), maps it
//      at IOVA 0x25800000, and initializes the HFI 4XX queue table + 3 queues + SFR.
//   6. Loads Xiaomi-signed `venus.mbn` via PAS_ID=9 (PAS_INIT_IMAGE, PAS_MEM_SETUP
//      at venus_mem 0x97600000/5 MiB, WC load + UNMAP, PAS_AUTH_AND_RESET,
//      QCOM_SCM_MP_VIDEO_VAR, QCOM_SCM_BOOT_SET_REMOTE_STATE).
//   7. Programs Venus HFI registers, boots ARM9 (VIDC_CTRL_INIT -> CTRL_INIT_DONE),
//      and executes HFI SYS_INIT + SYS_GET_PROPERTY(IMAGE_VERSION) handshake.
//
// No global C++ constructors (zero __DATA,__mod_init_func).

#include "NabuVideoProbe.h"
#include "NabuHwLocks.h"
#include "NabuVenusHfi.h"
#include "QcomMdt.h"
#include "QcomRpmh.h"
#include "QcomScm.h"
#include "Sm8150VideoCc.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <IOKit/IOService.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdarg.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int nabu_modem_addon_ready(void);
int nabu_modem_fw_open(const char *path, void **handle_out, uint64_t *size_out);
int nabu_modem_fw_read(void *handle, uint64_t offset, void *to, size_t length);
void nabu_modem_fw_close(void *handle);
}

static char gNabuVideoStatus[512] = "stage=disabled";

namespace {

// ---- SM8150 Physical Addresses & Constants ----
constexpr uint64_t kCmdDbBase       = 0x85f20000ULL;
constexpr uint32_t kCmdDbSize       = 0x00020000u;

constexpr uint64_t kAppsRscBase     = 0x18220000ULL;
constexpr uint32_t kAppsRscSize     = 0x00010000u;
constexpr uint32_t kRscTcsOffset    = 0x00000d00u;
constexpr uint32_t kRscTcsIndex     = 1u;  // CRITICAL 900E RULE: TCS 1 ONLY (TCS 0=GPU, TCS 2=SLEEP)

constexpr uint64_t kVenusMmioBase   = 0x0aa00000ULL;
constexpr uint32_t kVenusMmioSize   = 0x00100000u;

// SM8150 nabu venus_mem carveout (sm8150-xiaomi-nabu.dts: memory@97600000, 5 MiB)
constexpr uint64_t kVenusMemBase    = 0x97600000ULL;
constexpr uint64_t kVenusMemSize    = 0x00500000ULL;
constexpr uint32_t kPasIdVenus      = 9u;

// QCOM SCM Video VAR & Remote State (Linux qcom_scm.h / qcom_scm.c)
constexpr uint32_t kScmSvcBoot            = 0x01u;
constexpr uint32_t kScmBootSetRemoteState = 0x0au;
constexpr uint32_t kScmMpVideoVar         = 0x08u;

// SM8150 Venus non-secure / CP address ranges (matches IOVA 0x25800000..0xe0000000)
constexpr uint32_t kVenusCpStart         = 0x00000000u;
constexpr uint32_t kVenusCpSize          = 0x25800000u;
constexpr uint32_t kVenusCpNonPixelStart = 0x01000000u;
constexpr uint32_t kVenusCpNonPixelSize  = 0x24800000u;

constexpr const char *kVenusFwPath = "/private/var/ngpu/fw/venus.mbn";

// Linux drivers/media/platform/qcom/venus/hfi_venus_io.h
constexpr uint32_t kVenusCpuBase               = 0x000c0000u;
constexpr uint32_t kVenusCpuCsBase             = kVenusCpuBase + 0x12000u;  // 0x0d2000
constexpr uint32_t kVenusCpuIcBase             = kVenusCpuBase + 0x1f000u;  // 0x0df000

constexpr uint32_t kVenusCpuCsA2hSoftIntClr    = kVenusCpuCsBase + 0x1cu;
constexpr uint32_t kVenusVidcCtrlInit          = kVenusCpuCsBase + 0x48u;
constexpr uint32_t kVenusCpuCsSciaCmdArg0      = kVenusCpuCsBase + 0x4cu;
constexpr uint32_t kVenusCpuCsSciaCmdArg1      = kVenusCpuCsBase + 0x50u;
constexpr uint32_t kVenusCpuCsSciaCmdArg2      = kVenusCpuCsBase + 0x54u;
constexpr uint32_t kVenusSfrAddr               = kVenusCpuCsBase + 0x5cu;
constexpr uint32_t kVenusUcRegionAddr          = kVenusCpuCsBase + 0x64u;
constexpr uint32_t kVenusUcRegionSize          = kVenusCpuCsBase + 0x68u;

constexpr uint32_t kVenusCpuIcSoftInt          = kVenusCpuIcBase + 0x18u;
constexpr uint32_t kVenusCpuIcSoftIntH2aBit    = (1u << 15);  // 0x8000 (SM8150 AR50 V4)

constexpr uint32_t kVenusWrapperBase           = 0x000e0000u;
constexpr uint32_t kVenusWrapperHwVersion      = kVenusWrapperBase + 0x0000u;
constexpr uint32_t kVenusWrapperIntrStatus     = kVenusWrapperBase + 0x000cu;
constexpr uint32_t kVenusWrapperIntrMask       = kVenusWrapperBase + 0x0010u;
constexpr uint32_t kVenusWrapperIntrClear      = kVenusWrapperBase + 0x0014u;
constexpr uint32_t kVenusWrapperPowerStatus    = kVenusWrapperBase + 0x0044u;
constexpr uint32_t kVenusWrapperVcodec0PwrStat = kVenusWrapperBase + 0x0090u;
constexpr uint32_t kVenusWrapperCpuStatus      = kVenusWrapperBase + 0x2014u;

constexpr uint32_t kVenusIntrVcodecMask        = 0x08u;
constexpr uint32_t kVenusIntrA2hWdMask         = 0x10u;

// apps_smmu (ARM SMMUv2 / QSMMUv500)
// SM8150 V2 (sm8150-v2.dtsi & msm-arm-smmu-sm8150-v2.dtsi on nabu):
//   mnoc_sf_0_tbu stream-id-range = <0x2000 0x400>
//   venus_ns:            <&apps_smmu 0x2300 0x60>
//   venus_sec_bitstream: <&apps_smmu 0x2301 0x04>
//   venus_sec_pixel:     <&apps_smmu 0x2303 0x20>
//   venus_sec_non_pixel: <&apps_smmu 0x2304 0x60>
constexpr uint64_t kAppsSmmuBase      = 0x15000000ULL;
constexpr uint32_t kAppsSmmuSize      = 0x00100000u;
constexpr uint32_t kVenusNsSid        = 0x2300u;
constexpr uint32_t kVenusNsSidMask    = 0x0060u;
constexpr uint32_t kVenusNsSmrVal     = (1u << 31) | (kVenusNsSidMask << 16) | kVenusNsSid;
constexpr uint32_t kVenusNsSmrNoMask  = (1u << 31) | kVenusNsSid;

// RPMh regulator nominal level (rpmh-regulator-levels.h: LOW_SVS=64, SVS=128, NOM=256)
constexpr uint32_t kMmcxTargetLevel = 256u;
// BCM TCS vote: commit=1 (bit 30), valid=1 (bit 29), vote_x=1 (bits 27:14), vote_y=1 (bits 13:0)
constexpr uint32_t kBcmActiveVote   = (1u << 30) | (1u << 29) | (1u << 14) | 1u;

struct MmioWin {
    IOMemoryMap *map;
    volatile uint8_t *va;
    uint32_t size;
};

struct SmmuPtPage {
    IOBufferMemoryDescriptor *desc;
    uint64_t *va;
    uint64_t pa;
};

struct VenusSmmuState {
    bool ready;
    uint32_t bank;
    uint32_t slot;
    uint32_t globalPages;
    uint32_t cbOff;
    SmmuPtPage l1;
    static constexpr uint32_t kMaxSubTables = 512u;
    SmmuPtPage sub[kMaxSubTables];
    uint32_t subCount;
};

struct IovaSpan {
    uint32_t start;
    uint32_t size;
};

constexpr uint32_t kVenusIovaBase = 0x25900000u;
constexpr uint32_t kVenusIovaEnd  = 0xd0000000u;
constexpr uint32_t kMaxIovaFree   = 128u;

static uint32_t gProbeStarted = 0;
static VenusSmmuState gVenusSmmu = {};
static IOBufferMemoryDescriptor *gVenusHfiDmaDesc = nullptr;
static nabu_venus_hfi_t gVenusHfi = {};
static MmioWin gVenusMmio = {};
static volatile uint32_t gVenusReady = 0;
static IOLock *gIovaLock = nullptr;
static IovaSpan gIovaFree[kMaxIovaFree] = {};
static uint32_t gIovaFreeCount = 0;
static bool gIovaInited = false;
static char gLastSfr[128] = "<none>";
static uint32_t gLastSmmuFsr = 0;
static uint64_t gLastSmmuFar = 0;
static uint32_t gLastSmmuCb = 0xffffffffu;
static uint32_t gLastSmmuSlot = 0xffffffffu;
static uint32_t gLastSmmuSmrVal = 0;
static uint32_t gLastSmmuRbSmr = 0;
static uint32_t gLastSmmuRbS2cr = 0;
static uint32_t gLastSmmuRbSctlr = 0;
static char gLastSmmuErr[128] = "";
static char gLastPasErr[96] = "";
static char gLastFwVer[128] = "<none>";
static uint32_t gLastHwVer = 0;

static void setVideoStatus(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void setVideoStatus(const char *fmt, ...) {
    char tmp[sizeof(gNabuVideoStatus)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);
    tmp[sizeof(tmp) - 1u] = '\0';
    memcpy(gNabuVideoStatus, tmp, sizeof(gNabuVideoStatus));
    __asm__ volatile("dmb ishst" ::: "memory");
    if (IOService *res = IOService::getResourceService()) {
        res->setProperty("NabuVideoStatus", gNabuVideoStatus);
    }
}

static inline uint64_t nowUs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000ULL;
}

static inline uint64_t nowMs() {
    return nowUs() / 1000ULL;
}

static bool mapMmio(MmioWin &w, uint64_t phys, uint32_t size,
                    IOOptionBits cache = kIOMapInhibitCache) {
    w = {};
    const uint64_t granule = PAGE_SIZE;
    const uint64_t off = phys & (granule - 1u);
    const uint64_t span = (static_cast<uint64_t>(size) + off + granule - 1u) & ~(granule - 1u);
    IODeviceMemory *mem = IODeviceMemory::withRange(phys - off, span);
    w.map = mem ? mem->map(kIOMapAnywhere | cache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress() + off) : nullptr;
    w.size = size;
    return w.va != nullptr;
}

static void unmapMmio(MmioWin &w) {
    if (w.map) {
        w.map->release();
        w.map = nullptr;
    }
    w.va = nullptr;
    w.size = 0;
}

static inline uint32_t rd32(const MmioWin &w, uint32_t off) {
    __asm__ volatile("dsb ld" ::: "memory");
    const uint32_t v = *reinterpret_cast<const volatile uint32_t *>(w.va + off);
    __asm__ volatile("dsb ld" ::: "memory");
    return v;
}

static inline void wr32(const MmioWin &w, uint32_t off, uint32_t v) {
    __asm__ volatile("dsb st" ::: "memory");
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = v;
    __asm__ volatile("dsb st" ::: "memory");
}

static void cleanInvToPoc(const void *addr, size_t len) {
    if (!addr || !len) return;
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    const uintptr_t begin = reinterpret_cast<uintptr_t>(addr) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(addr) + len;
    for (uintptr_t p = begin; p < end; p += line) {
        __asm__ volatile("dc civac, %0" :: "r"(p) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void hfiCacheClean(void *, const void *addr, size_t len) {
    cleanInvToPoc(addr, len);
}

static void hfiCacheInv(void *, void *addr, size_t len) {
    cleanInvToPoc(addr, len);
}

// WC/Device-safe memory helpers (no dc zva, no folded memcpy/bzero).
static void wcZero(volatile uint8_t *dst, size_t len) {
    while (len && (reinterpret_cast<uintptr_t>(dst) & 7u)) {
        *dst++ = 0;
        --len;
    }
    volatile uint64_t *d64 = reinterpret_cast<volatile uint64_t *>(dst);
    while (len >= 8u) {
        *d64++ = 0ULL;
        len -= 8u;
    }
    dst = reinterpret_cast<volatile uint8_t *>(d64);
    while (len) {
        *dst++ = 0;
        --len;
    }
    __asm__ volatile("" ::: "memory");
}

static void wcCopy(volatile uint8_t *dst, const uint8_t *src, size_t len) {
    while (len && (reinterpret_cast<uintptr_t>(dst) & 7u)) {
        *dst++ = *src++;
        --len;
    }
    volatile uint64_t *d64 = reinterpret_cast<volatile uint64_t *>(dst);
    while (len >= 8u) {
        uint64_t v = 0;
        memcpy(&v, src, sizeof(v));
        *d64++ = v;
        src += 8u;
        len -= 8u;
    }
    dst = reinterpret_cast<volatile uint8_t *>(d64);
    while (len) {
        *dst++ = *src++;
        --len;
    }
    __asm__ volatile("" ::: "memory");
}

// ---- Serialized SMC64 calls under nabu_scm_lock() ----
struct ScmReply {
    int64_t transport;
    int64_t result;
    uint64_t elapsedUs;
    uint32_t calls;
    uint32_t interrupted;
    uint32_t busy;
    bool timedOut;
};

static ScmReply scmCallEx(uint32_t fn, uint32_t arginfo,
                          uint64_t a0, uint64_t a1, uint64_t a2, uint64_t a3) {
    const uint64_t startUs = nowUs();
    constexpr uint64_t kTimeoutUs = 10000000ULL;
    constexpr uint32_t kMaxResumes = 100000u;
    constexpr uint32_t kMaxBusy = 20u;

    ScmReply rep = {};
    rep.transport = -1;

    for (uint32_t busyTry = 0; busyTry <= kMaxBusy; ++busyTry) {
        uint64_t curFn = fn;
        uint64_t session = 0;
        uint32_t resumes = 0;

        nabu_scm_lock();
        for (;;) {
            register uint64_t x0 __asm__("x0") = curFn;
            register uint64_t x1 __asm__("x1") = arginfo;
            register uint64_t x2 __asm__("x2") = a0;
            register uint64_t x3 __asm__("x3") = a1;
            register uint64_t x4 __asm__("x4") = a2;
            register uint64_t x5 __asm__("x5") = a3;
            register uint64_t x6 __asm__("x6") = session;
            register uint64_t x7 __asm__("x7") = 0;
            __asm__ volatile(
                "dsb sy\n\tsmc #0\n\tisb"
                : "+r"(x0), "+r"(x1), "+r"(x2), "+r"(x3), "+r"(x4), "+r"(x5), "+r"(x6), "+r"(x7)
                :
                : "x8", "x9", "x10", "x11", "x12", "x13", "x14", "x15", "x16", "x17", "memory", "cc");
            rep.calls++;
            rep.transport = static_cast<int32_t>(x0);
            rep.result = static_cast<int32_t>(x1);
            rep.elapsedUs = nowUs() - startUs;

            if (x0 == static_cast<uint64_t>(QCOM_SCM_INTERRUPTED)) {
                rep.interrupted++;
                if (++resumes >= kMaxResumes || rep.elapsedUs >= kTimeoutUs) {
                    rep.timedOut = true;
                    break;
                }
                curFn = QCOM_SCM_INTERRUPTED;
                session = x6;
                continue;
            }
            break;
        }
        nabu_scm_unlock();

        if (rep.timedOut) break;
        if (rep.transport == QCOM_SCM_V2_EBUSY) {
            if (busyTry == kMaxBusy || rep.elapsedUs >= kTimeoutUs) {
                rep.timedOut = true;
                break;
            }
            rep.busy++;
            IOSleep(30);
            continue;
        }
        break;
    }

    IOLog("NabuVideo: SMC fn=0x%08x info=0x%x args=(0x%llx,0x%llx,0x%llx,0x%llx) -> x0=%lld x1=%lld calls=%u intr=%u us=%llu%s\n",
          fn, arginfo, (unsigned long long)a0, (unsigned long long)a1,
          (unsigned long long)a2, (unsigned long long)a3,
          (long long)rep.transport, (long long)rep.result, rep.calls, rep.interrupted,
          (unsigned long long)rep.elapsedUs, rep.timedOut ? " TIMEOUT" : "");
    return rep;
}

static bool scmOk(const ScmReply &r) {
    return !r.timedOut && r.transport == 0 && r.result == 0;
}

// ---- Wait for gpuaddon + /private/var/ngpu/fw/venus.mbn ----
static int waitForVenusFirmware(void **fwHandle, uint64_t *fwSize) {
    for (unsigned s = 0; s < 180; s += 2) {
        if (nabu_modem_addon_ready()) break;
        if (s == 0 || (s % 20) == 0) {
            IOLog("NabuVideo: waiting for gpuaddon install (%us)...\n", s);
        }
        IOSleep(2000);
    }

    static const uint32_t kBackoffSec[] = {1, 2, 4, 8, 16, 30, 30};
    int rc = 0;
    for (unsigned attempt = 0;; ++attempt) {
        rc = nabu_modem_fw_open(kVenusFwPath, fwHandle, fwSize);
        if (rc == 0) {
            IOLog("NabuVideo: opened %s (%llu bytes, attempt=%u)\n",
                  kVenusFwPath, (unsigned long long)*fwSize, attempt + 1u);
            return 0;
        }
        if (attempt >= sizeof(kBackoffSec) / sizeof(kBackoffSec[0])) {
            IOLog("NabuVideo: failed to open %s after backoff (rc=%d)\n", kVenusFwPath, rc);
            return rc;
        }
        IOLog("NabuVideo: %s not ready (rc=%d), retry in %us\n", kVenusFwPath, rc, kBackoffSec[attempt]);
        IOSleep(kBackoffSec[attempt] * 1000u);
    }
}

static int mdtReadCb(void *ctx, uint64_t offset, void *to, size_t length) {
    return nabu_modem_fw_read(ctx, offset, to, length);
}

// ---- RPMh TCS 1 (shared with Modem/Wi-Fi via nabu_rpmh_tcs1_lock) ----
static bool rpmhSendTcs1Locked(const MmioWin &rscW, const uint32_t *addrs,
                               const uint32_t *vals, unsigned count, const char *label) {
    if (!count || count > 4u) return false;

    const uint32_t tcsBase = kRscTcsOffset + kRscTcsIndex * 672u;
    const uint32_t tcsBit  = 1u << kRscTcsIndex;

    const uint32_t control = rd32(rscW, tcsBase + 0x14u);
    const uint32_t ctrlSeq[3] = {
        control & ~(1u << 24),
        control & ~((1u << 24) | (1u << 16)),
        (1u << 16),
    };
    for (unsigned step = 0; step < 3u; ++step) {
        const uint32_t target = ctrlSeq[step];
        wr32(rscW, tcsBase + 0x14u, target);
        bool ok = false;
        uint32_t obs = 0;
        for (unsigned i = 0; i < 1000u; ++i) {
            obs = rd32(rscW, tcsBase + 0x14u);
            if (obs == target) {
                ok = true;
                break;
            }
            IODelay(1);
        }
        if (!ok) {
            IOLog("NabuVideo: RPMh TCS%u %s ctrl step=%u timeout want=0x%08x got=0x%08x\n",
                  kRscTcsIndex, label, step, target, obs);
            return false;
        }
    }

    wr32(rscW, kRscTcsOffset + 0x08u, tcsBit);
    wr32(rscW, kRscTcsOffset + 0x00u, rd32(rscW, kRscTcsOffset + 0x00u) | tcsBit);

    for (unsigned c = 0; c < count; ++c) {
        wr32(rscW, tcsBase + 0x30u + c * 20u, 0x10108u);  // MSGID_WRITE_RESPONSE
        wr32(rscW, tcsBase + 0x34u + c * 20u, addrs[c]);
        wr32(rscW, tcsBase + 0x38u + c * 20u, vals[c]);
    }

    const uint32_t mask = (1u << count) - 1u;
    wr32(rscW, tcsBase + 0x10u, mask);                    // wait_for_cmpl
    wr32(rscW, tcsBase + 0x1cu, mask);                    // cmd_enable
    wr32(rscW, tcsBase + 0x14u, (1u << 16) | (1u << 24)); // AMC | TRIGGER

    constexpr uint32_t kCmdDoneMask = (1u << 8) | (1u << 16);
    bool irqDone = false;
    bool cmdOk = false;
    for (unsigned i = 0; i < 10000u; ++i) {
        irqDone = (rd32(rscW, kRscTcsOffset + 0x04u) & tcsBit) != 0u;
        bool allDone = true;
        for (unsigned c = 0; c < count; ++c) {
            if ((rd32(rscW, tcsBase + 0x3cu + c * 20u) & kCmdDoneMask) != kCmdDoneMask) {
                allDone = false;
                break;
            }
        }
        cmdOk = allDone;
        if (irqDone || cmdOk) break;
        IODelay(10);
    }

    if (irqDone && !cmdOk) {
        cmdOk = true;
        for (unsigned c = 0; c < count; ++c) {
            bool ok = false;
            for (unsigned i = 0; i < 1000u; ++i) {
                if ((rd32(rscW, tcsBase + 0x3cu + c * 20u) & kCmdDoneMask) == kCmdDoneMask) {
                    ok = true;
                    break;
                }
                IODelay(1);
            }
            if (!ok) cmdOk = false;
        }
    }

    wr32(rscW, tcsBase + 0x1cu, 0u);
    wr32(rscW, kRscTcsOffset + 0x08u, tcsBit);

    IOLog("NabuVideo: RPMh TCS%u %s count=%u irq_done=%u cmd_ok=%u\n",
          kRscTcsIndex, label, count, irqDone ? 1u : 0u, cmdOk ? 1u : 0u);
    return cmdOk;
}

static bool voteMmcxAndBcms() {
    MmioWin dbW = {};
    if (!mapMmio(dbW, kCmdDbBase, kCmdDbSize)) {
        IOLog("NabuVideo: failed to map cmd-db @ 0x%llx\n", (unsigned long long)kCmdDbBase);
        return false;
    }
    uint8_t *copy = static_cast<uint8_t *>(IOMallocData(kCmdDbSize));
    if (!copy) {
        unmapMmio(dbW);
        return false;
    }
    for (uint32_t i = 0; i < kCmdDbSize; i += 4u) {
        const uint32_t w = rd32(dbW, i);
        memcpy(copy + i, &w, 4u);
    }
    unmapMmio(dbW);

    QcomRpmhResource mmcxRes = {};
    QcomRpmhResource mm3Res  = {};
    QcomRpmhResource mm2Res  = {};
    const int rcMmcx = qcom_cmd_db_find(copy, kCmdDbSize, "mmcx.lvl", &mmcxRes);
    const int rcMm3  = qcom_cmd_db_find(copy, kCmdDbSize, "MM3",      &mm3Res);
    const int rcMm2  = qcom_cmd_db_find(copy, kCmdDbSize, "MM2",      &mm2Res);
    IOFreeData(copy, kCmdDbSize);

    if (rcMmcx != QcomRpmhOk) {
        IOLog("NabuVideo: cmd-db mmcx.lvl lookup failed rc=%d\n", rcMmcx);
        return false;
    }
    uint32_t mmcxIdx = 0;
    if (qcom_rpmh_level_index(&mmcxRes, kMmcxTargetLevel, &mmcxIdx) != QcomRpmhOk) {
        IOLog("NabuVideo: mmcx.lvl level index lookup failed (lvls=%u)\n", mmcxRes.level_count);
        return false;
    }

    uint32_t addrs[3] = {};
    uint32_t vals[3]  = {};
    unsigned count = 0;
    addrs[count] = mmcxRes.address;
    vals[count]  = mmcxIdx;
    count++;

    if (rcMm3 == QcomRpmhOk && mm3Res.address != 0u) {
        addrs[count] = mm3Res.address;
        vals[count]  = kBcmActiveVote;
        count++;
    }
    if (rcMm2 == QcomRpmhOk && mm2Res.address != 0u) {
        addrs[count] = mm2Res.address;
        vals[count]  = kBcmActiveVote;
        count++;
    }

    IOLog("NabuVideo: cmd-db mmcx.lvl=0x%x idx=%u(lvl=%u) MM3=0x%x(rc=%d) MM2=0x%x(rc=%d)\n",
          mmcxRes.address, mmcxIdx, mmcxRes.levels[mmcxIdx],
          mm3Res.address, rcMm3, mm2Res.address, rcMm2);

    MmioWin rscW = {};
    if (!mapMmio(rscW, kAppsRscBase, kAppsRscSize)) {
        IOLog("NabuVideo: failed to map apps_rsc @ 0x%llx\n", (unsigned long long)kAppsRscBase);
        return false;
    }

    nabu_rpmh_tcs1_lock();
    const bool ok = rpmhSendTcs1Locked(rscW, addrs, vals, count, "MMCX+MM3/MM2");
    nabu_rpmh_tcs1_unlock();

    unmapMmio(rscW);
    return ok;
}

// ---- Sm8150VideoCc MMIO bridge ----
struct VideoCcCtx {
    MmioWin gccW;
    MmioWin vccW;
};

static uint32_t vccGccRead32(void *ctx, uint32_t off) {
    return rd32(static_cast<VideoCcCtx *>(ctx)->gccW, off);
}
static void vccGccWrite32(void *ctx, uint32_t off, uint32_t val) {
    wr32(static_cast<VideoCcCtx *>(ctx)->gccW, off, val);
}
static uint32_t vccRead32(void *ctx, uint32_t off) {
    return rd32(static_cast<VideoCcCtx *>(ctx)->vccW, off);
}
static void vccWrite32(void *ctx, uint32_t off, uint32_t val) {
    wr32(static_cast<VideoCcCtx *>(ctx)->vccW, off, val);
}
static void vccUdelay(void *ctx, uint32_t us) {
    (void)ctx;
    IODelay(us);
}

// ---- apps_smmu (0x15000000) 3-level 4KB ARMv8 LPAE page table ----
static bool allocPtPage(SmmuPtPage &pg) {
    pg = {};
    pg.desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        4096u,
        0x0000000ffffff000ULL);
    if (!pg.desc || pg.desc->prepare() != kIOReturnSuccess) {
        if (pg.desc) {
            pg.desc->release();
            pg.desc = nullptr;
        }
        return false;
    }
    pg.va = static_cast<uint64_t *>(pg.desc->getBytesNoCopy());
    IOByteCount segLen = 0;
    pg.pa = pg.desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    if (!pg.va || !pg.pa || (pg.pa & 0xfffULL) || segLen < 4096u) {
        pg.desc->complete();
        pg.desc->release();
        pg = {};
        return false;
    }
    bzero(pg.va, 4096u);
    cleanInvToPoc(pg.va, 4096u);
    return true;
}

static uint64_t *findSubTableVa(uint64_t pa) {
    const uint64_t masked = pa & 0x0000fffffffff000ULL;
    for (uint32_t i = 0; i < gVenusSmmu.subCount; ++i) {
        if (gVenusSmmu.sub[i].pa == masked) {
            return gVenusSmmu.sub[i].va;
        }
    }
    return nullptr;
}

static uint64_t *getOrAllocNextTable(uint64_t *parentTable, uint32_t idx) {
    const uint64_t entry = parentTable[idx];
    if ((entry & 0x3ULL) == 0x3ULL) {
        return findSubTableVa(entry);
    }
    if (gVenusSmmu.subCount >= VenusSmmuState::kMaxSubTables) {
        return nullptr;
    }
    SmmuPtPage pg = {};
    if (!allocPtPage(pg)) {
        return nullptr;
    }
    gVenusSmmu.sub[gVenusSmmu.subCount++] = pg;
    parentTable[idx] = (pg.pa & 0x0000fffffffff000ULL) | 0x3ULL;  // valid table descriptor
    cleanInvToPoc(&parentTable[idx], sizeof(uint64_t));
    return pg.va;
}

static void smmuInvalidateTlbLocked(const MmioWin &smmu, uint64_t iova, uint64_t size) {
    constexpr uint32_t kCbTlbiVa   = 0x600u;
    constexpr uint32_t kCbTlbiAsid = 0x610u;
    constexpr uint32_t kCbTlbSync  = 0x7f0u;
    constexpr uint32_t kCbTlbStat  = 0x7f4u;

    const uint32_t cbOff = gVenusSmmu.cbOff;
    const uint64_t pages = size >> 12;
    if (pages > 0 && pages <= 16u) {
        for (uint64_t p = 0; p < pages; ++p) {
            const uint32_t vaPage = static_cast<uint32_t>((iova + (p << 12)) >> 12);
            wr32(smmu, cbOff + kCbTlbiVa, vaPage);
        }
    } else {
        wr32(smmu, cbOff + kCbTlbiAsid, 0u);
    }
    wr32(smmu, cbOff + kCbTlbSync, 0u);
    for (unsigned i = 0; i < 1000u && (rd32(smmu, cbOff + kCbTlbStat) & 1u); ++i) {
        IODelay(10);
    }
}

static bool nabuVenusSmmuMap(uint64_t iova, uint64_t phys, uint64_t size, bool rw) {
    if (!gVenusSmmu.ready || !size || (iova & 0xfffULL) || (phys & 0xfffULL) || (size & 0xfffULL)) {
        return false;
    }
    if (iova >= (1ULL << 36) || size > (1ULL << 36) - iova) {
        return false;
    }

    // AttrIndx=1 (Normal Non-Cacheable, MAIR0[15:8]=0x44), SH=3 (Inner Shareable),
    // AF=1, AP[2:1]=(rw ? 01 : 11), PXN=1, UXN=1, Page=0b11
    const uint64_t leafFlags =
        0x3ULL |
        (1ULL << 2) |
        ((rw ? 1ULL : 3ULL) << 6) |
        (3ULL << 8) |
        (1ULL << 10) |
        (1ULL << 53) |
        (1ULL << 54);

    nabu_apps_smmu_lock();
    bool ok = true;
    for (uint64_t off = 0; off < size; off += 4096u) {
        const uint64_t va = iova + off;
        const uint64_t pa = phys + off;
        const uint32_t l1Idx = static_cast<uint32_t>((va >> 30) & 0x3fu);
        const uint32_t l2Idx = static_cast<uint32_t>((va >> 21) & 0x1ffu);
        const uint32_t l3Idx = static_cast<uint32_t>((va >> 12) & 0x1ffu);

        uint64_t *l2 = getOrAllocNextTable(gVenusSmmu.l1.va, l1Idx);
        if (!l2) {
            ok = false;
            break;
        }
        uint64_t *l3 = getOrAllocNextTable(l2, l2Idx);
        if (!l3) {
            ok = false;
            break;
        }
        l3[l3Idx] = (pa & 0x0000fffffffff000ULL) | leafFlags;
        cleanInvToPoc(&l3[l3Idx], sizeof(uint64_t));
    }

    MmioWin smmu = {};
    if (ok && mapMmio(smmu, kAppsSmmuBase, kAppsSmmuSize)) {
        smmuInvalidateTlbLocked(smmu, iova, size);
        unmapMmio(smmu);
    } else if (ok) {
        ok = false;
    }
    nabu_apps_smmu_unlock();

    IOLog("NabuVideo: SMMU map iova=0x%llx -> phys=0x%llx size=0x%llx rw=%u ok=%u (subtables=%u)\n",
          (unsigned long long)iova, (unsigned long long)phys, (unsigned long long)size,
          rw ? 1u : 0u, ok ? 1u : 0u, gVenusSmmu.subCount);
    return ok;
}

static bool nabuVenusSmmuUnmap(uint64_t iova, uint64_t size) {
    if (!gVenusSmmu.ready || !size || (iova & 0xfffULL) || (size & 0xfffULL)) {
        return false;
    }
    if (iova >= (1ULL << 36) || size > (1ULL << 36) - iova) {
        return false;
    }

    nabu_apps_smmu_lock();
    for (uint64_t off = 0; off < size; off += 4096u) {
        const uint64_t va = iova + off;
        const uint32_t l1Idx = static_cast<uint32_t>((va >> 30) & 0x3fu);
        const uint32_t l2Idx = static_cast<uint32_t>((va >> 21) & 0x1ffu);
        const uint32_t l3Idx = static_cast<uint32_t>((va >> 12) & 0x1ffu);

        const uint64_t l1e = gVenusSmmu.l1.va[l1Idx];
        if ((l1e & 0x3ULL) != 0x3ULL) continue;
        uint64_t *l2 = findSubTableVa(l1e);
        if (!l2) continue;
        const uint64_t l2e = l2[l2Idx];
        if ((l2e & 0x3ULL) != 0x3ULL) continue;
        uint64_t *l3 = findSubTableVa(l2e);
        if (!l3) continue;
        l3[l3Idx] = 0ULL;
        cleanInvToPoc(&l3[l3Idx], sizeof(uint64_t));
    }

    MmioWin smmu = {};
    if (mapMmio(smmu, kAppsSmmuBase, kAppsSmmuSize)) {
        smmuInvalidateTlbLocked(smmu, iova, size);
        unmapMmio(smmu);
    }
    nabu_apps_smmu_unlock();
    return true;
}

static void dumpVenusSmmuFault(const char *tag) {
    if (!gVenusSmmu.ready) return;
    constexpr uint32_t kCbFsr    = 0x058u;
    constexpr uint32_t kCbFarLo  = 0x060u;
    constexpr uint32_t kCbFarHi  = 0x064u;
    constexpr uint32_t kCbFsynr0 = 0x068u;

    nabu_apps_smmu_lock();
    MmioWin smmu = {};
    if (mapMmio(smmu, kAppsSmmuBase, kAppsSmmuSize)) {
        const uint32_t fsr    = rd32(smmu, gVenusSmmu.cbOff + kCbFsr);
        const uint32_t farLo  = rd32(smmu, gVenusSmmu.cbOff + kCbFarLo);
        const uint32_t farHi  = rd32(smmu, gVenusSmmu.cbOff + kCbFarHi);
        const uint32_t fsynr0 = rd32(smmu, gVenusSmmu.cbOff + kCbFsynr0);
        const uint64_t far = (static_cast<uint64_t>(farHi) << 32) | farLo;
        gLastSmmuFsr = fsr;
        gLastSmmuFar = far;
        IOLog("NabuVideo: [%s] SMMU cb=%u FSR=0x%08x FAR=0x%llx FSYNR0=0x%08x\n",
              tag, gVenusSmmu.bank, fsr, (unsigned long long)far, fsynr0);
        unmapMmio(smmu);
    }
    nabu_apps_smmu_unlock();
}

static bool setupVenusAppsSmmu() {
    constexpr uint32_t kIdr0       = 0x020u;
    constexpr uint32_t kIdr1       = 0x024u;
    constexpr uint32_t kIdr2       = 0x028u;
    constexpr uint32_t kTlbiAll    = 0x060u;
    constexpr uint32_t kTlbgSync   = 0x070u;
    constexpr uint32_t kTlbgStat   = 0x074u;
    constexpr uint32_t kSmrBase    = 0x800u;
    constexpr uint32_t kS2crBase   = 0xc00u;
    constexpr uint32_t kCbarBase   = 0x1000u;
    constexpr uint32_t kCba2rBase  = 0x1800u;
    constexpr uint32_t kCbSctlr    = 0x000u;
    constexpr uint32_t kCbTcr2     = 0x010u;
    constexpr uint32_t kCbTtbr0    = 0x020u;
    constexpr uint32_t kCbTtbr1    = 0x028u;
    constexpr uint32_t kCbTcr      = 0x030u;
    constexpr uint32_t kCbMair0    = 0x038u;
    constexpr uint32_t kCbMair1    = 0x03cu;
    constexpr uint32_t kCbFsr      = 0x058u;
    constexpr uint32_t kCbTlbiAsid = 0x610u;
    constexpr uint32_t kCbTlbSync  = 0x7f0u;
    constexpr uint32_t kCbTlbStat  = 0x7f4u;

    gLastSmmuErr[0] = '\0';
    gLastSmmuCb = 0xffffffffu;
    gLastSmmuSlot = 0xffffffffu;
    gLastSmmuSmrVal = 0u;
    gLastSmmuRbSmr = 0u;
    gLastSmmuRbS2cr = 0u;
    gLastSmmuRbSctlr = 0u;

    nabu_apps_smmu_lock();

    MmioWin smmu = {};
    if (!mapMmio(smmu, kAppsSmmuBase, kAppsSmmuSize)) {
        nabu_apps_smmu_unlock();
        snprintf(gLastSmmuErr, sizeof(gLastSmmuErr), "map_fail");
        IOLog("NabuVideo: failed to map apps_smmu @ 0x%llx\n", (unsigned long long)kAppsSmmuBase);
        return false;
    }

    const uint32_t idr0 = rd32(smmu, kIdr0);
    const uint32_t idr1 = rd32(smmu, kIdr1);
    const uint32_t idr2 = rd32(smmu, kIdr2);
    const uint32_t numSmr = idr0 & 0xffu;
    const uint32_t numSidBits = (idr0 >> 9) & 0xfu;
    const bool sms = (idr0 & (1u << 27)) != 0u;
    const bool exids = (idr0 & (1u << 8)) != 0u;
    const uint32_t sidWidthMask = (exids || numSidBits >= 16u) ? 0xffffu : ((1u << numSidBits) - 1u);
    const bool page4k = ((idr1 & (1u << 31)) == 0u) && ((idr2 & (1u << 12)) != 0u);
    const uint32_t numCb = idr1 & 0xffu;
    const uint32_t globalPages = 1u << (((idr1 >> 28) & 0x7u) + 1u);

    if (!sms || !page4k || numSmr == 0u || numSmr > 255u || numCb < 2u || numCb > 128u ||
        (globalPages + numCb) * 4096u > kAppsSmmuSize) {
        snprintf(gLastSmmuErr, sizeof(gLastSmmuErr), "geom(0x%x,0x%x,0x%x)", idr0, idr1, idr2);
        IOLog("NabuVideo: unsupported apps_smmu geometry idr0=0x%x idr1=0x%x idr2=0x%x\n",
              idr0, idr1, idr2);
        unmapMmio(smmu);
        nabu_apps_smmu_unlock();
        return false;
    }

    uint64_t usedBanks[2] = {};
    uint32_t slot = 0xffffffffu;
    for (uint32_t i = 0; i < numSmr; ++i) {
        const uint32_t smr = rd32(smmu, kSmrBase + 4u * i);
        if ((smr & (1u << 31)) == 0u) {
            if (slot == 0xffffffffu) slot = i;
            continue;
        }
        const uint32_t s2cr = rd32(smmu, kS2crBase + 4u * i);
        const uint32_t id   = smr & 0xffffu;
        const uint32_t mask = (smr >> 16) & 0x7fffu;
        const bool overlaps = (((kVenusNsSid ^ id) & sidWidthMask & ~(kVenusNsSidMask | mask)) == 0u);
        if (overlaps) {
            if (id == kVenusNsSid && (mask == kVenusNsSidMask || mask == 0u)) {
                slot = i;
                IOLog("NabuVideo: reusing existing SMR[%u]=0x%08x (old S2CR=0x%08x)\n", i, smr, s2cr);
            } else {
                snprintf(gLastSmmuErr, sizeof(gLastSmmuErr), "conflict_smr[%u]=0x%08x", i, smr);
                IOLog("NabuVideo: SID 0x%x/0x%x conflicts with SMR[%u]=0x%08x, refusing\n",
                      kVenusNsSid, kVenusNsSidMask, i, smr);
                unmapMmio(smmu);
                nabu_apps_smmu_unlock();
                return false;
            }
        } else if (((s2cr >> 16) & 3u) == 0u) {
            const uint32_t b = s2cr & 0xffu;
            if (b < 128u) usedBanks[b / 64u] |= 1ULL << (b % 64u);
        }
    }

    if (slot == 0xffffffffu) {
        snprintf(gLastSmmuErr, sizeof(gLastSmmuErr), "no_free_smr(%u)", numSmr);
        IOLog("NabuVideo: no free SMR slot in apps_smmu (num_smr=%u)\n", numSmr);
        unmapMmio(smmu);
        nabu_apps_smmu_unlock();
        return false;
    }

    uint32_t bank = 0xffffffffu;
    for (uint32_t b = numCb; b-- > 1u;) {
        if ((usedBanks[b / 64u] >> (b % 64u)) & 1ULL) continue;
        const uint32_t cbOff = (globalPages + b) * 4096u;
        const uint32_t sctlr = rd32(smmu, cbOff + kCbSctlr);
        const uint32_t cbar  = rd32(smmu, kCbarBase + 4u * b);
        const uint32_t cba2r = rd32(smmu, kCba2rBase + 4u * b);
        if (sctlr == 0u && cbar == 0u && cba2r == 0u) {
            bank = b;
            break;
        }
    }
    if (bank == 0xffffffffu) {
        for (uint32_t b = numCb; b-- > 1u;) {
            if ((usedBanks[b / 64u] >> (b % 64u)) & 1ULL) continue;
            const uint32_t cbOff = (globalPages + b) * 4096u;
            if ((rd32(smmu, cbOff + kCbSctlr) & 1u) == 0u) {
                bank = b;
                break;
            }
        }
    }
    if (bank == 0xffffffffu) {
        IOLog("NabuVideo: no free context bank in apps_smmu (num_cb=%u)\n", numCb);
        unmapMmio(smmu);
        nabu_apps_smmu_unlock();
        return false;
    }

    if (!gVenusSmmu.l1.desc && !allocPtPage(gVenusSmmu.l1)) {
        IOLog("NabuVideo: failed to allocate 4K SMMU L1 page table\n");
        unmapMmio(smmu);
        nabu_apps_smmu_unlock();
        return false;
    }

    const uint32_t oas = (idr2 >> 4) & 7u;
    const uint32_t cbOff = (globalPages + bank) * 4096u;
    const uint64_t tablePa = gVenusSmmu.l1.pa;

    wr32(smmu, cbOff + kCbSctlr, 0u);
    wr32(smmu, kCba2rBase + 4u * bank, 1u);                                      // VA64
    wr32(smmu, kCbarBase  + 4u * bank, (1u << 16) | (0xfu << 12) | (3u << 8));   // S1TransS2Bypass
    wr32(smmu, cbOff + kCbTcr2, oas | (7u << 15));
    wr32(smmu, cbOff + kCbTcr, 28u | (1u << 8) | (1u << 10) | (3u << 12) | (1u << 23));
    wr32(smmu, cbOff + kCbTtbr0, static_cast<uint32_t>(tablePa));
    wr32(smmu, cbOff + kCbTtbr0 + 4u, static_cast<uint32_t>(tablePa >> 32));
    wr32(smmu, cbOff + kCbTtbr1, 0u);
    wr32(smmu, cbOff + kCbTtbr1 + 4u, 0u);
    wr32(smmu, cbOff + kCbMair0, 0x000044ffu);  // Attr0=WB-WA(0xff), Attr1=NC(0x44)
    wr32(smmu, cbOff + kCbMair1, 0u);

    wr32(smmu, cbOff + kCbTlbiAsid, 0u);
    wr32(smmu, cbOff + kCbTlbSync, 0u);
    for (unsigned i = 0; i < 1000u && (rd32(smmu, cbOff + kCbTlbStat) & 1u); ++i) IODelay(10);

    wr32(smmu, cbOff + kCbFsr, rd32(smmu, cbOff + kCbFsr));
    wr32(smmu, cbOff + kCbSctlr, 1u | (1u << 1) | (1u << 2) | (1u << 5) | (1u << 12));

    wr32(smmu, kS2crBase + 4u * slot, bank & 0xffu);
    uint32_t wantSmr = kVenusNsSmrVal;
    wr32(smmu, kSmrBase  + 4u * slot, wantSmr);
    wr32(smmu, kTlbiAll, 0u);
    wr32(smmu, kTlbgSync, 0u);
    for (unsigned i = 0; i < 1000u && (rd32(smmu, kTlbgStat) & 1u); ++i) IODelay(10);

    uint32_t rbSmr = rd32(smmu, kSmrBase + 4u * slot);
    if (rbSmr != wantSmr) {
        IOLog("NabuVideo: apps_smmu SMR[%u] write 0x%08x read back 0x%08x, trying mask=0 (0x%08x)\n",
              slot, wantSmr, rbSmr, kVenusNsSmrNoMask);
        wantSmr = kVenusNsSmrNoMask;
        wr32(smmu, kSmrBase + 4u * slot, wantSmr);
        wr32(smmu, kTlbiAll, 0u);
        wr32(smmu, kTlbgSync, 0u);
        for (unsigned i = 0; i < 1000u && (rd32(smmu, kTlbgStat) & 1u); ++i) IODelay(10);
        rbSmr = rd32(smmu, kSmrBase + 4u * slot);
    }
    const uint32_t rbS2cr  = rd32(smmu, kS2crBase + 4u * slot);
    const uint32_t rbSctlr = rd32(smmu, cbOff + kCbSctlr);

    unmapMmio(smmu);
    nabu_apps_smmu_unlock();

    gLastSmmuCb = bank;
    gLastSmmuSlot = slot;
    gLastSmmuSmrVal = wantSmr;
    gLastSmmuRbSmr = rbSmr;
    gLastSmmuRbS2cr = rbS2cr;
    gLastSmmuRbSctlr = rbSctlr;

    const bool ok = (rbSmr == wantSmr) && ((rbS2cr & 0xffu) == bank) && ((rbSctlr & 1u) != 0u);
    if (ok) {
        gVenusSmmu.ready = true;
        gVenusSmmu.bank = bank;
        gVenusSmmu.slot = slot;
        gVenusSmmu.globalPages = globalPages;
        gVenusSmmu.cbOff = cbOff;
    }

    IOLog("NabuVideo: apps_smmu cb=%u smr[%u]=0x%08x (want=0x%08x) s2cr=0x%08x sctlr=0x%08x ttbr0=0x%llx ok=%u\n",
          bank, slot, rbSmr, wantSmr, rbS2cr, rbSctlr, (unsigned long long)tablePa, ok ? 1u : 0u);
    return ok;
}

// ---- PAS_ID=9 Venus Firmware Boot (venus_mem 0x97600000, 5 MiB) ----
static bool bootVenusPas(void *fwHandle, uint64_t fwSize, bool doVideoVarAndRemoteState) {
    QcomMdtImage mdt = {};
    const int prc = qcom_mdt_parse(&mdt, fwSize, mdtReadCb, fwHandle);
    if (prc != QcomMdtOk) {
        IOLog("NabuVideo: qcom_mdt_parse(venus.mbn) failed rc=%d\n", prc);
        return false;
    }

    unsigned loadCount = 0;
    for (unsigned i = 0; i < mdt.count; ++i) {
        if (mdt.segment[i].load) loadCount++;
    }
    const uint64_t span = qcom_mdt_span(&mdt);
    const uint64_t metaRaw = qcom_mdt_metadata_size(&mdt);
    const uint64_t metaAligned = (metaRaw + 0xfffULL) & ~0xfffULL;
    IOLog("NabuVideo: venus.mbn parsed phnum=%u load=%u reloc=%u lo=0x%llx hi=0x%llx span=0x%llx meta=0x%llx(aligned 0x%llx)\n",
          mdt.count, loadCount, mdt.relocatable,
          (unsigned long long)mdt.min_address, (unsigned long long)mdt.max_address,
          (unsigned long long)span, (unsigned long long)metaRaw, (unsigned long long)metaAligned);
    if (!span || span > kVenusMemSize || (span & 0xfffULL)) {
        IOLog("NabuVideo: unsafe venus span=0x%llx (max=0x%llx)\n",
              (unsigned long long)span, (unsigned long long)kVenusMemSize);
        return false;
    }

    // Query PAS_IS_SUPPORTED(9)
    const ScmReply sup = scmCallEx(
        qcom_scm_fn(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_IS_SUPPORTED),
        qcom_scm_args(1, QCOM_SCM_VAL, 0, 0),
        kPasIdVenus, 0, 0, 0);
    IOLog("NabuVideo: PAS_IS_SUPPORTED(9) -> transport=%lld supported=%lld\n",
          (long long)sup.transport, (long long)sup.result);

    // Allocate 4K-aligned physically contiguous metadata buffer
    IOBufferMemoryDescriptor *metaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        metaAligned,
        0x000000fffffff000ULL);
    if (!metaDesc || metaDesc->prepare() != kIOReturnSuccess) {
        IOLog("NabuVideo: failed to allocate/prepare MDT metadata buffer (%lluB)\n",
              (unsigned long long)metaAligned);
        if (metaDesc) metaDesc->release();
        return false;
    }
    uint8_t *metaVa = static_cast<uint8_t *>(metaDesc->getBytesNoCopy());
    bzero(metaVa, static_cast<size_t>(metaAligned));
    if (qcom_mdt_metadata(&mdt, mdtReadCb, fwHandle, metaVa, metaAligned) != QcomMdtOk) {
        IOLog("NabuVideo: qcom_mdt_metadata read failed\n");
        metaDesc->complete();
        metaDesc->release();
        return false;
    }
    cleanInvToPoc(metaVa, static_cast<size_t>(metaAligned));
    IOByteCount segLen = 0;
    const uint64_t metaPa = metaDesc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    if (!metaPa || (metaPa & 0xfffULL) || segLen < metaAligned || (metaPa >> 40)) {
        IOLog("NabuVideo: invalid MDT metadata PA=0x%llx len=%llu\n",
              (unsigned long long)metaPa, (unsigned long long)segLen);
        metaDesc->complete();
        metaDesc->release();
        return false;
    }

    // 1. PAS_INIT_IMAGE(9, metaPa)
    const ScmReply initRep = scmCallEx(qcom_scm_fn(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_INIT_IMAGE),
                                       qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_RW, 0),
                                       kPasIdVenus, metaPa, 0, 0);
    if (!scmOk(initRep)) {
        snprintf(gLastPasErr, sizeof(gLastPasErr), "init_image(x0=%lld,x1=%lld)",
                 (long long)initRep.transport, (long long)initRep.result);
        IOLog("NabuVideo: PAS_INIT_IMAGE(9) failed\n");
        metaDesc->complete();
        metaDesc->release();
        return false;
    }

    // 2. PAS_MEM_SETUP(9, 0x97600000, 0x500000)
    const ScmReply memRep = scmCallEx(qcom_scm_fn(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_MEM_SETUP),
                                      qcom_scm_args(3, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
                                      kPasIdVenus, kVenusMemBase, span, 0);
    if (!scmOk(memRep)) {
        snprintf(gLastPasErr, sizeof(gLastPasErr), "mem_setup(x0=%lld,x1=%lld)",
                 (long long)memRep.transport, (long long)memRep.result);
        IOLog("NabuVideo: PAS_MEM_SETUP(9, 0x%llx, 0x%llx) failed\n",
              (unsigned long long)kVenusMemBase, (unsigned long long)span);
        metaDesc->complete();
        metaDesc->release();
        return false;
    }

    // 3. WC-map venus_mem (0x97600000, span), zero it, load PT_LOAD segments, dsb sy, UNMAP!
    MmioWin vmemW = {};
    if (!mapMmio(vmemW, kVenusMemBase, static_cast<uint32_t>(span), kIOMapWriteCombineCache)) {
        IOLog("NabuVideo: failed to WC-map venus_mem @ 0x%llx\n", (unsigned long long)kVenusMemBase);
        metaDesc->complete();
        metaDesc->release();
        return false;
    }
    wcZero(vmemW.va, static_cast<size_t>(span));

    constexpr size_t kBounceBytes = 128u * 1024u;
    uint8_t *bounce = static_cast<uint8_t *>(IOMallocData(kBounceBytes));
    int loadRc = bounce ? 0 : -12;
    uint64_t totalCopied = 0;
    for (unsigned i = 0; !loadRc && i < mdt.count; ++i) {
        const QcomMdtSegment &seg = mdt.segment[i];
        if (!seg.load) continue;
        uint64_t at = 0;
        if (qcom_mdt_place(&mdt, i, kVenusMemBase, span, &at) != QcomMdtOk) {
            IOLog("NabuVideo: segment[%u] outside venus_mem (addr=0x%llx mem=0x%llx)\n",
                  i, (unsigned long long)seg.address, (unsigned long long)seg.memory_size);
            loadRc = -7;
            break;
        }
        volatile uint8_t *dst = vmemW.va + at;
        for (uint64_t done = 0; !loadRc && done < seg.file_size;) {
            const size_t n = (seg.file_size - done < kBounceBytes)
                                 ? static_cast<size_t>(seg.file_size - done)
                                 : kBounceBytes;
            if (nabu_modem_fw_read(fwHandle, seg.file_offset + done, bounce, n) != 0) {
                loadRc = -5;
                break;
            }
            wcCopy(dst + done, bounce, n);
            done += n;
            totalCopied += n;
        }
    }
    __asm__ volatile("dsb sy" ::: "memory");
    if (bounce) IOFreeData(bounce, kBounceBytes);
    // CRITICAL 900E-Safety: Unmap venus_mem completely BEFORE PAS_AUTH_AND_RESET(9)!
    unmapMmio(vmemW);

    if (loadRc != 0) {
        IOLog("NabuVideo: venus.mbn segment load failed rc=%d\n", loadRc);
        metaDesc->complete();
        metaDesc->release();
        return false;
    }
    IOLog("NabuVideo: loaded %u venus.mbn segments (%lluB), venus_mem UNMAPPED; calling PAS_AUTH_AND_RESET(9)...\n",
          loadCount, (unsigned long long)totalCopied);

    // 4. PAS_AUTH_AND_RESET(9)
    const ScmReply authRep = scmCallEx(
        qcom_scm_fn(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_AUTH_AND_RESET),
        qcom_scm_args(1, QCOM_SCM_VAL, 0, 0),
        kPasIdVenus, 0, 0, 0);
    metaDesc->complete();
    metaDesc->release();

    if (!scmOk(authRep)) {
        snprintf(gLastPasErr, sizeof(gLastPasErr), "auth_reset(x0=%lld,x1=%lld)",
                 (long long)authRep.transport, (long long)authRep.result);
        IOLog("NabuVideo: PAS_AUTH_AND_RESET(9) FAILED (x0=%lld x1=%lld)\n",
              (long long)authRep.transport, (long long)authRep.result);
        return false;
    }
    IOLog("NabuVideo: PAS_AUTH_AND_RESET(9) SUCCEEDED in %llu us!\n",
          (unsigned long long)authRep.elapsedUs);

    if (!doVideoVarAndRemoteState) {
        IOLog("NabuVideo: stopping before QCOM_SCM_MP_VIDEO_VAR / SET_REMOTE_STATE (mode=2)\n");
        return true;
    }

    // 5. QCOM_SCM_MP_VIDEO_VAR: tell TZ where NS IOVA starts (0x25800000)
    const ScmReply varRep = scmCallEx(
        qcom_scm_fn(QCOM_SCM_SVC_MP, kScmMpVideoVar),
        qcom_scm_args4(4, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL, QCOM_SCM_VAL),
        kVenusCpStart, kVenusCpSize, kVenusCpNonPixelStart, kVenusCpNonPixelSize);
    if (!scmOk(varRep)) {
        snprintf(gLastPasErr, sizeof(gLastPasErr), "video_var(x0=%lld,x1=%lld)",
                 (long long)varRep.transport, (long long)varRep.result);
        IOLog("NabuVideo: QCOM_SCM_MP_VIDEO_VAR failed (x0=%lld x1=%lld), shutting down PAS 9\n",
              (long long)varRep.transport, (long long)varRep.result);
        (void)scmCallEx(qcom_scm_fn(QCOM_SCM_SVC_PIL, QCOM_SCM_PAS_SHUTDOWN),
                        qcom_scm_args(1, QCOM_SCM_VAL, 0, 0), kPasIdVenus, 0, 0, 0);
        return false;
    }

    // 6. QCOM_SCM_BOOT_SET_REMOTE_STATE(resume=1, id=0) (matches Linux venus_set_hw_state)
    const ScmReply rsRep = scmCallEx(
        qcom_scm_fn(kScmSvcBoot, kScmBootSetRemoteState),
        qcom_scm_args(2, QCOM_SCM_VAL, QCOM_SCM_VAL, 0),
        1ULL, 0ULL, 0, 0);
    IOLog("NabuVideo: SET_REMOTE_STATE(1, 0) -> x0=%lld x1=%lld\n",
          (long long)rsRep.transport, (long long)rsRep.result);

    return true;
}

// ---- HFI 4XX Boot + SYS_INIT + SYS_IMAGE_VERSION Handshake ----
static void dumpVenusSfr(const char *tag) {
    char sfrBuf[256];
    const size_t n = nabu_venus_hfi_read_sfr(&gVenusHfi, sfrBuf, sizeof(sfrBuf));
    snprintf(gLastSfr, sizeof(gLastSfr), "%s", n ? sfrBuf : "<empty>");
    IOLog("NabuVideo: [%s] SFR (%zuB): \"%s\"\n", tag, n, n ? sfrBuf : "<empty>");
}

static void drainVenusDebugQueue(const MmioWin &venusW) {
    static uint8_t dbgPkt[512];
    for (unsigned i = 0; i < 16u; ++i) {
        uint32_t pktLen = 0u, txReq = 0u;
        const int rc = nabu_venus_hfi_read_queue(
            &gVenusHfi, NABU_HFI_IFACEQ_DBG_IDX, dbgPkt, sizeof(dbgPkt), &pktLen, &txReq);
        if (rc != NABU_HFI_OK) break;
        if (txReq) {
            wr32(venusW, kVenusCpuIcSoftInt, kVenusCpuIcSoftIntH2aBit);
        }
        if (pktLen > sizeof(nabu_hfi_msg_sys_debug_pkt_t)) {
            nabu_hfi_pkt_hdr_t hdr = {};
            memcpy(&hdr, dbgPkt, sizeof(hdr));
            if (hdr.pkt_type == NABU_HFI_MSG_SYS_DEBUG) {
                char msg[160];
                const size_t avail = pktLen - sizeof(nabu_hfi_msg_sys_debug_pkt_t);
                const size_t copyLen = avail < (sizeof(msg) - 1u) ? avail : (sizeof(msg) - 1u);
                size_t j = 0;
                for (; j < copyLen; ++j) {
                    const uint8_t c = dbgPkt[sizeof(nabu_hfi_msg_sys_debug_pkt_t) + j];
                    if (!c || c == '\n' || c == '\r') break;
                    msg[j] = (c >= 0x20u && c < 0x7fu) ? static_cast<char>(c) : ' ';
                }
                msg[j] = '\0';
                if (j > 0u) {
                    IOLog("NabuVideo: FW DBG: %s\n", msg);
                }
            }
        }
    }
}

static bool runVenusHfiBringup(const MmioWin &venusW) {
    // 1. Program HFI shared queue registers (matches Linux hfi_venus.c venus_run())
    wr32(venusW, kVenusUcRegionAddr, gVenusHfi.dma_iova);
    wr32(venusW, kVenusUcRegionSize, gVenusHfi.dma_size);
    wr32(venusW, kVenusCpuCsSciaCmdArg2, gVenusHfi.dma_iova);
    wr32(venusW, kVenusCpuCsSciaCmdArg1, 0x01u);
    wr32(venusW, kVenusSfrAddr, gVenusHfi.sfr_iova);

    // 2. Boot ARM9 core (matches Linux hfi_venus.c venus_boot_core())
    wr32(venusW, kVenusWrapperIntrMask, kVenusIntrVcodecMask);
    wr32(venusW, kVenusVidcCtrlInit, 0x01u);

    uint32_t ctrlStatus = 0u;
    unsigned tries = 0u;
    for (; tries < 500u; ++tries) {
        ctrlStatus = rd32(venusW, kVenusCpuCsSciaCmdArg0);
        if (ctrlStatus != 0u) break;
        IOSleep(1);
    }

    const uint32_t cpuStat = rd32(venusW, kVenusWrapperCpuStatus);
    const uint32_t intrStat = rd32(venusW, kVenusWrapperIntrStatus);
    IOLog("NabuVideo: CTRL_INIT poll tries=%u ctrl_status=0x%08x cpu_stat=0x%08x intr=0x%08x\n",
          tries, ctrlStatus, cpuStat, intrStat);

    if (ctrlStatus == 0u || (ctrlStatus & 0xfeu) == 4u || (ctrlStatus & 0x1u) == 0u) {
        IOLog("NabuVideo: Venus CTRL_INIT failed/timeout (ctrl_status=0x%08x)\n", ctrlStatus);
        dumpVenusSfr("CTRL_INIT_FAIL");
        dumpVenusSmmuFault("CTRL_INIT_FAIL");
        setVideoStatus("stage=fail:hfi_ctrl_init hw=0x%08x cb=%u ctrl=0x%x cpu=0x%x intr=0x%x fsr=0x%x far=0x%llx sfr=%s",
                       gLastHwVer, gVenusSmmu.bank, ctrlStatus, cpuStat, intrStat,
                       gLastSmmuFsr, (unsigned long long)gLastSmmuFar, gLastSfr);
        return false;
    }

    // 3. Push HFI_CMD_SYS_INIT (HFI_VIDEO_ARCH_OX = 1)
    uint8_t cmdBuf[64];
    const int initLen = nabu_venus_hfi_build_sys_init(cmdBuf, sizeof(cmdBuf), NABU_HFI_VIDEO_ARCH_OX);
    uint32_t rxReq = 0u;
    if (initLen <= 0 ||
        nabu_venus_hfi_write_queue(&gVenusHfi, NABU_HFI_IFACEQ_CMD_IDX,
                                   cmdBuf, static_cast<uint32_t>(initLen), &rxReq) != NABU_HFI_OK) {
        IOLog("NabuVideo: failed to enqueue HFI_CMD_SYS_INIT\n");
        return false;
    }
    if (rxReq) {
        wr32(venusW, kVenusCpuIcSoftInt, kVenusCpuIcSoftIntH2aBit);
    }

    // 4. Poll for HFI_MSG_SYS_INIT, then send SYS_GET_PROPERTY(IMAGE_VERSION) and wait for reply
    uint8_t *msgBuf = static_cast<uint8_t *>(IOMallocData(NABU_HFI_MAX_PKT_BYTES));
    if (!msgBuf) {
        IOLog("NabuVideo: OOM allocating HFI msg buffer\n");
        return false;
    }

    bool gotSysInit = false;
    bool sentGetVer = false;
    bool gotFwVer = false;
    bool sysError = false;
    uint32_t initErr = 0xffffffffu;
    uint32_t initProps = 0u;
    uint32_t intrSeen = 0u;
    char fwVersion[128] = "<none>";

    const uint64_t deadline = nowMs() + 4000ULL;
    while (nowMs() < deadline && !gotFwVer && !sysError) {
        const uint32_t st = rd32(venusW, kVenusWrapperIntrStatus);
        if (st != 0u) {
            intrSeen |= st;
            wr32(venusW, kVenusCpuCsA2hSoftIntClr, 1u);
            wr32(venusW, kVenusWrapperIntrClear, st);
            if (st & kVenusIntrA2hWdMask) {
                IOLog("NabuVideo: *** Venus WATCHDOG IRQ (WRAPPER_INTR_STATUS=0x%08x)! ***\n", st);
                sysError = true;
                break;
            }
        }

        for (;;) {
            uint32_t pktLen = 0u, txReq = 0u;
            const int rrc = nabu_venus_hfi_read_queue(
                &gVenusHfi, NABU_HFI_IFACEQ_MSG_IDX, msgBuf, NABU_HFI_MAX_PKT_BYTES, &pktLen, &txReq);
            if (rrc == NABU_HFI_ERR_EMPTY) break;
            if (txReq) {
                wr32(venusW, kVenusCpuIcSoftInt, kVenusCpuIcSoftIntH2aBit);
            }
            if (rrc != NABU_HFI_OK || pktLen < sizeof(nabu_hfi_pkt_hdr_t)) {
                IOLog("NabuVideo: MSG queue read error rc=%d len=%u\n", rrc, pktLen);
                break;
            }

            nabu_hfi_pkt_hdr_t hdr = {};
            memcpy(&hdr, msgBuf, sizeof(hdr));
            if (hdr.pkt_type == NABU_HFI_MSG_SYS_INIT) {
                nabu_hfi_sys_init_done_info_t info = {};
                if (nabu_venus_hfi_parse_sys_init_done(msgBuf, pktLen, &info) == NABU_HFI_OK) {
                    gotSysInit = true;
                    initErr = info.error_type;
                    initProps = info.num_properties;
                    IOLog("NabuVideo: HFI_MSG_SYS_INIT received err=0x%x props=%u payload=%uB\n",
                          info.error_type, info.num_properties, info.payload_bytes);
                    if (info.error_type != NABU_HFI_ERR_NONE) {
                        sysError = true;
                        break;
                    }
                    if (!sentGetVer) {
                        const int verLen = nabu_venus_hfi_build_sys_get_prop(
                            cmdBuf, sizeof(cmdBuf), NABU_HFI_PROPERTY_SYS_IMAGE_VERSION);
                        uint32_t rxReq2 = 0u;
                        if (verLen > 0 &&
                            nabu_venus_hfi_write_queue(&gVenusHfi, NABU_HFI_IFACEQ_CMD_IDX,
                                                       cmdBuf, static_cast<uint32_t>(verLen), &rxReq2) == NABU_HFI_OK) {
                            sentGetVer = true;
                            if (rxReq2) {
                                wr32(venusW, kVenusCpuIcSoftInt, kVenusCpuIcSoftIntH2aBit);
                            }
                        }
                    }
                }
            } else if (hdr.pkt_type == NABU_HFI_MSG_SYS_PROPERTY_INFO) {
                if (nabu_venus_hfi_parse_sys_image_version(msgBuf, pktLen, fwVersion, sizeof(fwVersion)) == NABU_HFI_OK) {
                    gotFwVer = true;
                }
            } else if (hdr.pkt_type == NABU_HFI_MSG_EVENT_NOTIFY) {
                nabu_hfi_event_notify_info_t ev = {};
                if (nabu_venus_hfi_parse_event_notify(msgBuf, pktLen, &ev) == NABU_HFI_OK) {
                    IOLog("NabuVideo: HFI_MSG_EVENT_NOTIFY event_id=0x%x data1=0x%x data2=0x%x\n",
                          ev.event_id, ev.event_data1, ev.event_data2);
                    if (ev.event_id == NABU_HFI_EVENT_SYS_ERROR) {
                        sysError = true;
                        break;
                    }
                }
            } else {
                IOLog("NabuVideo: HFI MSG type=0x%x size=%u\n", hdr.pkt_type, hdr.size);
            }
        }

        drainVenusDebugQueue(venusW);
        if (!gotFwVer && !sysError) {
            IOSleep(5);
        }
    }

    IOFreeData(msgBuf, NABU_HFI_MAX_PKT_BYTES);

    if (sysError || !gotSysInit) {
        IOLog("NabuVideo: HFI handshake failed (gotSysInit=%u gotFwVer=%u sysError=%u intr_seen=0x%x)\n",
              gotSysInit ? 1u : 0u, gotFwVer ? 1u : 0u, sysError ? 1u : 0u, intrSeen);
        dumpVenusSfr("HFI_FAIL");
        dumpVenusSmmuFault("HFI_FAIL");
        setVideoStatus("stage=fail:hfi_msg hw=0x%08x cb=%u init=%u ver=%u syserr=%u intr=0x%x fsr=0x%x far=0x%llx sfr=%s",
                       gLastHwVer, gVenusSmmu.bank, gotSysInit ? 1u : 0u, gotFwVer ? 1u : 0u,
                       sysError ? 1u : 0u, intrSeen, gLastSmmuFsr, (unsigned long long)gLastSmmuFar, gLastSfr);
        return false;
    }

    snprintf(gLastFwVer, sizeof(gLastFwVer), "%s", fwVersion);
    setVideoStatus("stage=hfi_ok hw=0x%08x cb=%u err=0x%x props=%u intr=0x%x fw=%s",
                   gLastHwVer, gVenusSmmu.bank, initErr, initProps, intrSeen, gLastFwVer);
    IOLog("NabuVideo: HFI SYS_INIT OK! err=0x%x props=%u fw_version=\"%s\" (got_ver=%u intr_seen=0x%x)\n",
          initErr, initProps, fwVersion, gotFwVer ? 1u : 0u, intrSeen);
    return true;
}

static void videoProbeThread(void *arg, wait_result_t) {
    thread_set_thread_name(current_thread(), "nabu-video");
    const unsigned mode = static_cast<unsigned>(reinterpret_cast<uintptr_t>(arg));
    setVideoStatus("stage=waiting_fw mode=%u", mode);
    IOLog("NabuVideo: Phase 2 bring-up starting (nabu-video=%u)\n", mode);

    // 1. Wait for gpuaddon + /private/var/ngpu/fw/venus.mbn first (ensures GPU enableCx settled)
    void *fwHandle = nullptr;
    uint64_t fwSize = 0;
    const int fwRc = waitForVenusFirmware(&fwHandle, &fwSize);
    if (fwRc != 0) {
        setVideoStatus("stage=fail:fw rc=%d", fwRc);
        IOLog("NabuVideo: venus.mbn unavailable, aborting Phase 2 cleanly\n");
        return;
    }
    setVideoStatus("stage=fw_ok size=%llu", (unsigned long long)fwSize);

    // 2. Vote MMCX (and optional MM3/MM2) on apps_rsc TCS 1.
    const bool rpmhOk = voteMmcxAndBcms();
    if (!rpmhOk) {
        setVideoStatus("stage=fail:rpmh");
        IOLog("NabuVideo: RPMh mmcx vote failed, aborting safely\n");
        nabu_modem_fw_close(fwHandle);
        return;
    }
    setVideoStatus("stage=rpmh_ok");

    // 3. Enable GCC + VIDEOCC clocks & GDSCs.
    VideoCcCtx ccCtx = {};
    if (!mapMmio(ccCtx.gccW, SM8150_GCC_PHYS_BASE, SM8150_GCC_MMIO_SIZE) ||
        !mapMmio(ccCtx.vccW, SM8150_VIDEOCC_PHYS_BASE, SM8150_VIDEOCC_MMIO_SIZE)) {
        setVideoStatus("stage=fail:videocc_map");
        IOLog("NabuVideo: failed to map GCC/VIDEOCC MMIO\n");
        unmapMmio(ccCtx.vccW);
        unmapMmio(ccCtx.gccW);
        nabu_modem_fw_close(fwHandle);
        return;
    }

    const sm8150_videocc_ops_t ops = {
        &ccCtx,
        vccGccRead32,
        vccGccWrite32,
        vccRead32,
        vccWrite32,
        vccUdelay,
    };

    const int ccRc = sm8150_videocc_enable_core(&ops);
    sm8150_videocc_state_t st = {};
    sm8150_videocc_dump_state(&ops, &st);
    IOLog("NabuVideo: videocc enable rc=%d pll_mode=0x%08x pll_opmode=0x%x iris_cfg=0x%x "
          "venus_gdsc=0x%08x vcodec0_gdsc=0x%08x mvsc=0x%08x mvs0=0x%08x ahb=0x%08x\n",
          ccRc, st.pll_mode, st.pll_opmode, st.iris_cfg_rcgr,
          st.venus_gdscr, st.vcodec0_gdscr,
          st.mvsc_core_cbcr, st.mvs0_core_cbcr, st.iris_ahb_cbcr);

    unmapMmio(ccCtx.vccW);
    unmapMmio(ccCtx.gccW);

    if (ccRc != SM8150_VIDEOCC_OK) {
        setVideoStatus("stage=fail:videocc rc=%d axi0=0x%x axic=0x%x pll=0x%x vgdsc=0x%x vc0gdsc=0x%x mvsc=0x%x mvs0=0x%x",
                       ccRc, st.gcc_video_axi0, st.gcc_video_axic, st.pll_mode,
                       st.venus_gdscr, st.vcodec0_gdscr, st.mvsc_core_cbcr, st.mvs0_core_cbcr);
        IOLog("NabuVideo: videocc fail dump gcc: ahb(0xb004)=0x%08x cvp(0xb010)=0x%08x "
              "vcodec(0xb014)=0x%08x axi0(0xb024)=0x%08x axi1(0xb028)=0x%08x "
              "axic(0xb02c)=0x%08x xo(0xb040)=0x%08x\n",
              st.gcc_video_ahb, st.gcc_qmip_cvp_ahb, st.gcc_qmip_vcodec_ahb,
              st.gcc_video_axi0, st.gcc_video_axi1, st.gcc_video_axic, st.gcc_video_xo);
        IOLog("NabuVideo: videocc fail dump vcc: pll_st=0x%08x iris_cmd=0x%08x "
              "xo(0x984)=0x%08x mvs1(0x8d0)=0x%08x\n",
              st.pll_status, st.iris_cmd_rcgr, st.xo_cbcr, st.mvs1_core_cbcr);
        IOLog("NabuVideo: videocc enable failed (rc=%d), aborting\n", ccRc);
        nabu_modem_fw_close(fwHandle);
        return;
    }

    // 4. Map Venus MMIO and read WRAPPER_HW_VERSION to prove clocks + GDSC + bus are live.
    MmioWin venusW = {};
    if (!mapMmio(venusW, kVenusMmioBase, kVenusMmioSize)) {
        setVideoStatus("stage=fail:venus_map");
        IOLog("NabuVideo: failed to map Venus MMIO @ 0x%llx\n", (unsigned long long)kVenusMmioBase);
        nabu_modem_fw_close(fwHandle);
        return;
    }
    {
        const uint32_t hwVer = rd32(venusW, kVenusWrapperHwVersion);
        const uint32_t pwrSt = rd32(venusW, kVenusWrapperPowerStatus);
        const uint32_t vc0St = rd32(venusW, kVenusWrapperVcodec0PwrStat);
        const uint32_t major = (hwVer & 0x78000000u) >> 28;
        const uint32_t minor = (hwVer & 0x0fff0000u) >> 16;
        const uint32_t step  = (hwVer & 0x0000ffffu);
        gLastHwVer = hwVer;
        setVideoStatus("stage=videocc_ok hw=0x%08x pwr=0x%x vc0=0x%x", hwVer, pwrSt, vc0St);
        IOLog("NabuVideo: Venus WRAPPER_HW_VERSION=0x%08x (v%u.%u.%u) pwr=0x%08x vcodec0_pwr=0x%08x\n",
              hwVer, major, minor, step, pwrSt, vc0St);
        if (mode == 1u) {
            setVideoStatus("stage=mode1_videocc_ok hw=0x%08x pwr=0x%x vc0=0x%x", hwVer, pwrSt, vc0St);
            IOLog("NabuVideo: nabu-video=1 milestone reached (clocks + HW_VER OK), stopping cleanly\n");
            unmapMmio(venusW);
            nabu_modem_fw_close(fwHandle);
            return;
        }
    }

    // 5. Setup apps_smmu context bank + 3-level 4K page table for SM8150 V2 Venus NS SID 0x2300/0x60.
    if (!setupVenusAppsSmmu()) {
        if (gLastSmmuErr[0]) {
            setVideoStatus("stage=fail:smmu hw=0x%08x err=%s", gLastHwVer, gLastSmmuErr);
        } else {
            setVideoStatus("stage=fail:smmu hw=0x%08x cb=%u smr=%u want=0x%08x rb=0x%08x s2cr=0x%08x sctlr=0x%08x",
                           gLastHwVer, gLastSmmuCb, gLastSmmuSlot, gLastSmmuSmrVal,
                           gLastSmmuRbSmr, gLastSmmuRbS2cr, gLastSmmuRbSctlr);
        }
        unmapMmio(venusW);
        nabu_modem_fw_close(fwHandle);
        return;
    }
    setVideoStatus("stage=smmu_ok cb=%u smr=%u val=0x%08x hw=0x%08x",
                   gVenusSmmu.bank, gVenusSmmu.slot, gLastSmmuRbSmr, gLastHwVer);

    // 6. Allocate 1 MiB physically contiguous HFI DMA buffer (SHARED_QSIZE) & map at IOVA 0x25800000.
    gVenusHfiDmaDesc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        NABU_HFI_DMA_TOTAL_BYTES,
        0x000000fffffff000ULL);
    if (!gVenusHfiDmaDesc || gVenusHfiDmaDesc->prepare() != kIOReturnSuccess) {
        setVideoStatus("stage=fail:hfi_dma_alloc cb=%u hw=0x%08x", gVenusSmmu.bank, gLastHwVer);
        IOLog("NabuVideo: failed to allocate 1 MiB HFI DMA buffer\n");
        if (gVenusHfiDmaDesc) {
            gVenusHfiDmaDesc->release();
            gVenusHfiDmaDesc = nullptr;
        }
        unmapMmio(venusW);
        nabu_modem_fw_close(fwHandle);
        return;
    }
    void *dmaVa = gVenusHfiDmaDesc->getBytesNoCopy();
    IOByteCount dmaSegLen = 0;
    const uint64_t dmaPa = gVenusHfiDmaDesc->getPhysicalSegment(0, &dmaSegLen, kIOMemoryMapperNone);
    if (!dmaVa || !dmaPa || (dmaPa & 0xfffULL) || dmaSegLen < NABU_HFI_DMA_TOTAL_BYTES) {
        setVideoStatus("stage=fail:hfi_dma_pa cb=%u hw=0x%08x", gVenusSmmu.bank, gLastHwVer);
        IOLog("NabuVideo: invalid HFI DMA buffer va=%p pa=0x%llx len=%llu\n",
              dmaVa, (unsigned long long)dmaPa, (unsigned long long)dmaSegLen);
        unmapMmio(venusW);
        nabu_modem_fw_close(fwHandle);
        return;
    }

    if (!nabuVenusSmmuMap(NABU_HFI_DMA_IOVA_BASE, dmaPa, NABU_HFI_DMA_TOTAL_BYTES, true)) {
        setVideoStatus("stage=fail:hfi_dma_map cb=%u hw=0x%08x", gVenusSmmu.bank, gLastHwVer);
        IOLog("NabuVideo: failed to map HFI DMA buffer in apps_smmu\n");
        unmapMmio(venusW);
        nabu_modem_fw_close(fwHandle);
        return;
    }

    const nabu_venus_hfi_cache_ops_t cacheOps = {nullptr, hfiCacheClean, hfiCacheInv};
    if (nabu_venus_hfi_init(&gVenusHfi, dmaVa, NABU_HFI_DMA_IOVA_BASE,
                            NABU_HFI_DMA_TOTAL_BYTES, &cacheOps) != NABU_HFI_OK) {
        setVideoStatus("stage=fail:hfi_init cb=%u hw=0x%08x", gVenusSmmu.bank, gLastHwVer);
        IOLog("NabuVideo: nabu_venus_hfi_init failed\n");
        (void)nabuVenusSmmuUnmap(NABU_HFI_DMA_IOVA_BASE, NABU_HFI_DMA_TOTAL_BYTES);
        unmapMmio(venusW);
        nabu_modem_fw_close(fwHandle);
        return;
    }

    // 7. PAS_ID=9 firmware authentication and reset.
    const bool pasOk = bootVenusPas(fwHandle, fwSize, mode >= 3u);
    nabu_modem_fw_close(fwHandle);
    fwHandle = nullptr;
    if (!pasOk) {
        setVideoStatus("stage=fail:pas cb=%u hw=0x%08x detail=%s",
                       gVenusSmmu.bank, gLastHwVer, gLastPasErr[0] ? gLastPasErr : "parse_or_load");
        IOLog("NabuVideo: PAS boot failed, aborting HFI bring-up\n");
        unmapMmio(venusW);
        return;
    }
    if (mode == 2u) {
        setVideoStatus("stage=mode2_pas_ok cb=%u smr=%u hw=0x%08x",
                       gVenusSmmu.bank, gVenusSmmu.slot, gLastHwVer);
        IOLog("NabuVideo: nabu-video=2 milestone reached (SMMU + PAS_AUTH_AND_RESET OK), stopping cleanly\n");
        unmapMmio(venusW);
        return;
    }
    setVideoStatus("stage=pas_ok cb=%u hw=0x%08x", gVenusSmmu.bank, gLastHwVer);

    // 8. HFI 4XX boot + SYS_INIT + SYS_IMAGE_VERSION handshake.
    const bool hfiOk = runVenusHfiBringup(venusW);
    if (hfiOk) {
        gVenusMmio = venusW;
        __atomic_store_n(&gVenusReady, 1u, __ATOMIC_RELEASE);
        const bool mediaOk = nabu_venus_media_init();
        int vtRc = -1;
        if (mediaOk) {
            vtRc = vt_paravirt_attach();
        }
        setVideoStatus("stage=hfi_ok hw=0x%08x cb=%u media=%u vt=%u fw=%s",
                       gLastHwVer, gVenusSmmu.bank, mediaOk ? 1u : 0u,
                       (vtRc == 0) ? 1u : 0u, gLastFwVer);
        IOLog("NabuVideo: Phase 3 VideoToolbox bridge complete (hfi=1 media=%u vt_rc=%d)\n",
              mediaOk ? 1u : 0u, vtRc);
    } else {
        unmapMmio(venusW);
        IOLog("NabuVideo: Phase 2 bring-up failed at HFI (rpmh=1 videocc=1 smmu=1 pas=1 hfi=0)\n");
    }
}

static bool iovaEnsureInitLocked() {
    if (!gIovaInited) {
        gIovaFree[0] = {kVenusIovaBase, kVenusIovaEnd - kVenusIovaBase};
        gIovaFreeCount = 1u;
        gIovaInited = true;
    }
    return true;
}

}  // namespace

extern "C" bool nabu_venus_is_ready(void) {
    return __atomic_load_n(&gVenusReady, __ATOMIC_ACQUIRE) != 0u;
}

extern "C" nabu_venus_hfi_t *nabu_venus_get_hfi(void) {
    return nabu_venus_is_ready() ? &gVenusHfi : nullptr;
}

extern "C" void nabu_venus_ring_doorbell(void) {
    if (!nabu_venus_is_ready() || !gVenusMmio.va) return;
    wr32(gVenusMmio, kVenusCpuIcSoftInt, kVenusCpuIcSoftIntH2aBit);
}

extern "C" uint32_t nabu_venus_ack_irq(void) {
    if (!nabu_venus_is_ready() || !gVenusMmio.va) return 0u;
    const uint32_t st = rd32(gVenusMmio, kVenusWrapperIntrStatus);
    if (st != 0u) {
        wr32(gVenusMmio, kVenusCpuCsA2hSoftIntClr, 1u);
        wr32(gVenusMmio, kVenusWrapperIntrClear, st);
    }
    return st;
}

extern "C" void nabu_venus_drain_dbg(void) {
    if (!nabu_venus_is_ready() || !gVenusMmio.va) return;
    drainVenusDebugQueue(gVenusMmio);
}

extern "C" bool nabu_venus_smmu_map_pages(uint64_t iova, const uint64_t *phys_pages,
                                          uint32_t page_count, bool rw) {
    if (!gVenusSmmu.ready || !phys_pages || !page_count || (iova & 0xfffULL)) {
        return false;
    }
    const uint64_t size = static_cast<uint64_t>(page_count) << 12;
    if (iova >= (1ULL << 36) || size > (1ULL << 36) - iova) {
        return false;
    }

    const uint64_t leafFlags =
        0x3ULL |
        (1ULL << 2) |
        ((rw ? 1ULL : 3ULL) << 6) |
        (3ULL << 8) |
        (1ULL << 10) |
        (1ULL << 53) |
        (1ULL << 54);

    nabu_apps_smmu_lock();
    bool ok = true;
    for (uint32_t i = 0; i < page_count; ++i) {
        const uint64_t va = iova + (static_cast<uint64_t>(i) << 12);
        const uint64_t pa = phys_pages[i];
        if (!pa || (pa & 0xfffULL)) {
            ok = false;
            break;
        }
        const uint32_t l1Idx = static_cast<uint32_t>((va >> 30) & 0x3fu);
        const uint32_t l2Idx = static_cast<uint32_t>((va >> 21) & 0x1ffu);
        const uint32_t l3Idx = static_cast<uint32_t>((va >> 12) & 0x1ffu);

        uint64_t *l2 = getOrAllocNextTable(gVenusSmmu.l1.va, l1Idx);
        if (!l2) { ok = false; break; }
        uint64_t *l3 = getOrAllocNextTable(l2, l2Idx);
        if (!l3) { ok = false; break; }
        l3[l3Idx] = (pa & 0x0000fffffffff000ULL) | leafFlags;
        cleanInvToPoc(&l3[l3Idx], sizeof(uint64_t));
    }

    MmioWin smmu = {};
    if (ok && mapMmio(smmu, kAppsSmmuBase, kAppsSmmuSize)) {
        smmuInvalidateTlbLocked(smmu, iova, size);
        unmapMmio(smmu);
    } else if (ok) {
        ok = false;
    }
    nabu_apps_smmu_unlock();
    return ok;
}

extern "C" bool nabu_venus_smmu_unmap(uint64_t iova, uint64_t size) {
    return nabuVenusSmmuUnmap(iova, size);
}

extern "C" uint32_t nabu_venus_iova_alloc(uint32_t size) {
    if (!size) return 0u;
    const uint32_t aligned = (size + 0xfffu) & ~0xfffu;
    if (!aligned) return 0u;
    if (!gIovaLock) {
        IOLock *l = IOLockAlloc();
        if (!l) return 0u;
        if (!OSCompareAndSwapPtr(nullptr, l, &gIovaLock)) IOLockFree(l);
    }
    IOLockLock(gIovaLock);
    iovaEnsureInitLocked();
    uint32_t addr = 0u;
    for (uint32_t i = 0; i < gIovaFreeCount; ++i) {
        if (gIovaFree[i].size >= aligned) {
            addr = gIovaFree[i].start;
            gIovaFree[i].start += aligned;
            gIovaFree[i].size  -= aligned;
            if (gIovaFree[i].size == 0u) {
                for (uint32_t j = i + 1u; j < gIovaFreeCount; ++j) {
                    gIovaFree[j - 1u] = gIovaFree[j];
                }
                gIovaFreeCount--;
            }
            break;
        }
    }
    IOLockUnlock(gIovaLock);
    return addr;
}

extern "C" void nabu_venus_iova_free(uint32_t iova, uint32_t size) {
    if (!iova || !size || !gIovaLock) return;
    const uint32_t aligned = (size + 0xfffu) & ~0xfffu;
    if (iova < kVenusIovaBase || iova >= kVenusIovaEnd || aligned > kVenusIovaEnd - iova) return;

    IOLockLock(gIovaLock);
    iovaEnsureInitLocked();
    uint32_t pos = 0u;
    while (pos < gIovaFreeCount && gIovaFree[pos].start < iova) pos++;
    if (gIovaFreeCount < kMaxIovaFree) {
        for (uint32_t j = gIovaFreeCount; j > pos; --j) {
            gIovaFree[j] = gIovaFree[j - 1u];
        }
        gIovaFree[pos] = {iova, aligned};
        gIovaFreeCount++;
        /* Coalesce adjacent spans */
        for (uint32_t i = 0; i + 1u < gIovaFreeCount; ) {
            if (gIovaFree[i].start + gIovaFree[i].size == gIovaFree[i + 1u].start) {
                gIovaFree[i].size += gIovaFree[i + 1u].size;
                for (uint32_t j = i + 2u; j < gIovaFreeCount; ++j) {
                    gIovaFree[j - 1u] = gIovaFree[j];
                }
                gIovaFreeCount--;
            } else {
                ++i;
            }
        }
    }
    IOLockUnlock(gIovaLock);
}

extern "C" void nabu_video_probe_init(void) {
    unsigned mode = 0;
    if (!PE_parse_boot_argn("nabu-video", &mode, sizeof(mode)) || mode == 0u) {
        return;
    }
    if (__atomic_exchange_n(&gProbeStarted, 1u, __ATOMIC_ACQ_REL) != 0u) {
        return;
    }
    thread_t th = nullptr;
    const kern_return_t kr = kernel_thread_start(
        videoProbeThread,
        reinterpret_cast<void *>(static_cast<uintptr_t>(mode)),
        &th);
    if (kr != KERN_SUCCESS) {
        setVideoStatus("stage=fail:thread kr=0x%x", kr);
        IOLog("NabuVideo: kernel_thread_start failed kr=0x%x\n", kr);
        return;
    }
    thread_deallocate(th);
}
