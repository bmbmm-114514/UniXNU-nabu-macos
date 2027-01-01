// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8150 (Xiaomi Pad 5 / nabu) DPU 5.0 Hardware VBlank IRQ (GIC SPI 83 / INTID 115)
// and Auto-Discovering Double-Buffered Hardware Page-Flip for nabu-rotate=270.
//
// All register offsets verified against Linux 6.18.39 sm8150.dtsi, dpu_5_0_sm8150.h,
// dpu_hwio.h, dpu_hw_ctl.c, and dpu_hw_sspp.c.
// Strictly fail-safe: any failure cleanly falls back to software timer vsync / UEFI GOP 0x9c000000.

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <kern/clock.h>
#include <kern/task.h>
#include <kern/thread_call.h>
#include <libkern/libkern.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

extern "C" int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *),
                                 void *ctx, uint32_t *outCpu, uint64_t *outAffinity) __attribute__((weak_import));
extern "C" volatile uint32_t native_ufs_dpu_state __attribute__((weak_import));
extern "C" uint32_t native_ufs_dpu_map(unsigned slot, const uint64_t *pages, unsigned count) __attribute__((weak_import));
extern "C" uint32_t native_ufs_dpu_live(unsigned reg) __attribute__((weak_import));

namespace {

// ---- SM8150 MDSS / DPU 5.0 Hardware Constants ----
constexpr uint64_t kMdssPhysBase          = 0x0ae00000ULL;
constexpr uint64_t kMdssPhysSize          = 0x1000ULL;
constexpr uint64_t kMdpPhysBase           = 0x0ae01000ULL;
constexpr uint64_t kMdpPhysSize           = 0x8f000ULL;

constexpr uint32_t kMdssGicIntid          = 32u + 83u;  // GIC_SPI 83 -> INTID 115
constexpr uint32_t kMdssHwIntrStatus      = 0x010u;
constexpr uint32_t kMdssIntrMdpBit        = 1u << 0;

constexpr uint32_t kMdpIntrEn             = 0x010u;
constexpr uint32_t kMdpIntrStatus         = 0x014u;
constexpr uint32_t kMdpIntrClear          = 0x018u;
constexpr uint32_t kMdpIrqIntf1Vsync      = 1u << 27;   // INTF_1 (DSI0) VSYNC
constexpr uint32_t kMdpIrqIntf2Vsync      = 1u << 29;   // INTF_2 (DSI1) VSYNC

constexpr uint32_t kIntf1Base             = 0x6a800u;
constexpr uint32_t kIntf2Base             = 0x6b000u;
constexpr uint32_t kIntfTimingEn          = 0x000u;
constexpr uint32_t kIntfFrameCount        = 0x0acu;
constexpr uint32_t kIntfLineCount         = 0x0b0u;

// SM8150 SSPP registers (dpu_hw_sspp.c)
constexpr uint32_t kSsppSrcSize           = 0x00u;
constexpr uint32_t kSsppSrcXy             = 0x08u;
constexpr uint32_t kSsppOutSize           = 0x0cu;
constexpr uint32_t kSsppSrc0Addr          = 0x14u;
constexpr uint32_t kSsppSrcYstride0       = 0x24u;

// SM8150 CTL registers (dpu_hw_ctl.c)
constexpr uint32_t kCtlCount              = 6u;
constexpr uint32_t kCtlBases[kCtlCount]   = {0x1000u, 0x1200u, 0x1400u, 0x1600u, 0x1800u, 0x1a00u};
constexpr uint32_t kCtlLayerOffs[6]       = {0x00u, 0x04u, 0x08u, 0x0cu, 0x10u, 0x24u}; // LM_0..LM_5
constexpr uint32_t kCtlTop                = 0x14u;
constexpr uint32_t kCtlFlush              = 0x18u;
constexpr uint32_t kCtlLayerExtBase       = 0x40u;
constexpr uint32_t kCtlLayerExt2Base      = 0x70u;
constexpr uint32_t kCtlLayerExt3Base      = 0xa0u;
constexpr uint32_t kCtlIntfActive         = 0xf4u;
constexpr uint32_t kCtlFetchPipeActive    = 0xfcu;

constexpr uint32_t kSmmuFaultMask         = 0xc00001feU;

struct SsppSpec {
    const char *name;
    uint32_t base;
    uint32_t flushBit;
    uint32_t fetchBit;
    // Rect0 blendstage location in CTL_LAYER / CTL_LAYER_EXT / CTL_LAYER_EXT2 (dpu_hw_ctl.c)
    int8_t   r0Idx;      // 0 = CTL_LAYER (+ext in EXT), 2 = CTL_LAYER_EXT2
    uint8_t  r0Shift;
    uint8_t  r0ExtShift; // valid when r0Idx == 0
    // Rect1 blendstage location in CTL_LAYER_EXT2 / CTL_LAYER_EXT3
    int8_t   r1Idx;      // 2 = CTL_LAYER_EXT2, 3 = CTL_LAYER_EXT3
    uint8_t  r1Shift;
};

constexpr uint32_t kSsppCount = 8u;
constexpr SsppSpec kSsppSpecs[kSsppCount] = {
    {"VIG0", 0x04000u, 1u << 0,  16u, 0,  0u,  0u, 3,  0u},
    {"VIG1", 0x06000u, 1u << 1,  17u, 0,  3u,  2u, 3,  4u},
    {"VIG2", 0x08000u, 1u << 2,  18u, 0,  6u,  4u, 3,  8u},
    {"VIG3", 0x0a000u, 1u << 18, 19u, 0, 26u,  6u, 3, 12u},
    {"DMA0", 0x24000u, 1u << 11,  0u, 0, 18u, 16u, 2,  8u},
    {"DMA1", 0x26000u, 1u << 12,  1u, 0, 21u, 18u, 2, 12u},
    {"DMA2", 0x28000u, 1u << 24,  2u, 2,  0u,  0u, 2, 16u},
    {"DMA3", 0x2a000u, 1u << 25,  3u, 2,  4u,  0u, 2, 20u},
};

static inline uint32_t rd32(uintptr_t base, uint32_t off) {
    return *reinterpret_cast<volatile uint32_t *>(base + off);
}

static inline void wr32(uintptr_t base, uint32_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(base + off) = val;
    __asm__ volatile("dsb st" ::: "memory");
}

static void cleanDcacheCivac(const void *addr, uint64_t len) {
    const uint8_t *p = static_cast<const uint8_t *>(addr);
    for (uint64_t off = 0; off < len; off += 64u) {
        __asm__ volatile("dc civac, %0" :: "r"(p + off) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static void cleanDcacheCvac(const void *addr, uint64_t len) {
    const uint8_t *p = static_cast<const uint8_t *>(addr);
    for (uint64_t off = 0; off < len; off += 64u) {
        __asm__ volatile("dc cvac, %0" :: "r"(p + off) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

// Shared MMIO mappings for MDSS (0x0ae00000, 4K) and MDP (0x0ae01000, 0x8f000)
struct SharedDpuMmio {
    IOMemoryMap *mdssMap;
    IOMemoryMap *mdpMap;
    uintptr_t    mdssVa;
    uintptr_t    mdpVa;
};

static SharedDpuMmio gMmio = {};

static bool ensureMdpMapped() {
    if (!gMmio.mdssVa) {
        IODeviceMemory *mem = IODeviceMemory::withRange(kMdssPhysBase, kMdssPhysSize);
        gMmio.mdssMap = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (mem) mem->release();
        if (gMmio.mdssMap) gMmio.mdssVa = gMmio.mdssMap->getVirtualAddress();
    }
    if (!gMmio.mdpVa) {
        IODeviceMemory *mem = IODeviceMemory::withRange(kMdpPhysBase, kMdpPhysSize);
        gMmio.mdpMap = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
        if (mem) mem->release();
        if (gMmio.mdpMap) gMmio.mdpVa = gMmio.mdpMap->getVirtualAddress();
    }
    return gMmio.mdssVa != 0 && gMmio.mdpVa != 0;
}

// ============================================================================
// Part A: SM8150 DPU 5.0 Hardware VBlank IRQ (GIC SPI 83 / INTID 115)
// ============================================================================
struct NabuVblankState {
    bool         initialized;
    bool         enabled;
    uint32_t     vsyncBit;
    uint32_t     intfId;
    uint32_t     intfBase;
    uint32_t     spiReadback;
    uint64_t     spiRouter;
    const char  *intfName;
    void       (*cb)(void *);
    void        *cbCtx;
    volatile uint32_t armed;
    volatile uint32_t faulted;
    volatile uint32_t spurious;
    volatile uint64_t lastAbs;
    volatile uint64_t irqCount;
    volatile uint64_t firstAbs;
    volatile uint64_t sixtyFirstAbs;
    volatile uint64_t avgHzX100;
    volatile uint32_t intervalLogged;
    thread_call_t     logCall;
};

static NabuVblankState gVblank = {};

static void vblankLogIntervalCallout(thread_call_param_t, thread_call_param_t) {
    const uint64_t t0 = __atomic_load_n(&gVblank.firstAbs, __ATOMIC_ACQUIRE);
    const uint64_t t1 = __atomic_load_n(&gVblank.sixtyFirstAbs, __ATOMIC_ACQUIRE);
    if (t1 <= t0) return;
    uint64_t deltaNs = 0;
    absolutetime_to_nanoseconds(t1 - t0, &deltaNs);
    const uint64_t avgUs = (deltaNs / 60ULL) / 1000ULL;
    const uint64_t msWhole = avgUs / 1000ULL;
    const uint64_t msFrac = (avgUs % 1000ULL) / 10ULL; // 2 decimal places
    const uint64_t hzX100 = avgUs ? (100000000ULL / avgUs) : 0ULL;
    __atomic_store_n(&gVblank.avgHzX100, hzX100, __ATOMIC_RELEASE);
    IOLog("NabuDpu: HW VBlank 60-frame measured interval=%llu.%02llu ms (%llu.%02llu Hz) intf=%s bit=0x%08x\n",
          (unsigned long long)msWhole, (unsigned long long)msFrac,
          (unsigned long long)(hzX100 / 100ULL), (unsigned long long)(hzX100 % 100ULL),
          gVblank.intfName ? gVblank.intfName : "?", gVblank.vsyncBit);
}

static void nabuMdssVblankIrq(void *ctx) {
    NabuVblankState *st = static_cast<NabuVblankState *>(ctx);
    if (!st || !st->enabled || !gMmio.mdssVa || !gMmio.mdpVa) return;
    if (__atomic_load_n(&st->faulted, __ATOMIC_ACQUIRE) != 0u) return;

    const uint32_t mdssSt = rd32(gMmio.mdssVa, kMdssHwIntrStatus);
    if ((mdssSt & kMdssIntrMdpBit) == 0u) {
        if (__atomic_fetch_add(&st->spurious, 1u, __ATOMIC_RELAXED) > 50000u) {
            __atomic_store_n(&st->faulted, 1u, __ATOMIC_RELEASE);
            wr32(gMmio.mdpVa, kMdpIntrEn, rd32(gMmio.mdpVa, kMdpIntrEn) & ~st->vsyncBit);
        }
        return;
    }

    const uint32_t mdpSt = rd32(gMmio.mdpVa, kMdpIntrStatus);
    if ((mdpSt & st->vsyncBit) != 0u) {
        wr32(gMmio.mdpVa, kMdpIntrClear, st->vsyncBit);
        const uint64_t now = mach_absolute_time();
        __atomic_store_n(&st->lastAbs, now, __ATOMIC_RELEASE);
        const uint64_t n = __atomic_fetch_add(&st->irqCount, 1ull, __ATOMIC_RELAXED) + 1ull;
        if (n == 1ull) {
            __atomic_store_n(&st->firstAbs, now, __ATOMIC_RELEASE);
        } else if (n == 61ull) {
            __atomic_store_n(&st->sixtyFirstAbs, now, __ATOMIC_RELEASE);
            if (__atomic_exchange_n(&st->intervalLogged, 1u, __ATOMIC_ACQ_REL) == 0u && st->logCall) {
                thread_call_enter(st->logCall);
            }
        }
        void (*cb)(void *) = __atomic_load_n(&st->cb, __ATOMIC_ACQUIRE);
        void *cbCtx = __atomic_load_n(&st->cbCtx, __ATOMIC_ACQUIRE);
        if (cb) cb(cbCtx);
        return;
    }

    if (__atomic_fetch_add(&st->spurious, 1u, __ATOMIC_RELAXED) > 50000u) {
        __atomic_store_n(&st->faulted, 1u, __ATOMIC_RELEASE);
        wr32(gMmio.mdpVa, kMdpIntrEn, rd32(gMmio.mdpVa, kMdpIntrEn) & ~st->vsyncBit);
    }
}

static bool initVblankOnce() {
    if (gVblank.initialized) return gVblank.enabled;
    gVblank.initialized = true;

    uint32_t vblankArg = 0;
    PE_parse_boot_argn("dpu-vblank", &vblankArg, sizeof(vblankArg));
    if (vblankArg == 0u) {
        IOLog("NabuDpu: HW VBlank disabled (dpu-vblank=0)\n");
        return false;
    }
    if (!&armcpu_spi_attach) {
        IOLog("NabuDpu: armcpu_spi_attach unavailable, HW VBlank disabled\n");
        return false;
    }
    if (!ensureMdpMapped()) {
        IOLog("NabuDpu: failed to map MDSS/MDP MMIO, HW VBlank disabled\n");
        return false;
    }

    const uint32_t intf1En = rd32(gMmio.mdpVa, kIntf1Base + kIntfTimingEn);
    const uint32_t intf2En = rd32(gMmio.mdpVa, kIntf2Base + kIntfTimingEn);
    const uint32_t intf1Fc = rd32(gMmio.mdpVa, kIntf1Base + kIntfFrameCount);
    const uint32_t intf2Fc = rd32(gMmio.mdpVa, kIntf2Base + kIntfFrameCount);
    const uint32_t intf1Lc = rd32(gMmio.mdpVa, kIntf1Base + kIntfLineCount);
    const uint32_t intf2Lc = rd32(gMmio.mdpVa, kIntf2Base + kIntfLineCount);
    IOLog("NabuDpu: INTF_1 en=%u fc=%u lc=%u | INTF_2 en=%u fc=%u lc=%u\n",
          intf1En & 1u, intf1Fc, intf1Lc, intf2En & 1u, intf2Fc, intf2Lc);

    if (intf1En & 1u) {
        gVblank.vsyncBit = kMdpIrqIntf1Vsync;
        gVblank.intfId = 1u;
        gVblank.intfBase = kIntf1Base;
        gVblank.intfName = "INTF_1(DSI0)";
    } else if (intf2En & 1u) {
        gVblank.vsyncBit = kMdpIrqIntf2Vsync;
        gVblank.intfId = 2u;
        gVblank.intfBase = kIntf2Base;
        gVblank.intfName = "INTF_2(DSI1)";
    } else {
        IOLog("NabuDpu: no active DSI INTF timing engine, HW VBlank disabled\n");
        return false;
    }

    // Ensure VSYNC bit starts masked and cleared before attaching IRQ.
    const uint32_t curEn = rd32(gMmio.mdpVa, kMdpIntrEn);
    wr32(gMmio.mdpVa, kMdpIntrEn, curEn & ~(kMdpIrqIntf1Vsync | kMdpIrqIntf2Vsync));
    wr32(gMmio.mdpVa, kMdpIntrClear, kMdpIrqIntf1Vsync | kMdpIrqIntf2Vsync);

    gVblank.logCall = thread_call_allocate(&vblankLogIntervalCallout, nullptr);

    const int rc = armcpu_spi_attach(kMdssGicIntid, false, nabuMdssVblankIrq, &gVblank,
                                     &gVblank.spiReadback, &gVblank.spiRouter);
    if (rc != 0) {
        IOLog("NabuDpu: armcpu_spi_attach(INTID %u) failed rc=%d, HW VBlank disabled\n", kMdssGicIntid, rc);
        return false;
    }

    gVblank.enabled = true;
    IOLog("NabuDpu: HW VBlank attached INTID=%u (SPI 83) %s bit=0x%08x spiRb=0x%x router=0x%llx\n",
          kMdssGicIntid, gVblank.intfName, gVblank.vsyncBit,
          gVblank.spiReadback, (unsigned long long)gVblank.spiRouter);
    return true;
}

// ============================================================================
// Part B: SM8150 DPU 5.0 Auto-Discovering Triple-Buffered Page-Flip
// ============================================================================
constexpr uint32_t kMaxActivePipes = 4u;
constexpr uint32_t kMaxActiveCtls  = 6u;
constexpr unsigned kFlipBufCount   = 3u;

struct DiscoveredPipe {
    uint32_t specIdx;
    uint32_t base;
    uint32_t flushBit;
    uint32_t origAddr;
    uint32_t pipeOffset; // origAddr - gopBase
    uint32_t srcSize;
    uint32_t stride;
};

struct DiscoveredCtl {
    uint32_t ctlIdx;
    uint32_t base;
    uint32_t flushMask;
};

struct NabuDpu5FlipState {
    bool                       attempted;
    bool                       ready;
    bool                       faulted;
    bool                       smmuPendingLogged;
    uint32_t                   failCode;
    uint64_t                   savedGopBase;
    uint64_t                   savedGopBytes;
    uint64_t                   savedGopRowBytes;
    uint32_t                   pipeCount;
    DiscoveredPipe             pipes[kMaxActivePipes];
    uint32_t                   ctlCount;
    DiscoveredCtl              ctls[kMaxActiveCtls];
    IOBufferMemoryDescriptor  *bufDesc[kFlipBufCount];
    IOMemoryMap               *wcMap[kFlipBufCount];
    volatile void             *bufVa[kFlipBufCount];
    bool                       isWc[kFlipBufCount];
    uint32_t                   iova[kFlipBufCount];
    uint64_t                   bufBytes;
    int                        front;
    int                        latchedBuf;
    uint64_t                   lastCommitFrame;
    uint64_t                   flipCount;
};

static NabuDpu5FlipState gFlip = {};

static uint64_t currentDpuFrameCount() {
    if (gMmio.mdpVa && gVblank.intfBase) {
        return static_cast<uint64_t>(rd32(gMmio.mdpVa, gVblank.intfBase + kIntfFrameCount));
    }
    return __atomic_load_n(&gVblank.irqCount, __ATOMIC_ACQUIRE);
}

static bool ctlReferencesSspp(uintptr_t mdpVa, uint32_t ctlBase, const SsppSpec &spec) {
    // 1. Check CTL_FETCH_PIPE_ACTIVE (+0xFC) on DPU 5.0+
    const uint32_t fetchActive = rd32(mdpVa, ctlBase + kCtlFetchPipeActive);
    if (fetchActive & (1u << spec.fetchBit)) return true;

    // 2. Check CTL_LAYER / EXT / EXT2 / EXT3 across all 6 Layer Mixers (LM_0..LM_5)
    for (uint32_t lm = 0; lm < 6u; ++lm) {
        const uint32_t l0 = rd32(mdpVa, ctlBase + kCtlLayerOffs[lm]);
        const uint32_t l1 = rd32(mdpVa, ctlBase + kCtlLayerExtBase + 4u * lm);
        const uint32_t l2 = rd32(mdpVa, ctlBase + kCtlLayerExt2Base + 4u * lm);
        const uint32_t l3 = rd32(mdpVa, ctlBase + kCtlLayerExt3Base + 4u * lm);

        // Rect 0
        if (spec.r0Idx == 0) {
            if (((l0 >> spec.r0Shift) & 0x7u) != 0u) return true;
            if (((l1 >> spec.r0ExtShift) & 0x3u) != 0u) return true;
        } else if (spec.r0Idx == 2) {
            if (((l2 >> spec.r0Shift) & 0xfu) != 0u) return true;
        }

        // Rect 1
        if (spec.r1Idx == 2) {
            if (((l2 >> spec.r1Shift) & 0xfu) != 0u) return true;
        } else if (spec.r1Idx == 3) {
            if (((l3 >> spec.r1Shift) & 0xfu) != 0u) return true;
        }
    }
    return false;
}

static void freeFlipBuffers() {
    for (unsigned i = 0; i < kFlipBufCount; ++i) {
        if (gFlip.wcMap[i]) {
            gFlip.wcMap[i]->release();
            gFlip.wcMap[i] = nullptr;
        }
        if (gFlip.bufDesc[i]) {
            gFlip.bufDesc[i]->release();
            gFlip.bufDesc[i] = nullptr;
        }
        gFlip.bufVa[i] = nullptr;
        gFlip.isWc[i] = false;
        gFlip.iova[i] = 0;
    }
    gFlip.bufBytes = 0;
}

static bool anyCtlFlushPending() {
    if (!gMmio.mdpVa) return false;
    for (uint32_t c = 0; c < gFlip.ctlCount; ++c) {
        if ((rd32(gMmio.mdpVa, gFlip.ctls[c].base + kCtlFlush) & gFlip.ctls[c].flushMask) != 0u) {
            return true;
        }
    }
    return false;
}

static void waitCtlFlushClear() {
    if (!anyCtlFlushPending()) return;
    // Wait up to one 120 Hz VBlank (~8.33 ms + margin) for hardware to latch the prior
    // CTL_FLUSH so we never overwrite SSPP_SRC0_ADDR while CTL_FLUSH is armed (which
    // would split dual-SSPP left/right halves across two different buffers on a VSYNC edge).
    for (unsigned i = 0; i < 190u; ++i) {
        IODelay(50);
        if (!anyCtlFlushPending()) return;
    }
}

static void writePipesAndFlush(uint32_t baseIova, bool useOrig) {
    if (!gMmio.mdpVa) return;
    for (uint32_t p = 0; p < gFlip.pipeCount; ++p) {
        const uint32_t addr = useOrig ? gFlip.pipes[p].origAddr : (baseIova + gFlip.pipes[p].pipeOffset);
        wr32(gMmio.mdpVa, gFlip.pipes[p].base + kSsppSrc0Addr, addr);
    }
    __asm__ volatile("dsb sy" ::: "memory");
    for (uint32_t c = 0; c < gFlip.ctlCount; ++c) {
        wr32(gMmio.mdpVa, gFlip.ctls[c].base + kCtlFlush, gFlip.ctls[c].flushMask);
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

} // namespace

// ---- Exported C hooks for NativeLegacyDisplay.cpp ----

extern "C" int sheng_dpu_vblank_register(void (*cb)(void *), void *ctx) {
    if (!initVblankOnce()) return -1;
    __atomic_store_n(&gVblank.cbCtx, ctx, __ATOMIC_RELEASE);
    __atomic_store_n(&gVblank.cb, cb, __ATOMIC_RELEASE);
    return 0;
}

extern "C" void sheng_dpu_vblank_arm(bool enable) {
    if (!gVblank.enabled || !gMmio.mdpVa) return;
    if (__atomic_load_n(&gVblank.faulted, __ATOMIC_ACQUIRE) != 0u) return;
    // Keep HW VBlank armed for the first 65 frames so vbHz always measures true panel refresh rate.
    if (!enable && __atomic_load_n(&gVblank.irqCount, __ATOMIC_ACQUIRE) < 65ull) return;
    const uint32_t want = enable ? 1u : 0u;
    const uint32_t prev = __atomic_exchange_n(&gVblank.armed, want, __ATOMIC_ACQ_REL);
    if (prev == want) return;
    const uint32_t cur = rd32(gMmio.mdpVa, kMdpIntrEn);
    if (enable) {
        wr32(gMmio.mdpVa, kMdpIntrClear, gVblank.vsyncBit);
        wr32(gMmio.mdpVa, kMdpIntrEn, cur | gVblank.vsyncBit);
    } else {
        wr32(gMmio.mdpVa, kMdpIntrEn, cur & ~gVblank.vsyncBit);
        wr32(gMmio.mdpVa, kMdpIntrClear, gVblank.vsyncBit);
    }
}

extern "C" uint64_t sheng_dpu_vblank_last_abs(void) {
    return gVblank.enabled ? __atomic_load_n(&gVblank.lastAbs, __ATOMIC_ACQUIRE) : 0ull;
}

extern "C" bool nabu_dpu5_flip_init(uint64_t gopBase, uint64_t gopBytes, uint64_t gopRowBytes) {
    if (gFlip.attempted) return gFlip.ready && !gFlip.faulted;

    gFlip.savedGopBase = gopBase;
    gFlip.savedGopBytes = gopBytes;
    gFlip.savedGopRowBytes = gopRowBytes;

    uint32_t scanout = 0;
    PE_parse_boot_argn("dpu-scanout", &scanout, sizeof(scanout));
    if (scanout < 2u) {
        gFlip.attempted = true;
        gFlip.failCode = 2u;
        IOLog("NabuDpu: page-flip disabled (dpu-scanout=%u)\n", scanout);
        return false;
    }
    if (!&native_ufs_dpu_state || !&native_ufs_dpu_map) {
        gFlip.attempted = true;
        gFlip.failCode = 3u;
        IOLog("NabuDpu: SMMU DPU map symbols unavailable, falling back to UEFI GOP\n");
        return false;
    }
    const uint32_t smmuState = native_ufs_dpu_state;
    if ((smmuState >> 31) == 0u) {
        // Boot-order race: NativeUfs may bring up the DPU SMMU bank after NativeLegacyDisplay::startDirect().
        // Keep gFlip.attempted=false so nabu_dpu5_flip_acquire() retries lazily once SMMU is active.
        gFlip.failCode = 1u;
        if (!gFlip.smmuPendingLogged) {
            gFlip.smmuPendingLogged = true;
            IOLog("NabuDpu: SMMU DPU bank pending (state=0x%08x), deferring flip init\n", smmuState);
        }
        return false;
    }

    gFlip.attempted = true;
    if (!gopBase || !gopBytes || gopBase > 0xffffffffULL || gopBytes > (64ULL << 20)) {
        gFlip.failCode = 4u;
        IOLog("NabuDpu: invalid GOP range base=0x%llx bytes=%llu, falling back\n",
              (unsigned long long)gopBase, (unsigned long long)gopBytes);
        return false;
    }
    if (!ensureMdpMapped()) {
        gFlip.failCode = 5u;
        IOLog("NabuDpu: MDP MMIO map failed, falling back to UEFI GOP\n");
        return false;
    }

    // 1. Scan all SM8150 SSPPs for active pipe(s) scanning out UEFI GOP [gopBase, gopBase + gopBytes).
    gFlip.pipeCount = 0;
    for (uint32_t i = 0; i < kSsppCount; ++i) {
        const SsppSpec &spec = kSsppSpecs[i];
        const uint32_t srcSize = rd32(gMmio.mdpVa, spec.base + kSsppSrcSize);
        const uint32_t srcXy   = rd32(gMmio.mdpVa, spec.base + kSsppSrcXy);
        const uint32_t outSize = rd32(gMmio.mdpVa, spec.base + kSsppOutSize);
        const uint32_t addr0   = rd32(gMmio.mdpVa, spec.base + kSsppSrc0Addr);
        const uint32_t stride0 = rd32(gMmio.mdpVa, spec.base + kSsppSrcYstride0) & 0xffffu;
        if (srcSize != 0u && stride0 != 0u &&
            uint64_t(addr0) >= gopBase && uint64_t(addr0) < gopBase + gopBytes) {
            if (gFlip.pipeCount < kMaxActivePipes) {
                DiscoveredPipe &p = gFlip.pipes[gFlip.pipeCount++];
                p.specIdx    = i;
                p.base       = spec.base;
                p.flushBit   = spec.flushBit;
                p.origAddr   = addr0;
                p.pipeOffset = static_cast<uint32_t>(uint64_t(addr0) - gopBase);
                p.srcSize    = srcSize;
                p.stride     = stride0;
                IOLog("NabuDpu: SSPP[%u] %s base=0x%05x src0=0x%08x off=0x%x stride=%u src=%ux%u xy=%u,%u out=%ux%u\n",
                      gFlip.pipeCount - 1u, spec.name, spec.base, addr0, p.pipeOffset, stride0,
                      srcSize & 0xffffu, srcSize >> 16, srcXy & 0xffffu, srcXy >> 16,
                      outSize & 0xffffu, outSize >> 16);
            }
        }
    }
    if (gFlip.pipeCount == 0u) {
        gFlip.failCode = 6u;
        IOLog("NabuDpu: no active SSPP matching GOP 0x%llx..0x%llx, falling back to UEFI GOP\n",
              (unsigned long long)gopBase, (unsigned long long)(gopBase + gopBytes));
        return false;
    }

    // 2. Scan SM8150 CTL_0..5 for all active CTL(s) referencing our active SSPP(s).
    gFlip.ctlCount = 0;
    for (uint32_t c = 0; c < kCtlCount; ++c) {
        const uint32_t ctlBase = kCtlBases[c];
        uint32_t flushMask = 0;
        for (uint32_t p = 0; p < gFlip.pipeCount; ++p) {
            if (ctlReferencesSspp(gMmio.mdpVa, ctlBase, kSsppSpecs[gFlip.pipes[p].specIdx])) {
                flushMask |= gFlip.pipes[p].flushBit;
            }
        }
        if (flushMask != 0u) {
            DiscoveredCtl &dc = gFlip.ctls[gFlip.ctlCount++];
            dc.ctlIdx    = c;
            dc.base      = ctlBase;
            dc.flushMask = flushMask;
            const uint32_t ctlTop = rd32(gMmio.mdpVa, ctlBase + kCtlTop);
            const uint32_t intfAct = rd32(gMmio.mdpVa, ctlBase + kCtlIntfActive);
            const uint32_t fetchAct = rd32(gMmio.mdpVa, ctlBase + kCtlFetchPipeActive);
            IOLog("NabuDpu: CTL_%u base=0x%04x flush_mask=0x%08x ctl_top=0x%08x intf_active=0x%08x fetch_active=0x%08x\n",
                  c, ctlBase, flushMask, ctlTop, intfAct, fetchAct);
        }
    }
    if (gFlip.ctlCount == 0u) {
        gFlip.failCode = 7u;
        IOLog("NabuDpu: no active CTL references discovered SSPP(s), falling back to UEFI GOP\n");
        return false;
    }

    // 3. Allocate 3 pinned 4K-page-backed portrait buffers and map into DPU SMMU slots 0, 1, 2.
    const uint64_t bufBytes = (gopBytes + 4095ULL) & ~4095ULL;
    const uint32_t numPages = static_cast<uint32_t>(bufBytes / 4096ULL);
    uint64_t *pageList = static_cast<uint64_t *>(IOMallocData(size_t(numPages) * sizeof(uint64_t)));
    if (!pageList) {
        gFlip.failCode = 8u;
        IOLog("NabuDpu: failed to allocate page list (%u pages), falling back\n", numPages);
        return false;
    }

    const IOOptionBits allocOpts = static_cast<IOOptionBits>(kIODirectionInOut) |
                                   static_cast<IOOptionBits>(kIOMemoryMapperNone);
    bool ok = true;
    for (unsigned s = 0; s < kFlipBufCount && ok; ++s) {
        IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithOptions(
            kernel_task, allocOpts, static_cast<vm_size_t>(bufBytes), PAGE_SIZE);
        if (!desc || !desc->getBytesNoCopy()) {
            if (desc) desc->release();
            IOLog("NabuDpu: buffer[%u] alloc (%llu bytes) failed, falling back\n",
                  s, (unsigned long long)bufBytes);
            ok = false;
            break;
        }
        gFlip.bufDesc[s] = desc;

        // Zero via cached mapping, then clean+invalidate to PoC so no dirty cache lines alias WC writes.
        void *cachedVa = desc->getBytesNoCopy();
        bzero(cachedVa, static_cast<size_t>(bufBytes));
        cleanDcacheCivac(cachedVa, bufBytes);

        // Prefer Write-Combining mapping (copyRotate270BGRA is 16x16 tiled for 64-bit WC stores).
        IOMemoryMap *wc = desc->createMappingInTask(kernel_task, 0, kIOMapAnywhere | kIOMapWriteCombineCache);
        if (wc && wc->getVirtualAddress() && wc->getLength() >= bufBytes) {
            gFlip.wcMap[s] = wc;
            gFlip.bufVa[s] = reinterpret_cast<volatile void *>(wc->getVirtualAddress());
            gFlip.isWc[s] = true;
        } else {
            if (wc) wc->release();
            gFlip.bufVa[s] = cachedVa;
            gFlip.isWc[s] = false;
        }

        // Extract every 4 KiB physical page and map into SMMU DPU slot s (0, 1, 2).
        for (uint32_t pg = 0; pg < numPages; ++pg) {
            IOByteCount segLen = 0;
            const uint64_t pa = desc->getPhysicalSegment(static_cast<IOByteCount>(pg) * 4096u, &segLen, kIOMemoryMapperNone);
            if (!pa || (pa & 4095ULL) || segLen < 4096u) {
                IOLog("NabuDpu: buffer[%u] page %u invalid pa=0x%llx len=%llu\n",
                      s, pg, (unsigned long long)pa, (unsigned long long)segLen);
                ok = false;
                break;
            }
            pageList[pg] = pa;
        }
        if (!ok) break;

        const uint32_t iova = native_ufs_dpu_map(s, pageList, numPages);
        if (!iova) {
            IOLog("NabuDpu: native_ufs_dpu_map(slot=%u, pages=%u) failed, falling back\n", s, numPages);
            ok = false;
            break;
        }
        gFlip.iova[s] = iova;
    }

    IOFreeData(pageList, size_t(numPages) * sizeof(uint64_t));

    if (!ok) {
        gFlip.failCode = 9u;
        freeFlipBuffers();
        return false;
    }

    gFlip.bufBytes = bufBytes;
    gFlip.front = static_cast<int>(kFlipBufCount - 1u); // first acquire returns 0, then 1, then 2
    gFlip.latchedBuf = -1;
    gFlip.lastCommitFrame = 0;
    gFlip.flipCount = 0;
    gFlip.faulted = false;
    gFlip.failCode = 0u;
    gFlip.ready = true;
    IOLog("NabuDpu: HW triple-buffered flip READY pipes=%u ctls=%u bufs=%u bytes=%llu rowBytes=%llu pages=%u iova0=0x%08x iova1=0x%08x iova2=0x%08x wc=%u/%u/%u smmu_bank=%u\n",
          gFlip.pipeCount, gFlip.ctlCount, kFlipBufCount, (unsigned long long)bufBytes, (unsigned long long)gopRowBytes,
          numPages, gFlip.iova[0], gFlip.iova[1], gFlip.iova[2],
          gFlip.isWc[0] ? 1u : 0u, gFlip.isWc[1] ? 1u : 0u, gFlip.isWc[2] ? 1u : 0u,
          smmuState & 0xffu);
    return true;
}

extern "C" int nabu_dpu5_flip_acquire(volatile void **outVa, uint64_t *outBytes) {
    if (!gFlip.ready && !gFlip.faulted && !gFlip.attempted && gFlip.savedGopBase != 0ull) {
        if (&native_ufs_dpu_state && ((native_ufs_dpu_state >> 31) != 0u)) {
            nabu_dpu5_flip_init(gFlip.savedGopBase, gFlip.savedGopBytes, gFlip.savedGopRowBytes);
        }
    }
    if (!gFlip.ready || gFlip.faulted) return -1;
    const uint64_t curFrame = currentDpuFrameCount();
    if (gFlip.flipCount > 0ull && curFrame != gFlip.lastCommitFrame) {
        gFlip.latchedBuf = gFlip.front;
    }
    int back = (gFlip.front + 1) % static_cast<int>(kFlipBufCount);
    // Never hand back the buffer DPU is still actively scanning out within the same VBlank.
    if (gFlip.latchedBuf >= 0 && back == gFlip.latchedBuf && gFlip.front != gFlip.latchedBuf) {
        back = (gFlip.front + 2) % static_cast<int>(kFlipBufCount);
    }
    if (!gFlip.bufVa[back] || !gFlip.iova[back]) return -1;
    if (outVa) *outVa = gFlip.bufVa[back];
    if (outBytes) *outBytes = gFlip.bufBytes;
    return back;
}

extern "C" bool nabu_dpu5_flip_commit(int bufIndex) {
    if (!gFlip.ready || gFlip.faulted || bufIndex < 0 || bufIndex >= static_cast<int>(kFlipBufCount)) return false;
    if (!gFlip.isWc[bufIndex]) {
        cleanDcacheCvac(const_cast<const void *>(reinterpret_cast<const volatile void *>(gFlip.bufVa[bufIndex])), gFlip.bufBytes);
    } else {
        __asm__ volatile("dsb sy" ::: "memory");
    }

    // Ensure prior dual-SSPP CTL_FLUSH has cleanly latched at VSYNC before updating SSPP_SRC0_ADDR.
    waitCtlFlushClear();

    const uint64_t curFrame = currentDpuFrameCount();
    if (gFlip.flipCount > 0ull && (curFrame != gFlip.lastCommitFrame || !anyCtlFlushPending())) {
        gFlip.latchedBuf = gFlip.front;
    }
    writePipesAndFlush(gFlip.iova[bufIndex], false);
    gFlip.front = bufIndex;
    gFlip.lastCommitFrame = curFrame;
    const uint64_t n = ++gFlip.flipCount;
    if (n == 1ull && gVblank.enabled && !__atomic_load_n(&gVblank.armed, __ATOMIC_ACQUIRE) &&
        !__atomic_load_n(&gVblank.faulted, __ATOMIC_ACQUIRE)) {
        sheng_dpu_vblank_arm(true);
    }

    // Watch SMMU FSR on early flips (and periodically) for instant fail-safe revert to UEFI GOP.
    if (&native_ufs_dpu_live && (n <= 16ull || (n & 255ull) == 0ull)) {
        const uint32_t fsr = native_ufs_dpu_live(1u);
        if (fsr != 0xffffffffU && (fsr & kSmmuFaultMask) != 0u) {
            writePipesAndFlush(0u, true);
            gFlip.faulted = true;
            gFlip.ready = false;
            IOLog("NabuDpu: SMMU fault fsr=0x%08x on flip #%llu, reverted to UEFI GOP\n",
                  fsr, (unsigned long long)n);
            return false;
        }
        if (n == 1ull) {
            IOLog("NabuDpu: First HW page-flip committed buf=%d iova=0x%08x fsr=0x%08x\n",
                  bufIndex, gFlip.iova[bufIndex], fsr);
        }
    } else if (n == 1ull) {
        IOLog("NabuDpu: First HW page-flip committed buf=%d iova=0x%08x\n",
              bufIndex, gFlip.iova[bufIndex]);
    }
    return true;
}

extern "C" void nabu_dpu5_flip_revert(void) {
    if (!gFlip.ready && !gFlip.faulted) return;
    if (gFlip.pipeCount > 0u && gFlip.ctlCount > 0u && gMmio.mdpVa) {
        writePipesAndFlush(0u, true);
    }
    gFlip.ready = false;
}

extern "C" IOBufferMemoryDescriptor *nabu_dpu5_flip_get_desc(int bufIndex) {
    if (!gFlip.ready || gFlip.faulted || bufIndex < 0 || bufIndex >= static_cast<int>(kFlipBufCount)) {
        return nullptr;
    }
    return gFlip.bufDesc[bufIndex];
}

extern "C" void nabu_dpu5_format_status(char *buf, size_t bufLen) {
    if (!buf || bufLen == 0u) return;
    const uint32_t smmu = (&native_ufs_dpu_state) ? static_cast<uint32_t>(native_ufs_dpu_state) : 0u;
    const uint64_t vbIrq = __atomic_load_n(&gVblank.irqCount, __ATOMIC_ACQUIRE);
    uint64_t hzX100 = __atomic_load_n(&gVblank.avgHzX100, __ATOMIC_ACQUIRE);
    if (hzX100 == 0ull && vbIrq >= 2ull) {
        const uint64_t t0 = __atomic_load_n(&gVblank.firstAbs, __ATOMIC_ACQUIRE);
        const uint64_t t1 = __atomic_load_n(&gVblank.lastAbs, __ATOMIC_ACQUIRE);
        if (t1 > t0) {
            uint64_t deltaNs = 0;
            absolutetime_to_nanoseconds(t1 - t0, &deltaNs);
            const uint64_t avgUs = (deltaNs / (vbIrq - 1ull)) / 1000ull;
            if (avgUs > 0ull) hzX100 = 100000000ull / avgUs;
        }
    }
    const uint32_t mdpEn = gMmio.mdpVa ? rd32(gMmio.mdpVa, kMdpIntrEn) : 0u;
    const uint32_t mdpSt = gMmio.mdpVa ? rd32(gMmio.mdpVa, kMdpIntrStatus) : 0u;
    const uint32_t mdssSt = gMmio.mdssVa ? rd32(gMmio.mdssVa, kMdssHwIntrStatus) : 0u;
    const uint32_t fc = (gMmio.mdpVa && gVblank.intfBase) ? rd32(gMmio.mdpVa, gVblank.intfBase + kIntfFrameCount) : 0u;
    snprintf(buf, bufLen,
             "smmu=0x%08x flipReady=%u fault=%u fail=%u pipes=%u ctls=%u bufs=%u flips=%llu vblankEn=%u vbArmed=%u vbIntf=%u vbIrq=%llu vbSpur=%u vbFault=%u vbHz=%llu.%02llu mdpEn=0x%x mdpSt=0x%x mdssSt=0x%x spiRb=0x%x fc=%u",
             smmu,
             gFlip.ready ? 1u : 0u,
             gFlip.faulted ? 1u : 0u,
             gFlip.failCode,
             gFlip.pipeCount,
             gFlip.ctlCount,
             gFlip.ready ? kFlipBufCount : 0u,
             (unsigned long long)gFlip.flipCount,
             gVblank.enabled ? 1u : 0u,
             __atomic_load_n(&gVblank.armed, __ATOMIC_ACQUIRE),
             gVblank.intfId,
             (unsigned long long)vbIrq,
             __atomic_load_n(&gVblank.spurious, __ATOMIC_ACQUIRE),
             __atomic_load_n(&gVblank.faulted, __ATOMIC_ACQUIRE),
             (unsigned long long)(hzX100 / 100ull),
             (unsigned long long)(hzX100 % 100ull),
             mdpEn, mdpSt, mdssSt, gVblank.spiReadback, fc);
}
