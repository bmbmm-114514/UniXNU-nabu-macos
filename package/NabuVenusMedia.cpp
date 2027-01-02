// SPDX-License-Identifier: BSD-2-Clause-Patent
// SM8150 Venus 4.x Stateful V4L2 Decoder Bridge (implements QcomIris IrisMedia.h
// for macOS 27.3 VideoToolbox VtHost.cpp / VtParavirt.cpp).
//
// No global C++ constructors (zero __DATA,__mod_init_func).

#include "video/IrisMedia.h"
#include "NabuVenusHfi.h"
#include "NabuVenusSession.h"
#include "NabuVideoProbe.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <stdint.h>
#include <string.h>

extern "C" {
volatile uint32_t nabu_venus_media_stats[16];
}

namespace {

enum : uint32_t {
    IocGFmt           = 4,
    IocSFmt           = 5,
    IocReqbufs        = 8,
    IocQuerybuf       = 9,
    IocQbuf           = 15,
    IocStreamon       = 18,
    IocStreamoff      = 19,
    IocGCtrl          = 27,
    IocSCtrl          = 28,
    IocEnumFramesizes = 74,
    IocSubscribeEvent = 90,
    IocDecoderCmd     = 96,

    TypeCaptureMplane = 9,
    TypeOutputMplane  = 10,
    MemoryUserPtr     = 2,

    EventEos          = 2,
    EventSourceChange = 5,

    BufFlagKeyframe   = 0x00000008u,
    BufFlagError      = 0x00000040u,
    BufFlagLast       = 0x00100000u,

    CidMinBuffersForCapture = 0x00980927u,
    CidDisplayDelay         = 0x00990b8du,
    CidDisplayDelayEnable   = 0x00990b8eu,

    DecCmdStart       = 0,
    DecCmdStop        = 1,

    EvtError          = 0,
    EvtDqbuf          = 1,
    EvtEvent          = 2,

    FourccH264        = 0x34363248u,
    FourccHevc        = 0x43564548u,
    FourccNv12        = 0x3231564eu,

    FrmsizeStepwise   = 3,
};

enum : int {
    Enoent = 2,
    Eio    = 5,
    Enomem = 12,
    Ebusy  = 16,
    Enodev = 19,
    Einval = 22,
    Enotty = 25,
};

struct V4l2Buffer {
    uint32_t index, type, bytesused, flags, field, pad0;
    int64_t sec, usec;
    uint8_t timecode[16];
    uint32_t sequence, memory;
    uint64_t m;
    uint32_t length, reserved2, request_fd, pad1;
    struct {
        uint32_t bytesused, length;
        uint64_t m;
        uint32_t data_offset, reserved[11];
    } plane;
};
static_assert(sizeof(V4l2Buffer) == 88 + 64, "v4l2_buffer + v4l2_plane");

struct V4l2Format {
    uint32_t type, pad;
    uint32_t width, height, pixelformat, field, colorspace;
    struct {
        uint32_t sizeimage, bytesperline;
        uint16_t reserved[6];
    } planes[8];
    uint8_t num_planes, flags, ycbcr, quantization, xfer, reserved[7];
    uint8_t rest[200 - 192];
};
static_assert(sizeof(V4l2Format) == 208, "v4l2_format");

constexpr unsigned kMaxSessions   = 8;
constexpr unsigned kMaxInputs     = 8;
constexpr unsigned kMaxCaptures   = 32;
constexpr unsigned kMaxInternal   = 24;
constexpr unsigned kMaxDpb        = 24;
constexpr unsigned kRingSize      = 256;
constexpr uint32_t kDpbTagBase    = 0x100u;

constexpr uint32_t kMinWidth      = 96;
constexpr uint32_t kMinHeight     = 96;
constexpr uint32_t kMaxWidth      = 4096;
constexpr uint32_t kMaxHeight     = 4096;

struct VenusBufMap {
    IOMemoryDescriptor *memory;
    uint32_t iova;
    uint32_t size;
    bool ownedDesc; /* true if allocated by us */
};

struct Slot {
    VenusBufMap map;
    IOMemoryDescriptor *clientMem;
    uint64_t user;
    uint32_t length;
    bool mapped;
    bool queued;
};

struct InternalBuf {
    uint32_t type;
    VenusBufMap map;
    bool active;
};

struct DpbBuf {
    VenusBufMap map;
    uint32_t tag;
    bool active;
    bool ownedByFw;
};

struct VenusSession {
    bool used;
    bool opened;
    bool loaded;
    bool started;
    bool failed;
    bool inputOn;
    bool outputOn;
    bool haveInfo;
    bool draining;
    bool delayEnabled;
    uint32_t delay;

    uint32_t id;        /* V4L2 session ID (also HFI session_id) */
    uint32_t hfiCodec;  /* NABU_HFI_VIDEO_CODEC_H264 / HEVC */
    bool codecSet;

    uint32_t width;        /* input / coded width */
    uint32_t height;       /* input / coded height */
    uint32_t outWidth;     /* aligned 128 stride */
    uint32_t outHeight;    /* aligned 32 scanlines */
    uint32_t inSize;       /* compressed input buffer size */
    uint32_t opbSize;      /* linear NV12 output2 buffer size */
    uint32_t dpbSize;      /* UBWC NV12 output buffer size */
    uint32_t minCapBufs;   /* minimum capture/DPB buffers */
    uint32_t bitDepth;

    uint32_t inCount;
    uint32_t outCount;
    Slot in[kMaxInputs];
    Slot out[kMaxCaptures];
    InternalBuf internal[kMaxInternal];
    DpbBuf dpb[kMaxDpb];

    /* Synchronous HFI command wait state (protected by gLock) */
    uint32_t waitPktType;
    bool cmdDone;
    uint32_t cmdErr;
    bool propDone;
    nabu_hfi_bufreqs_info_t bufreqs;
};

struct Note {
    uint32_t kind;
    uint32_t session;
    V4l2Buffer buffer;
    uint32_t event;
};

static IOLock *gLock = nullptr;
static bool gMediaUp = false;
static bool gEventThreadStarted = false;
static bool gPumpThreadStarted = false;
static VenusSession *gSessions = nullptr;
static Note *gRing = nullptr;
static uint32_t gHead = 0;
static uint32_t gTail = 0;
static uint32_t gNextId = 1;
static void (*gSink)(void *, const uint8_t *, uint32_t) = nullptr;
static void *gSinkContext = nullptr;

static inline uint32_t alignUp(uint32_t v, uint32_t a) {
    return (v + a - 1u) & ~(a - 1u);
}

static void cacheSync(IOMemoryDescriptor *memory, uint64_t length) {
    if (memory && length) {
        memory->performOperation(kIOMemoryIncoherentIOFlush, 0, length);
    }
}

static bool mapMemDescToVenus(IOMemoryDescriptor *memory, uint32_t needBytes,
                              bool ownedDesc, VenusBufMap *out) {
    *out = {};
    if (!memory || !needBytes) return false;
    const uint32_t aligned = alignUp(needBytes, 4096u);
    if (memory->getLength() < aligned) return false;

    if (!ownedDesc) {
        if (memory->prepare(kIODirectionInOut) != kIOReturnSuccess) return false;
        memory->retain();
    }

    const uint32_t pageCount = aligned >> 12;
    uint64_t *pages = static_cast<uint64_t *>(IOMallocData(pageCount * sizeof(uint64_t)));
    if (!pages) {
        if (!ownedDesc) {
            memory->complete(kIODirectionInOut);
            memory->release();
        }
        return false;
    }

    bool gatherOk = true;
    uint32_t idx = 0;
    for (uint64_t off = 0; off < aligned;) {
        IOByteCount segLen = 0;
        const addr64_t pa = memory->getPhysicalSegment(off, &segLen, kIOMemoryMapperNone);
        if (!pa || (pa & 0xfffULL) || !segLen) {
            gatherOk = false;
            break;
        }
        const uint64_t rem = aligned - off;
        const uint64_t take = (segLen < rem) ? segLen : rem;
        const uint32_t segPages = static_cast<uint32_t>((take + 4095u) >> 12);
        for (uint32_t p = 0; p < segPages && idx < pageCount; ++p) {
            pages[idx++] = pa + (static_cast<uint64_t>(p) << 12);
        }
        off += static_cast<uint64_t>(segPages) << 12;
    }

    uint32_t iova = 0;
    if (gatherOk && idx == pageCount) {
        iova = nabu_venus_iova_alloc(aligned);
        if (iova && !nabu_venus_smmu_map_pages(iova, pages, pageCount, true)) {
            nabu_venus_iova_free(iova, aligned);
            iova = 0;
        }
    }
    IOFreeData(pages, pageCount * sizeof(uint64_t));

    if (!iova) {
        if (!ownedDesc) {
            memory->complete(kIODirectionInOut);
            memory->release();
        }
        return false;
    }

    out->memory    = memory;
    out->iova      = iova;
    out->size      = aligned;
    out->ownedDesc = ownedDesc;
    return true;
}

static bool allocVenusBuf(uint32_t bytes, VenusBufMap *out) {
    *out = {};
    const uint32_t aligned = alignUp(bytes, 4096u);
    if (!aligned) return false;
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithOptions(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPageable),
        aligned,
        4096u);
    if (!desc) return false;
    if (desc->prepare(kIODirectionInOut) != kIOReturnSuccess) {
        desc->release();
        return false;
    }
    if (void *va = desc->getBytesNoCopy()) {
        bzero(va, aligned);
    }
    cacheSync(desc, aligned);
    if (!mapMemDescToVenus(desc, aligned, true, out)) {
        desc->complete(kIODirectionInOut);
        desc->release();
        return false;
    }
    return true;
}

static void freeVenusBuf(VenusBufMap *b) {
    if (!b || !b->memory) return;
    if (b->iova && b->size) {
        (void)nabu_venus_smmu_unmap(b->iova, b->size);
        nabu_venus_iova_free(b->iova, b->size);
    }
    b->memory->complete(kIODirectionInOut);
    b->memory->release();
    *b = {};
}

static VenusSession *findSessionLocked(uint32_t id) {
    if (!gSessions) return nullptr;
    for (unsigned i = 0; i < kMaxSessions; ++i) {
        if (gSessions[i].used && gSessions[i].id == id) return &gSessions[i];
    }
    return nullptr;
}

static void notePushLocked(const Note &n) {
    if (!gRing) return;
    if (gHead - gTail >= kRingSize) {
        if (VenusSession *m = findSessionLocked(n.session)) m->failed = true;
        nabu_venus_media_stats[6] = nabu_venus_media_stats[6] + 1;
        return;
    }
    gRing[gHead++ % kRingSize] = n;
    IOLockWakeup(gLock, &gRing, true);
}

static void noteEventLocked(VenusSession *m, uint32_t kind, uint32_t event) {
    Note n = {};
    n.kind    = kind;
    n.session = m->id;
    n.event   = event;
    notePushLocked(n);
}

static void noteBufferLocked(VenusSession *m, uint32_t type, uint32_t index,
                             const Slot &slot, uint32_t bytesused,
                             uint32_t flags, uint64_t timestamp) {
    Note n = {};
    n.kind    = EvtDqbuf;
    n.session = m->id;
    V4l2Buffer &b = n.buffer;
    b.index           = index;
    b.type            = type;
    b.flags           = flags;
    b.memory          = MemoryUserPtr;
    b.length          = 1;
    b.sec             = static_cast<int64_t>(timestamp);
    b.plane.bytesused = bytesused;
    b.plane.length    = slot.length;
    b.plane.m         = slot.user;
    notePushLocked(n);
}

static int hfiSendLocked(const void *pkt, int pktLen) {
    if (pktLen <= 0) return -Einval;
    nabu_venus_hfi_t *hfi = nabu_venus_get_hfi();
    if (!hfi) return -Enodev;
    uint32_t rxReq = 0u;
    const int rc = nabu_venus_hfi_write_queue(
        hfi, NABU_HFI_IFACEQ_CMD_IDX, pkt, static_cast<uint32_t>(pktLen), &rxReq);
    if (rc != NABU_HFI_OK) return -Eio;
    if (rxReq) {
        nabu_venus_ring_doorbell();
    }
    return 0;
}

static int hfiSendAndWaitLocked(VenusSession *m, const void *pkt, int pktLen,
                                uint32_t expectMsgType, uint32_t timeoutMs = 2000u) {
    m->waitPktType = expectMsgType;
    m->cmdDone     = false;
    m->cmdErr      = NABU_HFI_ERR_NONE;
    const int rc = hfiSendLocked(pkt, pktLen);
    if (rc) {
        m->waitPktType = 0u;
        return rc;
    }
    uint64_t deadline = 0;
    clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
    while (!m->cmdDone && !m->failed && mach_absolute_time() < deadline) {
        IOLockSleepDeadline(gLock, m, deadline, THREAD_UNINT);
    }
    m->waitPktType = 0u;
    if (!m->cmdDone) {
        IOLog("NabuVenus: session %u wait msg 0x%x TIMEOUT\n", m->id, expectMsgType);
        return -Eio;
    }
    if (m->cmdErr != NABU_HFI_ERR_NONE) {
        IOLog("NabuVenus: session %u msg 0x%x err=0x%x\n", m->id, expectMsgType, m->cmdErr);
        return -Eio;
    }
    return 0;
}

static int hfiGetBufreqsLocked(VenusSession *m, uint32_t timeoutMs = 2000u) {
    uint8_t pkt[32];
    const int n = nabu_venus_build_session_get_prop(
        pkt, sizeof(pkt), m->id, NABU_HFI_PROPERTY_CONFIG_BUFFER_REQUIREMENTS);
    m->propDone = false;
    memset(&m->bufreqs, 0, sizeof(m->bufreqs));
    const int rc = hfiSendLocked(pkt, n);
    if (rc) return rc;

    uint64_t deadline = 0;
    clock_interval_to_deadline(timeoutMs, kMillisecondScale, &deadline);
    while (!m->propDone && !m->failed && mach_absolute_time() < deadline) {
        IOLockSleepDeadline(gLock, m, deadline, THREAD_UNINT);
    }
    return m->propDone ? 0 : -Eio;
}

static const nabu_hfi_buffer_requirements_t *findBufreqLocked(const VenusSession *m, uint32_t type) {
    for (uint32_t i = 0; i < m->bufreqs.count; ++i) {
        if (m->bufreqs.req[i].type == type) return &m->bufreqs.req[i];
    }
    return nullptr;
}

static void queueDpbBufLocked(VenusSession *m, DpbBuf &d) {
    if (!d.active || d.ownedByFw || !d.map.iova) return;
    uint8_t pkt[64];
    const int n = nabu_venus_build_session_ftb(
        pkt, sizeof(pkt), m->id, 0u /* HFI_BUFFER_OUTPUT */, d.map.iova, d.map.size, d.tag);
    if (hfiSendLocked(pkt, n) == 0) {
        d.ownedByFw = true;
    }
}

static void freeInternalBufsLocked(VenusSession *m, bool scratchOnly) {
    uint8_t pkt[64];
    for (unsigned i = 0; i < kMaxInternal; ++i) {
        InternalBuf &ib = m->internal[i];
        if (!ib.active) continue;
        if (scratchOnly && (ib.type == NABU_HFI_BUFFER_INTERNAL_PERSIST ||
                            ib.type == NABU_HFI_BUFFER_INTERNAL_PERSIST_1)) {
            continue;
        }
        if (m->opened && !m->failed) {
            const int n = nabu_venus_build_session_release_buffer(
                pkt, sizeof(pkt), m->id, ib.type, ib.map.size, ib.map.iova, 1u);
            (void)hfiSendAndWaitLocked(m, pkt, n, NABU_HFI_MSG_SESSION_RELEASE_BUFFERS, 1000u);
        }
        VenusBufMap toFree = ib.map;
        ib = {};
        IOLockUnlock(gLock);
        freeVenusBuf(&toFree);
        IOLockLock(gLock);
    }
}

static int allocInternalBufsLocked(VenusSession *m, bool scratchOnly) {
    static const uint32_t kAllTypes[] = {
        NABU_HFI_BUFFER_INTERNAL_SCRATCH_4XX,
        NABU_HFI_BUFFER_INTERNAL_SCRATCH_1_4XX,
        NABU_HFI_BUFFER_INTERNAL_SCRATCH_2_4XX,
        NABU_HFI_BUFFER_INTERNAL_PERSIST,
        NABU_HFI_BUFFER_INTERNAL_PERSIST_1,
    };
    const unsigned typeCount = scratchOnly ? 3u : 5u;

    if (hfiGetBufreqsLocked(m) != 0) {
        IOLog("NabuVenus: session %u GET_PROPERTY(BUFFER_REQUIREMENTS) failed\n", m->id);
        return -Eio;
    }

    uint8_t pkt[64];
    for (unsigned t = 0; t < typeCount; ++t) {
        const nabu_hfi_buffer_requirements_t *req = findBufreqLocked(m, kAllTypes[t]);
        if (!req || !req->size) continue;
        const uint32_t cnt = req->count_actual ? req->count_actual : 1u;
        for (uint32_t c = 0; c < cnt; ++c) {
            unsigned slot = kMaxInternal;
            for (unsigned s = 0; s < kMaxInternal; ++s) {
                if (!m->internal[s].active) { slot = s; break; }
            }
            if (slot == kMaxInternal) return -Enomem;

            const uint32_t sz = req->size;
            IOLockUnlock(gLock);
            VenusBufMap bm = {};
            const bool ok = allocVenusBuf(sz, &bm);
            IOLockLock(gLock);
            if (!ok) return -Enomem;

            const int n = nabu_venus_build_session_set_buffer(
                pkt, sizeof(pkt), m->id, kAllTypes[t], bm.size, bm.iova);
            if (hfiSendLocked(pkt, n) != 0) {
                IOLockUnlock(gLock);
                freeVenusBuf(&bm);
                IOLockLock(gLock);
                return -Eio;
            }
            m->internal[slot] = {kAllTypes[t], bm, true};
        }
    }
    return 0;
}

static void freeDpbBufsLocked(VenusSession *m) {
    for (unsigned i = 0; i < kMaxDpb; ++i) {
        if (!m->dpb[i].active) continue;
        VenusBufMap toFree = m->dpb[i].map;
        m->dpb[i] = {};
        IOLockUnlock(gLock);
        freeVenusBuf(&toFree);
        IOLockLock(gLock);
    }
}

static int allocDpbBufsLocked(VenusSession *m) {
    freeDpbBufsLocked(m);
    const uint32_t dpbSz = m->dpbSize;
    if (!dpbSz) return -Einval;

    uint32_t count = m->minCapBufs;
    if (const nabu_hfi_buffer_requirements_t *req = findBufreqLocked(m, NABU_HFI_BUFFER_OUTPUT)) {
        const uint32_t fwMin = nabu_hfi_bufreq_count_min_4xx(req);
        if (fwMin > count) count = fwMin;
    }
    if (count < 6u) count = 6u;
    if (count > kMaxDpb) count = kMaxDpb;

    for (uint32_t i = 0; i < count; ++i) {
        IOLockUnlock(gLock);
        VenusBufMap bm = {};
        const bool ok = allocVenusBuf(dpbSz, &bm);
        IOLockLock(gLock);
        if (!ok) {
            freeDpbBufsLocked(m);
            return -Enomem;
        }
        m->dpb[i] = {bm, kDpbTagBase + i, true, false};
    }
    return 0;
}

static void unmapSlotLocked(Slot &slot) {
    if (!slot.mapped) {
        slot = {};
        return;
    }
    VenusBufMap bm = slot.map;
    slot = {};
    IOLockUnlock(gLock);
    freeVenusBuf(&bm);
    IOLockLock(gLock);
}

static void unmapQueueLocked(VenusSession *m, bool input) {
    Slot *slots = input ? m->in : m->out;
    const unsigned count = input ? kMaxInputs : kMaxCaptures;
    for (unsigned i = 0; i < count; ++i) {
        if (slots[i].mapped) unmapSlotLocked(slots[i]);
        else slots[i] = {};
    }
}

static int configureOutputPropsLocked(VenusSession *m, uint32_t width, uint32_t height) {
    uint8_t pkt[64];
    const uint32_t alignedW = alignUp(width, 128u);
    const uint32_t alignedH = alignUp(height, 32u);
    m->opbSize = nabu_venus_framesz_nv12(width, height);
    m->dpbSize = nabu_venus_framesz_nv12_ubwc(width, height);

    const uint32_t mbs = (alignUp(width, 16u) * alignUp(height, 16u)) / 256u;
    const uint32_t workMode = (mbs <= 3680u) ? NABU_HFI_VIDC_WORK_MODE_1 : NABU_HFI_VIDC_WORK_MODE_2;

    if (hfiSendLocked(pkt, nabu_venus_build_prop_work_mode(pkt, sizeof(pkt), m->id, workMode))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_core_usage(pkt, sizeof(pkt), m->id, NABU_HFI_VIDC_CORE_ID_1))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_uncomp_fmt(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT2, NABU_HFI_COLOR_FORMAT_NV12))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_multi_stream_4xx(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT, 0u))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_multi_stream_4xx(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT2, 1u))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_uncomp_fmt(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT, NABU_HFI_COLOR_FORMAT_NV12_UBWC))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_frame_size(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT2, alignedW, alignedH))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_buf_size(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT2, m->opbSize))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_buf_size(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT, m->dpbSize))) return -Eio;

    const uint32_t inCnt  = m->inCount ? m->inCount : 4u;
    const uint32_t outCnt = m->outCount ? m->outCount : 16u;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_buf_count_4xx(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_INPUT, inCnt, inCnt))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_buf_count_4xx(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT, outCnt, outCnt))) return -Eio;
    if (hfiSendLocked(pkt, nabu_venus_build_prop_buf_count_4xx(pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_OUTPUT2, outCnt, outCnt))) return -Eio;
    return 0;
}

static void closeVenusSessionLocked(VenusSession *m) {
    uint8_t pkt[64];
    if (m->opened) {
        if (m->started && !m->failed) {
            (void)hfiSendAndWaitLocked(
                m, pkt, nabu_venus_build_session_cmd(pkt, sizeof(pkt), NABU_HFI_CMD_SESSION_STOP, m->id),
                NABU_HFI_MSG_SESSION_STOP, 1000u);
        }
        m->started = false;
        if (m->loaded && !m->failed) {
            (void)hfiSendAndWaitLocked(
                m, pkt, nabu_venus_build_session_cmd(pkt, sizeof(pkt), NABU_HFI_CMD_SESSION_RELEASE_RESOURCES, m->id),
                NABU_HFI_MSG_SESSION_RELEASE_RESOURCES, 1000u);
        }
        m->loaded = false;
        freeInternalBufsLocked(m, false);
        if (!m->failed) {
            (void)hfiSendAndWaitLocked(
                m, pkt, nabu_venus_build_session_cmd(pkt, sizeof(pkt), NABU_HFI_CMD_SYS_SESSION_END, m->id),
                NABU_HFI_MSG_SYS_SESSION_END, 1000u);
        } else {
            (void)hfiSendAndWaitLocked(
                m, pkt, nabu_venus_build_session_cmd(pkt, sizeof(pkt), NABU_HFI_CMD_SYS_SESSION_ABORT, m->id),
                NABU_HFI_MSG_SYS_SESSION_ABORT, 500u);
        }
        m->opened = false;
    }
    freeDpbBufsLocked(m);
    m->inputOn  = false;
    m->outputOn = false;
    m->draining = false;
}

// ---- HFI MSG Pump Thread & Event Delivery Thread ----
static void dispatchHfiMsgLocked(const uint8_t *msgBuf, uint32_t pktLen) {
    if (pktLen < sizeof(nabu_hfi_pkt_hdr_t)) return;
    nabu_hfi_pkt_hdr_t hdr = {};
    memcpy(&hdr, msgBuf, sizeof(hdr));

    switch (hdr.pkt_type) {
    case NABU_HFI_MSG_SYS_SESSION_INIT:
    case NABU_HFI_MSG_SYS_SESSION_END:
    case NABU_HFI_MSG_SYS_SESSION_ABORT:
    case NABU_HFI_MSG_SESSION_LOAD_RESOURCES:
    case NABU_HFI_MSG_SESSION_START:
    case NABU_HFI_MSG_SESSION_STOP:
    case NABU_HFI_MSG_SESSION_FLUSH:
    case NABU_HFI_MSG_SESSION_RELEASE_RESOURCES:
    case NABU_HFI_MSG_SESSION_RELEASE_BUFFERS: {
        nabu_hfi_session_resp_t resp = {};
        if (nabu_venus_parse_session_done(msgBuf, pktLen, &resp) != NABU_HFI_OK) return;
        VenusSession *m = findSessionLocked(resp.session_id);
        if (m && m->waitPktType == hdr.pkt_type) {
            m->cmdErr  = resp.error_type;
            m->cmdDone = true;
            IOLockWakeup(gLock, m, false);
        }
        return;
    }

    case NABU_HFI_MSG_SESSION_PROPERTY_INFO: {
        nabu_hfi_bufreqs_info_t br = {};
        if (nabu_venus_parse_session_bufreqs(msgBuf, pktLen, &br) == NABU_HFI_OK) {
            VenusSession *m = findSessionLocked(br.session_id);
            if (m) {
                m->bufreqs  = br;
                m->propDone = true;
                IOLockWakeup(gLock, m, false);
            }
        }
        return;
    }

    case NABU_HFI_MSG_SESSION_EMPTY_BUFFER: {
        nabu_hfi_ebd_info_t ebd = {};
        if (nabu_venus_parse_session_ebd(msgBuf, pktLen, &ebd) != NABU_HFI_OK) return;
        VenusSession *m = findSessionLocked(ebd.session_id);
        if (!m || ebd.input_tag >= m->inCount) return;
        Slot &slot = m->in[ebd.input_tag];
        slot.queued = false;
        const uint32_t flags = (ebd.error_type != NABU_HFI_ERR_NONE) ? BufFlagError : 0u;
        noteBufferLocked(m, TypeOutputMplane, ebd.input_tag, slot, 0u, flags, 0u);
        return;
    }

    case NABU_HFI_MSG_SESSION_FILL_BUFFER: {
        nabu_hfi_fbd_info_t fbd = {};
        if (nabu_venus_parse_session_fbd(msgBuf, pktLen, &fbd) != NABU_HFI_OK) return;
        VenusSession *m = findSessionLocked(fbd.session_id);
        if (!m) return;

        if (fbd.stream_id == 0u) {
            /* Internal UBWC DPB buffer returned by firmware */
            for (unsigned i = 0; i < kMaxDpb; ++i) {
                if (m->dpb[i].active && m->dpb[i].tag == fbd.output_tag) {
                    m->dpb[i].ownedByFw = false;
                    if (m->outputOn && !m->draining && !m->failed &&
                        !(fbd.flags & NABU_HFI_BUFFERFLAG_READONLY)) {
                        queueDpbBufLocked(m, m->dpb[i]);
                    }
                    break;
                }
            }
            return;
        }

        /* Client linear NV12 OPB buffer (stream_id == 1) */
        if (fbd.output_tag >= m->outCount) return;
        Slot &slot = m->out[fbd.output_tag];
        slot.queued = false;

        uint32_t flags = 0u;
        uint32_t bytesused = fbd.filled_len;
        if (fbd.flags & NABU_HFI_BUFFERFLAG_EOS) flags |= BufFlagLast;
        if (fbd.picture_type == NABU_HFI_PICTURE_IDR || fbd.picture_type == NABU_HFI_PICTURE_I) {
            flags |= BufFlagKeyframe;
        }
        if (fbd.error_type != NABU_HFI_ERR_NONE ||
            (fbd.flags & (NABU_HFI_BUFFERFLAG_DATACORRUPT | NABU_HFI_BUFFERFLAG_DROP_FRAME))) {
            flags |= BufFlagError;
            if (fbd.flags & NABU_HFI_BUFFERFLAG_DROP_FRAME) bytesused = 0u;
        }
        if (bytesused) nabu_venus_media_stats[11] = nabu_venus_media_stats[11] + 1;
        if (flags & BufFlagError) nabu_venus_media_stats[12] = nabu_venus_media_stats[12] + 1;

        const bool isLast = (flags & BufFlagLast) != 0u;
        if (isLast && m->draining) {
            m->draining = false;
        }
        noteBufferLocked(m, TypeCaptureMplane, fbd.output_tag, slot, bytesused, flags, fbd.timestamp_us);
        if (isLast) {
            noteEventLocked(m, EvtEvent, EventEos);
        }
        return;
    }

    case NABU_HFI_MSG_EVENT_NOTIFY: {
        nabu_hfi_session_event_t ev = {};
        if (nabu_venus_parse_session_event(msgBuf, pktLen, &ev) != NABU_HFI_OK) return;

        if (ev.event_id == NABU_HFI_EVENT_SYS_ERROR) {
            IOLog("NabuVenus: HFI_EVENT_SYS_ERROR data1=0x%x data2=0x%x\n", ev.event_data1, ev.event_data2);
            nabu_venus_media_stats[4] = nabu_venus_media_stats[4] + 1;
            nabu_venus_media_stats[5] = ev.event_data1;
            for (unsigned i = 0; i < kMaxSessions; ++i) {
                if (gSessions[i].used) {
                    gSessions[i].failed = true;
                    IOLockWakeup(gLock, &gSessions[i], true);
                    noteEventLocked(&gSessions[i], EvtError, 0u);
                }
            }
            return;
        }

        VenusSession *m = findSessionLocked(ev.session_id);
        if (!m) return;

        if (ev.event_id == NABU_HFI_EVENT_SESSION_SEQUENCE_CHANGED) {
            if (ev.width && ev.height) {
                m->width  = ev.width;
                m->height = ev.height;
            }
            m->outWidth  = alignUp(m->width, 128u);
            m->outHeight = alignUp(m->height, 32u);
            m->opbSize   = nabu_venus_framesz_nv12(m->width, m->height);
            m->dpbSize   = nabu_venus_framesz_nv12_ubwc(m->width, m->height);
            m->minCapBufs = ev.buf_count ? ev.buf_count : 8u;
            if (m->minCapBufs < 4u) m->minCapBufs = 4u;
            if (m->minCapBufs > kMaxCaptures) m->minCapBufs = kMaxCaptures;
            m->bitDepth = ev.bit_depth;
            m->haveInfo = true;

            nabu_venus_media_stats[2] = nabu_venus_media_stats[2] + 1;
            nabu_venus_media_stats[7] = m->bitDepth;
            nabu_venus_media_stats[8] = (m->width << 16) | (m->height & 0xffffu);
            IOLog("NabuVenus: session %u SEQ_CHANGED %ux%u (aligned %ux%u) min_bufs=%u bd=0x%x\n",
                  m->id, m->width, m->height, m->outWidth, m->outHeight, m->minCapBufs, m->bitDepth);
            noteEventLocked(m, EvtEvent, EventSourceChange);
        } else if (ev.event_id == NABU_HFI_EVENT_RELEASE_BUFFER_REFERENCE) {
            for (unsigned i = 0; i < kMaxDpb; ++i) {
                if (m->dpb[i].active && m->dpb[i].tag == ev.rel_output_tag) {
                    m->dpb[i].ownedByFw = false;
                    if (m->outputOn && !m->draining && !m->failed) {
                        queueDpbBufLocked(m, m->dpb[i]);
                    }
                    break;
                }
            }
        } else if (ev.event_id == NABU_HFI_EVENT_SESSION_ERROR) {
            /* Ignore non-fatal session errors just like Linux hfi_msgs.c */
            if (ev.event_data1 == 0x1012u || ev.event_data1 == 0x1010u ||
                ev.event_data1 == 0x1008u || ev.event_data1 == 0x1013u) {
                return;
            }
            IOLog("NabuVenus: session %u SESSION_ERROR err=0x%x data2=0x%x\n",
                  m->id, ev.event_data1, ev.event_data2);
            nabu_venus_media_stats[4] = nabu_venus_media_stats[4] + 1;
            nabu_venus_media_stats[5] = ev.event_data1;
            m->failed = true;
            IOLockWakeup(gLock, m, true);
            noteEventLocked(m, EvtError, 0u);
        }
        return;
    }

    default:
        return;
    }
}

static void msgPumpThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nabu-venus-hfi");
    uint8_t *msgBuf = static_cast<uint8_t *>(IOMallocData(NABU_HFI_MAX_PKT_BYTES));
    if (!msgBuf) return;

    for (;;) {
        nabu_venus_hfi_t *hfi = nabu_venus_get_hfi();
        if (!hfi) {
            IOSleep(50);
            continue;
        }

        (void)nabu_venus_ack_irq();

        bool gotAny = false;
        for (;;) {
            uint32_t pktLen = 0u, txReq = 0u;
            const int rc = nabu_venus_hfi_read_queue(
                hfi, NABU_HFI_IFACEQ_MSG_IDX, msgBuf, NABU_HFI_MAX_PKT_BYTES, &pktLen, &txReq);
            if (rc == NABU_HFI_ERR_EMPTY) break;
            if (txReq) nabu_venus_ring_doorbell();
            if (rc != NABU_HFI_OK || pktLen < sizeof(nabu_hfi_pkt_hdr_t)) break;
            gotAny = true;

            IOLockLock(gLock);
            dispatchHfiMsgLocked(msgBuf, pktLen);
            IOLockUnlock(gLock);
        }

        nabu_venus_drain_dbg();

        if (!gotAny) {
            bool anyActive = false;
            if (gSessions) {
                for (unsigned i = 0; i < kMaxSessions; ++i) {
                    if (gSessions[i].used) { anyActive = true; break; }
                }
            }
            IOSleep(anyActive ? 1u : 5u);
        }
    }
}

static void eventThread(void *, wait_result_t) {
    thread_set_thread_name(current_thread(), "nabu-venus-evt");
    IOLockLock(gLock);
    for (;;) {
        while (gHead == gTail || !gRing) {
            IOLockSleep(gLock, &gRing, THREAD_UNINT);
        }
        const Note n = gRing[gTail++ % kRingSize];
        void (*sink)(void *, const uint8_t *, uint32_t) = gSink;
        void *context = gSinkContext;
        IOLockUnlock(gLock);
        if (sink) {
            uint8_t bytes[8 + sizeof(V4l2Buffer)];
            memcpy(bytes, &n.kind, 4);
            memcpy(bytes + 4, &n.session, 4);
            uint32_t size = 8;
            if (n.kind == EvtDqbuf) {
                memcpy(bytes + 8, &n.buffer, sizeof(n.buffer));
                size += sizeof(n.buffer);
            } else if (n.kind == EvtEvent) {
                memcpy(bytes + 8, &n.event, 4);
                size += 4;
            }
            sink(context, bytes, size);
        }
        IOLockLock(gLock);
    }
}

// ---- V4L2 Ioctl Handlers (gLock held) ----
static int setFormatLocked(VenusSession *m, V4l2Format *f) {
    if (f->type != TypeOutputMplane) return Einval;
    if (m->inputOn || m->opened) return Ebusy;
    if (f->pixelformat == FourccH264) m->hfiCodec = NABU_HFI_VIDEO_CODEC_H264;
    else if (f->pixelformat == FourccHevc) m->hfiCodec = NABU_HFI_VIDEO_CODEC_HEVC;
    else return Einval;
    if (f->width < kMinWidth || f->height < kMinHeight ||
        f->width > kMaxWidth || f->height > kMaxHeight) return Einval;

    m->codecSet = true;
    m->width    = f->width;
    m->height   = f->height;
    m->inSize   = nabu_venus_framesz_compressed(m->width, m->height);

    /* Open HFI session immediately and set initial input resolution */
    uint8_t pkt[64];
    const int nInit = nabu_venus_build_session_init(
        pkt, sizeof(pkt), m->id, NABU_HFI_SESSION_TYPE_DEC, m->hfiCodec);
    if (hfiSendAndWaitLocked(m, pkt, nInit, NABU_HFI_MSG_SYS_SESSION_INIT, 2000u) != 0) {
        m->codecSet = false;
        return Eio;
    }
    m->opened = true;

    const int nFs = nabu_venus_build_prop_frame_size(
        pkt, sizeof(pkt), m->id, NABU_HFI_BUFFER_INPUT, m->width, m->height);
    if (hfiSendLocked(pkt, nFs) != 0) {
        closeVenusSessionLocked(m);
        m->codecSet = false;
        return Eio;
    }

    f->num_planes           = 1;
    f->planes[0].sizeimage  = m->inSize;
    f->planes[0].bytesperline = 0;
    return 0;
}

static int getFormatLocked(VenusSession *m, V4l2Format *f) {
    const uint32_t type = f->type;
    memset(f, 0, sizeof(*f));
    f->type       = type;
    f->num_planes = 1;
    if (type == TypeOutputMplane) {
        if (!m->codecSet) return Einval;
        f->width                = m->width;
        f->height               = m->height;
        f->pixelformat          = (m->hfiCodec == NABU_HFI_VIDEO_CODEC_H264) ? FourccH264 : FourccHevc;
        f->planes[0].sizeimage  = m->inSize;
        return 0;
    }
    if (type != TypeCaptureMplane || !m->haveInfo) return Einval;
    f->width                  = m->outWidth;
    f->height                 = m->outHeight;
    f->pixelformat            = FourccNv12;
    f->planes[0].bytesperline = m->outWidth;
    f->planes[0].sizeimage    = m->opbSize;
    return 0;
}

static int requestBuffersLocked(VenusSession *m, uint32_t *req) {
    const bool input = (req[1] == TypeOutputMplane);
    if (!input && req[1] != TypeCaptureMplane) return Einval;
    if (req[2] != MemoryUserPtr) return Einval;
    if (input ? m->inputOn : m->outputOn) return Ebusy;

    unmapQueueLocked(m, input);
    uint32_t count = req[0];
    if (input) {
        if (count > kMaxInputs) count = kMaxInputs;
        m->inCount = count;
    } else {
        if (count && !m->haveInfo) return Einval;
        if (count && count < m->minCapBufs) count = m->minCapBufs;
        if (count > kMaxCaptures) count = kMaxCaptures;
        m->outCount = count;
    }
    req[0] = count;
    return 0;
}

static int queryBufferLocked(VenusSession *m, V4l2Buffer *b) {
    const bool input = (b->type == TypeOutputMplane);
    if (!input && b->type != TypeCaptureMplane) return Einval;
    if (b->index >= (input ? m->inCount : m->outCount)) return Einval;
    b->memory       = MemoryUserPtr;
    b->length       = 1;
    b->plane.length = input ? m->inSize : m->opbSize;
    return 0;
}

static int streamOnLocked(VenusSession *m, uint32_t type) {
    uint8_t pkt[64];
    if (type == TypeOutputMplane) {
        if (!m->opened) return Einval;
        if (m->inputOn) return 0;

        /* Set decode order if requested (display_delay_enable && delay == 0) */
        if (m->delayEnabled && m->delay == 0u) {
            (void)hfiSendLocked(pkt, nabu_venus_build_prop_output_order(
                pkt, sizeof(pkt), m->id, NABU_HFI_OUTPUT_ORDER_DECODE));
        }
        /* Conceal color: black (Y=16, U=128, V=128) */
        (void)hfiSendLocked(pkt, nabu_venus_build_prop_conceal_color_4xx(
            pkt, sizeof(pkt), m->id, 0x00808010u, 0x00200200u));

        if (configureOutputPropsLocked(m, m->width, m->height) != 0) return Eio;
        if (allocInternalBufsLocked(m, false) != 0) return Enomem;

        if (hfiSendAndWaitLocked(
                m, pkt, nabu_venus_build_session_cmd(pkt, sizeof(pkt), NABU_HFI_CMD_SESSION_LOAD_RESOURCES, m->id),
                NABU_HFI_MSG_SESSION_LOAD_RESOURCES, 2000u) != 0) {
            freeInternalBufsLocked(m, false);
            return Eio;
        }
        m->loaded = true;

        if (hfiSendAndWaitLocked(
                m, pkt, nabu_venus_build_session_cmd(pkt, sizeof(pkt), NABU_HFI_CMD_SESSION_START, m->id),
                NABU_HFI_MSG_SESSION_START, 2000u) != 0) {
            return Eio;
        }
        m->started = true;
        m->inputOn = true;
        return 0;
    }

    if (type != TypeCaptureMplane || !m->haveInfo || !m->started) return Einval;
    if (m->outputOn) return 0;

    if (configureOutputPropsLocked(m, m->width, m->height) != 0) return Eio;
    freeInternalBufsLocked(m, true);
    if (allocInternalBufsLocked(m, true) != 0) return Enomem;
    if (allocDpbBufsLocked(m) != 0) return Enomem;

    /* Resume firmware after SEQ_CHANGED pause (HFI_CMD_SESSION_CONTINUE has no reply) */
    if (hfiSendLocked(pkt, nabu_venus_build_session_cmd(pkt, sizeof(pkt), NABU_HFI_CMD_SESSION_CONTINUE, m->id)) != 0) {
        freeDpbBufsLocked(m);
        return Eio;
    }

    m->outputOn = true;
    /* Queue all internal UBWC DPB buffers (stream_id = 0) */
    for (unsigned i = 0; i < kMaxDpb; ++i) {
        if (m->dpb[i].active) queueDpbBufLocked(m, m->dpb[i]);
    }
    /* Queue any client NV12 OPB buffers pre-queued before STREAMON (stream_id = 1) */
    for (unsigned i = 0; i < m->outCount; ++i) {
        Slot &slot = m->out[i];
        if (!slot.mapped || !slot.queued) continue;
        const int n = nabu_venus_build_session_ftb(
            pkt, sizeof(pkt), m->id, 1u /* HFI_BUFFER_OUTPUT2 */, slot.map.iova, slot.length, i);
        if (hfiSendLocked(pkt, n) != 0) {
            slot.queued = false;
            return Eio;
        }
        nabu_venus_media_stats[10] = nabu_venus_media_stats[10] + 1;
    }
    return 0;
}

static int streamOffLocked(VenusSession *m, uint32_t type) {
    const bool input = (type == TypeOutputMplane);
    if (!input && type != TypeCaptureMplane) return Einval;

    uint8_t pkt[32];
    if (m->started && !m->failed) {
        const uint32_t flushType = input ? NABU_HFI_FLUSH_INPUT : NABU_HFI_FLUSH_ALL;
        (void)hfiSendAndWaitLocked(
            m, pkt, nabu_venus_build_session_flush(pkt, sizeof(pkt), m->id, flushType),
            NABU_HFI_MSG_SESSION_FLUSH, 1000u);
    }

    if (input) {
        m->inputOn = false;
        for (unsigned i = 0; i < m->inCount; ++i) m->in[i].queued = false;
    } else {
        m->outputOn = false;
        m->draining = false;
        for (unsigned i = 0; i < m->outCount; ++i) m->out[i].queued = false;
        for (unsigned i = 0; i < kMaxDpb; ++i) m->dpb[i].ownedByFw = false;
    }
    return 0;
}

static int decoderCommandLocked(VenusSession *m, const uint32_t *cmd) {
    if (!m->opened) return Einval;
    if (cmd[0] == DecCmdStop) {
        if (!m->inputOn || !m->outputOn) return Einval;
        if (m->draining) return 0;
        /* Signal EOS by queuing an empty input buffer with HFI_BUFFERFLAG_EOS (Linux vdec.c) */
        uint8_t pkt[64];
        const int n = nabu_venus_build_session_etb(
            pkt, sizeof(pkt), m->id, 0xdeadb000u, 0u, 0u, 0u, NABU_HFI_BUFFERFLAG_EOS, 0u, 0xffffffffu);
        if (hfiSendLocked(pkt, n) != 0) return Eio;
        m->draining = true;
        return 0;
    }
    if (cmd[0] == DecCmdStart) {
        m->draining = false;
        for (unsigned i = 0; i < kMaxDpb; ++i) {
            if (m->dpb[i].active && !m->dpb[i].ownedByFw) queueDpbBufLocked(m, m->dpb[i]);
        }
        uint8_t pkt[64];
        for (unsigned i = 0; i < m->outCount; ++i) {
            Slot &slot = m->out[i];
            if (slot.mapped && slot.queued) {
                const int n = nabu_venus_build_session_ftb(
                    pkt, sizeof(pkt), m->id, 1u, slot.map.iova, slot.length, i);
                (void)hfiSendLocked(pkt, n);
            }
        }
        return 0;
    }
    return Einval;
}

static int getControlLocked(VenusSession *m, uint32_t *ctrl) {
    if (ctrl[0] != CidMinBuffersForCapture || !m->haveInfo) return Einval;
    ctrl[1] = m->minCapBufs;
    return 0;
}

static int setControlLocked(VenusSession *m, uint32_t *ctrl) {
    if (!m->opened || m->inputOn) return Einval;
    if (ctrl[0] == CidDisplayDelayEnable) {
        m->delayEnabled = (ctrl[1] != 0u);
        return 0;
    }
    if (ctrl[0] == CidDisplayDelay) {
        m->delay = ctrl[1];
        return 0;
    }
    return Einval;
}

static int enumFramesizes(uint32_t *sizes) {
    if (sizes[0] != 0u) return Einval;
    if (sizes[1] != FourccH264 && sizes[1] != FourccHevc) return Einval;
    sizes[2] = FrmsizeStepwise;
    sizes[3] = kMinWidth;
    sizes[4] = kMaxWidth;
    sizes[5] = 1;
    sizes[6] = kMinHeight;
    sizes[7] = kMaxHeight;
    sizes[8] = 1;
    return 0;
}

}  // namespace

// ---- Initialization Entry Point (called from NabuVideoProbe once HFI is live) ----
extern "C" bool nabu_venus_media_init(void) {
    if (!nabu_venus_is_ready()) return false;
    if (!gLock) {
        gLock = IOLockAlloc();
        if (!gLock) return false;
    }
    IOLockLock(gLock);
    if (!gSessions) {
        gSessions = static_cast<VenusSession *>(IOMallocZero(sizeof(VenusSession) * kMaxSessions));
    }
    if (!gRing) {
        gRing = static_cast<Note *>(IOMallocZero(sizeof(Note) * kRingSize));
    }
    const bool allocOk = (gSessions != nullptr && gRing != nullptr);
    const bool startPump = allocOk && !gPumpThreadStarted;
    if (startPump) gPumpThreadStarted = true;
    if (allocOk) gMediaUp = true;
    IOLockUnlock(gLock);

    if (startPump) {
        thread_t th = nullptr;
        if (kernel_thread_start(msgPumpThread, nullptr, &th) == KERN_SUCCESS) {
            thread_deallocate(th);
        } else {
            return false;
        }
    }
    return allocOk;
}

// ---- IrisMedia.h Implementation ----
unsigned iris_media_devices(void) {
    return IrisMediaDevices;
}

bool iris_media_is_up(unsigned device) {
    return device == IrisMediaDecoder && gMediaUp && nabu_venus_is_ready();
}

const char *iris_media_card(unsigned device) {
    return device == IrisMediaDecoder ? "venus decoder" : "";
}

void iris_media_set_sink(unsigned device, void (*sink)(void *, const uint8_t *, uint32_t), void *context) {
    if (device != IrisMediaDecoder || !gLock) return;
    IOLockLock(gLock);
    gSink        = sink;
    gSinkContext = context;
    const bool startEvt = !gEventThreadStarted;
    if (startEvt) gEventThreadStarted = true;
    IOLockUnlock(gLock);
    if (startEvt) {
        thread_t th = nullptr;
        if (kernel_thread_start(eventThread, nullptr, &th) == KERN_SUCCESS) {
            thread_deallocate(th);
        }
    }
}

int iris_media_open(unsigned device, uint32_t *session) {
    if (!iris_media_is_up(device) || !session || !gLock) return Enodev;
    IOLockLock(gLock);
    VenusSession *m = nullptr;
    for (unsigned i = 0; i < kMaxSessions; ++i) {
        if (!gSessions[i].used) {
            m = &gSessions[i];
            break;
        }
    }
    if (m) {
        memset(m, 0, sizeof(*m));
        m->used = true;
        m->id   = gNextId++;
        if (!gNextId) gNextId = 1;
        *session = m->id;
        nabu_venus_media_stats[0] = nabu_venus_media_stats[0] + 1;
    }
    IOLockUnlock(gLock);
    return m ? 0 : Ebusy;
}

int iris_media_close(unsigned device, uint32_t session) {
    if (device != IrisMediaDecoder || !gLock) return Enodev;
    IOLockLock(gLock);
    VenusSession *m = findSessionLocked(session);
    if (m) {
        closeVenusSessionLocked(m);
        unmapQueueLocked(m, true);
        unmapQueueLocked(m, false);
        m->used = false;
        nabu_venus_media_stats[1] = nabu_venus_media_stats[1] + 1;
    }
    IOLockUnlock(gLock);
    return m ? 0 : Enoent;
}

int iris_media_ioctl(unsigned device, uint32_t session, uint32_t code, void *payload, uint32_t out, uint32_t in) {
    if (device != IrisMediaDecoder || !payload || !gLock) return Enodev;
    const uint32_t size = (out > in) ? out : in;
    IOLockLock(gLock);
    VenusSession *m = findSessionLocked(session);
    int r = Enotty;
    if (!m) r = Enoent;
    else if (m->failed && code != IocStreamoff) r = Eio;
    else switch (code) {
    case IocSFmt:           r = (size >= sizeof(V4l2Format)) ? setFormatLocked(m, static_cast<V4l2Format *>(payload)) : Einval; break;
    case IocGFmt:           r = (size >= sizeof(V4l2Format)) ? getFormatLocked(m, static_cast<V4l2Format *>(payload)) : Einval; break;
    case IocReqbufs:        r = (size >= 20u) ? requestBuffersLocked(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocQuerybuf:       r = (size >= sizeof(V4l2Buffer)) ? queryBufferLocked(m, static_cast<V4l2Buffer *>(payload)) : Einval; break;
    case IocStreamon:       r = (size >= 4u) ? streamOnLocked(m, *static_cast<uint32_t *>(payload)) : Einval; break;
    case IocStreamoff:      r = (size >= 4u) ? streamOffLocked(m, *static_cast<uint32_t *>(payload)) : Einval; break;
    case IocGCtrl:          r = (size >= 8u) ? getControlLocked(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocSCtrl:          r = (size >= 8u) ? setControlLocked(m, static_cast<uint32_t *>(payload)) : Einval; break;
    case IocEnumFramesizes: r = (size >= 44u) ? enumFramesizes(static_cast<uint32_t *>(payload)) : Einval; break;
    case IocSubscribeEvent: r = 0; break;
    case IocDecoderCmd:     r = (size >= 4u) ? decoderCommandLocked(m, static_cast<uint32_t *>(payload)) : Einval; break;
    default: break;
    }
    if (r) nabu_venus_media_stats[13] = (code << 16) | static_cast<uint32_t>(r);
    IOLockUnlock(gLock);
    return r;
}

int iris_media_qbuf(unsigned device, uint32_t session, void *v4l2_buffer, IOMemoryDescriptor *memory) {
    if (device != IrisMediaDecoder || !v4l2_buffer || !memory || !gLock) return Enodev;
    V4l2Buffer *b = static_cast<V4l2Buffer *>(v4l2_buffer);
    IOLockLock(gLock);
    VenusSession *m = findSessionLocked(session);
    int r = 0;
    if (!m) r = Enoent;
    else if (m->failed) r = Eio;
    else {
        const bool input = (b->type == TypeOutputMplane);
        const unsigned count = input ? m->inCount : (b->type == TypeCaptureMplane ? m->outCount : 0u);
        const uint32_t need  = input ? m->inSize  : (m->haveInfo ? m->opbSize : 0u);
        if (b->index >= count || !need || b->plane.length < need || memory->getLength() < need) {
            r = Einval;
        } else {
            Slot &slot = (input ? m->in : m->out)[b->index];
            if (slot.queued) {
                r = Ebusy;
            } else {
                if (slot.mapped && slot.clientMem != memory) {
                    unmapSlotLocked(slot);
                }
                if (!slot.mapped) {
                    IOLockUnlock(gLock);
                    VenusBufMap bm = {};
                    const bool mapOk = mapMemDescToVenus(memory, need, false, &bm);
                    if (mapOk && !input) {
                        cacheSync(memory, need);
                    }
                    IOLockLock(gLock);
                    if (!mapOk) {
                        r = Enomem;
                    } else {
                        slot.map       = bm;
                        slot.clientMem = memory;
                        slot.mapped    = true;
                    }
                }
                if (!r) {
                    slot.user   = b->plane.m;
                    slot.length = need;
                    uint8_t pkt[64];
                    if (input) {
                        if (!m->inputOn || b->plane.bytesused > need) {
                            r = Einval;
                        } else {
                            cacheSync(memory, b->plane.bytesused);
                            const uint32_t hfiFlags = (b->plane.bytesused == 0u) ? NABU_HFI_BUFFERFLAG_EOS : 0u;
                            const int n = nabu_venus_build_session_etb(
                                pkt, sizeof(pkt), m->id, slot.map.iova, need,
                                b->plane.bytesused, 0u, hfiFlags,
                                static_cast<uint64_t>(b->sec), b->index);
                            if (hfiSendLocked(pkt, n) != 0) r = Eio;
                            else {
                                slot.queued = true;
                                nabu_venus_media_stats[9] = nabu_venus_media_stats[9] + 1;
                            }
                        }
                    } else if (!m->outputOn) {
                        slot.queued = true; /* held until CAPTURE STREAMON */
                    } else {
                        const int n = nabu_venus_build_session_ftb(
                            pkt, sizeof(pkt), m->id, 1u /* HFI_BUFFER_OUTPUT2 */,
                            slot.map.iova, need, b->index);
                        if (hfiSendLocked(pkt, n) != 0) r = Eio;
                        else {
                            slot.queued = true;
                            nabu_venus_media_stats[10] = nabu_venus_media_stats[10] + 1;
                        }
                    }
                }
            }
        }
    }
    IOLockUnlock(gLock);
    return r;
}
