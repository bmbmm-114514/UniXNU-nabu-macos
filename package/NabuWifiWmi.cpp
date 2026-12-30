// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi Pad 5 (nabu, SM8150) WCN3990 Wi-Fi Stage 3A —
// Copy Engine (CE0..CE4) + HTC + WMI-TLV + Real MAC Address + Real SSID Scan.
//
// Design & Safety Invariants:
//   1. Pure kernel C++ unit: zero IOKit C++ subclasses, zero global constructors
//      (0 __mod_init_func), zero `dc zva`, tiny kernel stack (all state heap-allocated).
//   2. Dedicated `nabu-wifi-wmi` kernel thread so `NabuModem` GLINK/QRTR/TFTP/RMTFS
//      keeps pumping unobstructed.
//   3. All DMA buffers (CE rings, RRI, fixed per-slot TX/RX buffers, WMI host_mem_chunks)
//      allocated physically contiguous < 35-bit (0x00000007fffff000ULL, pa+size <= 0x800000000ULL).
//   4. Fixed pre-allocated per-slot TX/RX DMA buffers — never unmapped on TX completion
//      (completely avoids WCN3990 CE3 delay_unmap_buffer SMMU fault).
//   5. RX rings keep a 4-descriptor (64B cacheline) gap between write_index and sw_index
//      so CPU descriptor writes never share a 64B cacheline with HW RX descriptor writes.
//   6. Level-high GIC SPIs 446..449: ISR clears HOST_IE = 0 IMMEDIATELY before returning;
//      worker W1Cs HOST_IS = 0x1F before draining and re-enables HOST_IE = 1 afterward.

#include "NabuWifiWmi.h"

#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IODeviceMemory.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOMemoryDescriptor.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <libkern/libkern.h>
#include <stdint.h>
#include <string.h>

extern "C" {
int armcpu_spi_attach(uint32_t intid, bool edge, void (*handler)(void *),
                      void *arg, uint32_t *count, uint64_t *last)
    __attribute__((weak_import));
}

namespace {

// ---- WCN3990 MMIO & Copy Engine Hardware Constants (Linux ath10k hw.c / ce.c / snoc.c) ----
constexpr uint64_t kWcn3990MmioBase       = 0x18800000ULL;
constexpr uint64_t kWcn3990MmioSize       = 0x00800000ULL;
constexpr uint64_t kDmaMask35Bit          = 0x00000007fffff000ULL;
constexpr uint64_t kDmaLimit35Bit         = 0x0000000800000000ULL;
constexpr uint64_t kCeDescAddrMask35      = 0x00000007ffffffffULL;

constexpr uint32_t kCeBaseAddr            = 0x00240000u;
constexpr uint32_t kCeStride              = 0x00001000u;
constexpr uint32_t kCeCountTotal          = 12u;
constexpr uint32_t kCeActiveCount         = 5u;   // CE0..CE4

constexpr uint32_t kCeWrapIntSumOff       = 0x0024c000u;
constexpr uint32_t kCeRriLowOff           = 0x0024c004u;
constexpr uint32_t kCeRriHighOff          = 0x0024c008u;

constexpr uint32_t kCeSrBaLoOff           = 0x00u;
constexpr uint32_t kCeSrBaHiOff           = 0x04u;
constexpr uint32_t kCeSrSizeOff           = 0x08u;
constexpr uint32_t kCeDrBaLoOff           = 0x0cu;
constexpr uint32_t kCeDrBaHiOff           = 0x10u;
constexpr uint32_t kCeDrSizeOff           = 0x14u;
constexpr uint32_t kCeCtrl1Off            = 0x18u;
constexpr uint32_t kCeHostIeOff           = 0x2cu;
constexpr uint32_t kCeHostIsOff           = 0x30u;
constexpr uint32_t kCeMiscIeOff           = 0x34u;
constexpr uint32_t kCeMiscIsOff           = 0x38u;
constexpr uint32_t kCeSrWrIdxOff          = 0x3cu;
constexpr uint32_t kCeDstWrIdxOff         = 0x40u;
constexpr uint32_t kCeCurSrriOff          = 0x44u;
constexpr uint32_t kCeCurDrriOff          = 0x48u;
constexpr uint32_t kCeSrWmOff             = 0x4cu;
constexpr uint32_t kCeDrWmOff             = 0x50u;

constexpr uint32_t kCeCtrl1RriUpd         = 0x00080000u;  // bit 19
constexpr uint32_t kCeCtrl1DmaxMask       = 0x0000ffffu;
constexpr uint32_t kCeCtrl1SrcSwapMask    = (1u << 17);
constexpr uint32_t kCeCtrl1DstSwapMask    = (1u << 18);
constexpr uint32_t kCeHostIsClearMask     = 0x0000001fu;  // CC (bit 0) | WM (bits 4:1)
constexpr uint32_t kCeMiscErrMask         = 0x000003e0u;

constexpr uint32_t kCeShadowSrWr0         = 0x00032000u;
constexpr uint32_t kCeShadowSrWr3         = 0x0003200cu;
constexpr uint32_t kCeShadowSrWr4         = 0x00032010u;

constexpr uint32_t kCeIntidBase           = 446u;  // GIC_SPI 414 + 32 = INTID 446 (CE0..CE3 => 446..449)
constexpr uint32_t kCeRxGapSlots          = 4u;    // 4 * 16B = 64B full cacheline separation

// ---- HTC Protocol Constants (Linux ath10k htc.h / htc.c) ----
constexpr uint8_t  kHtcTxFlagNeedCredit   = 0x01u;
constexpr uint8_t  kHtcRxFlagTrailer      = 0x02u;

constexpr uint16_t kHtcMsgReady           = 1u;
constexpr uint16_t kHtcMsgConnSvc         = 2u;
constexpr uint16_t kHtcMsgConnSvcResp     = 3u;
constexpr uint16_t kHtcMsgSetupCompleteEx = 5u;

constexpr uint16_t kHtcSvcWmiControl      = 0x0100u;
constexpr uint16_t kHtcSvcHttData         = 0x0300u;

constexpr uint16_t kHtcConnFlagDisCredit  = 0x0008u;
constexpr uint8_t  kHtcRecCredits         = 1u;

// ---- WMI-TLV Protocol Constants (Linux ath10k wmi-tlv.h / wmi-tlv.c / wmi.h) ----
constexpr uint32_t kWmiTlvInitCmdId           = 0x00001u;
constexpr uint32_t kWmiTlvStartScanCmdId      = 0x03001u;
constexpr uint32_t kWmiTlvScanChanListCmdId   = 0x03003u;
constexpr uint32_t kWmiTlvPdevSetRdCmdId      = 0x04001u;
constexpr uint32_t kWmiTlvPdevSetParamCmdId   = 0x04003u;
constexpr uint32_t kWmiTlvVdevCreateCmdId     = 0x05001u;
constexpr uint32_t kWmiTlvVdevSetParamCmdId   = 0x05008u;

constexpr uint32_t kWmiTlvSvcReadyEvId        = 0x00001u;
constexpr uint32_t kWmiTlvReadyEvId           = 0x00002u;
constexpr uint32_t kWmiTlvSvcAvailEvId        = 0x00003u;
constexpr uint32_t kWmiTlvScanEvId            = 0x03001u;
constexpr uint32_t kWmiTlvChanInfoEvId        = 0x04002u;
constexpr uint32_t kWmiTlvMgmtRxEvId          = 0x07001u;

constexpr uint16_t kWmiTagArrayUint32         = 16u;
constexpr uint16_t kWmiTagArrayByte           = 17u;
constexpr uint16_t kWmiTagArrayStruct         = 18u;
constexpr uint16_t kWmiTagArrayFixedStruct    = 19u;
constexpr uint16_t kWmiTagSvcReadyEv          = 32u;
constexpr uint16_t kWmiTagHalRegCap           = 33u;
constexpr uint16_t kWmiTagHostMemReq          = 34u;
constexpr uint16_t kWmiTagReadyEv             = 35u;
constexpr uint16_t kWmiTagScanEv              = 36u;
constexpr uint16_t kWmiTagMgmtRxHdr           = 44u;
constexpr uint16_t kWmiTagInitCmd             = 74u;
constexpr uint16_t kWmiTagResourceConfig      = 75u;
constexpr uint16_t kWmiTagHostMemChunk        = 76u;
constexpr uint16_t kWmiTagStartScanCmd        = 77u;
constexpr uint16_t kWmiTagScanChanListCmd     = 79u;
constexpr uint16_t kWmiTagChannel             = 80u;
constexpr uint16_t kWmiTagPdevSetRdCmd        = 81u;
constexpr uint16_t kWmiTagPdevSetParamCmd     = 82u;
constexpr uint16_t kWmiTagVdevCreateCmd       = 86u;
constexpr uint16_t kWmiTagVdevSetParamCmd     = 95u;
constexpr uint16_t kWmiTagSvcAvailEv          = 559u;

// WMI-TLV PDEV & VDEV parameter IDs (verified against Linux 6.18.39 ath10k/wmi-tlv.h)
constexpr uint32_t kWmiPdevParamTxChainMask   = 1u;   // 0x01
constexpr uint32_t kWmiPdevParamRxChainMask   = 2u;   // 0x02
constexpr uint32_t kWmiPdevParamDynamicBw     = 10u;  // 0x0a
constexpr uint32_t kWmiPdevParamPmfQos        = 34u;  // 0x22
constexpr uint32_t kWmiPdevParamArpAcOverride = 35u;  // 0x23
constexpr uint32_t kWmiPdevParamAniEnable     = 37u;  // 0x25
constexpr uint32_t kWmiVdevParamNss           = 34u;  // 0x22

// ---- HTT Protocol Constants (Linux 6.18.39 ath10k htt.h / htt.c / htt_tx.c) ----
constexpr uint8_t  kHttH2tMsgVersionReq       = 0u;
constexpr uint8_t  kHttH2tMsgRxRingCfg        = 2u;
constexpr uint8_t  kHttH2tMsgAggrCfg          = 5u;
constexpr uint8_t  kHttH2tMsgFragDescBankCfg  = 6u;
constexpr uint8_t  kHttT2hMsgVersionConf      = 0u;

constexpr uint32_t kHttRxRingSize             = 256u;
constexpr uint32_t kHttRxFillCount            = 127u;  // < size/2, 127 x 2048B RX buffers
constexpr uint32_t kHttRxBufSize              = 2048u;
constexpr uint32_t kHttRxSlabBufs             = 32u;   // 32 * 2048B = 64 KiB per contiguous slab
constexpr uint32_t kHttRxSlabCount            = 4u;    // 4 * 32 = 128 buffers (>= kHttRxFillCount)
constexpr uint32_t kHttMsduExtDesc64Size      = 72u;   // sizeof(struct htt_msdu_ext_desc_64)
constexpr uint16_t kHttRxRingFlagsAll         = 0xffffu;

// Synthesized unicast locally-administered MAC when WCN3990 FW returns 00:00:00:00:00:00.
// (Linux ath10k/wmi-tlv.c leaves .gen_pdev_set_base_macaddr = NULL -> -EOPNOTSUPP and
// passes the host-assigned MAC directly into WMI_TLV_VDEV_CREATE_CMDID.)
static const uint8_t kDefaultLaaMac[6] = {0x02u, 0x81u, 0x50u, 0x4eu, 0xabu, 0x01u};

constexpr uint32_t kWmiTlvAbiVer0             = 0x01000000u;
constexpr uint32_t kWmiTlvAbiVer1             = 53u;
constexpr uint32_t kWmiTlvAbiNs0              = 0x5f414351u;  // "_ACQ"
constexpr uint32_t kWmiTlvAbiNs1              = 0x00004c4du;  // "LM\0\0"
constexpr uint32_t kWmiTlvAbiNs2              = 0x00000000u;
constexpr uint32_t kWmiTlvAbiNs3              = 0x00000000u;

constexpr uint32_t kWmiSvcBitRxFullReorder    = 65u;
constexpr uint32_t kWmiSvcBitTxDataAckRssi    = 174u;
constexpr uint32_t kWmiSvcBitExtendAddr       = 179u;

constexpr uint32_t kNumUnitsIsVdevs           = (1u << 0);
constexpr uint32_t kNumUnitsIsPeers           = (1u << 1);
constexpr uint32_t kNumUnitsIsActivePeers     = (1u << 2);

constexpr uint32_t kTargetTlvNumVdevs         = 4u;
constexpr uint32_t kTargetHlTlvNumPeers       = 33u;
constexpr uint32_t kTargetHlTlvAstSkid        = 16u;
constexpr uint32_t kTargetHlTlvNumWds         = 2u;
constexpr uint32_t kTargetTlvNumMsduDesc      = 1056u;  // 1024 + 32
constexpr uint32_t kTargetTlvNumTdlsVdevs     = 1u;
constexpr uint32_t kTargetTlvNumWowPatterns   = 22u;
constexpr uint32_t kRxDecapModeNativeWifi     = 1u;
constexpr uint32_t kWmiFlagMgmtBundleTxCompl  = (1u << 9);
constexpr uint32_t kWmiRsrcFlagTxAckRssi      = (1u << 18);

constexpr uint32_t kWmiChanFlagAdhocAllowed   = (1u << 8);
constexpr uint32_t kWmiChanFlagAllowHt        = (1u << 11);
constexpr uint32_t kWmiChanFlagAllowVht       = (1u << 12);
constexpr uint32_t kWmiPhyMode11A             = 0u;
constexpr uint32_t kWmiPhyMode11G             = 1u;

constexpr uint32_t kWmiVdevTypeSta            = 2u;
constexpr uint32_t kWmiVdevSubtypeNone        = 0u;

constexpr uint32_t kWmiScanReqIdPrefix        = 0xa000u;
constexpr uint32_t kWmiScanPriorityLow        = 1u;
constexpr uint32_t kWmiScanCtrlChanStatEv     = 0x10u;
constexpr uint32_t kWmiScanCtrlFilterProbeReq = 0x20u;

constexpr uint32_t kWmiScanEvStarted          = (1u << 0);
constexpr uint32_t kWmiScanEvCompleted        = (1u << 1);
constexpr uint32_t kWmiScanEvBssChan          = (1u << 2);
constexpr uint32_t kWmiScanEvForeignChan      = (1u << 3);
constexpr uint32_t kWmiScanEvDequeued         = (1u << 4);
constexpr uint32_t kWmiScanEvStartFailed      = (1u << 6);
constexpr uint32_t kWmiScanEvForeignChanExit  = (1u << 8);

constexpr uint32_t kMaxHostMemChunks          = 64u;
constexpr uint32_t kMaxHostMemChunkBytes      = 256u * 1024u;
constexpr uint32_t kMaxScanAps                = 64u;
constexpr uint32_t kScanChannelCount          = 22u;

static const uint16_t kScanChannelsMhz[kScanChannelCount] = {
    // 13 x 2.4 GHz (ch 1..13)
    2412u, 2417u, 2422u, 2427u, 2432u, 2437u, 2442u,
    2447u, 2452u, 2457u, 2462u, 2467u, 2472u,
    // 9 x 5 GHz non-DFS (ch 36,40,44,48, 149,153,157,161,165)
    5180u, 5200u, 5220u, 5240u,
    5745u, 5765u, 5785u, 5805u, 5825u,
};

// ---- Packed Wire Structures (verified byte-for-byte against Linux 6.18.39 ath10k) ----
struct __attribute__((packed)) CeDesc64 {
    uint64_t addr;
    uint16_t nbytes;
    uint16_t flags;
    uint32_t toeplitzHashResult;
};
static_assert(sizeof(CeDesc64) == 16u, "CeDesc64 must be 16 bytes");

struct __attribute__((packed)) HtcHdr {
    uint8_t  eid;
    uint8_t  flags;
    uint16_t len;
    uint8_t  trailerLen;
    uint8_t  seqNo;
    uint16_t padLen;
};
static_assert(sizeof(HtcHdr) == 8u, "HtcHdr must be 8 bytes");

struct __attribute__((packed)) WmiTlvHdr {
    uint16_t len;   // payload length at +0
    uint16_t tag;   // TLV tag at +2
};
static_assert(sizeof(WmiTlvHdr) == 4u, "WmiTlvHdr must be 4 bytes");

struct __attribute__((packed)) WmiMacAddr {
    uint8_t addr[6];
    uint8_t pad[2];
};
static_assert(sizeof(WmiMacAddr) == 8u, "WmiMacAddr must be 8 bytes");

struct __attribute__((packed)) WmiSsid {
    uint32_t ssidLen;
    uint8_t  ssid[32];
};
static_assert(sizeof(WmiSsid) == 36u, "WmiSsid must be 36 bytes");

struct __attribute__((packed)) WmiTlvAbiVersion {
    uint32_t abiVer0;
    uint32_t abiVer1;
    uint32_t abiVerNs0;
    uint32_t abiVerNs1;
    uint32_t abiVerNs2;
    uint32_t abiVerNs3;
};
static_assert(sizeof(WmiTlvAbiVersion) == 24u, "WmiTlvAbiVersion must be 24 bytes");

struct __attribute__((packed)) WmiTlvSvcRdyEv {
    uint32_t         fwBuildVers;
    WmiTlvAbiVersion abi;
    uint32_t         phyCapability;
    uint32_t         maxFragEntry;
    uint32_t         numRfChains;
    uint32_t         htCapInfo;
    uint32_t         vhtCapInfo;
    uint32_t         vhtSuppMcs;
    uint32_t         hwMinTxPower;
    uint32_t         hwMaxTxPower;
    uint32_t         sysCapInfo;
    uint32_t         minPktSizeEnable;
    uint32_t         maxBcnIeSize;
    uint32_t         numMemReqs;
    uint32_t         maxNumScanChans;
    uint32_t         hwBdId;
    uint8_t          hwBdInfo[20];
};
static_assert(sizeof(WmiTlvSvcRdyEv) == 104u, "WmiTlvSvcRdyEv must be 104 bytes");

struct __attribute__((packed)) WmiHalRegCap {
    uint32_t eepromRd;
    uint32_t eepromRdExt;
    uint32_t regcap1;
    uint32_t regcap2;
    uint32_t wirelessModes;
    uint32_t low2gChan;
    uint32_t high2gChan;
    uint32_t low5gChan;
    uint32_t high5gChan;
};
static_assert(sizeof(WmiHalRegCap) == 36u, "WmiHalRegCap must be 36 bytes");

struct __attribute__((packed)) WmiHostMemReq {
    uint32_t reqId;
    uint32_t unitSize;
    uint32_t numUnitInfo;
    uint32_t numUnits;
};
static_assert(sizeof(WmiHostMemReq) == 16u, "WmiHostMemReq must be 16 bytes");

struct __attribute__((packed)) WmiTlvInitCmd {
    WmiTlvAbiVersion abi;
    uint32_t         numHostMemChunks;
};
static_assert(sizeof(WmiTlvInitCmd) == 28u, "WmiTlvInitCmd must be 28 bytes");

struct __attribute__((packed)) WmiTlvResourceConfig {
    uint32_t numVdevs;
    uint32_t numPeers;
    uint32_t numOffloadPeers;
    uint32_t numOffloadReorderBufs;
    uint32_t numPeerKeys;
    uint32_t numTids;
    uint32_t astSkidLimit;
    uint32_t txChainMask;
    uint32_t rxChainMask;
    uint32_t rxTimeoutPri[4];
    uint32_t rxDecapMode;
    uint32_t scanMaxPendingReqs;
    uint32_t bmissOffloadMaxVdev;
    uint32_t roamOffloadMaxVdev;
    uint32_t roamOffloadMaxApProfiles;
    uint32_t numMcastGroups;
    uint32_t numMcastTableElems;
    uint32_t mcast2ucastMode;
    uint32_t txDbgLogSize;
    uint32_t numWdsEntries;
    uint32_t dmaBurstSize;
    uint32_t macAggrDelim;
    uint32_t rxSkipDefragTimeoutDupDetectionCheck;
    uint32_t vowConfig;
    uint32_t gtkOffloadMaxVdev;
    uint32_t numMsduDesc;
    uint32_t maxFragEntries;
    uint32_t numTdlsVdevs;
    uint32_t numTdlsConnTableEntries;
    uint32_t beaconTxOffloadMaxVdev;
    uint32_t numMulticastFilterEntries;
    uint32_t numWowFilters;
    uint32_t numKeepAlivePattern;
    uint32_t keepAlivePatternSize;
    uint32_t maxTdlsConcurrentSleepSta;
    uint32_t maxTdlsConcurrentBufferSta;
    uint32_t wmiSendSeparate;
    uint32_t numOcbVdevs;
    uint32_t numOcbChannels;
    uint32_t numOcbSchedules;
    uint32_t hostCapab;
};
static_assert(sizeof(WmiTlvResourceConfig) == 176u, "WmiTlvResourceConfig must be 176 bytes");

struct __attribute__((packed)) WmiHostMemChunkTlv {
    uint32_t reqId;
    uint32_t ptrLo;
    uint32_t size;
    uint32_t ptrHi;
};
static_assert(sizeof(WmiHostMemChunkTlv) == 16u, "WmiHostMemChunkTlv must be 16 bytes");

struct __attribute__((packed)) WmiTlvRdyEv {
    WmiTlvAbiVersion abi;
    WmiMacAddr       macAddr;
    uint32_t         status;
};
static_assert(sizeof(WmiTlvRdyEv) == 36u, "WmiTlvRdyEv must be 36 bytes");

struct __attribute__((packed)) WmiChannel {
    uint32_t mhz;
    uint32_t bandCenterFreq1;
    uint32_t bandCenterFreq2;
    uint32_t flags;
    uint32_t reginfo0;
    uint32_t reginfo1;
};
static_assert(sizeof(WmiChannel) == 24u, "WmiChannel must be 24 bytes");

struct __attribute__((packed)) WmiVdevCreateCmd {
    uint32_t   vdevId;
    uint32_t   vdevType;
    uint32_t   vdevSubtype;
    WmiMacAddr vdevMacAddr;
};
static_assert(sizeof(WmiVdevCreateCmd) == 20u, "WmiVdevCreateCmd must be 20 bytes");

struct __attribute__((packed)) WmiTlvPdevSetRdCmd {
    uint32_t pdevId;
    uint32_t regd;
    uint32_t regd2g;
    uint32_t regd5g;
    uint32_t ctl2g;
    uint32_t ctl5g;
};
static_assert(sizeof(WmiTlvPdevSetRdCmd) == 24u, "WmiTlvPdevSetRdCmd must be 24 bytes");

struct __attribute__((packed)) WmiTlvPdevSetParamCmd {
    uint32_t pdevId;
    uint32_t paramId;
    uint32_t paramValue;
};
static_assert(sizeof(WmiTlvPdevSetParamCmd) == 12u, "WmiTlvPdevSetParamCmd must be 12 bytes");

struct __attribute__((packed)) WmiVdevSetParamCmd {
    uint32_t vdevId;
    uint32_t paramId;
    uint32_t paramValue;
};
static_assert(sizeof(WmiVdevSetParamCmd) == 12u, "WmiVdevSetParamCmd must be 12 bytes");

struct __attribute__((packed)) HttFragDescBankId {
    uint16_t bankMinId;
    uint16_t bankMaxId;
};
static_assert(sizeof(HttFragDescBankId) == 4u, "HttFragDescBankId must be 4 bytes");

struct __attribute__((packed)) HttQStateConf {
    uint32_t paddr;
    uint16_t numPeers;
    uint16_t numTids;
    uint8_t  recordSize;
    uint8_t  recordMultiplier;
    uint8_t  pad[2];
};
static_assert(sizeof(HttQStateConf) == 12u, "HttQStateConf must be 12 bytes");

struct __attribute__((packed)) HttFragDescBankCfg64Cmd {
    uint8_t           msgType;
    uint8_t           info;
    uint8_t           numBanks;
    uint8_t           descSize;
    uint64_t          bankBaseAddrs[4];
    HttFragDescBankId bankId[4];
    HttQStateConf     qState;
};
static_assert(sizeof(HttFragDescBankCfg64Cmd) == 64u, "HttFragDescBankCfg64Cmd must be 64 bytes");

struct __attribute__((packed)) HttRxDescOffsets {
    uint16_t mac80211HdrOff;
    uint16_t msduPayloadOff;
    uint16_t ppduStartOff;
    uint16_t ppduEndOff;
    uint16_t mpduStartOff;
    uint16_t mpduEndOff;
    uint16_t msduStartOff;
    uint16_t msduEndOff;
    uint16_t rxAttentionOff;
    uint16_t fragInfoOff;
};
static_assert(sizeof(HttRxDescOffsets) == 20u, "HttRxDescOffsets must be 20 bytes");

struct __attribute__((packed)) HttRxRingCfg64Cmd {
    uint8_t          msgType;
    uint8_t          numRings;
    uint16_t         rsvd0;
    uint64_t         fwIdxShadowRegPaddr;
    uint64_t         rxRingBasePaddr;
    uint16_t         rxRingLen;
    uint16_t         rxRingBufSize;
    uint16_t         flags;
    uint16_t         fwIdxInitVal;
    HttRxDescOffsets offsets;
};
static_assert(sizeof(HttRxRingCfg64Cmd) == 48u, "HttRxRingCfg64Cmd must be 48 bytes");

struct __attribute__((packed)) WmiStartScanCommon {
    uint32_t scanId;
    uint32_t scanReqId;
    uint32_t vdevId;
    uint32_t scanPriority;
    uint32_t notifyScanEvents;
    uint32_t dwellTimeActive;
    uint32_t dwellTimePassive;
    uint32_t minRestTime;
    uint32_t maxRestTime;
    uint32_t repeatProbeTime;
    uint32_t probeSpacingTime;
    uint32_t idleTime;
    uint32_t maxScanTime;
    uint32_t probeDelay;
    uint32_t scanCtrlFlags;
};
static_assert(sizeof(WmiStartScanCommon) == 60u, "WmiStartScanCommon must be 60 bytes");

struct __attribute__((packed)) WmiTlvStartScanCmd {
    WmiStartScanCommon common;
    uint32_t           burstDurationMs;
    uint32_t           numChannels;
    uint32_t           numBssids;
    uint32_t           numSsids;
    uint32_t           ieLen;
    uint32_t           numProbes;
    WmiMacAddr         macAddr;
    WmiMacAddr         macMask;
};
static_assert(sizeof(WmiTlvStartScanCmd) == 100u, "WmiTlvStartScanCmd must be 100 bytes");

struct __attribute__((packed)) WmiScanEvent {
    uint32_t eventType;
    uint32_t reason;
    uint32_t channelFreq;
    uint32_t scanReqId;
    uint32_t scanId;
    uint32_t vdevId;
};
static_assert(sizeof(WmiScanEvent) == 24u, "WmiScanEvent must be 24 bytes");

struct __attribute__((packed)) WmiTlvMgmtRxEv {
    uint32_t channel;
    uint32_t snr;
    uint32_t rate;
    uint32_t phyMode;
    uint32_t bufLen;
    uint32_t status;
    uint32_t rssi[4];
};
static_assert(sizeof(WmiTlvMgmtRxEv) == 40u, "WmiTlvMgmtRxEv must be 40 bytes");

// ---- Driver Runtime Structures (heap-allocated) ----
struct MmioWin {
    IOMemoryMap      *map;
    volatile uint8_t *va;
};

struct DmaBuf {
    IOBufferMemoryDescriptor *desc;
    uint8_t                  *va;
    uint64_t                  pa;
    uint32_t                  size;
};

struct CePipe {
    uint32_t id;
    bool     isTx;
    bool     disIntr;
    uint32_t nentries;
    uint32_t mask;
    uint32_t bufSize;
    uint32_t shadowWrOff;
    uint32_t swIdx;
    uint32_t wrIdx;
    DmaBuf   ring;
    DmaBuf   slots;
};

struct HostMemChunk {
    uint32_t reqId;
    DmaBuf   buf;
};

struct ScanApEntry {
    uint8_t  bssid[6];
    uint16_t freqMhz;
    int32_t  rssiDbm;
    uint8_t  ssidLen;
    char     ssid[33];
};

struct WifiWmiState {
    MmioWin wcn;
    DmaBuf  rri;
    CePipe  ce[kCeActiveCount];

    uint32_t pendingCeMask;
    uint32_t ceIrqCounts[kCeActiveCount];

    // HTC state
    bool     htcReady;
    uint16_t htcFwCreditCount;
    uint16_t htcCreditSize;
    uint8_t  htcMaxEndpoints;
    uint32_t htcTotalCredits;

    bool     connRespReady;
    uint16_t connRespSvc;
    uint8_t  connRespStatus;
    uint8_t  connRespEid;
    uint16_t connRespMaxMsg;

    uint8_t  httEid;
    uint8_t  wmiEid;
    uint8_t  ep0Seq;
    uint8_t  wmiSeq;
    uint8_t  httSeq;
    int32_t  wmiCredits;

    // HTT state (WCN3990 ATH10K_DEV_TYPE_LL, target_64bit=true, continuous_frag_desc=true)
    bool     httVerReceived;
    uint8_t  httVerMajor;
    uint8_t  httVerMinor;
    DmaBuf   httFragDesc;
    DmaBuf   httRxPaddrsRing;
    DmaBuf   httRxAllocIdx;
    DmaBuf   httRxBufSlabs[kHttRxSlabCount];
    uint32_t ce1RxCount;

    // WMI-TLV state
    bool     svcAvailReceived;
    bool     svcReadyReceived;
    bool     wmiReadyReceived;
    bool     hasRxFullReorder;
    bool     hasTxAckRssi;
    bool     hasExtendAddr;
    uint32_t numRfChains;
    uint32_t eepromRd;

    uint32_t hostMemChunkCount;
    HostMemChunk hostMemChunks[kMaxHostMemChunks];

    uint8_t  macAddr[6];
    uint32_t wmiReadyStatus;

    // Scan state & diagnostics
    bool     scanStarted;
    bool     scanCompleted;
    bool     scanFailed;
    uint32_t scanCompleteReason;
    uint32_t scanOtherEvents;
    uint32_t chanInfoEvents;
    uint32_t unknownWmiEvents;
    uint32_t mgmtRxCount;
    uint32_t beaconProbeCount;
    uint32_t apCount;
    ScanApEntry aps[kMaxScanAps];

    // Scratch buffers for building HTC/WMI commands (keeps kernel stack tiny)
    uint8_t  cmdScratch[2048];
    uint8_t  payloadScratch[2048];
};

static WifiWmiState *gWmi = nullptr;
static volatile uint32_t gWmiStarted = 0u;

// ---- Helpers ----
static inline uint64_t nowMs() {
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns / 1000000ULL;
}

static inline uint32_t ceBase(uint32_t id) {
    return kCeBaseAddr + id * kCeStride;
}

static inline uint16_t rdLe16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8));
}

static inline uint32_t rdLe32(const uint8_t *p) {
    return static_cast<uint32_t>(rdLe16(p)) | (static_cast<uint32_t>(rdLe16(p + 2)) << 16);
}

static inline void wrLe16(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xffu);
}

static inline void wrLe32(uint8_t *p, uint32_t v) {
    wrLe16(p, static_cast<uint16_t>(v & 0xffffu));
    wrLe16(p + 2, static_cast<uint16_t>((v >> 16) & 0xffffu));
}

static void zeroMem(void *dst, size_t len) {
    volatile uint8_t *p = static_cast<volatile uint8_t *>(dst);
    for (size_t i = 0; i < len; ++i) {
        p[i] = 0u;
    }
}

static void cleanToPoc(const void *start, size_t length) {
    if (!start || length == 0u) return;
    uint64_t ctr = 0;
    __asm__ volatile("mrs %0, ctr_el0" : "=r"(ctr));
    const uintptr_t line = static_cast<uintptr_t>(4u) << ((ctr >> 16) & 15u);
    const uintptr_t begin = reinterpret_cast<uintptr_t>(start) & ~(line - 1u);
    const uintptr_t end = reinterpret_cast<uintptr_t>(start) + length;
    for (uintptr_t a = begin; a < end; a += line) {
        __asm__ volatile("dc civac, %0" :: "r"(a) : "memory");
    }
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool mapMmio(MmioWin &w, uint64_t phys, uint64_t size) {
    const uint64_t granule = PAGE_SIZE;
    const uint64_t off = phys & (granule - 1u);
    const uint64_t span = (size + off + granule - 1u) & ~(granule - 1u);
    IODeviceMemory *mem = IODeviceMemory::withRange(phys - off, span);
    w.map = mem ? mem->map(kIOMapAnywhere | kIOMapInhibitCache) : nullptr;
    if (mem) mem->release();
    w.va = w.map ? reinterpret_cast<volatile uint8_t *>(w.map->getVirtualAddress() + off) : nullptr;
    return w.va != nullptr;
}

static inline uint32_t mmioRd32(const MmioWin &w, uint64_t off) {
    return *reinterpret_cast<const volatile uint32_t *>(w.va + off);
}

static inline void mmioWr32(const MmioWin &w, uint64_t off, uint32_t val) {
    *reinterpret_cast<volatile uint32_t *>(w.va + off) = val;
    __asm__ volatile("dsb sy" ::: "memory");
}

static bool allocDma(DmaBuf *out, uint32_t size, const char *label) {
    out->desc = nullptr;
    out->va = nullptr;
    out->pa = 0;
    out->size = 0;

    const uint32_t allocSize = (size + 4095u) & ~4095u;
    IOBufferMemoryDescriptor *desc = IOBufferMemoryDescriptor::inTaskWithPhysicalMask(
        kernel_task,
        static_cast<IOOptionBits>(kIODirectionInOut) | static_cast<IOOptionBits>(kIOMemoryPhysicallyContiguous),
        allocSize,
        kDmaMask35Bit);
    if (!desc) {
        IOLog("NabuWifiWmi: allocDma(%s, %uB) failed (OOM)\n", label, allocSize);
        return false;
    }
    const IOReturn pr = desc->prepare(kIODirectionInOut);
    if (pr != kIOReturnSuccess) {
        IOLog("NabuWifiWmi: allocDma(%s, %uB) prepare failed 0x%x\n", label, allocSize, pr);
        desc->release();
        return false;
    }
    IOByteCount segLen = 0;
    const uint64_t pa = desc->getPhysicalSegment(0, &segLen, kIOMemoryMapperNone);
    uint8_t *va = static_cast<uint8_t *>(desc->getBytesNoCopy());
    if (!va || !pa || segLen < allocSize || (pa + allocSize) > kDmaLimit35Bit || (pa & 0xfffULL) != 0ULL) {
        IOLog("NabuWifiWmi: allocDma(%s, %uB) bad PA=0x%llx segLen=%llu\n",
              label, allocSize, (unsigned long long)pa, (unsigned long long)segLen);
        desc->complete(kIODirectionInOut);
        desc->release();
        return false;
    }

    zeroMem(va, allocSize);
    cleanToPoc(va, allocSize);

    out->desc = desc;
    out->va = va;
    out->pa = pa;
    out->size = allocSize;
    return true;
}

static uint32_t freqToChannel(uint32_t freqMhz) {
    if (freqMhz == 2484u) return 14u;
    if (freqMhz >= 2412u && freqMhz <= 2472u) return (freqMhz - 2407u) / 5u;
    if (freqMhz >= 5000u && freqMhz <= 5900u) return (freqMhz - 5000u) / 5u;
    return 0u;
}

static bool testSvcBit(const uint8_t *mapBytes, uint32_t mapLenBytes, uint32_t bit) {
    const uint32_t wordIdx = bit / 32u;
    const uint32_t byteOff = wordIdx * 4u;
    if (byteOff + 4u > mapLenBytes) return false;
    const uint32_t w = rdLe32(mapBytes + byteOff);
    return ((w >> (bit % 32u)) & 1u) != 0u;
}

// ---- Forward Declarations ----
static void handleHtcRxPacket(WifiWmiState *s, uint32_t ceId, const uint8_t *buf, uint32_t len);
static void serviceAllCes(WifiWmiState *s, bool pollAll);

// ---- Level-High GIC SPI Handler (INTID 446..449) ----
static void ceIrqHandler(void *arg) {
    WifiWmiState *s = gWmi;
    const uint32_t ceId = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(arg));
    if (!s || !s->wcn.va || ceId >= kCeActiveCount) return;

    // Level-high SPI: deassert interrupt line IMMEDIATELY before returning!
    mmioWr32(s->wcn, ceBase(ceId) + kCeHostIeOff, 0u);
    __atomic_fetch_add(&s->ceIrqCounts[ceId], 1u, __ATOMIC_RELAXED);
    __atomic_fetch_or(&s->pendingCeMask, 1u << ceId, __ATOMIC_RELEASE);
    thread_wakeup(reinterpret_cast<event_t>(&s->pendingCeMask));
}

// ---- Copy Engine Bring-Up & Data Path ----
static void cePostRxBufs(WifiWmiState *s, CePipe &p) {
    if (p.isTx || !p.ring.va || !p.slots.va) return;

    CeDesc64 *ring = reinterpret_cast<CeDesc64 *>(p.ring.va);
    bool posted = false;

    // Maintain a 4-slot (64B cacheline) gap so wrIdx and swIdx never share a cacheline.
    while (true) {
        const uint32_t used = (p.wrIdx - p.swIdx) & p.mask;
        if (used + kCeRxGapSlots >= p.nentries) break;

        const uint32_t idx = p.wrIdx;
        uint8_t *slotVa = p.slots.va + idx * p.bufSize;
        const uint64_t slotPa = p.slots.pa + idx * p.bufSize;

        cleanToPoc(slotVa, p.bufSize);

        CeDesc64 *d = &ring[idx];
        d->addr = slotPa & kCeDescAddrMask35;
        d->nbytes = 0u;
        d->flags = 0u;
        d->toeplitzHashResult = 0u;
        cleanToPoc(d, sizeof(CeDesc64));

        p.wrIdx = (idx + 1u) & p.mask;
        posted = true;
    }

    if (posted) {
        mmioWr32(s->wcn, ceBase(p.id) + kCeDstWrIdxOff, p.wrIdx);
    }
}

static bool initCopyEngines(WifiWmiState *s) {
    if (!mapMmio(s->wcn, kWcn3990MmioBase, kWcn3990MmioSize)) {
        IOLog("NabuWifiWmi: failed to map WCN3990 MMIO 0x%llx\n", (unsigned long long)kWcn3990MmioBase);
        return false;
    }

    // 1. Allocate 4K RRI DMA buffer (48B used for 12 CEs) & enable RRI_UPD on all 12 CEs.
    if (!allocDma(&s->rri, 4096u, "CE-RRI")) return false;
    mmioWr32(s->wcn, kCeRriLowOff, static_cast<uint32_t>(s->rri.pa & 0xffffffffULL));
    mmioWr32(s->wcn, kCeRriHighOff, static_cast<uint32_t>((s->rri.pa >> 32) & 0x1fu));

    for (uint32_t i = 0; i < kCeCountTotal; ++i) {
        const uint32_t base = ceBase(i);
        // Disable all interrupts and clear stale status first.
        mmioWr32(s->wcn, base + kCeHostIeOff, 0u);
        const uint32_t miscIe = mmioRd32(s->wcn, base + kCeMiscIeOff);
        mmioWr32(s->wcn, base + kCeMiscIeOff, miscIe & ~kCeMiscErrMask);
        mmioWr32(s->wcn, base + kCeHostIsOff, kCeHostIsClearMask);

        const uint32_t ctrl1 = mmioRd32(s->wcn, base + kCeCtrl1Off);
        mmioWr32(s->wcn, base + kCeCtrl1Off, ctrl1 | kCeCtrl1RriUpd);
    }

    IOLog("NabuWifiWmi: RRI programmed pa=0x%llx (lo=0x%08x hi=0x%08x)\n",
          (unsigned long long)s->rri.pa,
          mmioRd32(s->wcn, kCeRriLowOff),
          mmioRd32(s->wcn, kCeRriHighOff));

    // 2. Configure active Stage 3A pipes CE0..CE4.
    struct PipeSpec {
        uint32_t id;
        bool     isTx;
        bool     disIntr;
        uint32_t nentries;
        uint32_t bufSize;
        uint32_t shadowWrOff;
    };
    static const PipeSpec kSpecs[kCeActiveCount] = {
        {0u, true,  false, 16u, 2048u, kCeShadowSrWr0},  // CE0: HTC ctrl TX
        {1u, false, false, 32u, 2048u, 0u},              // CE1: HTT+HTC RX
        {2u, false, false, 64u, 2048u, 0u},              // CE2: HTC/WMI RX
        {3u, true,  false, 32u, 2048u, kCeShadowSrWr3},  // CE3: WMI TX
        {4u, true,  true,  64u,  256u, kCeShadowSrWr4},  // CE4: HTT TX (DIS_INTR)
    };

    for (uint32_t i = 0; i < kCeActiveCount; ++i) {
        const PipeSpec &sp = kSpecs[i];
        CePipe &p = s->ce[i];
        p.id = sp.id;
        p.isTx = sp.isTx;
        p.disIntr = sp.disIntr;
        p.nentries = sp.nentries;
        p.mask = sp.nentries - 1u;
        p.bufSize = sp.bufSize;
        p.shadowWrOff = sp.shadowWrOff;

        char rLbl[24], sLbl[24];
        snprintf(rLbl, sizeof(rLbl), "CE%u-ring", sp.id);
        snprintf(sLbl, sizeof(sLbl), "CE%u-slots", sp.id);

        if (!allocDma(&p.ring, sp.nentries * static_cast<uint32_t>(sizeof(CeDesc64)), rLbl)) {
            return false;
        }
        if (!allocDma(&p.slots, sp.nentries * sp.bufSize, sLbl)) {
            return false;
        }

        const uint32_t base = ceBase(sp.id);
        const uint32_t baLo = static_cast<uint32_t>(p.ring.pa & 0xffffffffULL);
        const uint32_t baHi = static_cast<uint32_t>((p.ring.pa >> 32) & 0x1fu);

        if (p.isTx) {
            p.swIdx = mmioRd32(s->wcn, base + kCeCurSrriOff) & p.mask;
            p.wrIdx = mmioRd32(s->wcn, base + kCeSrWrIdxOff) & p.mask;

            mmioWr32(s->wcn, base + kCeSrBaLoOff, baLo);
            mmioWr32(s->wcn, base + kCeSrBaHiOff, baHi);
            mmioWr32(s->wcn, base + kCeSrSizeOff, p.nentries);

            uint32_t ctrl1 = mmioRd32(s->wcn, base + kCeCtrl1Off);
            ctrl1 = (ctrl1 & ~(kCeCtrl1DmaxMask | kCeCtrl1SrcSwapMask)) | (p.bufSize & kCeCtrl1DmaxMask) | kCeCtrl1RriUpd;
            mmioWr32(s->wcn, base + kCeCtrl1Off, ctrl1);

            // SR_WATERMARK: low=0 (bits 31:16), high=nentries (bits 15:0)
            mmioWr32(s->wcn, base + kCeSrWmOff, p.nentries & 0xffffu);
        } else {
            p.swIdx = mmioRd32(s->wcn, base + kCeCurDrriOff) & p.mask;
            p.wrIdx = mmioRd32(s->wcn, base + kCeDstWrIdxOff) & p.mask;

            mmioWr32(s->wcn, base + kCeDrBaLoOff, baLo);
            uint32_t drHi = mmioRd32(s->wcn, base + kCeDrBaHiOff);
            drHi = (drHi & ~0x1fu) | baHi;
            mmioWr32(s->wcn, base + kCeDrBaHiOff, drHi);
            mmioWr32(s->wcn, base + kCeDrSizeOff, p.nentries);

            uint32_t ctrl1 = mmioRd32(s->wcn, base + kCeCtrl1Off);
            ctrl1 = (ctrl1 & ~kCeCtrl1DstSwapMask) | kCeCtrl1RriUpd;
            mmioWr32(s->wcn, base + kCeCtrl1Off, ctrl1);

            // DR_WATERMARK: low=0 (bits 31:16), high=nentries (bits 15:0)
            mmioWr32(s->wcn, base + kCeDrWmOff, p.nentries & 0xffffu);
        }

        const uint32_t miscIe = mmioRd32(s->wcn, base + kCeMiscIeOff);
        mmioWr32(s->wcn, base + kCeMiscIeOff, miscIe & ~kCeMiscErrMask);
        mmioWr32(s->wcn, base + kCeHostIsOff, kCeHostIsClearMask);

        IOLog("NabuWifiWmi: CE%u (%s, n=%u, sz=%u) ring=0x%llx slots=0x%llx sw=%u wr=%u ctrl1=0x%08x\n",
              p.id, p.isTx ? "TX" : "RX", p.nentries, p.bufSize,
              (unsigned long long)p.ring.pa, (unsigned long long)p.slots.pa,
              p.swIdx, p.wrIdx, mmioRd32(s->wcn, base + kCeCtrl1Off));
    }

    // 3. Attach level-high GIC SPIs 446..449 (CE0..CE3).
    if (!&armcpu_spi_attach) {
        IOLog("NabuWifiWmi: armcpu_spi_attach symbol unavailable\n");
        return false;
    }
    for (uint32_t id = 0; id < 4u; ++id) {
        const uint32_t intid = kCeIntidBase + id;
        const int rc = armcpu_spi_attach(intid, /*edge=*/false, ceIrqHandler,
                                         reinterpret_cast<void *>(static_cast<uintptr_t>(id)),
                                         nullptr, nullptr);
        if (rc != kIOReturnSuccess) {
            IOLog("NabuWifiWmi: armcpu_spi_attach(CE%u INTID %u) failed rc=0x%x\n", id, intid, rc);
            return false;
        }
    }
    IOLog("NabuWifiWmi: attached level-high GIC SPIs %u..%u (CE0..CE3)\n",
          kCeIntidBase, kCeIntidBase + 3u);

    // 4. Enable copy-complete HOST_IE = 1 on CE0..CE3 BEFORE posting RX descriptors!
    for (uint32_t id = 0; id < 4u; ++id) {
        mmioWr32(s->wcn, ceBase(id) + kCeHostIeOff, 1u);
    }

    // 5. Post initial RX descriptors on CE1 & CE2 (triggers FW HTC_MSG_READY_ID on CE2).
    cePostRxBufs(s, s->ce[1]);
    cePostRxBufs(s, s->ce[2]);
    IOLog("NabuWifiWmi: RX buffers posted (CE1 wr=%u, CE2 wr=%u); waiting for HTC READY...\n",
          s->ce[1].wrIdx, s->ce[2].wrIdx);
    return true;
}

static void drainTxPipe(WifiWmiState *s, CePipe &p) {
    uint32_t hwIdx = 0;
    if (p.disIntr) {
        cleanToPoc(s->rri.va, kCeCountTotal * sizeof(uint32_t));
        const uint32_t *rriWords = reinterpret_cast<const uint32_t *>(s->rri.va);
        hwIdx = rriWords[p.id] & p.mask;
    } else {
        hwIdx = mmioRd32(s->wcn, ceBase(p.id) + kCeCurSrriOff) & p.mask;
    }
    // Fixed per-slot DMA buffers stay permanently mapped (never unmapped).
    p.swIdx = hwIdx;
}

static void drainRxPipe(WifiWmiState *s, CePipe &p) {
    CeDesc64 *ring = reinterpret_cast<CeDesc64 *>(p.ring.va);
    uint32_t drained = 0;

    while (drained < p.nentries) {
        const uint32_t idx = p.swIdx;
        if (idx == p.wrIdx) break;

        CeDesc64 *d = &ring[idx];
        cleanToPoc(d, sizeof(CeDesc64));
        const uint16_t nbytes = d->nbytes;
        if (nbytes == 0u) break;

        uint8_t *slotVa = p.slots.va + idx * p.bufSize;
        const uint32_t rxLen = (nbytes <= p.bufSize) ? static_cast<uint32_t>(nbytes) : p.bufSize;
        cleanToPoc(slotVa, rxLen);

        // Advance swIdx BEFORE reposting (and do NOT write to d here; cePostRxBufs resets
        // descriptors 4 slots behind swIdx so CPU writes never collide with HW RX writes).
        p.swIdx = (idx + 1u) & p.mask;
        drained++;

        handleHtcRxPacket(s, p.id, slotVa, rxLen);
    }

    if (drained > 0u) {
        cePostRxBufs(s, p);
    }
}

static void serviceAllCes(WifiWmiState *s, bool pollAll) {
    const uint32_t irqMask = __atomic_exchange_n(&s->pendingCeMask, 0u, __ATOMIC_ACQ_REL);
    for (uint32_t id = 0; id < 4u; ++id) {
        const bool fromIrq = (irqMask & (1u << id)) != 0u;
        if (!fromIrq && !pollAll) continue;

        const uint32_t base = ceBase(id);
        const uint32_t hostIs = mmioRd32(s->wcn, base + kCeHostIsOff);
        if (fromIrq || (hostIs & kCeHostIsClearMask) != 0u) {
            // W1C HOST_IS BEFORE draining descriptors.
            mmioWr32(s->wcn, base + kCeHostIsOff, kCeHostIsClearMask);
        }

        if (s->ce[id].isTx) {
            drainTxPipe(s, s->ce[id]);
        } else {
            drainRxPipe(s, s->ce[id]);
        }

        if (fromIrq) {
            mmioWr32(s->wcn, base + kCeHostIeOff, 1u);
        }
    }
}

static void waitAndPump(WifiWmiState *s, uint32_t waitMs) {
    if (__atomic_load_n(&s->pendingCeMask, __ATOMIC_ACQUIRE) != 0u) {
        serviceAllCes(s, /*pollAll=*/false);
        return;
    }
    assert_wait_timeout(reinterpret_cast<event_t>(&s->pendingCeMask),
                        THREAD_UNINT, waitMs, kMillisecondScale);
    if (__atomic_load_n(&s->pendingCeMask, __ATOMIC_ACQUIRE) != 0u) {
        clear_wait(current_thread(), THREAD_AWAKENED);
        serviceAllCes(s, /*pollAll=*/false);
        return;
    }
    thread_block(THREAD_CONTINUE_NULL);
    serviceAllCes(s, /*pollAll=*/true);
}

static bool ceSendPacket(WifiWmiState *s, uint32_t ceId, uint32_t transferId,
                         const uint8_t *data, uint32_t len) {
    if (ceId >= kCeActiveCount || !s->ce[ceId].isTx) return false;
    CePipe &p = s->ce[ceId];
    if (len == 0u || len > p.bufSize) {
        IOLog("NabuWifiWmi: ceSendPacket(CE%u) bad len=%u (max=%u)\n", ceId, len, p.bufSize);
        return false;
    }

    // Refresh swIdx from HW if ring appears full.
    const uint64_t deadline = nowMs() + 2000ULL;
    while (true) {
        drainTxPipe(s, p);
        const uint32_t nextWr = (p.wrIdx + 1u) & p.mask;
        if (nextWr != p.swIdx) break;
        if (nowMs() >= deadline) {
            IOLog("NabuWifiWmi: CE%u TX ring full timeout (sw=%u wr=%u)\n", ceId, p.swIdx, p.wrIdx);
            return false;
        }
        waitAndPump(s, 10u);
    }

    const uint32_t idx = p.wrIdx;
    uint8_t *slotVa = p.slots.va + idx * p.bufSize;
    const uint64_t slotPa = p.slots.pa + idx * p.bufSize;

    memcpy(slotVa, data, len);
    cleanToPoc(slotVa, len);

    CeDesc64 *ring = reinterpret_cast<CeDesc64 *>(p.ring.va);
    CeDesc64 *d = &ring[idx];
    d->addr = slotPa & kCeDescAddrMask35;
    d->nbytes = static_cast<uint16_t>(len);
    d->flags = static_cast<uint16_t>((transferId << 4) & 0xfff0u);
    d->toeplitzHashResult = 0u;
    cleanToPoc(d, sizeof(CeDesc64));

    p.wrIdx = (idx + 1u) & p.mask;
    mmioWr32(s->wcn, p.shadowWrOff, p.wrIdx);
    return true;
}

// ---- HTC Layer ----
static bool htcSendEp0(WifiWmiState *s, const uint8_t *payload, uint32_t payloadLen) {
    if (sizeof(HtcHdr) + payloadLen > s->ce[0].bufSize) return false;
    uint8_t buf[256];
    if (sizeof(HtcHdr) + payloadLen > sizeof(buf)) return false;

    HtcHdr hdr = {};
    hdr.eid = 0u;
    hdr.flags = 0u;
    hdr.len = static_cast<uint16_t>(payloadLen);
    hdr.trailerLen = 0u;
    hdr.seqNo = s->ep0Seq++;
    hdr.padLen = 0u;

    memcpy(buf, &hdr, sizeof(hdr));
    memcpy(buf + sizeof(hdr), payload, payloadLen);
    return ceSendPacket(s, 0u, 0u, buf, static_cast<uint32_t>(sizeof(hdr) + payloadLen));
}

static bool htcSendWmi(WifiWmiState *s, uint32_t cmdId, const uint8_t *tlvPayload, uint32_t tlvLen) {
    const uint32_t wmiLen = 4u + tlvLen;
    const uint32_t totalLen = static_cast<uint32_t>(sizeof(HtcHdr)) + wmiLen;
    if (totalLen > s->ce[3].bufSize || totalLen > sizeof(s->cmdScratch)) {
        IOLog("NabuWifiWmi: WMI cmd 0x%x too large (%uB)\n", cmdId, totalLen);
        return false;
    }

    const uint32_t creditSz = (s->htcCreditSize > 0u) ? s->htcCreditSize : 1536u;
    const int32_t needCredits = static_cast<int32_t>((totalLen + creditSz - 1u) / creditSz);

    const uint64_t deadline = nowMs() + 5000ULL;
    while (s->wmiCredits < needCredits) {
        if (nowMs() >= deadline) {
            IOLog("NabuWifiWmi: WMI cmd 0x%x timed out waiting for HTC credits (have=%d need=%d)\n",
                  cmdId, s->wmiCredits, needCredits);
            return false;
        }
        waitAndPump(s, 20u);
    }
    s->wmiCredits -= needCredits;

    HtcHdr *hdr = reinterpret_cast<HtcHdr *>(s->cmdScratch);
    hdr->eid = s->wmiEid;
    hdr->flags = kHtcTxFlagNeedCredit;
    hdr->len = static_cast<uint16_t>(wmiLen);
    hdr->trailerLen = 0u;
    hdr->seqNo = s->wmiSeq++;
    hdr->padLen = 0u;

    wrLe32(s->cmdScratch + sizeof(HtcHdr), cmdId & 0x00ffffffu);
    if (tlvLen > 0u && tlvPayload) {
        memcpy(s->cmdScratch + sizeof(HtcHdr) + 4u, tlvPayload, tlvLen);
    }

    return ceSendPacket(s, 3u, s->wmiEid, s->cmdScratch, totalLen);
}

static void htcProcessTrailer(WifiWmiState *s, const uint8_t *trailer, uint32_t len) {
    uint32_t off = 0;
    while (off + 4u <= len) {
        const uint8_t recId = trailer[off];
        const uint8_t recLen = trailer[off + 1u];
        off += 4u;
        if (recLen > len - off) break;

        if (recId == kHtcRecCredits) {
            for (uint32_t i = 0; i + 4u <= recLen; i += 4u) {
                const uint8_t eid = trailer[off + i];
                const uint8_t credits = trailer[off + i + 1u];
                if (eid == s->wmiEid && s->wmiEid != 0u) {
                    s->wmiCredits += static_cast<int32_t>(credits);
                }
            }
        }
        off += recLen;
    }
}

// ---- WMI-TLV Event Parsers ----
static bool allocHostMemReqs(WifiWmiState *s, const uint8_t *arrPtr, uint32_t arrLen, uint32_t expectedReqs) {
    uint32_t off = 0;
    uint32_t reqIndex = 0;
    while (off + sizeof(WmiTlvHdr) <= arrLen) {
        const uint16_t len = rdLe16(arrPtr + off);
        const uint16_t tag = rdLe16(arrPtr + off + 2u);
        off += sizeof(WmiTlvHdr);
        const uint32_t aligned = (static_cast<uint32_t>(len) + 3u) & ~3u;
        if (len > arrLen - off || aligned > arrLen - off) break;

        if (tag == kWmiTagHostMemReq && len >= sizeof(WmiHostMemReq)) {
            WmiHostMemReq req = {};
            memcpy(&req, arrPtr + off, sizeof(req));
            uint32_t numUnits = req.numUnits;
            if (req.numUnitInfo & (kNumUnitsIsActivePeers | kNumUnitsIsPeers)) {
                numUnits = kTargetHlTlvNumPeers + 1u;
            } else if (req.numUnitInfo & kNumUnitsIsVdevs) {
                numUnits = kTargetTlvNumVdevs + 1u;
            }
            const uint32_t alignedUnit = (req.unitSize + 3u) & ~3u;
            IOLog("NabuWifiWmi: host_mem_req[%u] id=%u unit=%u(aligned=%u) info=0x%x units=%u total=%uB\n",
                  reqIndex, req.reqId, req.unitSize, alignedUnit, req.numUnitInfo, numUnits,
                  alignedUnit * numUnits);

            if (numUnits > 0u && alignedUnit > 0u) {
                const uint32_t maxUnitsPerChunk = (alignedUnit >= kMaxHostMemChunkBytes)
                                                      ? 1u
                                                      : (kMaxHostMemChunkBytes / alignedUnit);
                uint32_t rem = numUnits;
                while (rem > 0u) {
                    if (s->hostMemChunkCount >= kMaxHostMemChunks) {
                        IOLog("NabuWifiWmi: exceeded kMaxHostMemChunks (%u)\n", kMaxHostMemChunks);
                        return false;
                    }
                    const uint32_t chunkUnits = (rem > maxUnitsPerChunk) ? maxUnitsPerChunk : rem;
                    const uint32_t chunkBytes = chunkUnits * alignedUnit;
                    char lbl[32];
                    snprintf(lbl, sizeof(lbl), "WMI-mem-req%u-%u", req.reqId, s->hostMemChunkCount);
                    HostMemChunk &slot = s->hostMemChunks[s->hostMemChunkCount];
                    slot.reqId = req.reqId;
                    if (!allocDma(&slot.buf, chunkBytes, lbl)) {
                        return false;
                    }
                    // Store exact requested chunkBytes (pool size) for WMI_INIT_CMD.
                    slot.buf.size = chunkBytes;
                    IOLog("NabuWifiWmi:   allocated chunk[%u] req_id=%u pa=0x%llx len=%uB\n",
                          s->hostMemChunkCount, slot.reqId,
                          (unsigned long long)slot.buf.pa, slot.buf.size);
                    s->hostMemChunkCount++;
                    rem -= chunkUnits;
                }
            }
            reqIndex++;
        }
        off += aligned;
    }
    IOLog("NabuWifiWmi: host_mem_reqs parsed=%u (expected=%u) total_chunks=%u\n",
          reqIndex, expectedReqs, s->hostMemChunkCount);
    return true;
}

static void handleWmiServiceAvailable(WifiWmiState *s, const uint8_t *buf, uint32_t len) {
    uint32_t off = 0;
    while (off + sizeof(WmiTlvHdr) <= len) {
        const uint16_t tlen = rdLe16(buf + off);
        const uint16_t tag = rdLe16(buf + off + 2u);
        off += sizeof(WmiTlvHdr);
        const uint32_t aligned = (static_cast<uint32_t>(tlen) + 3u) & ~3u;
        if (tlen > len - off || aligned > len - off) break;

        if (tag == kWmiTagSvcAvailEv && tlen >= 4u) {
            const uint32_t extLen = rdLe32(buf + off);
            const uint8_t *extMap = buf + off + 4u;
            const uint32_t availBytes = tlen - 4u;
            const uint32_t useBytes = (extLen <= availBytes) ? extLen : availBytes;
            s->hasTxAckRssi = testSvcBit(extMap, useBytes, kWmiSvcBitTxDataAckRssi - 128u);
            s->hasExtendAddr = testSvcBit(extMap, useBytes, kWmiSvcBitExtendAddr - 128u);
            s->svcAvailReceived = true;
            IOLog("NabuWifiWmi: RX WMI_TLV_SERVICE_AVAILABLE ext_len=%u tx_ack_rssi=%u ext_addr=%u\n",
                  extLen, s->hasTxAckRssi ? 1u : 0u, s->hasExtendAddr ? 1u : 0u);
        }
        off += aligned;
    }
}

static void handleWmiServiceReady(WifiWmiState *s, const uint8_t *buf, uint32_t len) {
    const uint8_t *evPtr = nullptr;
    uint32_t evLen = 0;
    const uint8_t *regPtr = nullptr;
    uint32_t regLen = 0;
    const uint8_t *svcMapPtr = nullptr;
    uint32_t svcMapLen = 0;
    const uint8_t *memReqsPtr = nullptr;
    uint32_t memReqsLen = 0;

    uint32_t off = 0;
    while (off + sizeof(WmiTlvHdr) <= len) {
        const uint16_t tlen = rdLe16(buf + off);
        const uint16_t tag = rdLe16(buf + off + 2u);
        off += sizeof(WmiTlvHdr);
        const uint32_t aligned = (static_cast<uint32_t>(tlen) + 3u) & ~3u;
        if (tlen > len - off || aligned > len - off) break;

        if (tag == kWmiTagSvcReadyEv && !evPtr) {
            evPtr = buf + off;
            evLen = tlen;
        } else if (tag == kWmiTagHalRegCap && !regPtr) {
            regPtr = buf + off;
            regLen = tlen;
        } else if (tag == kWmiTagArrayUint32 && !svcMapPtr) {
            svcMapPtr = buf + off;
            svcMapLen = tlen;
        } else if (tag == kWmiTagArrayStruct && !memReqsPtr) {
            memReqsPtr = buf + off;
            memReqsLen = tlen;
        }
        off += aligned;
    }

    if (!evPtr || evLen < sizeof(WmiTlvSvcRdyEv)) {
        IOLog("NabuWifiWmi: SERVICE_READY missing Tag 32 (evLen=%u)\n", evLen);
        return;
    }

    WmiTlvSvcRdyEv ev = {};
    memcpy(&ev, evPtr, sizeof(ev));
    s->numRfChains = (ev.numRfChains >= 1u && ev.numRfChains <= 4u) ? ev.numRfChains : 2u;
    IOLog("NabuWifiWmi: RX WMI_TLV_SERVICE_READY fw=0x%x abi=0x%x/%u rf_chains=%u(use=%u) mem_reqs=%u max_scan_ch=%u\n",
          ev.fwBuildVers, ev.abi.abiVer0, ev.abi.abiVer1,
          ev.numRfChains, s->numRfChains, ev.numMemReqs, ev.maxNumScanChans);

    if (regPtr && regLen >= sizeof(WmiHalRegCap)) {
        WmiHalRegCap reg = {};
        memcpy(&reg, regPtr, sizeof(reg));
        s->eepromRd = reg.eepromRd;
        IOLog("NabuWifiWmi: HAL_REG_CAP eeprom_rd=0x%x 2G=%u..%uMHz 5G=%u..%uMHz modes=0x%x\n",
              reg.eepromRd, reg.low2gChan, reg.high2gChan, reg.low5gChan, reg.high5gChan, reg.wirelessModes);
    }

    if (svcMapPtr && svcMapLen > 0u) {
        s->hasRxFullReorder = testSvcBit(svcMapPtr, svcMapLen, kWmiSvcBitRxFullReorder);
        IOLog("NabuWifiWmi: service_map len=%uB rx_full_reorder=%u\n",
              svcMapLen, s->hasRxFullReorder ? 1u : 0u);
    }

    if (memReqsPtr && memReqsLen > 0u && ev.numMemReqs > 0u) {
        if (!allocHostMemReqs(s, memReqsPtr, memReqsLen, ev.numMemReqs)) {
            IOLog("NabuWifiWmi: failed to allocate WMI host_mem_chunks!\n");
            return;
        }
    }

    s->svcReadyReceived = true;
}

static void handleWmiReady(WifiWmiState *s, const uint8_t *buf, uint32_t len) {
    uint32_t off = 0;
    while (off + sizeof(WmiTlvHdr) <= len) {
        const uint16_t tlen = rdLe16(buf + off);
        const uint16_t tag = rdLe16(buf + off + 2u);
        off += sizeof(WmiTlvHdr);
        const uint32_t aligned = (static_cast<uint32_t>(tlen) + 3u) & ~3u;
        if (tlen > len - off || aligned > len - off) break;

        if (tag == kWmiTagReadyEv && tlen >= sizeof(WmiTlvRdyEv)) {
            WmiTlvRdyEv ev = {};
            memcpy(&ev, buf + off, sizeof(ev));
            memcpy(s->macAddr, ev.macAddr.addr, 6u);
            s->wmiReadyStatus = ev.status;
            s->wmiReadyReceived = true;
            IOLog("NabuWifiWmi: *** WCN3990 WMI READY! FW_MAC=%02x:%02x:%02x:%02x:%02x:%02x *** (status=%u abi=0x%x/%u)\n",
                  s->macAddr[0], s->macAddr[1], s->macAddr[2],
                  s->macAddr[3], s->macAddr[4], s->macAddr[5],
                  ev.status, ev.abi.abiVer0, ev.abi.abiVer1);
            const uint8_t macOr = s->macAddr[0] | s->macAddr[1] | s->macAddr[2] |
                                  s->macAddr[3] | s->macAddr[4] | s->macAddr[5];
            if (macOr == 0u || (s->macAddr[0] & 1u) != 0u) {
                memcpy(s->macAddr, kDefaultLaaMac, 6u);
                IOLog("NabuWifiWmi: FW MAC invalid/zero -> using synthesized unicast LAA %02x:%02x:%02x:%02x:%02x:%02x\n",
                      s->macAddr[0], s->macAddr[1], s->macAddr[2],
                      s->macAddr[3], s->macAddr[4], s->macAddr[5]);
            }
            return;
        }
        off += aligned;
    }
    IOLog("NabuWifiWmi: RX WMI_TLV_READY_EVENTID without valid Tag 35 (len=%u)\n", len);
}

static void handleWmiScanEvent(WifiWmiState *s, const uint8_t *buf, uint32_t len) {
    uint32_t off = 0;
    while (off + sizeof(WmiTlvHdr) <= len) {
        const uint16_t tlen = rdLe16(buf + off);
        const uint16_t tag = rdLe16(buf + off + 2u);
        off += sizeof(WmiTlvHdr);
        const uint32_t aligned = (static_cast<uint32_t>(tlen) + 3u) & ~3u;
        if (tlen > len - off || aligned > len - off) break;

        if (tag == kWmiTagScanEv && tlen >= sizeof(WmiScanEvent)) {
            WmiScanEvent ev = {};
            memcpy(&ev, buf + off, sizeof(ev));
            const bool isPrimary = (ev.eventType & (kWmiScanEvStarted | kWmiScanEvCompleted | kWmiScanEvStartFailed)) != 0u;
            if (ev.eventType & kWmiScanEvStarted) {
                s->scanStarted = true;
                IOLog("NabuWifiWmi: SCAN_EVENT STARTED (id=0x%x req=0x%x vdev=%u)\n",
                      ev.scanId, ev.scanReqId, ev.vdevId);
            }
            if (ev.eventType & kWmiScanEvStartFailed) {
                s->scanFailed = true;
                IOLog("NabuWifiWmi: SCAN_EVENT START_FAILED reason=%u\n", ev.reason);
            }
            if (ev.eventType & kWmiScanEvCompleted) {
                s->scanCompleted = true;
                s->scanCompleteReason = ev.reason;
                IOLog("NabuWifiWmi: SCAN_EVENT COMPLETED reason=%u mgmtRx=%u bcnProbe=%u uniqueAPs=%u chanInfo=%u otherScan=%u unkWmi=%u ce1Rx=%u\n",
                      ev.reason, s->mgmtRxCount, s->beaconProbeCount, s->apCount,
                      s->chanInfoEvents, s->scanOtherEvents, s->unknownWmiEvents, s->ce1RxCount);
            }
            if (!isPrimary) {
                s->scanOtherEvents++;
                if (s->scanOtherEvents <= 10u) {
                    IOLog("NabuWifiWmi: SCAN_EVENT[%u] type=0x%x reason=%u freq=%uMHz vdev=%u\n",
                          s->scanOtherEvents, ev.eventType, ev.reason, ev.channelFreq, ev.vdevId);
                }
            }
            return;
        }
        off += aligned;
    }
}

static void handleWmiMgmtRx(WifiWmiState *s, const uint8_t *buf, uint32_t len) {
    s->mgmtRxCount++;

    const uint8_t *hdrPtr = nullptr;
    uint32_t hdrLen = 0;
    const uint8_t *framePtr = nullptr;
    uint32_t frameTlvLen = 0;

    uint32_t off = 0;
    while (off + sizeof(WmiTlvHdr) <= len) {
        const uint16_t tlen = rdLe16(buf + off);
        const uint16_t tag = rdLe16(buf + off + 2u);
        off += sizeof(WmiTlvHdr);
        const uint32_t aligned = (static_cast<uint32_t>(tlen) + 3u) & ~3u;
        if (tlen > len - off || aligned > len - off) break;

        if (tag == kWmiTagMgmtRxHdr && !hdrPtr) {
            hdrPtr = buf + off;
            hdrLen = tlen;
        } else if (tag == kWmiTagArrayByte && !framePtr) {
            framePtr = buf + off;
            frameTlvLen = tlen;
        }
        off += aligned;
    }

    if (!hdrPtr || hdrLen < sizeof(WmiTlvMgmtRxEv) || !framePtr) return;

    WmiTlvMgmtRxEv hdr = {};
    memcpy(&hdr, hdrPtr, sizeof(hdr));
    const uint32_t frameLen = (hdr.bufLen <= frameTlvLen) ? hdr.bufLen : frameTlvLen;
    if (frameLen < 36u) return;  // 24B 802.11 header + 12B beacon/probe fixed fields

    const uint8_t fc0 = framePtr[0];
    const uint8_t ftype = fc0 & 0xfcu;
    if (ftype != 0x80u && ftype != 0x50u) return;  // Beacon (0x80) or ProbeResp (0x50)
    s->beaconProbeCount++;

    const uint8_t *bssid = framePtr + 16u;
    const int32_t rssiDbm = static_cast<int32_t>(hdr.snr) - 95;
    const uint32_t chNum = freqToChannel(hdr.channel);

    // Extract SSID IE (id == 0) starting at offset 36.
    char ssidStr[33];
    uint8_t ssidLen = 0;
    uint32_t ieOff = 36u;
    while (ieOff + 2u <= frameLen) {
        const uint8_t ieId = framePtr[ieOff];
        const uint8_t ieLen = framePtr[ieOff + 1u];
        ieOff += 2u;
        if (ieLen > frameLen - ieOff) break;
        if (ieId == 0u) {
            const uint8_t copyLen = (ieLen <= 32u) ? ieLen : 32u;
            for (uint8_t k = 0; k < copyLen; ++k) {
                const uint8_t c = framePtr[ieOff + k];
                if (c >= 0x20u && c != 0x7fu && c != '"') {
                    ssidStr[k] = static_cast<char>(c);
                } else {
                    ssidStr[k] = '?';
                }
            }
            ssidLen = copyLen;
            break;
        }
        ieOff += ieLen;
    }
    ssidStr[ssidLen] = '\0';

    // Deduplicate against discovered AP table (update SSID if previously hidden).
    for (uint32_t i = 0; i < s->apCount; ++i) {
        if (memcmp(s->aps[i].bssid, bssid, 6u) == 0) {
            if (s->aps[i].ssidLen == 0u && ssidLen > 0u) {
                memcpy(s->aps[i].ssid, ssidStr, ssidLen + 1u);
                s->aps[i].ssidLen = ssidLen;
                IOLog("NabuWifiScan: AP #%u bssid=%02x:%02x:%02x:%02x:%02x:%02x ch=%u rssi=%ddBm ssid=\"%s\" (updated)\n",
                      i + 1u, bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5],
                      chNum ? chNum : hdr.channel, rssiDbm, ssidStr);
            }
            return;
        }
    }

    if (s->apCount < kMaxScanAps) {
        ScanApEntry &ap = s->aps[s->apCount];
        memcpy(ap.bssid, bssid, 6u);
        ap.freqMhz = static_cast<uint16_t>(hdr.channel);
        ap.rssiDbm = rssiDbm;
        ap.ssidLen = ssidLen;
        memcpy(ap.ssid, ssidStr, ssidLen + 1u);
        s->apCount++;

        IOLog("NabuWifiScan: AP #%u bssid=%02x:%02x:%02x:%02x:%02x:%02x ch=%u rssi=%ddBm ssid=\"%s\"\n",
              s->apCount, bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5],
              chNum ? chNum : hdr.channel, rssiDbm,
              (ssidLen > 0u) ? ssidStr : "<hidden>");
    }
}

static void handleWmiEvent(WifiWmiState *s, const uint8_t *buf, uint32_t len) {
    if (len < 4u) return;
    const uint32_t evId = rdLe32(buf) & 0x00ffffffu;
    const uint8_t *tlvBuf = buf + 4u;
    const uint32_t tlvLen = len - 4u;

    switch (evId) {
    case kWmiTlvSvcAvailEvId:
        handleWmiServiceAvailable(s, tlvBuf, tlvLen);
        break;
    case kWmiTlvSvcReadyEvId:
        handleWmiServiceReady(s, tlvBuf, tlvLen);
        break;
    case kWmiTlvReadyEvId:
        handleWmiReady(s, tlvBuf, tlvLen);
        break;
    case kWmiTlvScanEvId:
        handleWmiScanEvent(s, tlvBuf, tlvLen);
        break;
    case kWmiTlvMgmtRxEvId:
        handleWmiMgmtRx(s, tlvBuf, tlvLen);
        break;
    case kWmiTlvChanInfoEvId:
        s->chanInfoEvents++;
        break;
    default:
        s->unknownWmiEvents++;
        if (s->unknownWmiEvents <= 10u) {
            IOLog("NabuWifiWmi: RX unknown WMI evId=0x%05x len=%u (#%u)\n",
                  evId, tlvLen, s->unknownWmiEvents);
        }
        break;
    }
}

static void handleHttRx(WifiWmiState *s, const uint8_t *buf, uint32_t len) {
    s->ce1RxCount++;
    if (len == 0u) return;
    const uint8_t msgType = buf[0];
    if (msgType == kHttT2hMsgVersionConf && len >= 4u) {
        s->httVerMinor = buf[1];
        s->httVerMajor = buf[2];
        s->httVerReceived = true;
        IOLog("NabuWifiWmi: RX HTT_T2H_VERSION_CONF major=%u minor=%u (len=%u)\n",
              s->httVerMajor, s->httVerMinor, len);
    } else if (s->ce1RxCount <= 10u) {
        IOLog("NabuWifiWmi: RX CE1 HTT T2H msgType=0x%02x len=%u (#%u)\n",
              msgType, len, s->ce1RxCount);
    }
}

static void handleHtcControlRx(WifiWmiState *s, const uint8_t *buf, uint32_t len) {
    if (len < 2u) return;
    const uint16_t msgId = rdLe16(buf);
    if (msgId == kHtcMsgReady && len >= 8u) {
        s->htcFwCreditCount = rdLe16(buf + 2u);
        s->htcCreditSize = rdLe16(buf + 4u);
        s->htcMaxEndpoints = buf[6u];
        // wcn3990 has .use_fw_tx_credits = false -> force total_credits = 1!
        s->htcTotalCredits = 1u;
        s->htcReady = true;
        IOLog("NabuWifiWmi: RX HTC_MSG_READY credit_count=%u(forced=1) credit_size=%u max_ep=%u len=%u\n",
              s->htcFwCreditCount, s->htcCreditSize, s->htcMaxEndpoints, len);
    } else if (msgId == kHtcMsgConnSvcResp && len >= 8u) {
        s->connRespSvc = rdLe16(buf + 2u);
        s->connRespStatus = buf[4u];
        s->connRespEid = buf[5u];
        s->connRespMaxMsg = rdLe16(buf + 6u);
        s->connRespReady = true;
        IOLog("NabuWifiWmi: RX HTC_CONNECT_SERVICE_RESP svc=0x%04x status=%u eid=%u max_msg=%u\n",
              s->connRespSvc, s->connRespStatus, s->connRespEid, s->connRespMaxMsg);
    } else {
        IOLog("NabuWifiWmi: RX HTC EP0 msgId=0x%04x len=%u\n", msgId, len);
    }
}

static void handleHtcRxPacket(WifiWmiState *s, uint32_t ceId, const uint8_t *buf, uint32_t len) {
    if (len < sizeof(HtcHdr)) return;
    HtcHdr hdr = {};
    memcpy(&hdr, buf, sizeof(hdr));

    uint32_t payloadLen = hdr.len;
    if (sizeof(HtcHdr) + payloadLen > len) {
        IOLog("NabuWifiWmi: CE%u bad HTC len=%u > rx=%u (eid=%u)\n", ceId, payloadLen, len, hdr.eid);
        return;
    }

    const uint8_t *payload = buf + sizeof(HtcHdr);
    if ((hdr.flags & kHtcRxFlagTrailer) != 0u) {
        const uint32_t tlen = hdr.trailerLen;
        if (tlen >= 4u && tlen <= payloadLen) {
            htcProcessTrailer(s, payload + payloadLen - tlen, tlen);
            payloadLen -= tlen;
        }
    }

    if (payloadLen == 0u) return;

    if (hdr.eid == 0u) {
        handleHtcControlRx(s, payload, payloadLen);
    } else if (s->wmiEid != 0u && hdr.eid == s->wmiEid) {
        handleWmiEvent(s, payload, payloadLen);
    } else if (s->httEid != 0u && hdr.eid == s->httEid) {
        handleHttRx(s, payload, payloadLen);
    } else if (ceId == 1u) {
        s->ce1RxCount++;
        if (s->ce1RxCount <= 10u) {
            IOLog("NabuWifiWmi: RX CE1 unexpected eid=%u len=%u (#%u)\n",
                  hdr.eid, payloadLen, s->ce1RxCount);
        }
    }
}

// ---- HTC & WMI-TLV Command Builders ----
static bool htcConnectService(WifiWmiState *s, uint16_t svcId, uint16_t flags, uint8_t *eidOut) {
    s->connRespReady = false;
    uint8_t msg[8] = {};
    wrLe16(msg + 0u, kHtcMsgConnSvc);
    wrLe16(msg + 2u, svcId);
    wrLe16(msg + 4u, flags);
    wrLe16(msg + 6u, 0u);

    if (!htcSendEp0(s, msg, sizeof(msg))) {
        IOLog("NabuWifiWmi: failed to send HTC_CONNECT_SERVICE(0x%04x)\n", svcId);
        return false;
    }

    const uint64_t deadline = nowMs() + 3000ULL;
    while (!s->connRespReady && nowMs() < deadline) {
        waitAndPump(s, 20u);
    }
    if (!s->connRespReady || s->connRespSvc != svcId || s->connRespStatus != 0u) {
        IOLog("NabuWifiWmi: HTC_CONNECT_SERVICE(0x%04x) failed (ready=%u respSvc=0x%04x st=%u)\n",
              svcId, s->connRespReady ? 1u : 0u, s->connRespSvc, s->connRespStatus);
        return false;
    }
    *eidOut = s->connRespEid;
    return true;
}

static bool runHtcHandshake(WifiWmiState *s) {
    // 1. Wait up to 5s for HTC_MSG_READY_ID (1) on CE2 (EP0).
    const uint64_t deadline = nowMs() + 5000ULL;
    while (!s->htcReady && nowMs() < deadline) {
        waitAndPump(s, 20u);
    }
    if (!s->htcReady) {
        IOLog("NabuWifiWmi: TIMEOUT waiting for HTC_MSG_READY (wrapInt=0x%08x CE2 hostIs=0x%x miscIs=0x%x drri=%u wr=%u irqs=%u)\n",
              mmioRd32(s->wcn, kCeWrapIntSumOff),
              mmioRd32(s->wcn, ceBase(2u) + kCeHostIsOff),
              mmioRd32(s->wcn, ceBase(2u) + kCeMiscIsOff),
              mmioRd32(s->wcn, ceBase(2u) + kCeCurDrriOff),
              s->ce[2].wrIdx,
              __atomic_load_n(&s->ceIrqCounts[2], __ATOMIC_RELAXED));
        return false;
    }

    // 2. Connect HTT_DATA (0x0300, DISABLE_CREDIT_FLOW_CTRL).
    if (!htcConnectService(s, kHtcSvcHttData, kHtcConnFlagDisCredit, &s->httEid)) {
        return false;
    }

    // 3. Connect WMI_CONTROL (0x0100, tx_alloc = 1 -> flags = 1 << 8).
    if (!htcConnectService(s, kHtcSvcWmiControl, static_cast<uint16_t>(1u << 8), &s->wmiEid)) {
        return false;
    }
    s->wmiCredits = 1;

    // 4. Send HTC_MSG_SETUP_COMPLETE_EX_ID (5) (12B) on CE0.
    uint8_t setupMsg[12] = {};
    wrLe16(setupMsg + 0u, kHtcMsgSetupCompleteEx);
    if (!htcSendEp0(s, setupMsg, sizeof(setupMsg))) {
        IOLog("NabuWifiWmi: failed to send HTC_MSG_SETUP_COMPLETE_EX\n");
        return false;
    }

    IOLog("NabuWifiWmi: HTC handshake COMPLETE (httEid=%u wmiEid=%u wmiCredits=%d)\n",
          s->httEid, s->wmiEid, s->wmiCredits);
    return true;
}

static uint8_t *putTlvHdr(uint8_t *p, uint16_t tag, uint16_t len) {
    wrLe16(p + 0u, len);
    wrLe16(p + 2u, tag);
    return p + 4u;
}

static bool sendWmiInit(WifiWmiState *s) {
    uint8_t *buf = s->payloadScratch;
    zeroMem(buf, sizeof(s->payloadScratch));
    uint8_t *p = buf;

    const uint32_t chunksLen = s->hostMemChunkCount * static_cast<uint32_t>(sizeof(WmiTlvHdr) + sizeof(WmiHostMemChunkTlv));
    const uint32_t totalNeed = (4u + sizeof(WmiTlvInitCmd)) + (4u + sizeof(WmiTlvResourceConfig)) + (4u + chunksLen);
    if (totalNeed > sizeof(s->payloadScratch)) {
        IOLog("NabuWifiWmi: WMI_INIT_CMD too large (%uB, chunks=%u)\n", totalNeed, s->hostMemChunkCount);
        return false;
    }

    // Tag 74: wmi_tlv_init_cmd
    p = putTlvHdr(p, kWmiTagInitCmd, sizeof(WmiTlvInitCmd));
    WmiTlvInitCmd initCmd = {};
    initCmd.abi.abiVer0 = kWmiTlvAbiVer0;
    initCmd.abi.abiVer1 = kWmiTlvAbiVer1;
    initCmd.abi.abiVerNs0 = kWmiTlvAbiNs0;
    initCmd.abi.abiVerNs1 = kWmiTlvAbiNs1;
    initCmd.abi.abiVerNs2 = kWmiTlvAbiNs2;
    initCmd.abi.abiVerNs3 = kWmiTlvAbiNs3;
    initCmd.numHostMemChunks = s->hostMemChunkCount;
    memcpy(p, &initCmd, sizeof(initCmd));
    p += sizeof(initCmd);

    // Tag 75: wmi_tlv_resource_config (176B, matching Linux wmi-tlv.c:1908-1968)
    p = putTlvHdr(p, kWmiTagResourceConfig, sizeof(WmiTlvResourceConfig));
    WmiTlvResourceConfig cfg = {};
    cfg.numVdevs = kTargetTlvNumVdevs;
    cfg.numPeers = kTargetHlTlvNumPeers;
    if (s->hasRxFullReorder) {
        cfg.numOffloadPeers = kTargetTlvNumVdevs;
        cfg.numOffloadReorderBufs = kTargetTlvNumVdevs;
    }
    cfg.numPeerKeys = 2u;
    cfg.numTids = kTargetHlTlvNumPeers * 2u;
    cfg.astSkidLimit = kTargetHlTlvAstSkid;
    const uint32_t rfChains = (s->numRfChains >= 1u && s->numRfChains <= 4u) ? s->numRfChains : 2u;
    const uint32_t chainMask = (1u << rfChains) - 1u;
    cfg.txChainMask = chainMask;
    cfg.rxChainMask = chainMask;
    cfg.rxTimeoutPri[0] = 0x64u;
    cfg.rxTimeoutPri[1] = 0x64u;
    cfg.rxTimeoutPri[2] = 0x64u;
    cfg.rxTimeoutPri[3] = 0x28u;
    cfg.rxDecapMode = kRxDecapModeNativeWifi;
    cfg.scanMaxPendingReqs = 4u;
    cfg.bmissOffloadMaxVdev = kTargetTlvNumVdevs;
    cfg.roamOffloadMaxVdev = kTargetTlvNumVdevs;
    cfg.roamOffloadMaxApProfiles = 8u;
    cfg.txDbgLogSize = 0x400u;
    cfg.numWdsEntries = kTargetHlTlvNumWds;
    cfg.gtkOffloadMaxVdev = 2u;
    cfg.numMsduDesc = kTargetTlvNumMsduDesc;
    cfg.maxFragEntries = 2u;
    cfg.numTdlsVdevs = kTargetTlvNumTdlsVdevs;
    cfg.numTdlsConnTableEntries = 0x20u;
    cfg.beaconTxOffloadMaxVdev = 2u;
    cfg.numMulticastFilterEntries = 5u;
    cfg.numWowFilters = kTargetTlvNumWowPatterns;
    cfg.numKeepAlivePattern = 6u;
    cfg.maxTdlsConcurrentSleepSta = 1u;
    cfg.maxTdlsConcurrentBufferSta = 1u;
    cfg.hostCapab = kWmiFlagMgmtBundleTxCompl | (s->hasTxAckRssi ? kWmiRsrcFlagTxAckRssi : 0u);
    memcpy(p, &cfg, sizeof(cfg));
    p += sizeof(cfg);

    // Tag 18: ARRAY_STRUCT of Tag 76 host_memory_chunk_tlv
    p = putTlvHdr(p, kWmiTagArrayStruct, static_cast<uint16_t>(chunksLen));
    for (uint32_t i = 0; i < s->hostMemChunkCount; ++i) {
        p = putTlvHdr(p, kWmiTagHostMemChunk, sizeof(WmiHostMemChunkTlv));
        WmiHostMemChunkTlv ch = {};
        ch.reqId = s->hostMemChunks[i].reqId;
        ch.ptrLo = static_cast<uint32_t>(s->hostMemChunks[i].buf.pa & 0xffffffffULL);
        ch.size = s->hostMemChunks[i].buf.size;
        ch.ptrHi = static_cast<uint32_t>((s->hostMemChunks[i].buf.pa >> 32) & 0xffffffffULL);
        memcpy(p, &ch, sizeof(ch));
        p += sizeof(ch);
    }

    const uint32_t payloadLen = static_cast<uint32_t>(p - buf);
    IOLog("NabuWifiWmi: TX WMI_TLV_INIT_CMD (%uB, chunks=%u, chainMask=0x%x)\n",
          payloadLen, s->hostMemChunkCount, chainMask);
    return htcSendWmi(s, kWmiTlvInitCmdId, buf, payloadLen);
}

// ---- HTT Setup on CE4/CE1 (Linux 6.18.39 ath10k core.c:3266-3286 + htt.c + htt_tx.c) ----
static bool htcSendHtt(WifiWmiState *s, const uint8_t *payload, uint32_t payloadLen) {
    const uint32_t totalLen = static_cast<uint32_t>(sizeof(HtcHdr)) + payloadLen;
    if (totalLen > s->ce[4].bufSize || totalLen > 256u) {
        IOLog("NabuWifiWmi: HTT H2T cmd too large (%uB)\n", totalLen);
        return false;
    }
    uint8_t buf[256];
    HtcHdr hdr = {};
    hdr.eid = s->httEid;
    hdr.flags = 0u;  // HTT_DATA connected with DISABLE_CREDIT_FLOW_CTRL
    hdr.len = static_cast<uint16_t>(payloadLen);
    hdr.trailerLen = 0u;
    hdr.seqNo = s->httSeq++;
    hdr.padLen = 0u;
    memcpy(buf, &hdr, sizeof(hdr));
    memcpy(buf + sizeof(hdr), payload, payloadLen);
    return ceSendPacket(s, 4u, s->httEid, buf, totalLen);
}

static bool runHttSetup(WifiWmiState *s) {
    // 1. Allocate HTT frag desc bank (1056 * 72B = 76032B) & 64-bit RX ring (256 entries, 127 filled).
    const uint32_t fragBankBytes = kTargetTlvNumMsduDesc * kHttMsduExtDesc64Size;
    if (!allocDma(&s->httFragDesc, fragBankBytes, "HTT-frag-desc")) return false;
    if (!allocDma(&s->httRxPaddrsRing, kHttRxRingSize * sizeof(uint64_t), "HTT-rx-ring")) return false;
    if (!allocDma(&s->httRxAllocIdx, 4096u, "HTT-rx-alloc-idx")) return false;

    uint64_t *paddrs = reinterpret_cast<uint64_t *>(s->httRxPaddrsRing.va);
    uint32_t filled = 0u;
    for (uint32_t slab = 0u; slab < kHttRxSlabCount; ++slab) {
        char lbl[24];
        snprintf(lbl, sizeof(lbl), "HTT-rx-slab%u", slab);
        if (!allocDma(&s->httRxBufSlabs[slab], kHttRxSlabBufs * kHttRxBufSize, lbl)) {
            return false;
        }
        for (uint32_t j = 0u; j < kHttRxSlabBufs && filled < kHttRxFillCount; ++j) {
            paddrs[filled] = s->httRxBufSlabs[slab].pa + static_cast<uint64_t>(j) * kHttRxBufSize;
            filled++;
        }
    }
    wrLe32(s->httRxAllocIdx.va, filled);
    cleanToPoc(s->httRxPaddrsRing.va, kHttRxRingSize * sizeof(uint64_t));
    cleanToPoc(s->httRxAllocIdx.va, 64u);

    IOLog("NabuWifiWmi: HTT DMA ready frag=0x%llx(%uB) rxRing=0x%llx(n=%u fill=%u) idx=0x%llx\n",
          (unsigned long long)s->httFragDesc.pa, fragBankBytes,
          (unsigned long long)s->httRxPaddrsRing.pa, kHttRxRingSize, filled,
          (unsigned long long)s->httRxAllocIdx.pa);

    // 2. Send HTT_H2T_MSG_TYPE_VERSION_REQ (4B) on CE4 and wait for HTT_T2H_VERSION_CONF on CE1.
    s->httVerReceived = false;
    const uint8_t verReq[4] = {kHttH2tMsgVersionReq, 0u, 0u, 0u};
    if (!htcSendHtt(s, verReq, sizeof(verReq))) {
        IOLog("NabuWifiWmi: failed to send HTT_H2T_VERSION_REQ\n");
        return false;
    }
    IOLog("NabuWifiWmi: TX HTT_H2T_VERSION_REQ on CE4 (httEid=%u)\n", s->httEid);

    const uint64_t deadline = nowMs() + 3000ULL;
    while (!s->httVerReceived && nowMs() < deadline) {
        waitAndPump(s, 20u);
    }
    if (!s->httVerReceived) {
        IOLog("NabuWifiWmi: TIMEOUT waiting for HTT_T2H_VERSION_CONF (CE1 irqs=%u ce1Rx=%u)\n",
              __atomic_load_n(&s->ceIrqCounts[1], __ATOMIC_RELAXED), s->ce1RxCount);
        return false;
    }

    // 3. Send HTT_H2T_MSG_TYPE_FRAG_DESC_BANK_CFG (64B, continuous_frag_desc=true, target_64bit=true).
    HttFragDescBankCfg64Cmd fcfg = {};
    fcfg.msgType = kHttH2tMsgFragDescBankCfg;
    fcfg.info = 0u;
    fcfg.numBanks = 1u;
    fcfg.descSize = static_cast<uint8_t>(kHttMsduExtDesc64Size);
    fcfg.bankBaseAddrs[0] = s->httFragDesc.pa;
    fcfg.bankId[0].bankMinId = 0u;
    fcfg.bankId[0].bankMaxId = static_cast<uint16_t>(kTargetTlvNumMsduDesc - 1u);
    fcfg.qState.recordSize = 1u;
    fcfg.qState.recordMultiplier = 0u;
    if (!htcSendHtt(s, reinterpret_cast<const uint8_t *>(&fcfg), sizeof(fcfg))) {
        IOLog("NabuWifiWmi: failed to send HTT_H2T_FRAG_DESC_BANK_CFG\n");
        return false;
    }

    // 4. Send HTT_H2T_MSG_TYPE_RX_RING_CFG (48B, htt_rx_ring_setup_64 + WCN3990 htt_rx_desc_v2 offsets).
    HttRxRingCfg64Cmd rcfg = {};
    rcfg.msgType = kHttH2tMsgRxRingCfg;
    rcfg.numRings = 1u;
    rcfg.rsvd0 = 0u;
    rcfg.fwIdxShadowRegPaddr = s->httRxAllocIdx.pa;
    rcfg.rxRingBasePaddr = s->httRxPaddrsRing.pa;
    rcfg.rxRingLen = static_cast<uint16_t>(kHttRxRingSize);
    rcfg.rxRingBufSize = static_cast<uint16_t>(kHttRxBufSize);
    rcfg.flags = kHttRxRingFlagsAll;
    rcfg.fwIdxInitVal = static_cast<uint16_t>(filled);
    // Exact dword offsets from Linux 6.18.39 ath10k_rx_desc_wcn3990_get_offsets() (htt_rx_desc_v2):
    rcfg.offsets.mac80211HdrOff = 74u;
    rcfg.offsets.msduPayloadOff = 90u;
    rcfg.offsets.ppduStartOff   = 27u;
    rcfg.offsets.ppduEndOff     = 37u;
    rcfg.offsets.mpduStartOff   = 4u;
    rcfg.offsets.mpduEndOff     = 26u;
    rcfg.offsets.msduStartOff   = 7u;
    rcfg.offsets.msduEndOff     = 12u;
    rcfg.offsets.rxAttentionOff = 1u;
    rcfg.offsets.fragInfoOff    = 2u;
    if (!htcSendHtt(s, reinterpret_cast<const uint8_t *>(&rcfg), sizeof(rcfg))) {
        IOLog("NabuWifiWmi: failed to send HTT_H2T_RX_RING_CFG\n");
        return false;
    }

    // 5. Send HTT_H2T_MSG_TYPE_AGGR_CFG (4B, htt_aggr_conf_v2: ampdu=64, amsdu=3).
    const uint8_t aggrCmd[4] = {kHttH2tMsgAggrCfg, 64u, 3u, 0u};
    if (!htcSendHtt(s, aggrCmd, sizeof(aggrCmd))) {
        IOLog("NabuWifiWmi: failed to send HTT_H2T_AGGR_CFG\n");
        return false;
    }

    IOLog("NabuWifiWmi: HTT setup COMPLETE (ver=%u.%u frag=1 rxRing=256/127 aggr=64/3)\n",
          s->httVerMajor, s->httVerMinor);
    waitAndPump(s, 50u);
    return true;
}

static bool sendWmiPdevSetParam(WifiWmiState *s, uint32_t paramId, uint32_t paramValue) {
    uint8_t buf[32];
    zeroMem(buf, sizeof(buf));
    uint8_t *p = buf;
    p = putTlvHdr(p, kWmiTagPdevSetParamCmd, sizeof(WmiTlvPdevSetParamCmd));
    WmiTlvPdevSetParamCmd cmd = {};
    cmd.pdevId = 0u;
    cmd.paramId = paramId;
    cmd.paramValue = paramValue;
    memcpy(p, &cmd, sizeof(cmd));
    p += sizeof(cmd);
    return htcSendWmi(s, kWmiTlvPdevSetParamCmdId, buf, static_cast<uint32_t>(p - buf));
}

static bool sendWmiPdevSetRegdomain(WifiWmiState *s) {
    uint32_t rd = s->eepromRd;
    uint32_t ctl2g = 0xffu;  // NO_CTL (world regdomain)
    uint32_t ctl5g = 0xffu;  // NO_CTL
    if (rd == 0u || rd == 0x8000u || (rd & 0x8000u) != 0u) {
        rd = 0x64u;  // WOR4_WORLD default (ath_regd_sanitize)
    } else {
        rd &= 0x0fffu;
        if (rd < 0x60u || rd > 0x6cu) {
            ctl2g = 0x10u;  // CTL_FCC
            ctl5g = 0x10u;
        }
    }

    uint8_t buf[48];
    zeroMem(buf, sizeof(buf));
    uint8_t *p = buf;
    p = putTlvHdr(p, kWmiTagPdevSetRdCmd, sizeof(WmiTlvPdevSetRdCmd));
    WmiTlvPdevSetRdCmd cmd = {};
    cmd.pdevId = 0u;
    cmd.regd = rd;
    cmd.regd2g = rd;
    cmd.regd5g = rd;
    cmd.ctl2g = ctl2g;
    cmd.ctl5g = ctl5g;
    memcpy(p, &cmd, sizeof(cmd));
    p += sizeof(cmd);

    IOLog("NabuWifiWmi: TX WMI_TLV_PDEV_SET_REGDOMAIN_CMD (eeprom_rd=0x%x -> rd=0x%x ctl=0x%x/0x%x)\n",
          s->eepromRd, rd, ctl2g, ctl5g);
    return htcSendWmi(s, kWmiTlvPdevSetRdCmdId, buf, static_cast<uint32_t>(p - buf));
}

static bool sendWmiVdevSetParam(WifiWmiState *s, uint32_t vdevId, uint32_t paramId, uint32_t paramValue) {
    uint8_t buf[32];
    zeroMem(buf, sizeof(buf));
    uint8_t *p = buf;
    p = putTlvHdr(p, kWmiTagVdevSetParamCmd, sizeof(WmiVdevSetParamCmd));
    WmiVdevSetParamCmd cmd = {};
    cmd.vdevId = vdevId;
    cmd.paramId = paramId;
    cmd.paramValue = paramValue;
    memcpy(p, &cmd, sizeof(cmd));
    p += sizeof(cmd);
    return htcSendWmi(s, kWmiTlvVdevSetParamCmdId, buf, static_cast<uint32_t>(p - buf));
}

static bool sendWmiScanChanList(WifiWmiState *s) {
    uint8_t *buf = s->payloadScratch;
    zeroMem(buf, 1024u);
    uint8_t *p = buf;

    const uint32_t chansLen = kScanChannelCount * static_cast<uint32_t>(sizeof(WmiTlvHdr) + sizeof(WmiChannel));
    p = putTlvHdr(p, kWmiTagScanChanListCmd, 4u);
    wrLe32(p, kScanChannelCount);
    p += 4u;

    p = putTlvHdr(p, kWmiTagArrayStruct, static_cast<uint16_t>(chansLen));
    for (uint32_t i = 0; i < kScanChannelCount; ++i) {
        const uint32_t mhz = kScanChannelsMhz[i];
        const uint32_t mode = (mhz < 5000u) ? kWmiPhyMode11G : kWmiPhyMode11A;
        WmiChannel ch = {};
        ch.mhz = mhz;
        ch.bandCenterFreq1 = mhz;
        ch.bandCenterFreq2 = 0u;
        ch.flags = (mode & 0x3fu) | kWmiChanFlagAdhocAllowed | kWmiChanFlagAllowHt | kWmiChanFlagAllowVht;
        // reginfo0: min_power=0, max_power=40 (20dBm), reg_power=40, reg_classid=0
        ch.reginfo0 = (0u) | (40u << 8) | (40u << 16) | (0u << 24);
        // reginfo1: antenna_max=0, max_tx_power=40
        ch.reginfo1 = (0u) | (40u << 8);

        p = putTlvHdr(p, kWmiTagChannel, sizeof(WmiChannel));
        memcpy(p, &ch, sizeof(ch));
        p += sizeof(ch);
    }

    const uint32_t payloadLen = static_cast<uint32_t>(p - buf);
    IOLog("NabuWifiWmi: TX WMI_TLV_SCAN_CHAN_LIST_CMD (%u channels, %uB)\n", kScanChannelCount, payloadLen);
    return htcSendWmi(s, kWmiTlvScanChanListCmdId, buf, payloadLen);
}

static bool sendWmiVdevCreate(WifiWmiState *s) {
    uint8_t buf[64];
    zeroMem(buf, sizeof(buf));
    uint8_t *p = buf;

    p = putTlvHdr(p, kWmiTagVdevCreateCmd, sizeof(WmiVdevCreateCmd));
    WmiVdevCreateCmd cmd = {};
    cmd.vdevId = 0u;
    cmd.vdevType = kWmiVdevTypeSta;
    cmd.vdevSubtype = kWmiVdevSubtypeNone;
    memcpy(cmd.vdevMacAddr.addr, s->macAddr, 6u);
    memcpy(p, &cmd, sizeof(cmd));
    p += sizeof(cmd);

    const uint32_t payloadLen = static_cast<uint32_t>(p - buf);
    IOLog("NabuWifiWmi: TX WMI_TLV_VDEV_CREATE_CMD (vdev=0 STA mac=%02x:%02x:%02x:%02x:%02x:%02x)\n",
          s->macAddr[0], s->macAddr[1], s->macAddr[2],
          s->macAddr[3], s->macAddr[4], s->macAddr[5]);
    return htcSendWmi(s, kWmiTlvVdevCreateCmdId, buf, payloadLen);
}

static bool sendWmiStartScan(WifiWmiState *s) {
    uint8_t *buf = s->payloadScratch;
    zeroMem(buf, 512u);
    uint8_t *p = buf;

    // TLV 1: Tag 77 (wmi_tlv_start_scan_cmd, 100B)
    p = putTlvHdr(p, kWmiTagStartScanCmd, sizeof(WmiTlvStartScanCmd));
    WmiTlvStartScanCmd cmd = {};
    cmd.common.scanId = kWmiScanReqIdPrefix | 0u;
    cmd.common.scanReqId = kWmiScanReqIdPrefix | 1u;
    cmd.common.vdevId = 0u;
    cmd.common.scanPriority = kWmiScanPriorityLow;
    cmd.common.notifyScanEvents = kWmiScanEvStarted | kWmiScanEvCompleted |
                                  kWmiScanEvBssChan | kWmiScanEvForeignChan |
                                  kWmiScanEvDequeued | kWmiScanEvForeignChanExit;
    cmd.common.dwellTimeActive = 50u;
    cmd.common.dwellTimePassive = 150u;
    cmd.common.minRestTime = 50u;
    cmd.common.maxRestTime = 500u;
    cmd.common.repeatProbeTime = 0u;
    cmd.common.probeSpacingTime = 0u;
    cmd.common.idleTime = 0u;
    cmd.common.maxScanTime = 20000u;
    cmd.common.probeDelay = 5u;
    // WMI-TLV inverts WMI_SCAN_FILTER_PROBE_REQ: 0x10 ^ 0x20 = 0x30
    cmd.common.scanCtrlFlags = kWmiScanCtrlChanStatEv ^ kWmiScanCtrlFilterProbeReq;
    cmd.burstDurationMs = 0u;
    cmd.numChannels = kScanChannelCount;
    cmd.numBssids = 1u;
    cmd.numSsids = 1u;
    cmd.ieLen = 0u;
    cmd.numProbes = 3u;
    memcpy(p, &cmd, sizeof(cmd));
    p += sizeof(cmd);

    // TLV 2: Tag 16 (ARRAY_UINT32, 22 channels)
    p = putTlvHdr(p, kWmiTagArrayUint32, static_cast<uint16_t>(kScanChannelCount * 4u));
    for (uint32_t i = 0; i < kScanChannelCount; ++i) {
        wrLe32(p, kScanChannelsMhz[i]);
        p += 4u;
    }

    // TLV 3: Tag 19 (ARRAY_FIXED_STRUCT, 1 x 36B wildcard SSID)
    p = putTlvHdr(p, kWmiTagArrayFixedStruct, sizeof(WmiSsid));
    WmiSsid wildSsid = {};
    memcpy(p, &wildSsid, sizeof(wildSsid));
    p += sizeof(wildSsid);

    // TLV 4: Tag 19 (ARRAY_FIXED_STRUCT, 1 x 8B broadcast BSSID ff:ff:ff:ff:ff:ff)
    p = putTlvHdr(p, kWmiTagArrayFixedStruct, sizeof(WmiMacAddr));
    WmiMacAddr bcastBssid = {};
    memset(bcastBssid.addr, 0xff, 6u);
    memcpy(p, &bcastBssid, sizeof(bcastBssid));
    p += sizeof(bcastBssid);

    // TLV 5: Tag 17 (ARRAY_BYTE, 0B IE)
    p = putTlvHdr(p, kWmiTagArrayByte, 0u);

    const uint32_t payloadLen = static_cast<uint32_t>(p - buf);
    IOLog("NabuWifiWmi: TX WMI_TLV_START_SCAN_CMD (ch=%u flags=0x%x %uB)\n",
          kScanChannelCount, cmd.common.scanCtrlFlags, payloadLen);
    return htcSendWmi(s, kWmiTlvStartScanCmdId, buf, payloadLen);
}

// ---- Dedicated Kernel Thread (`nabu-wifi-wmi`) ----
static void wifiWmiThread(void *arg, wait_result_t) {
    WifiWmiState *s = static_cast<WifiWmiState *>(arg);
    IOLog("NabuWifiWmi: === WCN3990 Stage 3A thread started (CE + HTC + WMI-TLV + Scan) ===\n");

    if (!initCopyEngines(s)) {
        IOLog("NabuWifiWmi: initCopyEngines FAILED\n");
        return;
    }

    if (!runHtcHandshake(s)) {
        IOLog("NabuWifiWmi: HTC handshake FAILED\n");
        return;
    }

    // Wait up to 5s for WMI_TLV_SERVICE_READY_EVENTID.
    {
        const uint64_t deadline = nowMs() + 5000ULL;
        while (!s->svcReadyReceived && nowMs() < deadline) {
            waitAndPump(s, 20u);
        }
        if (!s->svcReadyReceived) {
            IOLog("NabuWifiWmi: TIMEOUT waiting for WMI_TLV_SERVICE_READY_EVENTID (irqs CE0=%u CE1=%u CE2=%u CE3=%u)\n",
                  __atomic_load_n(&s->ceIrqCounts[0], __ATOMIC_RELAXED),
                  __atomic_load_n(&s->ceIrqCounts[1], __ATOMIC_RELAXED),
                  __atomic_load_n(&s->ceIrqCounts[2], __ATOMIC_RELAXED),
                  __atomic_load_n(&s->ceIrqCounts[3], __ATOMIC_RELAXED));
            return;
        }
    }

    // Send WMI_TLV_INIT_CMDID and wait up to 5s for WMI_TLV_READY_EVENTID (real MAC address!).
    if (!sendWmiInit(s)) {
        IOLog("NabuWifiWmi: sendWmiInit FAILED\n");
        return;
    }
    {
        const uint64_t deadline = nowMs() + 5000ULL;
        while (!s->wmiReadyReceived && nowMs() < deadline) {
            waitAndPump(s, 20u);
        }
        if (!s->wmiReadyReceived) {
            IOLog("NabuWifiWmi: TIMEOUT waiting for WMI_TLV_READY_EVENTID (wmiCredits=%d)\n", s->wmiCredits);
            return;
        }
    }

    // Run HTT setup on CE4/CE1 (WCN3990 is ATH10K_DEV_TYPE_LL: VERSION_REQ -> FRAG_DESC -> RX_RING_CFG -> AGGR_CFG).
    if (!runHttSetup(s)) {
        IOLog("NabuWifiWmi: runHttSetup FAILED (continuing with WMI PDEV/scan for diagnostics)\n");
    }

    // Configure PDEV parameters matching Linux 6.18.39 ath10k_start().
    const uint32_t rfChains = (s->numRfChains >= 1u && s->numRfChains <= 4u) ? s->numRfChains : 2u;
    const uint32_t chainMask = (1u << rfChains) - 1u;
    IOLog("NabuWifiWmi: TX WMI_TLV_PDEV_SET_PARAM (pmf_qos=1 dyn_bw=1 tx/rx_mask=0x%x arp_ac=0 ani=1)\n",
          chainMask);
    if (!sendWmiPdevSetParam(s, kWmiPdevParamPmfQos, 1u) ||
        !sendWmiPdevSetParam(s, kWmiPdevParamDynamicBw, 1u) ||
        !sendWmiPdevSetParam(s, kWmiPdevParamTxChainMask, chainMask) ||
        !sendWmiPdevSetParam(s, kWmiPdevParamRxChainMask, chainMask) ||
        !sendWmiPdevSetParam(s, kWmiPdevParamArpAcOverride, 0u) ||
        !sendWmiPdevSetParam(s, kWmiPdevParamAniEnable, 1u)) {
        IOLog("NabuWifiWmi: sendWmiPdevSetParam FAILED\n");
        return;
    }

    // Configure scan channel list + regdomain (matching ath10k_regd_update()),
    // create STA VDEV 0 with valid non-zero MAC + NSS, and trigger real SSID scan!
    if (!sendWmiScanChanList(s)) {
        IOLog("NabuWifiWmi: sendWmiScanChanList FAILED\n");
        return;
    }
    if (!sendWmiPdevSetRegdomain(s)) {
        IOLog("NabuWifiWmi: sendWmiPdevSetRegdomain FAILED\n");
        return;
    }
    if (!sendWmiVdevCreate(s)) {
        IOLog("NabuWifiWmi: sendWmiVdevCreate FAILED\n");
        return;
    }
    if (!sendWmiVdevSetParam(s, 0u, kWmiVdevParamNss, rfChains)) {
        IOLog("NabuWifiWmi: sendWmiVdevSetParam(NSS=%u) FAILED\n", rfChains);
        return;
    }
    if (!sendWmiStartScan(s)) {
        IOLog("NabuWifiWmi: sendWmiStartScan FAILED\n");
        return;
    }

    // Pump RX events until WMI_SCAN_EVENT_COMPLETED (or 15s timeout).
    const uint64_t scanStartMs = nowMs();
    const uint64_t scanDeadline = scanStartMs + 15000ULL;
    while (!s->scanCompleted && !s->scanFailed && nowMs() < scanDeadline) {
        waitAndPump(s, 20u);
    }

    if (s->scanCompleted) {
        IOLog("NabuWifiWmi: *** WCN3990 Stage 3A SUCCESS! Scan complete: %u APs found *** (elapsed=%llums mgmtRx=%u bcnProbe=%u chanInfo=%u otherScan=%u unkWmi=%u ce1Rx=%u htt=%u.%u irqs=%u/%u/%u/%u)\n",
              s->apCount,
              (unsigned long long)(nowMs() - scanStartMs),
              s->mgmtRxCount,
              s->beaconProbeCount,
              s->chanInfoEvents,
              s->scanOtherEvents,
              s->unknownWmiEvents,
              s->ce1RxCount,
              s->httVerMajor,
              s->httVerMinor,
              __atomic_load_n(&s->ceIrqCounts[0], __ATOMIC_RELAXED),
              __atomic_load_n(&s->ceIrqCounts[1], __ATOMIC_RELAXED),
              __atomic_load_n(&s->ceIrqCounts[2], __ATOMIC_RELAXED),
              __atomic_load_n(&s->ceIrqCounts[3], __ATOMIC_RELAXED));
    } else {
        IOLog("NabuWifiWmi: scan ended without COMPLETED (started=%u failed=%u APs=%u mgmtRx=%u chanInfo=%u otherScan=%u unkWmi=%u ce1Rx=%u htt=%u.%u elapsed=%llums irqs=%u/%u/%u/%u)\n",
              s->scanStarted ? 1u : 0u, s->scanFailed ? 1u : 0u,
              s->apCount, s->mgmtRxCount, s->chanInfoEvents, s->scanOtherEvents,
              s->unknownWmiEvents, s->ce1RxCount, s->httVerMajor, s->httVerMinor,
              (unsigned long long)(nowMs() - scanStartMs),
              __atomic_load_n(&s->ceIrqCounts[0], __ATOMIC_RELAXED),
              __atomic_load_n(&s->ceIrqCounts[1], __ATOMIC_RELAXED),
              __atomic_load_n(&s->ceIrqCounts[2], __ATOMIC_RELAXED),
              __atomic_load_n(&s->ceIrqCounts[3], __ATOMIC_RELAXED));
    }

    // Keep worker idling cleanly so any future CE interrupts/events are drained safely.
    while (true) {
        waitAndPump(s, 250u);
    }
}

}  // namespace

bool nabu_wifi_wmi_start(void) {
    if (__atomic_exchange_n(&gWmiStarted, 1u, __ATOMIC_ACQ_REL) != 0u) {
        IOLog("NabuWifiWmi: already started\n");
        return true;
    }

    WifiWmiState *s = static_cast<WifiWmiState *>(IOMallocData(sizeof(WifiWmiState)));
    if (!s) {
        IOLog("NabuWifiWmi: OOM allocating WifiWmiState (%luB)\n", sizeof(WifiWmiState));
        __atomic_store_n(&gWmiStarted, 0u, __ATOMIC_RELEASE);
        return false;
    }
    zeroMem(s, sizeof(WifiWmiState));
    gWmi = s;

    thread_t th = nullptr;
    const kern_return_t kr = kernel_thread_start(wifiWmiThread, s, &th);
    if (kr != KERN_SUCCESS) {
        IOLog("NabuWifiWmi: kernel_thread_start failed kr=0x%x\n", kr);
        gWmi = nullptr;
        IOFreeData(s, sizeof(WifiWmiState));
        __atomic_store_n(&gWmiStarted, 0u, __ATOMIC_RELEASE);
        return false;
    }
    thread_deallocate(th);
    IOLog("NabuWifiWmi: spawned nabu-wifi-wmi thread\n");
    return true;
}
