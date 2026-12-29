// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi Pad 5 (nabu) macOS 27.3 minimal en0 IOEthernetController.
// Ported from UniXNU-sheng/package/ShengEthernet.cpp.
//
// macOS 27.3 IOTimeSyncFamily derives its TimeSync clock identifier from the MAC address of an
// IOEthernetInterface (en0) or IO80211Interface. Without one, clocksyncd never gets a clock,
// and WindowServer (QuartzCore's TimeSync clock) stalls waiting on clocksyncd before opening
// IOMobileFramebuffer or AGXAccelerator.
#include <IOKit/IOLib.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <libkern/c++/OSMetaClass.h>
#include <libkern/OSKextLib.h>
#include <pexpert/pexpert.h>
#include <kern/thread.h>
#include <sys/errno.h>
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-anon-enum-enum-conversion"
#define __PRIVATE_SPI__
#include <IOKit/network/IOEthernetController.h>
#include <IOKit/network/IOEthernetInterface.h>
#include <IOKit/network/IONetworkMedium.h>
#pragma clang diagnostic pop

static_assert(sizeof(IOEthernetController) == NABU_ETHERNET_CONTROLLER_SIZE,
              "IOEthernetController size must match 26C5035r IONetworkingFamily");

extern kmod_info_t g_kernel_kmod_info;
extern "C" void nabu_ethernet_static_init(void) __asm__("__GLOBAL__sub_I_NabuEthernet.cpp");

// Probe state: 0 not run, 1 started, negative: failing step.
extern "C" volatile int nabu_ethernet_state = 0;

namespace {

// Deterministic locally-administered unicast MAC derived via FNV-1a from /chosen/unique-chip-id.
void deriveAddress(uint8_t m[6]) {
    IORegistryEntry *chosen = IORegistryEntry::fromPath("/chosen", gIODTPlane);
    OSData *id = chosen ? OSDynamicCast(OSData, chosen->getProperty("unique-chip-id")) : nullptr;
    uint64_t seed = 0;
    if (id && id->getLength() >= sizeof seed) {
        memcpy(&seed, id->getBytesNoCopy(), sizeof seed);
    }
    OSSafeReleaseNULL(chosen);
    if (!seed) {
        // Fallback deterministic locally-administered unicast MAC ("NABU")
        m[0] = 0x02; m[1] = 0x4e; m[2] = 0x41; m[3] = 0x42; m[4] = 0x55; m[5] = 0x01;
        return;
    }
    uint64_t h = 0xcbf29ce484222325ull;
    for (unsigned i = 0; i < 8; ++i) {
        h = (h ^ ((seed >> (8 * i)) & 0xff)) * 0x100000001b3ull;
    }
    for (unsigned i = 0; i < 6; ++i) {
        m[i] = static_cast<uint8_t>(h >> (8 * i));
    }
    m[0] = static_cast<uint8_t>((m[0] & 0xfe) | 0x02);
}

}  // namespace

class NabuEthernet : public IOEthernetController {
    OSDeclareDefaultStructors(NabuEthernet)
    IOEthernetInterface *interface = nullptr;
    const IONetworkMedium *medium = nullptr;
    uint8_t address[6] = {};
public:
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    // Prevent IOBSD wait deadlock while starting under IOResources.
    UInt32 getFeatures() const override { return kIONetworkFeatureNoBSDWait; }
    IOReturn getHardwareAddress(IOEthernetAddress *out) override {
        if (!out) return kIOReturnBadArgument;
        memcpy(out->bytes, address, sizeof address);
        return kIOReturnSuccess;
    }
    IOReturn enable(IONetworkInterface *) override {
        setLinkStatus(kIONetworkLinkValid | kIONetworkLinkActive, medium, 1000ULL * 1000 * 1000);
        return kIOReturnSuccess;
    }
    IOReturn disable(IONetworkInterface *) override {
        setLinkStatus(kIONetworkLinkValid, nullptr);
        return kIOReturnSuccess;
    }
    UInt32 outputPacket(mbuf_t packet, void *) override {
        freePacket(packet);
        return ENOBUFS;
    }
    IOReturn setPromiscuousMode(bool) override { return kIOReturnSuccess; }
    IOReturn setMulticastMode(bool) override { return kIOReturnSuccess; }
    IOReturn setMulticastList(IOEthernetAddress *, UInt32) override { return kIOReturnSuccess; }
};

OSDefineMetaClassAndStructors(NabuEthernet, IOEthernetController)

static NabuEthernet *volatile gController = nullptr;

bool NabuEthernet::start(IOService *provider) {
    deriveAddress(address);
    if (!IOEthernetController::start(provider)) return false;

    OSDictionary *media = OSDictionary::withCapacity(1);
    IONetworkMedium *auto1g = IONetworkMedium::medium(IOMediumType(kIOMediumEthernetAuto), 1000ULL * 1000 * 1000);
    bool ok = media && auto1g && IONetworkMedium::addMedium(media, auto1g) && publishMediumDictionary(media);
    medium = ok ? IONetworkMedium::getMediumWithType(getMediumDictionary(), auto1g->getType()) : nullptr;
    OSSafeReleaseNULL(auto1g);
    OSSafeReleaseNULL(media);
    if (!ok || !medium || !setSelectedMedium(medium)) return false;

    setProperty("IOBuiltin", true);
    if (!attachInterface(reinterpret_cast<IONetworkInterface **>(&interface), false)) return false;
    interface->registerService();
    IOLog("NabuEthernet: en0 published (%02x:%02x:%02x:%02x:%02x:%02x)\n",
          address[0], address[1], address[2], address[3], address[4], address[5]);
    return true;
}

void NabuEthernet::stop(IOService *provider) {
    if (interface) {
        detachInterface(interface);
        OSSafeReleaseNULL(interface);
    }
    IOEthernetController::stop(provider);
}

namespace {

void worker(void *, wait_result_t) {
    // Load IONetworkingFamily so its OSMetaClass constructors run before NabuEthernet registers.
    const OSReturn loaded = OSKextLoadKextWithIdentifier("com.apple.iokit.IONetworkingFamily");
    if (loaded != kOSReturnSuccess && loaded != kOSKextReturnStartStopError) {
        nabu_ethernet_state = -1;
        IOLog("NabuEthernet: IONetworkingFamily load failed (0x%x)\n", static_cast<unsigned>(loaded));
        thread_terminate(current_thread());
    }
    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        nabu_ethernet_state = -2;
        IOLog("NabuEthernet: preModLoad failed\n");
        thread_terminate(current_thread());
    }
    nabu_ethernet_static_init();
    if (OSMetaClass::postModLoad(handle)) {
        nabu_ethernet_state = -3;
        IOLog("NabuEthernet: postModLoad failed\n");
        thread_terminate(current_thread());
    }

    NabuEthernet *controller = OSTypeAlloc(NabuEthernet);
    IOService *parent = IOService::getResourceService();
    bool attached = false;
    if (!controller || !controller->init(nullptr) || !parent) nabu_ethernet_state = -4;
    else if (!(attached = controller->attach(parent))) nabu_ethernet_state = -5;
    else if (!controller->start(parent)) nabu_ethernet_state = -6;
    else {
        controller->registerService();
        controller->retain();
        gController = controller;
        nabu_ethernet_state = 1;
    }
    if (nabu_ethernet_state != 1) {
        if (attached) controller->detach(parent);
        IOLog("NabuEthernet: not started (%d)\n", nabu_ethernet_state);
    }
    OSSafeReleaseNULL(controller);
    thread_terminate(current_thread());
}

}  // namespace

extern "C" void nabu_ethernet_probe(void) {
    unsigned enabled = 0;
    if (!PE_parse_boot_argn("ethernet", &enabled, sizeof enabled) || enabled != 1) return;
    thread_t thread = nullptr;
    if (kernel_thread_start(worker, nullptr, &thread) == KERN_SUCCESS) {
        thread_deallocate(thread);
    }
}
