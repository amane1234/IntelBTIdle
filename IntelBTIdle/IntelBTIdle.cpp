//
//  IntelBTIdle.cpp
//  IntelBTIdle
//
//  USB idle suspend for Intel USB Bluetooth controllers, as a standalone Lilu plugin.
//
//  macOS never sets an idle policy on USB Bluetooth (real Macs use UART/PCIe Bluetooth), so with Bluetooth on
//  the controller's USB port never suspends. This plugin routes only IOUSBHostInterface::copyPipe and, once
//  IntelBluetoothFirmware has loaded the firmware, sets an idle policy on the Bluetooth interfaces and on the
//  HCI event (0x81) and ACL data (0x82) IN pipes of interface 0. The controller wakes itself by remote wakeup.
//
//  The idle-policy logic is from IntelBTPatcher, lshbluesky/IntelBluetoothFirmware PR #3 by rodgod-rr.
//  Use together with IntelBluetoothFirmware 2.5.4 or newer from the same repository (its "on" power state only
//  requires kIOPMLowPower, which IOUSBHostFamily needs before it will idle-suspend the device).
//  Do not load together with an IntelBTPatcher that already contains PR #3.
//
//  Boot-arg ibtidle=<ms>: idle timeout, default 2000. ibtidle=0 disables the hook.
//
//  Firmware driver power detach (1.1.0): IntelBluetoothFirmware joins the device's power tree but stays in its "off"
//  power state (0), whose input requirement does not include kIOPMLowPower. Per IOUSBHostFamily.h that alone disables
//  idle suspend for the whole device. Its setPowerState does nothing, so once the firmware is loaded this plugin takes
//  it out of the power tree with PMstop() (once per driver instance, from a thread call). Boot-arg -ibtidlenopm keeps
//  the idle policies but skips this step.
//
//  bluetoothd idle-inhibit filter (1.2.0, experimental): user-space bluetoothd keeps the whole Bluetooth device open
//  through an AppleUSBHostDeviceUserClient, even with Bluetooth off, and the device then never counts as idle. This
//  plugin routes IOUSBHostDevice::idleAssertion (an Apple-private call) and, for the Intel Bluetooth device only,
//  swallows "inhibit" requests made for an AppleUSBHostDeviceUserClient, together with the matching "permit" later,
//  so IOUSBHostFamily's own bookkeeping never sees either. Boot-arg -ibtidlenoassert disables this step.
//
//  Camera (1.4.0, 1.4.1): the internal HD Camera (3277:0003) gets the same idle policy on all of its interfaces whenever
//  UVCAssistant opens any of its pipes (it opens the status pipe at boot, the video pipes only while streaming, and an
//  interface left at policy 0 keeps the device awake), plus a pipe policy on its status interrupt IN (0x83) so
//  a pending read there doesn't keep it awake. The camera has no remote wakeup; status messages sent while it is
//  suspended arrive after it resumes. The isochronous video pipe never gets a policy. -ibtidlenocam turns this off.
//
//  Bluetooth interface opener (1.7.0): see IntelBTIdleBTInterface at the end of this file. It holds the Bluetooth
//  interfaces only while bluetoothd has them closed (Bluetooth off), and hands them over when anyone opens them.
//
//  Idle diagnostics (1.5.0): routes IOUSBHostDevice::updateIdlePolicyGated to count how often the Bluetooth and camera
//  devices recalculate their idle policy and what it returns, and lists which attached clients have each device open
//  (checked with isOpen() from a thread call, at most once a second). No behaviour changes.
//
//  Goodix test driver (1.3.0): see IntelBTIdleGoodix below. On by default, -ibtidlenogoodix turns it off.
//
//  Diagnostics (1.0.1): the plugin publishes its state as the "IntelBTIdle" dictionary on IOResources, so it can
//  be read with `ioreg -rc IOResources -w0 -d1 | grep IntelBTIdle` even when early boot logs are lost.
//
//  SPDX-License-Identifier: GPL-3.0-only
//

#define __ACIDANTHERA_MAC_SDK 2600
#include <Headers/kern_api.hpp>
#include <Headers/kern_util.hpp>

#include <kern/thread_call.h>

#include "IntelBTIdle.hpp"

static IntelBTIdlePlugin *callbackIBTIdle = nullptr;

// Same timeout as Linux btusb autosuspend. Much shorter values were reported to make the controller stop
// requesting remote wakeup after many suspend cycles (PR #3), so do not go far below this.
static uint32_t idleTimeoutMs = 2000;

// Take IntelBluetoothFirmware out of the device's power tree once the firmware is loaded (see header comment).
static bool detachFirmwarePM = true;
static thread_call_t pmStopCall = nullptr;

// Swallow bluetoothd's idle inhibit on the Intel Bluetooth device (see header comment).
static bool filterIdleAssertions = true;
static IOLock *swallowLock = nullptr;
static OSSet *swallowedServices = nullptr;   // services whose inhibit was swallowed and whose permit is still due

// Camera idle policy (see header comment).
static bool cameraIdle = true;

// Idle diagnostics (1.5.0): the Bluetooth and camera device objects last seen (retained), and a thread call that lists
// which clients have them open.
static IOLock *watchLock = nullptr;
static IOUSBHostDevice *watchBT = nullptr;
static IOUSBHostDevice *watchCam = nullptr;
static thread_call_t openersCall = nullptr;
static volatile bool openersScheduled = false;

// Bluetooth interface handover (1.7.0): which IntelBTIdleBTInterface holds which interface.
static IOLock *btIfRegistryLock = nullptr;

#define VENDOR_USB_INTEL            0x8087
#define kUSBWirelessControllerClass 0xE0
#define VENDOR_CAMERA               0x3277
#define PRODUCT_CAMERA              0x0003
#define CAMERA_STATUS_PIPE          0x83

static const char *pathIOUSBHostFamily[] {
    "/System/Library/Extensions/IOUSBHostFamily.kext/Contents/MacOS/IOUSBHostFamily"
};

static KernelPatcher::KextInfo kextIOUSBHostFamily {
    "com.apple.iokit.IOUSBHostFamily",
    pathIOUSBHostFamily,
    arrsize(pathIOUSBHostFamily),
    {true, true},
    {},
    KernelPatcher::KextInfo::Unloaded
};

// ---------------------------------------------------------------------------------------------------------------
// Diagnostics, published on IOResources as one dictionary named "IntelBTIdle".
// ---------------------------------------------------------------------------------------------------------------

static struct {
    bool initCalled {false};
    bool kextSeen {false};
    bool hookRouted {false};
    int routeError {-1};
    uint32_t copyPipeCalls {0};
    uint32_t intelPipeCalls {0};
    uint32_t policyApplied {0};
    uint32_t ep81 {0}, ep82 {0}, ep02 {0}, epOther {0};
    uint32_t interfaceAlreadySet {0}, pipeAlreadySet {0};
    uint32_t interfaceFoundZero {0}, pipeFoundZero {0};
    uint32_t lastInterfacePolicyBefore {0xFFFFFFFF}, lastPipePolicyBefore {0xFFFFFFFF};
    uint32_t fwPMDetached {0};
    uint32_t fwPowerStateBefore {0xFFFFFFFF};
    char fwPMSkipReason[64] {"not tried yet"};
    bool assertHookRouted {false};
    int assertRouteError {-1};
    uint32_t idleAssertCalls {0};
    uint32_t idleAssertSwallowed {0};
    char lastIdleAssertion[112] {"none"};
    char goodixTest[96] {"not matched"};
    uint32_t camInterfacePolicySet {0};
    uint32_t camPipeOpens83 {0};
    uint32_t camPipeOpensOther {0};
    uint32_t camPipePolicySet {0};
    char camLastResult[96] {"none"};
    bool updateHookRouted {false};
    int updateRouteError {-1};
    uint32_t btIdleUpdates {0};
    uint32_t btIdleLastRet {0xFFFFFFFF};
    uint32_t camIdleUpdates {0};
    uint32_t camIdleLastRet {0xFFFFFFFF};
    char btOpeners[160] {"not checked yet"};
    char camOpeners[160] {"not checked yet"};
    bool openHookRouted {false};
    int openRouteError {-1};
    uint32_t btIfOtherOpens {0};
    char btIfState[2][112] {{"not seen"}, {"not seen"}};
    uint32_t btIfProbes {0};
    uint32_t btIfOpened {0};
    uint32_t btIfYielded {0};
    char btIfLast[112] {"not matched"};
    char lastIntelPipe[96] {"none"};
    char lastSkipReason[96] {"none"};
    char lastResult[64] {"none"};
} diag;

static void publishDiag()
{
    IOService *resources = IOService::getResourceService();
    OSDictionary *dict = OSDictionary::withCapacity(60);
    if (!resources || !dict) {
        OSSafeReleaseNULL(dict);
        return;
    }

    auto setNum = [dict](const char *key, unsigned long long value, unsigned bits) {
        OSNumber *num = OSNumber::withNumber(value, bits);
        if (num) { dict->setObject(key, num); num->release(); }
    };
    auto setStr = [dict](const char *key, const char *value) {
        OSString *str = OSString::withCString(value);
        if (str) { dict->setObject(key, str); str->release(); }
    };

    setStr("Version", xStringify(MODULE_VERSION));
    setNum("IdleTimeoutMs", idleTimeoutMs, 32);
    dict->setObject("InitCalled", diag.initCalled ? kOSBooleanTrue : kOSBooleanFalse);
    dict->setObject("IOUSBHostFamilySeen", diag.kextSeen ? kOSBooleanTrue : kOSBooleanFalse);
    dict->setObject("HookRouted", diag.hookRouted ? kOSBooleanTrue : kOSBooleanFalse);
    setNum("RouteError", static_cast<unsigned long long>(static_cast<long long>(diag.routeError)), 32);
    setNum("CopyPipeCalls", diag.copyPipeCalls, 32);
    setNum("IntelPipeCalls", diag.intelPipeCalls, 32);
    setNum("PolicyApplied", diag.policyApplied, 32);
    setNum("PipeOpens81", diag.ep81, 32);
    setNum("PipeOpens82", diag.ep82, 32);
    setNum("PipeOpens02", diag.ep02, 32);
    setNum("PipeOpensOther", diag.epOther, 32);
    setNum("InterfaceAlreadySet", diag.interfaceAlreadySet, 32);
    setNum("PipeAlreadySet", diag.pipeAlreadySet, 32);
    setNum("InterfaceFoundZero", diag.interfaceFoundZero, 32);
    setNum("PipeFoundZero", diag.pipeFoundZero, 32);
    setNum("LastInterfacePolicyBefore", diag.lastInterfacePolicyBefore, 32);
    setNum("LastPipePolicyBefore", diag.lastPipePolicyBefore, 32);
    setNum("FwPMDetached", diag.fwPMDetached, 32);
    setNum("FwPowerStateBefore", diag.fwPowerStateBefore, 32);
    setStr("FwPMSkipReason", diag.fwPMSkipReason);
    dict->setObject("AssertHookRouted", diag.assertHookRouted ? kOSBooleanTrue : kOSBooleanFalse);
    setNum("AssertRouteError", static_cast<unsigned long long>(static_cast<long long>(diag.assertRouteError)), 32);
    setNum("IdleAssertCalls", diag.idleAssertCalls, 32);
    setNum("IdleAssertSwallowed", diag.idleAssertSwallowed, 32);
    setStr("LastIdleAssertion", diag.lastIdleAssertion);
    setStr("GoodixTest", diag.goodixTest);
    setNum("CamInterfacePolicySet", diag.camInterfacePolicySet, 32);
    setNum("CamPipeOpens83", diag.camPipeOpens83, 32);
    setNum("CamPipeOpensOther", diag.camPipeOpensOther, 32);
    setNum("CamPipePolicySet", diag.camPipePolicySet, 32);
    setStr("CamLastResult", diag.camLastResult);
    dict->setObject("UpdateHookRouted", diag.updateHookRouted ? kOSBooleanTrue : kOSBooleanFalse);
    setNum("UpdateRouteError", static_cast<unsigned long long>(static_cast<long long>(diag.updateRouteError)), 32);
    setNum("BTIdleUpdates", diag.btIdleUpdates, 32);
    setNum("BTIdleLastRet", diag.btIdleLastRet, 32);
    setNum("CamIdleUpdates", diag.camIdleUpdates, 32);
    setNum("CamIdleLastRet", diag.camIdleLastRet, 32);
    setStr("BTDeviceOpeners", diag.btOpeners);
    setStr("CamDeviceOpeners", diag.camOpeners);
    dict->setObject("OpenHookRouted", diag.openHookRouted ? kOSBooleanTrue : kOSBooleanFalse);
    setNum("OpenRouteError", static_cast<unsigned long long>(static_cast<long long>(diag.openRouteError)), 32);
    setNum("BTInterfaceOtherOpens", diag.btIfOtherOpens, 32);
    setStr("BTInterface0", diag.btIfState[0]);
    setStr("BTInterface1", diag.btIfState[1]);
    setNum("BTInterfaceProbes", diag.btIfProbes, 32);
    setNum("BTInterfacesOpened", diag.btIfOpened, 32);
    setNum("BTInterfaceYielded", diag.btIfYielded, 32);
    setStr("BTInterfaceLast", diag.btIfLast);
    setStr("LastIntelPipe", diag.lastIntelPipe);
    setStr("LastSkipReason", diag.lastSkipReason);
    setStr("LastResult", diag.lastResult);

    resources->setProperty("IntelBTIdle", dict);
    dict->release();
}

static void skip(const char *reason)
{
    snprintf(diag.lastSkipReason, sizeof(diag.lastSkipReason), "%s", reason);
    publishDiag();
}

// ---------------------------------------------------------------------------------------------------------------
// IntelBluetoothFirmware power-tree detach
// ---------------------------------------------------------------------------------------------------------------

static void pmStopWorker(thread_call_param_t, thread_call_param_t param)
{
    IOService *firmwareDriver = static_cast<IOService *>(param);
    if (firmwareDriver) {
        diag.fwPowerStateBefore = firmwareDriver->getPowerState();
        // Runs on its own thread: PMstop() waits for the PM work loop, which must not happen inside the USB hook.
        // A later PMstop() from the driver's own stop() is ignored by IOService, so this is safe to do once.
        firmwareDriver->PMstop();
        diag.fwPMDetached++;
        snprintf(diag.fwPMSkipReason, sizeof(diag.fwPMSkipReason), "none (detached)");
        SYSLOG(DRV_NAME, "detached IntelBluetoothFirmware from the power tree (it was in state %u)",
               diag.fwPowerStateBefore);
        firmwareDriver->release();
    }
    publishDiag();
}

static void detachFirmwareDriverPM(IOUSBHostDevice *device)
{
    if (!detachFirmwarePM)
        return;
    // Once per device object. After sleep or a reset the controller re-enumerates as a new device object with a new
    // IntelBluetoothFirmware instance, which then gets handled again.
    if (device->getProperty("IntelBTIdleFwPMDetached"))
        return;
    if (!pmStopCall) {
        snprintf(diag.fwPMSkipReason, sizeof(diag.fwPMSkipReason), "no thread call");
        return;
    }

    IOService *firmwareDriver = nullptr;
    OSIterator *children = device->getChildIterator(gIOServicePlane);
    if (children) {
        OSObject *child;
        while ((child = children->getNextObject()) != nullptr) {
            if (child->metaCast("IntelBluetoothFirmware")) {
                firmwareDriver = OSDynamicCast(IOService, child);
                break;
            }
        }
    }
    if (!firmwareDriver) {
        OSSafeReleaseNULL(children);
        snprintf(diag.fwPMSkipReason, sizeof(diag.fwPMSkipReason), "IntelBluetoothFirmware not found");
        return;
    }
    firmwareDriver->retain();
    OSSafeReleaseNULL(children);

    device->setProperty("IntelBTIdleFwPMDetached", kOSBooleanTrue);
    if (thread_call_enter1(pmStopCall, firmwareDriver)) {
        // A previous request is still pending, so this one was not queued. Try again on a later pipe open.
        device->removeProperty("IntelBTIdleFwPMDetached");
        firmwareDriver->release();
        snprintf(diag.fwPMSkipReason, sizeof(diag.fwPMSkipReason), "busy, will retry");
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Idle diagnostics: device openers
// ---------------------------------------------------------------------------------------------------------------

enum WatchKind { WatchNone, WatchBluetooth, WatchCamera };

static WatchKind watchKind(IOUSBHostDevice *device)
{
    const StandardUSB::DeviceDescriptor *descriptor = device ? device->getDeviceDescriptor() : nullptr;
    if (!descriptor)
        return WatchNone;
    if (descriptor->idVendor == VENDOR_USB_INTEL && descriptor->bDeviceClass == kUSBWirelessControllerClass)
        return WatchBluetooth;
    if (descriptor->idVendor == VENDOR_CAMERA && descriptor->idProduct == PRODUCT_CAMERA)
        return WatchCamera;
    return WatchNone;
}

static void listOpeners(IOUSBHostDevice *device, char *out, size_t outSize)
{
    size_t used = 0;
    out[0] = '\0';
    OSIterator *children = device->getChildIterator(gIOServicePlane);
    if (children) {
        OSObject *child;
        while ((child = children->getNextObject()) != nullptr) {
            IOService *client = OSDynamicCast(IOService, child);
            if (!client || !device->isOpen(client))
                continue;
            const char *cls = client->getMetaClass() ? client->getMetaClass()->getClassName() : "?";
            const char *name = client->getName();
            int n = snprintf(out + used, outSize - used, "%s%s (%s)", used ? ", " : "", name ? name : "?", cls);
            if (n < 0 || static_cast<size_t>(n) >= outSize - used)
                break;
            used += static_cast<size_t>(n);
        }
        children->release();
    }
    if (used == 0)
        snprintf(out, outSize, "none");
}

static void openersWorker(thread_call_param_t, thread_call_param_t)
{
    openersScheduled = false;
    IOUSBHostDevice *bt = nullptr, *cam = nullptr;
    IOLockLock(watchLock);
    if (watchBT) { bt = watchBT; bt->retain(); }
    if (watchCam) { cam = watchCam; cam->retain(); }
    IOLockUnlock(watchLock);

    if (bt) { listOpeners(bt, diag.btOpeners, sizeof(diag.btOpeners)); bt->release(); }
    if (cam) { listOpeners(cam, diag.camOpeners, sizeof(diag.camOpeners)); cam->release(); }
    publishDiag();
}

// Remember the device (Bluetooth or camera) and schedule an openers check, at most once a second.
static void watchDevice(IOUSBHostDevice *device)
{
    if (!watchLock || !openersCall)
        return;
    WatchKind kind = watchKind(device);
    if (kind == WatchNone)
        return;
    IOLockLock(watchLock);
    IOUSBHostDevice **slot = kind == WatchBluetooth ? &watchBT : &watchCam;
    if (*slot != device) {
        if (*slot)
            (*slot)->release();
        device->retain();
        *slot = device;
    }
    IOLockUnlock(watchLock);
    if (!openersScheduled) {
        openersScheduled = true;
        uint64_t deadline;
        clock_interval_to_deadline(1, kSecondScale, &deadline);
        thread_call_enter_delayed(openersCall, deadline);
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Camera
// ---------------------------------------------------------------------------------------------------------------

static void cameraInterfacePolicy(IOUSBHostInterface *interface, const char *where)
{
    uint32_t before = interface->IOUSBHostInterface::getIdlePolicy();
    if (before == idleTimeoutMs)
        return;
    IOReturn ret = interface->IOUSBHostInterface::setIdlePolicy(idleTimeoutMs);
    const StandardUSB::InterfaceDescriptor *descriptor = interface->getInterfaceDescriptor();
    snprintf(diag.camLastResult, sizeof(diag.camLastResult), "%s: if %u policy %u -> %u ms: 0x%x", where,
             descriptor ? descriptor->bInterfaceNumber : 0xFF, before, idleTimeoutMs, ret);
    if (ret == kIOReturnSuccess) {
        diag.camInterfacePolicySet++;
        interface->setProperty("IdlePolicyMs", idleTimeoutMs, 32);
    }
}

static void cameraPipeOpened(IOUSBHostInterface *interface, void *pipe, uint8_t address)
{
    if (address == CAMERA_STATUS_PIPE)
        diag.camPipeOpens83++;
    else
        diag.camPipeOpensOther++;

    // Set the policy on every interface of the camera, not only the one whose pipe was opened. The video streaming
    // interface only opens pipes while video runs, so otherwise it keeps policy 0 (never idle) until the camera has
    // been used once.
    IOUSBHostDevice *device = OSDynamicCast(IOUSBHostDevice, interface->getProvider());
    OSIterator *children = device ? device->getChildIterator(gIOServicePlane) : nullptr;
    if (children) {
        OSObject *child;
        while ((child = children->getNextObject()) != nullptr) {
            IOUSBHostInterface *sibling = OSDynamicCast(IOUSBHostInterface, child);
            if (sibling)
                cameraInterfacePolicy(sibling, sibling == interface ? "pipe open" : "sibling");
        }
        children->release();
    } else {
        cameraInterfacePolicy(interface, "pipe open");
    }

    // Only the status interrupt IN pipe gets a pipe policy. The video pipe is isochronous, and IOUSBHostFamily
    // never idles isochronous pipes anyway.
    if (address != CAMERA_STATUS_PIPE)
        return;
    IOUSBHostPipe *hostPipe = static_cast<IOUSBHostPipe *>(pipe);
    uint32_t before = hostPipe->IOUSBHostPipe::getIdlePolicy();
    if (before == idleTimeoutMs)
        return;
    IOReturn ret = hostPipe->IOUSBHostPipe::setIdlePolicy(idleTimeoutMs);
    snprintf(diag.camLastResult, sizeof(diag.camLastResult), "pipe 0x83 policy %u -> %u ms: 0x%x", before,
             idleTimeoutMs, ret);
    if (ret == kIOReturnSuccess)
        diag.camPipePolicySet++;
}

// ---------------------------------------------------------------------------------------------------------------

void IntelBTIdlePlugin::init()
{
    callbackIBTIdle = this;
    diag.initCalled = true;
    PE_parse_boot_argn("ibtidle", &idleTimeoutMs, sizeof(idleTimeoutMs));
    if (checkKernelArgument("-ibtidlenopm")) {
        detachFirmwarePM = false;
        snprintf(diag.fwPMSkipReason, sizeof(diag.fwPMSkipReason), "disabled by -ibtidlenopm");
    } else {
        pmStopCall = thread_call_allocate(pmStopWorker, nullptr);
    }
    if (checkKernelArgument("-ibtidlenoassert")) {
        filterIdleAssertions = false;
        snprintf(diag.lastIdleAssertion, sizeof(diag.lastIdleAssertion), "filter disabled by -ibtidlenoassert");
    } else {
        swallowLock = IOLockAlloc();
        swallowedServices = OSSet::withCapacity(4);
        if (!swallowLock || !swallowedServices) {
            filterIdleAssertions = false;
            snprintf(diag.lastIdleAssertion, sizeof(diag.lastIdleAssertion), "filter off: allocation failed");
        }
    }
    SYSLOG(DRV_NAME, "%s starting, idle timeout %u ms", xStringify(MODULE_VERSION), idleTimeoutMs);
    if (idleTimeoutMs == 0) {
        skip("disabled by ibtidle=0");
        return;
    }
    watchLock = IOLockAlloc();
    openersCall = thread_call_allocate(openersWorker, nullptr);
    btIfRegistryLock = IOLockAlloc();

    if (checkKernelArgument("-ibtidlenocam")) {
        cameraIdle = false;
        snprintf(diag.camLastResult, sizeof(diag.camLastResult), "disabled by -ibtidlenocam");
    }
    publishDiag();
    lilu.onKextLoadForce(&kextIOUSBHostFamily, 1,
    [](void *user, KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
        static_cast<IntelBTIdlePlugin *>(user)->processKext(patcher, index, address, size);
    }, this);
}

void IntelBTIdlePlugin::processKext(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size)
{
    if (kextIOUSBHostFamily.loadIndex != index)
        return;

    diag.kextSeen = true;
    KernelPatcher::RouteRequest request {
        "__ZN18IOUSBHostInterface8copyPipeEh",
        newCopyPipe,
        orgCopyPipe
    };
    patcher.routeMultiple(index, &request, 1, address, size);
    diag.routeError = static_cast<int>(patcher.getError());
    if (patcher.getError() == KernelPatcher::Error::NoError) {
        diag.hookRouted = true;
        SYSLOG(DRV_NAME, "routed %s (idle policy %u ms)", request.symbol, idleTimeoutMs);
    } else {
        SYSLOG(DRV_NAME, "failed to resolve %s, error = %d", request.symbol, patcher.getError());
        patcher.clearError();
    }

    // Routed separately, so a missing symbol here never affects the copyPipe hook above.
    if (filterIdleAssertions) {
        KernelPatcher::RouteRequest assertRequest {
            "__ZN15IOUSBHostDevice13idleAssertionEP9IOServiceNS_14tIdleAssertionE",
            newIdleAssertion,
            orgIdleAssertion
        };
        patcher.routeMultiple(index, &assertRequest, 1, address, size);
        diag.assertRouteError = static_cast<int>(patcher.getError());
        if (patcher.getError() == KernelPatcher::Error::NoError) {
            diag.assertHookRouted = true;
            SYSLOG(DRV_NAME, "routed %s", assertRequest.symbol);
        } else {
            SYSLOG(DRV_NAME, "failed to resolve %s, error = %d", assertRequest.symbol, patcher.getError());
            patcher.clearError();
        }
    }
    // Diagnostics only. Routed separately, so a missing symbol never affects the hooks above.
    KernelPatcher::RouteRequest updateRequest {
        "__ZN15IOUSBHostDevice21updateIdlePolicyGatedEv",
        newUpdateIdlePolicyGated,
        orgUpdateIdlePolicyGated
    };
    patcher.routeMultiple(index, &updateRequest, 1, address, size);
    diag.updateRouteError = static_cast<int>(patcher.getError());
    if (patcher.getError() == KernelPatcher::Error::NoError) {
        diag.updateHookRouted = true;
    } else {
        SYSLOG(DRV_NAME, "failed to resolve %s, error = %d", updateRequest.symbol, patcher.getError());
        patcher.clearError();
    }
    // Bluetooth interface handover (1.7.0). The interface opener only runs when this route is in place.
    KernelPatcher::RouteRequest openRequest {
        "__ZN18IOUSBHostInterface4openEP9IOServicejPv",
        newInterfaceOpen,
        orgInterfaceOpen
    };
    patcher.routeMultiple(index, &openRequest, 1, address, size);
    diag.openRouteError = static_cast<int>(patcher.getError());
    if (patcher.getError() == KernelPatcher::Error::NoError) {
        diag.openHookRouted = true;
    } else {
        SYSLOG(DRV_NAME, "failed to resolve %s, error = %d", openRequest.symbol, patcher.getError());
        patcher.clearError();
    }
    publishDiag();
}

IOReturn IntelBTIdlePlugin::newUpdateIdlePolicyGated(void *that)
{
    IOReturn ret = FunctionCast(newUpdateIdlePolicyGated, callbackIBTIdle->orgUpdateIdlePolicyGated)(that);
    IOUSBHostDevice *device = OSDynamicCast(IOUSBHostDevice, static_cast<OSObject *>(that));
    switch (watchKind(device)) {
        case WatchBluetooth:
            diag.btIdleUpdates++;
            diag.btIdleLastRet = ret;
            watchDevice(device);
            break;
        case WatchCamera:
            diag.camIdleUpdates++;
            diag.camIdleLastRet = ret;
            watchDevice(device);
            break;
        default:
            break;
    }
    return ret;
}

IOReturn IntelBTIdlePlugin::newIdleAssertion(void *that, IOService *forService, int assertion)
{
    auto org = [&]() {
        return FunctionCast(newIdleAssertion, callbackIBTIdle->orgIdleAssertion)(that, forService, assertion);
    };

    IOUSBHostDevice *device = OSDynamicCast(IOUSBHostDevice, static_cast<OSObject *>(that));
    if (!device || !forService)
        return org();
    const StandardUSB::DeviceDescriptor *descriptor = device->getDeviceDescriptor();
    if (!descriptor || descriptor->idVendor != VENDOR_USB_INTEL || descriptor->bDeviceClass != kUSBWirelessControllerClass)
        return org();

    diag.idleAssertCalls++;
    const char *clientClass = forService->getMetaClass() ? forService->getMetaClass()->getClassName() : "?";
    bool isUserClient = forService->metaCast("AppleUSBHostDeviceUserClient") != nullptr;
    bool inhibit = assertion == IOUSBHostDevice::kIdleAssertionInhibit;

    // Only bluetoothd's device user client is filtered. Everything else, including IntelBluetoothFirmware's own
    // open/close during the firmware download, goes through untouched.
    bool swallow = false;
    if (filterIdleAssertions && isUserClient) {
        IOLockLock(swallowLock);
        bool pending = swallowedServices->containsObject(forService);
        if (inhibit) {
            if (!pending)
                swallowedServices->setObject(forService);   // retains forService until its permit arrives
            swallow = true;
        } else if (pending) {
            swallowedServices->removeObject(forService);    // the matching permit for an inhibit we swallowed
            swallow = true;
        }
        IOLockUnlock(swallowLock);
    }

    snprintf(diag.lastIdleAssertion, sizeof(diag.lastIdleAssertion), "%s: %s -> %s", clientClass,
             inhibit ? "inhibit" : "permit", swallow ? "swallowed" : "passed");
    if (swallow) {
        diag.idleAssertSwallowed++;
        publishDiag();
        return kIOReturnSuccess;
    }
    publishDiag();
    return org();
}

void *IntelBTIdlePlugin::newCopyPipe(void *that, uint8_t address)
{
    void *pipe = FunctionCast(newCopyPipe, callbackIBTIdle->orgCopyPipe)(that, address);
    diag.copyPipeCalls++;
    if (pipe)
        enableIdlePolicy(static_cast<IOService *>(that), pipe, address);
    // Pipes are only opened when a driver starts or reconfigures, so publishing on every call is cheap. It also
    // shows whether the hook runs at all (CopyPipeCalls > 0) even if no Intel device ever opens a pipe.
    publishDiag();
    return pipe;
}

void IntelBTIdlePlugin::enableIdlePolicy(IOService *service, void *pipe, uint8_t address)
{
    IOUSBHostInterface *interface = OSDynamicCast(IOUSBHostInterface, service);
    IOUSBHostDevice *device = interface ? OSDynamicCast(IOUSBHostDevice, interface->getProvider()) : nullptr;
    if (!device)
        return;

    const StandardUSB::DeviceDescriptor *deviceDescriptor = device->getDeviceDescriptor();
    if (!deviceDescriptor)
        return;
    watchDevice(device);
    if (cameraIdle && deviceDescriptor->idVendor == VENDOR_CAMERA && deviceDescriptor->idProduct == PRODUCT_CAMERA) {
        cameraPipeOpened(interface, pipe, address);
        return;
    }
    if (deviceDescriptor->idVendor != VENDOR_USB_INTEL)
        return;

    // From here on, every pipe opened on an Intel USB device is counted and described.
    diag.intelPipeCalls++;
    const StandardUSB::InterfaceDescriptor *interfaceDescriptor = interface->getInterfaceDescriptor();
    unsigned interfaceNumber = interfaceDescriptor ? interfaceDescriptor->bInterfaceNumber : 0xFF;
    OSBoolean *loaded = OSDynamicCast(OSBoolean, device->getProperty("FirmwareLoaded"));
    snprintf(diag.lastIntelPipe, sizeof(diag.lastIntelPipe), "pid 0x%04x if %u ep 0x%02x class 0x%02x fw %s",
             deviceDescriptor->idProduct, interfaceNumber, address, deviceDescriptor->bDeviceClass,
             loaded ? (loaded->isTrue() ? "loaded" : "false") : "not set");

    if (deviceDescriptor->bDeviceClass != kUSBWirelessControllerClass) {
        skip("not device class 0xE0");
        return;
    }

    // IntelBluetoothFirmware also takes pipes while it downloads the firmware, and sets FirmwareLoaded on the
    // device when it is done. Only the Bluetooth stack's pipes (opened after that) get the policy.
    if (!loaded || !loaded->isTrue()) {
        skip("FirmwareLoaded not set yet");
        return;
    }

    detachFirmwareDriverPM(device);

    // Count pipe opens per endpoint on the Bluetooth device, to see which pipe is opened so often.
    if (address == 0x81) diag.ep81++;
    else if (address == 0x82) diag.ep82++;
    else if (address == 0x02) diag.ep02++;
    else diag.epOther++;

    // The interface policy lets the device suspend when no IO is pending. The HCI event (0x81) and ACL data (0x82)
    // IN pipes of interface 0 always have a read pending, so they need their own policy too, or the device never
    // idles. The device resumes by itself (remote wakeup) when the controller has data.
    // The Bluetooth stack opens pipes very often on Tahoe, so only set a policy when it is not already in place:
    // re-setting it on every open could restart the idle timer.
    uint32_t interfaceBefore = interface->IOUSBHostInterface::getIdlePolicy();
    diag.lastInterfacePolicyBefore = interfaceBefore;
    if (interfaceBefore == 0)
        diag.interfaceFoundZero++;
    bool setInterface = interfaceBefore != idleTimeoutMs;
    IOReturn interfaceRet = kIOReturnSuccess;
    if (setInterface)
        interfaceRet = interface->IOUSBHostInterface::setIdlePolicy(idleTimeoutMs);
    else
        diag.interfaceAlreadySet++;

    bool pipePolicy = (address == 0x81 || address == 0x82) && interfaceNumber == 0;
    bool setPipe = false;
    IOReturn pipeRet = kIOReturnSuccess;
    if (pipePolicy) {
        IOUSBHostPipe *hostPipe = static_cast<IOUSBHostPipe *>(pipe);
        uint32_t pipeBefore = hostPipe->IOUSBHostPipe::getIdlePolicy();
        diag.lastPipePolicyBefore = pipeBefore;
        if (pipeBefore == 0)
            diag.pipeFoundZero++;
        setPipe = pipeBefore != idleTimeoutMs;
        if (setPipe)
            pipeRet = hostPipe->IOUSBHostPipe::setIdlePolicy(idleTimeoutMs);
        else
            diag.pipeAlreadySet++;
    }

    if (!setInterface && !setPipe) {
        skip("none (policy already in place)");
        return;
    }

    snprintf(diag.lastResult, sizeof(diag.lastResult), "if %u: %s 0x%x, pipe 0x%02x: %s 0x%x", interfaceNumber,
             setInterface ? "set" : "kept", interfaceRet, address, setPipe ? "set" : (pipePolicy ? "kept" : "n/a"), pipeRet);
    DBGLOG(DRV_NAME, "idle policy %u ms: %s", idleTimeoutMs, diag.lastResult);

    if (interfaceRet == kIOReturnSuccess && pipeRet == kIOReturnSuccess) {
        diag.policyApplied++;
        if (setInterface)
            interface->setProperty("IdlePolicyMs", idleTimeoutMs, 32);
        skip("none (policy applied)");
    } else {
        skip("setIdlePolicy returned an error, see LastResult");
    }
}

// ---------------------------------------------------------------------------------------------------------------
// Goodix test driver
// ---------------------------------------------------------------------------------------------------------------

OSDefineMetaClassAndStructors(IntelBTIdleGoodix, IOService)

IOService *IntelBTIdleGoodix::probe(IOService *provider, SInt32 *score)
{
    if (checkKernelArgument("-ibtidlenogoodix") || checkKernelArgument("-ibtidleoff") || idleTimeoutMs == 0) {
        snprintf(diag.goodixTest, sizeof(diag.goodixTest), "disabled by boot-arg");
        publishDiag();
        return nullptr;
    }
    return IOService::probe(provider, score);
}

bool IntelBTIdleGoodix::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;

    interface = OSDynamicCast(IOUSBHostInterface, provider);
    if (!interface) {
        snprintf(diag.goodixTest, sizeof(diag.goodixTest), "provider is not an interface");
        publishDiag();
        return false;
    }

    // IOUSBHostFamily ignores interfaces that no driver has opened when it works out the device's idle policy,
    // so the interface has to be opened for the policy to count.
    if (!interface->open(this)) {
        snprintf(diag.goodixTest, sizeof(diag.goodixTest), "could not open interface 0");
        interface = nullptr;
        publishDiag();
        return false;
    }

    IOReturn ret = interface->setIdlePolicy(idleTimeoutMs);
    snprintf(diag.goodixTest, sizeof(diag.goodixTest), "interface 0 opened, idle policy %u ms: 0x%x", idleTimeoutMs, ret);
    if (ret == kIOReturnSuccess)
        interface->setProperty("IdlePolicyMs", idleTimeoutMs, 32);
    SYSLOG(DRV_NAME, "goodix test: %s", diag.goodixTest);
    publishDiag();
    return true;
}

bool IntelBTIdleGoodix::willTerminate(IOService *provider, IOOptionBits options)
{
    if (interface && interface->isOpen(this))
        interface->close(this);
    return IOService::willTerminate(provider, options);
}

void IntelBTIdleGoodix::stop(IOService *provider)
{
    if (interface && interface->isOpen(this))
        interface->close(this);
    interface = nullptr;
    IOService::stop(provider);
}

// ---------------------------------------------------------------------------------------------------------------
// Bluetooth interface opener with handover (1.7.0)
// ---------------------------------------------------------------------------------------------------------------
//
// bluetoothd opens both Bluetooth interfaces itself (AppleUSBHostInterfaceUserClient) while Bluetooth is on, and closes
// them when Bluetooth is turned off. With nobody holding the interfaces, IOUSBHostFamily ignores their idle policy and
// the device never suspends. This driver opens an interface only while nobody else has it, so the idle policy counts
// with Bluetooth off. IOUSBHostInterface::open is routed: when any other client opens an interface this driver holds,
// the driver closes it first, so the other client's open succeeds. 1.6.x lacked this and broke bluetoothd.

static struct { IOUSBHostInterface *iface; IntelBTIdleBTInterface *drv; } btIfRegistry[8] {};

static void btIfRegister(IOUSBHostInterface *iface, IntelBTIdleBTInterface *drv)
{
    IOLockLock(btIfRegistryLock);
    for (auto &entry : btIfRegistry) {
        if (!entry.iface) {
            entry.iface = iface;
            entry.drv = drv;
            break;
        }
    }
    IOLockUnlock(btIfRegistryLock);
}

static void btIfUnregister(IntelBTIdleBTInterface *drv)
{
    if (!btIfRegistryLock)
        return;
    IOLockLock(btIfRegistryLock);
    for (auto &entry : btIfRegistry) {
        if (entry.drv == drv) {
            entry.iface = nullptr;
            entry.drv = nullptr;
        }
    }
    IOLockUnlock(btIfRegistryLock);
}

bool IntelBTIdlePlugin::newInterfaceOpen(void *that, IOService *forClient, IOOptionBits options, void *arg)
{
    IntelBTIdleBTInterface::handOver(static_cast<IOUSBHostInterface *>(that), forClient);
    return FunctionCast(newInterfaceOpen, callbackIBTIdle->orgInterfaceOpen)(that, forClient, options, arg);
}

void IntelBTIdleBTInterface::handOver(IOUSBHostInterface *iface, IOService *client)
{
    if (!btIfRegistryLock)
        return;
    IntelBTIdleBTInterface *drv = nullptr;
    IOLockLock(btIfRegistryLock);
    for (auto &entry : btIfRegistry) {
        if (entry.iface == iface) {
            drv = entry.drv;
            break;
        }
    }
    if (drv == client)
        drv = nullptr;
    if (drv)
        drv->retain();
    IOLockUnlock(btIfRegistryLock);
    if (drv) {
        drv->yieldTo(client);
        drv->release();
    }
}

OSDefineMetaClassAndStructors(IntelBTIdleBTInterface, IOService)

static void btIfLog(IOUSBHostInterface *interface, const char *what, IOReturn ret = kIOReturnSuccess)
{
    const StandardUSB::InterfaceDescriptor *descriptor = interface ? interface->getInterfaceDescriptor() : nullptr;
    snprintf(diag.btIfLast, sizeof(diag.btIfLast), "if %u: %s (0x%x)", descriptor ? descriptor->bInterfaceNumber : 0xFF,
             what, ret);
    publishDiag();
}

// The client that has the interface open, other than this driver, as "name (class)".
static void interfaceOwner(IOUSBHostInterface *interface, char *out, size_t outSize)
{
    snprintf(out, outSize, "someone");
    OSIterator *children = interface->getChildIterator(gIOServicePlane);
    if (!children)
        return;
    OSObject *child;
    while ((child = children->getNextObject()) != nullptr) {
        IOService *client = OSDynamicCast(IOService, child);
        if (!client || !interface->isOpen(client))
            continue;
        const char *cls = client->getMetaClass() ? client->getMetaClass()->getClassName() : "?";
        const char *name = client->getName();
        snprintf(out, outSize, "%s (%s)", name ? name : "?", cls);
        break;
    }
    children->release();
}

IOService *IntelBTIdleBTInterface::probe(IOService *provider, SInt32 *score)
{
    // The personality matches every Bluetooth interface (class 0xE0, subclass 1, protocol 1), because IOUSBHostFamily
    // does not accept idVendor + bInterfaceClass as a matching combination. Only Intel controllers are kept here.
    diag.btIfProbes++;
    IOUSBHostInterface *candidate = OSDynamicCast(IOUSBHostInterface, provider);
    IOUSBHostDevice *device = candidate ? OSDynamicCast(IOUSBHostDevice, candidate->getProvider()) : nullptr;
    const StandardUSB::DeviceDescriptor *deviceDescriptor = device ? device->getDeviceDescriptor() : nullptr;
    const StandardUSB::InterfaceDescriptor *descriptor = candidate ? candidate->getInterfaceDescriptor() : nullptr;
    unsigned number = descriptor ? descriptor->bInterfaceNumber : 0xFF;

    if (checkKernelArgument("-ibtidlenobtopen") || checkKernelArgument("-ibtidleoff") || idleTimeoutMs == 0) {
        snprintf(diag.btIfLast, sizeof(diag.btIfLast), "if %u: disabled by boot-arg", number);
        publishDiag();
        return nullptr;
    }
    // Without the open handover, holding the interface would lock bluetoothd out (the 1.6.x failure).
    if (!diag.openHookRouted || !btIfRegistryLock) {
        snprintf(diag.btIfLast, sizeof(diag.btIfLast), "if %u: declined, open handover not available", number);
        publishDiag();
        return nullptr;
    }
    if (!deviceDescriptor) {
        snprintf(diag.btIfLast, sizeof(diag.btIfLast), "if %u: declined, no device descriptor", number);
        publishDiag();
        return nullptr;
    }
    uint16_t vendor = deviceDescriptor->idVendor;
    uint16_t product = deviceDescriptor->idProduct;
    if (vendor != VENDOR_USB_INTEL) {
        snprintf(diag.btIfLast, sizeof(diag.btIfLast), "if %u: declined, not Intel (%04x:%04x)", number, vendor, product);
        publishDiag();
        return nullptr;
    }
    snprintf(diag.btIfLast, sizeof(diag.btIfLast), "if %u: probed (%04x:%04x)", number, vendor, product);
    publishDiag();
    return IOService::probe(provider, score);
}

bool IntelBTIdleBTInterface::start(IOService *provider)
{
    if (!IOService::start(provider))
        return false;
    interface = OSDynamicCast(IOUSBHostInterface, provider);
    lock = IOLockAlloc();
    opLock = IOLockAlloc();
    retryCall = thread_call_allocate(tryOpenThunk, this);
    if (!interface || !lock || !opLock || !retryCall) {
        if (retryCall) { thread_call_free(retryCall); retryCall = nullptr; }
        if (lock) { IOLockFree(lock); lock = nullptr; }
        if (opLock) { IOLockFree(opLock); opLock = nullptr; }
        interface = nullptr;
        return false;
    }
    const StandardUSB::InterfaceDescriptor *descriptor = interface->getInterfaceDescriptor();
    number = descriptor ? descriptor->bInterfaceNumber : 0xFF;
    btIfRegister(interface, this);
    btIfLog(interface, "matched, waiting for firmware");
    // Never open from start(): IntelBluetoothFirmware opens interface 0 itself while it uploads the firmware.
    schedule(1);
    return true;
}

void IntelBTIdleBTInterface::schedule(uint32_t seconds)
{
    IOLockLock(lock);
    bool skip = terminating;
    IOLockUnlock(lock);
    if (skip)
        return;
    uint64_t deadline;
    clock_interval_to_deadline(seconds, kSecondScale, &deadline);
    thread_call_enter_delayed(retryCall, deadline);
}

void IntelBTIdleBTInterface::tryOpenThunk(thread_call_param_t self, thread_call_param_t)
{
    static_cast<IntelBTIdleBTInterface *>(self)->tryOpen();
}

void IntelBTIdleBTInterface::publishState(const char *state)
{
    if (number > 1 || !opLock)
        return;
    IOLockLock(opLock);
    uint32_t policy = interface ? interface->getIdlePolicy() : 0;
    IOLockUnlock(opLock);
    snprintf(diag.btIfState[number], sizeof(diag.btIfState[number]), "%s, policy %u ms", state, policy);
    publishDiag();
}

void IntelBTIdleBTInterface::tryOpen()
{
    IOLockLock(lock);
    bool skip = terminating;
    IOLockUnlock(lock);
    if (skip)
        return;

    IOLockLock(opLock);
    if (!interface) {
        IOLockUnlock(opLock);
        return;
    }

    IOUSBHostDevice *device = OSDynamicCast(IOUSBHostDevice, interface->getProvider());
    OSBoolean *loaded = device ? OSDynamicCast(OSBoolean, device->getProperty("FirmwareLoaded")) : nullptr;
    if (!loaded || !loaded->isTrue()) {
        IOLockUnlock(opLock);
        // Keep waiting for the firmware for about two minutes, then slow down.
        tries++;
        schedule(tries < 120 ? 1 : 10);
        return;
    }

    if (interface->isOpen(this)) {
        IOLockUnlock(opLock);
        publishState("held by IntelBTIdle");
        schedule(kPollSeconds);
        return;
    }

    if (interface->isOpen()) {
        // bluetoothd (Bluetooth on) or another client has it. Leave it alone.
        freePolls = 0;
        char owner[64];
        interfaceOwner(interface, owner, sizeof(owner));
        IOLockUnlock(opLock);
        char state[96];
        snprintf(state, sizeof(state), "open by %s", owner);
        publishState(state);
        schedule(kPollSeconds);
        return;
    }

    // Nobody has it. Wait for two polls in a row, so a client that is in the middle of reopening it gets there first.
    if (++freePolls < 2) {
        IOLockUnlock(opLock);
        publishState("free");
        schedule(kPollSeconds);
        return;
    }

    if (!interface->open(this)) {
        IOLockUnlock(opLock);
        btIfLog(interface, "open failed, will retry");
        schedule(kPollSeconds);
        return;
    }
    IOReturn ret = interface->setIdlePolicy(idleTimeoutMs);
    if (ret == kIOReturnSuccess)
        interface->setProperty("IdlePolicyMs", idleTimeoutMs, 32);
    diag.btIfOpened++;
    IOLockUnlock(opLock);
    btIfLog(interface, "opened while free, idle policy set", ret);
    publishState("held by IntelBTIdle");
    schedule(kPollSeconds);
}

void IntelBTIdleBTInterface::yieldTo(IOService *client)
{
    diag.btIfOtherOpens++;
    IOLockLock(opLock);
    bool held = interface && interface->isOpen(this);
    if (held)
        interface->close(this);
    freePolls = 0;
    IOLockUnlock(opLock);
    if (held) {
        diag.btIfYielded++;
        char what[96];
        const char *cls = client && client->getMetaClass() ? client->getMetaClass()->getClassName() : "?";
        snprintf(what, sizeof(what), "handed over to %s", cls);
        btIfLog(interface, what);
        publishState("handed over");
    }
}

void IntelBTIdleBTInterface::closeInterface()
{
    if (!opLock)
        return;
    IOLockLock(opLock);
    if (interface && interface->isOpen(this))
        interface->close(this);
    IOLockUnlock(opLock);
}

IOReturn IntelBTIdleBTInterface::message(UInt32 type, IOService *provider, void *argument)
{
    if (type == kIOMessageServiceIsRequestingClose && provider == interface) {
        // Someone asked for the interface with kIOServiceSeize: give it up straight away.
        closeInterface();
        IOLockLock(opLock);
        freePolls = 0;
        IOLockUnlock(opLock);
        diag.btIfYielded++;
        btIfLog(interface, "yielded on close request");
        return kIOReturnSuccess;
    }
    return IOService::message(type, provider, argument);
}

bool IntelBTIdleBTInterface::willTerminate(IOService *provider, IOOptionBits options)
{
    IOLockLock(lock);
    terminating = true;
    IOLockUnlock(lock);
    btIfUnregister(this);
    if (retryCall)
        thread_call_cancel_wait(retryCall);
    closeInterface();
    return IOService::willTerminate(provider, options);
}

void IntelBTIdleBTInterface::stop(IOService *provider)
{
    if (lock) {
        IOLockLock(lock);
        terminating = true;
        IOLockUnlock(lock);
    }
    btIfUnregister(this);
    if (retryCall) {
        thread_call_cancel_wait(retryCall);
        thread_call_free(retryCall);
        retryCall = nullptr;
    }
    closeInterface();
    if (opLock) {
        IOLockLock(opLock);
        interface = nullptr;
        IOLockUnlock(opLock);
    } else {
        interface = nullptr;
    }
    if (lock) {
        IOLockFree(lock);
        lock = nullptr;
    }
    if (opLock) {
        IOLockFree(opLock);
        opLock = nullptr;
    }
    IOService::stop(provider);
}
