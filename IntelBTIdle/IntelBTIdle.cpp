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
//  Camera (1.4.0): the internal HD Camera (3277:0003) gets the same idle policy on both interfaces (set when they are
//  published, and re-applied when UVCAssistant opens a pipe), plus a pipe policy on its status interrupt IN (0x83) so
//  a pending read there doesn't keep it awake. The camera has no remote wakeup; status messages sent while it is
//  suspended arrive after it resumes. The isochronous video pipe never gets a policy. -ibtidlenocam turns this off.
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
static IONotifier *cameraNotifier = nullptr;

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
    uint32_t camInterfacesSeen {0};
    uint32_t camInterfacePolicySet {0};
    uint32_t camPipeOpens83 {0};
    uint32_t camPipeOpensOther {0};
    uint32_t camPipePolicySet {0};
    char camLastResult[96] {"none"};
    char lastIntelPipe[96] {"none"};
    char lastSkipReason[96] {"none"};
    char lastResult[64] {"none"};
} diag;

static void publishDiag()
{
    IOService *resources = IOService::getResourceService();
    OSDictionary *dict = OSDictionary::withCapacity(44);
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
    setNum("CamInterfacesSeen", diag.camInterfacesSeen, 32);
    setNum("CamInterfacePolicySet", diag.camInterfacePolicySet, 32);
    setNum("CamPipeOpens83", diag.camPipeOpens83, 32);
    setNum("CamPipeOpensOther", diag.camPipeOpensOther, 32);
    setNum("CamPipePolicySet", diag.camPipePolicySet, 32);
    setStr("CamLastResult", diag.camLastResult);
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

static bool cameraInterfacePublished(void *, void *, IOService *service, IONotifier *)
{
    IOUSBHostInterface *interface = OSDynamicCast(IOUSBHostInterface, service);
    if (interface) {
        diag.camInterfacesSeen++;
        cameraInterfacePolicy(interface, "publish");
        publishDiag();
    }
    return true;
}

static void cameraPipeOpened(IOUSBHostInterface *interface, void *pipe, uint8_t address)
{
    if (address == CAMERA_STATUS_PIPE)
        diag.camPipeOpens83++;
    else
        diag.camPipeOpensOther++;

    cameraInterfacePolicy(interface, "pipe open");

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

static void registerCameraNotification()
{
    OSDictionary *matching = IOService::serviceMatching("IOUSBHostInterface");
    if (!matching) {
        snprintf(diag.camLastResult, sizeof(diag.camLastResult), "no matching dictionary");
        return;
    }
    OSNumber *vendor = OSNumber::withNumber(VENDOR_CAMERA, 32);
    OSNumber *product = OSNumber::withNumber(PRODUCT_CAMERA, 32);
    if (vendor && product) {
        matching->setObject("idVendor", vendor);
        matching->setObject("idProduct", product);
        cameraNotifier = IOService::addMatchingNotification(gIOFirstPublishNotification, matching,
                                                            cameraInterfacePublished, nullptr, nullptr);
    }
    OSSafeReleaseNULL(vendor);
    OSSafeReleaseNULL(product);
    matching->release();
    if (!cameraNotifier)
        snprintf(diag.camLastResult, sizeof(diag.camLastResult), "notification not installed");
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
    if (checkKernelArgument("-ibtidlenocam")) {
        cameraIdle = false;
        snprintf(diag.camLastResult, sizeof(diag.camLastResult), "disabled by -ibtidlenocam");
    } else {
        registerCameraNotification();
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
    publishDiag();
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
