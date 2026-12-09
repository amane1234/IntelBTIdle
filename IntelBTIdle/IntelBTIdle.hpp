//
//  IntelBTIdle.hpp
//  IntelBTIdle
//
//  USB idle suspend for Intel USB Bluetooth controllers, as a standalone Lilu plugin.
//  The idle-policy logic is taken from IntelBTPatcher (lshbluesky/IntelBluetoothFirmware PR #3 by rodgod-rr),
//  so it can be used next to kexts that replace IntelBTPatcher's other hooks (e.g. BTLEAdvFixup).
//
//  SPDX-License-Identifier: GPL-3.0-only
//

#ifndef IntelBTIdle_hpp
#define IntelBTIdle_hpp

#include <Headers/kern_patcher.hpp>
#include <kern/thread_call.h>

#include <IOKit/usb/IOUSBHostDevice.h>
#include <IOKit/usb/IOUSBHostInterface.h>
#include <IOKit/usb/IOUSBHostPipe.h>

#define DRV_NAME "ibtidle"

class IntelBTIdlePlugin {
public:
    void init();

private:
    void processKext(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size);
    static void *newCopyPipe(void *that, uint8_t address);
    static void enableIdlePolicy(IOService *service, void *pipe, uint8_t address);
    static IOReturn newIdleAssertion(void *that, IOService *forService, int assertion);
    static IOReturn newUpdateIdlePolicyGated(void *that);

    mach_vm_address_t orgCopyPipe {};
    mach_vm_address_t orgIdleAssertion {};
    mach_vm_address_t orgUpdateIdlePolicyGated {};
};

// Test driver (1.3.0): claims interface 0 of the Goodix fingerprint reader (27c6:5125), which has no driver and no
// traffic, and gives it an idle policy. It shows whether devices on this USB controller can idle-suspend at all.
// On by default; boot-arg -ibtidlenogoodix turns it off.
class IntelBTIdleGoodix : public IOService {
    OSDeclareDefaultStructors(IntelBTIdleGoodix)

public:
    IOService *probe(IOService *provider, SInt32 *score) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    bool willTerminate(IOService *provider, IOOptionBits options) override;

private:
    IOUSBHostInterface *interface {nullptr};
};

// Bluetooth interface opener (1.6.0, matching fixed in 1.6.1): bluetoothd opens the whole Bluetooth device and never opens its interfaces.
// IOUSBHostFamily ignores the idle policy of interfaces that no driver has opened, so the device never idles. This
// driver opens each Intel Bluetooth interface once the firmware is loaded, sets the idle policy, and closes it again
// as soon as anyone else asks for it. On by default; -ibtidlenobtopen turns it off.
class IntelBTIdleBTInterface : public IOService {
    OSDeclareDefaultStructors(IntelBTIdleBTInterface)

public:
    IOService *probe(IOService *provider, SInt32 *score) override;
    bool start(IOService *provider) override;
    void stop(IOService *provider) override;
    bool willTerminate(IOService *provider, IOOptionBits options) override;
    IOReturn message(UInt32 type, IOService *provider, void *argument) override;

private:
    static void tryOpenThunk(thread_call_param_t self, thread_call_param_t);
    void tryOpen();
    void schedule(uint32_t seconds);
    void closeInterface();

    IOUSBHostInterface *interface {nullptr};
    thread_call_t retryCall {nullptr};
    IOLock *lock {nullptr};
    bool terminating {false};
    uint32_t tries {0};
};

#endif /* IntelBTIdle_hpp */
