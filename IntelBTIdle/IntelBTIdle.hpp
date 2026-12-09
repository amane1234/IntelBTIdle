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

#endif /* IntelBTIdle_hpp */
