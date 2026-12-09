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

    mach_vm_address_t orgCopyPipe {};
    mach_vm_address_t orgIdleAssertion {};
};

#endif /* IntelBTIdle_hpp */
