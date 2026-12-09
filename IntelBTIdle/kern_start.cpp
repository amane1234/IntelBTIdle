//
//  kern_start.cpp
//  IntelBTIdle
//
//  SPDX-License-Identifier: GPL-3.0-only
//

#define __ACIDANTHERA_MAC_SDK 2600
#include <Headers/plugin_start.hpp>
#include <Headers/kern_api.hpp>

#include "IntelBTIdle.hpp"

static IntelBTIdlePlugin ibtIdle;

static const char *bootargOff[] {
    "-ibtidleoff"
};

static const char *bootargDebug[] {
    "-ibtidledbg"
};

static const char *bootargBeta[] {
    "-ibtidlebeta"
};

PluginConfiguration ADDPR(config) {
    xStringify(PRODUCT_NAME),
    parseModuleVersion(xStringify(MODULE_VERSION)),
    LiluAPI::AllowNormal | LiluAPI::AllowInstallerRecovery | LiluAPI::AllowSafeMode,
    bootargOff,
    arrsize(bootargOff),
    bootargDebug,
    arrsize(bootargDebug),
    bootargBeta,
    arrsize(bootargBeta),
    KernelVersion::Monterey,
    KernelVersion::Tahoe,
    []() {
        ibtIdle.init();
    }
};
