# IntelBTIdle

USB idle suspend for Intel USB Bluetooth controllers on macOS (Monterey to Tahoe), as a standalone [Lilu](https://github.com/acidanthera/Lilu) plugin.

macOS never sets an idle policy on USB Bluetooth, because real Macs use UART/PCIe Bluetooth. With Bluetooth on, the controller's USB port therefore never suspends. This plugin sets that policy, so the port can suspend when Bluetooth is idle and wake itself by remote wakeup when there is data.

It contains **only** the idle-policy part of [IntelBTPatcher](https://github.com/lshbluesky/IntelBluetoothFirmware) ([PR #3](https://github.com/lshbluesky/IntelBluetoothFirmware/pull/3) by rodgod-rr). That makes it usable next to kexts that replace IntelBTPatcher's other hooks, such as BTLEAdvFixup from [ForbiddenItlwm](https://github.com/retropineaple/ForbiddenItlwm).

## How it works

- Routes one function: `IOUSBHostInterface::copyPipe` in IOUSBHostFamily. It hooks nothing else, and no Bluetooth or HCI code.
- When a pipe is opened on an Intel Bluetooth device (vendor `0x8087`, device class `0xE0`) and IntelBluetoothFirmware has already loaded the firmware (`FirmwareLoaded = true` on the device), it calls `setIdlePolicy` on the interface, and on the HCI event (`0x81`) and ACL data (`0x82`) IN pipes of interface 0.
- Pipes opened during the firmware download are left alone.
- **From 1.1.0, it also takes IntelBluetoothFirmware out of the device's power tree** (see below).

## The IntelBluetoothFirmware power-tree detach (1.1.0)

This is a workaround that acts on another driver.

IntelBluetoothFirmware joins the Bluetooth device's power tree. On some systems (seen on an AX210-family `8087:0032` on Tahoe) it stays in its "off" power state, `CurrentPowerState = 0` with `DesiredPowerState = 1`. That state's input power requirement doesn't include `kIOPMLowPower`, and according to `IOUSBHostFamily.h` that alone disables idle suspend for the whole device, whatever idle policies are set.

The driver's `setPowerState` does nothing, so it doesn't actually manage power. Once the firmware is loaded, IntelBTIdle calls `PMstop()` on it, once per driver instance, from a separate thread, so it is never called inside the USB hook. A later `PMstop()` from the driver's own `stop()` is ignored by IOService. After sleep, or a reset that makes the controller re-enumerate, the new driver instance is handled again.

Use `-ibtidlenopm` to skip this step and keep only the idle policies.

## The bluetoothd idle-inhibit filter (1.2.0, experimental)

On Tahoe, user-space `bluetoothd` keeps the whole Bluetooth device open through an `AppleUSBHostDeviceUserClient`, even with Bluetooth turned off. The device then never counts as idle.

IntelBTIdle routes `IOUSBHostDevice::idleAssertion`, which Apple's header marks as private. For the Intel Bluetooth device only, it swallows "inhibit" requests made for an `AppleUSBHostDeviceUserClient`, and later the matching "permit", so IOUSBHostFamily's own bookkeeping never sees either call. Every other device and caller is passed through unchanged, including IntelBluetoothFirmware's own open and close during the firmware download.

**Risks:** if `bluetoothd` relies on the device staying awake, Bluetooth devices may drop out or commands may fail. The hook may also break with a macOS update. Use `-ibtidlenoassert` to disable this step.

## Requirements

- Lilu
- [lshbluesky/IntelBluetoothFirmware](https://github.com/lshbluesky/IntelBluetoothFirmware) **2.5.4 or newer**. That version's "on" power state only requires `kIOPMLowPower`, which IOUSBHostFamily needs before it will idle-suspend the device.
- **Do not** load it together with an IntelBTPatcher that already includes PR #3. They would both set the same policy.

In OpenCore, add it under Kernel → Add **after** Lilu and IntelBluetoothFirmware.

## Boot-args

| Boot-arg | Effect |
|---|---|
| `ibtidle=<ms>` | Idle timeout in milliseconds. Default `2000`. `ibtidle=0` disables the hook. |
| `-ibtidlenobtopen` | Doesn't hold the Bluetooth interfaces while Bluetooth is off (1.7.0). |
| `-ibtidlenocam` | Leaves the internal camera alone (1.4.0). |
| `-ibtidlenogoodix` | Turns off the Goodix test driver (1.3.0). |
| `-ibtidlenoassert` | Doesn't filter `bluetoothd`'s idle inhibit (1.2.0). |
| `-ibtidlenopm` | Keeps the idle policies but doesn't take IntelBluetoothFirmware out of the power tree. |
| `-ibtidleoff` | Disables the plugin (Lilu standard). |
| `-ibtidledbg` | Debug logging (DEBUG build). |
| `-ibtidlebeta` | Allows loading on macOS newer than Tahoe. |

Avoid very short timeouts. PR #3 reports that at 50 ms the controller suspended hundreds of times per minute, and after about 1000 cycles its firmware stopped requesting remote wakeup.

## Internal camera (1.4.0)

The internal HD Camera (`3277:0003`) also gets the idle policy, on all of its interfaces, as soon as any of its pipes is opened. UVCAssistant opens the status pipe at boot, so this happens right after boot. Before 1.4.1, the video interface only got its policy once the camera had been used. Apple's UVCAssistant keeps them open even when no app uses the camera, so the policy counts. Its status interrupt IN pipe (`0x83`) also gets a pipe policy, so a waiting read there doesn't keep it awake. The camera has no remote wakeup, so status messages sent while it's suspended arrive once it resumes. Starting video always begins with requests from the Mac, which wake it first. The isochronous video pipe never gets a policy. `-ibtidlenocam` turns this off.

## Bluetooth interface opener (1.7.0)

While Bluetooth is on, `bluetoothd` opens both Bluetooth interfaces itself (`AppleUSBHostInterfaceUserClient`), so the idle policy counts. When Bluetooth is turned off, `bluetoothd` closes them. IOUSBHostFamily ignores the idle policy of interfaces nobody has open ("excluding those which have not been opened by a driver", `IOUSBHostFamily.h`), so with Bluetooth off the device never suspended.

IntelBTIdle therefore attaches a small driver to each Intel Bluetooth interface. It matches the standard Bluetooth interface class (`0xE0`, subclass 1, protocol 1) and declines any device whose vendor isn't Intel (`0x8087`). Every 5 seconds it checks its interface. Once the firmware is loaded and nobody has had the interface open for two checks in a row, it opens it and sets the idle policy.

It routes `IOUSBHostInterface::open`. When any other client (normally `bluetoothd`, when Bluetooth is turned on) opens an interface this driver holds, the driver closes it first, so the other open succeeds. If that route can't be installed, the driver doesn't run at all.

History: 1.6.0 never matched (vendor + class isn't a combination IOUSBHostFamily accepts, Apple QA1076). 1.6.1 matched but held the interfaces with no handover, so `bluetoothd` couldn't open them and Bluetooth didn't start. Don't use 1.6.1.

On by default; `-ibtidlenobtopen` turns it off.

## Idle diagnostics (1.5.0)

These change no behaviour. IntelBTIdle routes `IOUSBHostDevice::updateIdlePolicyGated`, the device's own "recalculate idle" function, and counts how often it runs for the Bluetooth and camera devices, and what it returns. It also lists which attached clients have each device open, checked with `isOpen()` from a separate thread at most once a second.

## Goodix test driver (1.3.0)

A test, not a feature. It claims interface 0 of the Goodix fingerprint reader (`27c6:5125`), which has no driver and no traffic, opens it and gives it the same idle policy. If even that device never suspends, devices on this USB controller can't idle-suspend under macOS at all.

It's on by default; `-ibtidlenogoodix` turns it off. While it's active, the reader is claimed, so fingerprint software can't use it. The result is shown as `GoodixTest` in the diagnostics dictionary.

## Checking that it works

```bash
# The policy was accepted:
ioreg -rn "Bluetooth USB Host Controller" -w0 -d3 | grep IdlePolicyMs

# The Bluetooth port spends time suspended (look at its kPowerStateSuspended):
ioreg -rc AppleUSBHostPort -w0 -d1 | grep -E '^\+-o|kPowerStateSuspended'
```

## Diagnostics

From 1.0.1 the plugin publishes what it is doing as an `IntelBTIdle` dictionary on IOResources. It doesn't depend on boot logs, which are often already gone by the time you can read them:

```bash
ioreg -rc IOResources -w0 -d1 | grep '"IntelBTIdle"'
```

| Key | Meaning |
|---|---|
| `InitCalled` | Lilu started the plugin |
| `IdleTimeoutMs` | timeout read from `ibtidle=` |
| `IOUSBHostFamilySeen` / `HookRouted` / `RouteError` | whether `IOUSBHostInterface::copyPipe` was hooked (`RouteError` 0 = no error) |
| `CopyPipeCalls` | pipes opened on any USB device since boot |
| `IntelPipeCalls` | pipes opened on Intel (`0x8087`) USB devices |
| `LastIntelPipe` | the last such pipe: product ID, interface, endpoint, device class, firmware state |
| `LastSkipReason` | why the last Intel pipe got no policy, or `none (policy applied)` |
| `LastResult` | return codes of the last `setIdlePolicy` calls |
| `PolicyApplied` | how many times the policy was applied successfully |
| `PipeOpens81` / `PipeOpens82` / `PipeOpens02` / `PipeOpensOther` | pipe opens on the Bluetooth device per endpoint (HCI events / ACL in / ACL out / other) |
| `InterfaceAlreadySet` / `PipeAlreadySet` | opens where the policy was already in place, so nothing was changed (from 1.0.2 the policy is only set when it differs) |
| `InterfaceFoundZero` / `PipeFoundZero` | opens where the policy was found at 0, i.e. something had reset it |
| `LastInterfacePolicyBefore` / `LastPipePolicyBefore` | policy value found before the last set (4294967295 = not read yet) |
| `FwPMDetached` | how many IntelBluetoothFirmware instances were taken out of the power tree |
| `FwPowerStateBefore` | the power state that driver was in at that moment (4294967295 = not done yet) |
| `AssertHookRouted` / `AssertRouteError` | whether `IOUSBHostDevice::idleAssertion` was hooked |
| `IdleAssertCalls` | idle assertions made on the Intel Bluetooth device |
| `IdleAssertSwallowed` | how many of them were swallowed (inhibits plus their matching permits) |
| `LastIdleAssertion` | the last one: caller class, inhibit or permit, passed or swallowed |
| `CamInterfacePolicySet` | how often a camera interface's policy was set (2 right after boot is expected) |
| `CamPipeOpens83` / `CamPipeOpensOther` / `CamPipePolicySet` | camera pipe opens (status pipe / other), and status-pipe policies set |
| `CamLastResult` | the last camera policy change and its return code |
| `UpdateHookRouted` / `UpdateRouteError` | whether `updateIdlePolicyGated` was hooked (1.5.0) |
| `BTIdleUpdates` / `BTIdleLastRet` | how often the Bluetooth device recalculated its idle policy, and the last return code |
| `CamIdleUpdates` / `CamIdleLastRet` | the same for the camera |
| `BTDeviceOpeners` / `CamDeviceOpeners` | attached clients that have the whole device open: name (class) |
| `OpenHookRouted` / `OpenRouteError` | Whether the `IOUSBHostInterface::open` route needed for the handover is in place (1.7.0) |
| `BTInterface0` / `BTInterface1` | Who has each Bluetooth interface open (`held by IntelBTIdle`, `open by bluetoothd (…)`, `free`, `handed over`) and its current idle policy (1.7.0) |
| `BTInterfaceOtherOpens` | Opens of a Bluetooth interface by any other client, seen by the route (1.7.0) |
| `BTInterfaceProbes` | Bluetooth interfaces macOS offered to the opener, Intel or not (1.6.1). 0 means it never matched. |
| `BTInterfacesOpened` / `BTInterfaceYielded` / `BTInterfaceLast` | Bluetooth interfaces opened, times one was given up to another client, and the last event (1.6.0) |
| `FwPMSkipReason` | `none (detached)`, or why it wasn't done (`IntelBluetoothFirmware not found`, `disabled by -ibtidlenopm`, ...) |

## Credits and license

- Idle-policy logic: rodgod-rr, [lshbluesky/IntelBluetoothFirmware PR #3](https://github.com/lshbluesky/IntelBluetoothFirmware/pull/3)
- IntelBTPatcher / IntelBluetoothFirmware: zxystd, OpenIntelWireless, lshbluesky
- Project and CI template: acidanthera (Lilu, MacKernelSDK)

GPL-3.0-only. See [LICENSE](LICENSE).
