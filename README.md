# IntelBTIdle

USB idle suspend for Intel USB Bluetooth controllers on macOS (Monterey to Tahoe), as a standalone [Lilu](https://github.com/acidanthera/Lilu) plugin. It also handles the internal HD Camera of the Huawei MateBook 16 (`3277:0003`).

macOS never sets an idle policy on USB Bluetooth, because real Macs use UART/PCIe Bluetooth, so the controller's USB port never suspends. IntelBTIdle sets that policy and removes the two other things that keep the controller awake. With Bluetooth **off**, the controller and its USB controller suspend almost all of the time. With Bluetooth **on**, macOS's constant scanning for nearby devices (Continuity) keeps it mostly awake; that's expected (see [Limits](#limits)).

It contains **only** the idle-policy part of [IntelBTPatcher](https://github.com/lshbluesky/IntelBluetoothFirmware) ([PR #3](https://github.com/lshbluesky/IntelBluetoothFirmware/pull/3) by rodgod-rr), plus the pieces below. That makes it usable next to kexts that replace IntelBTPatcher's other hooks, such as BTLEAdvFixup from [ForbiddenItlwm](https://github.com/retropineaple/ForbiddenItlwm).

Everything is on by default. No boot-args are needed; the ones below only turn parts off.

## How it works

IntelBTIdle routes three functions in IOUSBHostFamily, and nothing in Bluetooth or HCI code:

| Route | What it's for |
|---|---|
| `IOUSBHostInterface::copyPipe` | sets the idle policies when a pipe is opened |
| `IOUSBHostInterface::open` | hands a Bluetooth interface over when another client opens it |
| `IOUSBHostInterface::close` | notices when another client closes a Bluetooth interface |

### 1. Idle policy

When a pipe is opened on an Intel Bluetooth device (vendor `0x8087`, device class `0xE0`) after IntelBluetoothFirmware has loaded the firmware (`FirmwareLoaded = true` on the device), IntelBTIdle sets the idle policy on the interface. It also sets it on the HCI event (`0x81`) and ACL data (`0x82`) IN pipes of interface 0, which always have a read waiting. A policy is only set when it differs, because the Bluetooth stack opens pipes very often. The controller wakes itself by remote wakeup when it has data. Pipes opened during the firmware download are left alone.

### 2. IntelBluetoothFirmware power-tree detach

This is a workaround that acts on another driver.

IntelBluetoothFirmware joins the Bluetooth device's power tree and stays in its "off" power state, whose input requirement doesn't include `kIOPMLowPower`. According to `IOUSBHostFamily.h`, that alone disables idle suspend for the whole device. The driver's `setPowerState` does nothing, so it doesn't actually manage power. Once the firmware is loaded, IntelBTIdle calls `PMstop()` on it, once per driver instance and from a separate thread. A later `PMstop()` from the driver's own `stop()` is ignored by IOService. After sleep or a reset, the new driver instance is handled again.

`-ibtidlenopm` skips this step.

### 3. Bluetooth interface holder

While Bluetooth is on, `bluetoothd` has both Bluetooth interfaces open (`AppleUSBHostInterfaceUserClient`), so the idle policy counts. When Bluetooth is turned off, `bluetoothd` closes them. IOUSBHostFamily ignores the idle policy of interfaces nobody has open, so without help the device would never suspend with Bluetooth off.

IntelBTIdle attaches a small driver (`IntelBTIdleBTInterface`) to each Intel Bluetooth interface. It matches the standard Bluetooth interface class (`0xE0`, subclass 1, protocol 1) and declines any device whose vendor isn't Intel.

- **Taking an interface:** once the firmware is loaded, the driver opens an interface only after finding it free in two checks 5 s apart, and sets the idle policy.
- **Handing it over:** when any other client opens an interface the driver holds (normally `bluetoothd`, when Bluetooth is turned on), the open route closes the driver's session first, so the other open succeeds. If the open route can't be installed, the driver doesn't run at all, so it can never lock `bluetoothd` out.
- **Taking it back:** when another client closes an interface, the close route schedules a check 5 s later. There's also a safety check every 60 s. If the close route can't be installed, the driver falls back to checking every 5 s.

`-ibtidlenobtopen` turns the holder off.

### Internal camera

The internal HD Camera (`3277:0003`) gets the same idle policy on all of its interfaces as soon as any of its pipes is opened. Apple's UVCAssistant opens the status pipe at boot and keeps the interfaces open even when no app uses the camera, so the policy counts from boot. Its status interrupt IN pipe (`0x83`) also gets a pipe policy, so a waiting read there doesn't keep it awake. The camera has no remote wakeup, so status messages sent while it's suspended arrive once it resumes. Starting video always begins with requests from the Mac, which wake it first. The isochronous video pipe never gets a policy.

`-ibtidlenocam` turns this off.

## Requirements

- Lilu
- [lshbluesky/IntelBluetoothFirmware](https://github.com/lshbluesky/IntelBluetoothFirmware) **2.5.4 or newer**
- **Do not** load it together with an IntelBTPatcher that already includes PR #3; they would both set the same policy. BTLEAdvFixup is fine.

In OpenCore, add it under Kernel → Add **after** Lilu and IntelBluetoothFirmware.

IntelBTIdle doesn't depend on USB port or controller names, a location ID or a USB map. It finds devices by vendor/product ID and class, so remapping USB doesn't affect it.

## Boot-args

| Boot-arg | Effect |
|---|---|
| `ibtidle=<ms>` | Idle timeout in milliseconds. Default `2000`. `ibtidle=0` disables everything. |
| `-ibtidlenobtopen` | Doesn't hold the Bluetooth interfaces while Bluetooth is off. |
| `-ibtidlenocam` | Leaves the internal camera alone. |
| `-ibtidlenopm` | Doesn't take IntelBluetoothFirmware out of the power tree. |
| `-ibtidleoff` | Disables the plugin (Lilu standard). |
| `-ibtidledbg` | Debug logging (DEBUG build). |
| `-ibtidlebeta` | Allows loading on macOS newer than Tahoe. |

Avoid very short timeouts. PR #3 reports that at 50 ms the controller suspended hundreds of times per minute, and after about 1000 cycles its firmware stopped requesting remote wakeup.

## Limits

With Bluetooth on, macOS constantly runs a passive scan for nearby devices (Continuity: AirDrop, Handoff, Find My), restarting it every few seconds. In a measured 60 s with nothing connected, the controller sent about 4.5 events a second, mostly broadcasts from about 20 nearby devices. The longest quiet gap was under 3 s. The controller needs about 4 s of silence to suspend (2 s for the event pipe to count as idle, then the 2 s idle wait), so with Bluetooth on it stays mostly awake. Duplicate filtering would roughly halve the traffic but still leave no 4 s gaps. Windows suspends Bluetooth while it's on because its stack doesn't scan constantly.

With Bluetooth off, there's no traffic and the controller suspends nearly 100% of the time. Tools like Bluesnooze, which turn Bluetooth off during sleep, work well with the interface holder.

## Checking that it works

```bash
# State of the Bluetooth interfaces and the handover
ioreg -rc IOResources -w0 -d1 | grep -oE '"(OpenHookRouted|CloseHookRouted|BTInterfaceOtherOpens|BTInterfaceOtherCloses|BTInterfacesOpened|BTInterfaceYielded)"=[^,}]+|"BTInterface(0|1|Last)"="[^"]*"'

# Suspended time per USB port and controller (run twice, a minute apart, and compare)
ioreg -rc AppleUSBHostPort -w0 -d1 | grep -E '^\+-o|kPowerStateSuspended'
ioreg -rc AppleUSBXHCIPCI -w0 -d1 | grep -oE '^\+-o XHC[0-9]|"kPowerStateSuspended"="[^"]*"'
```

## Diagnostics

The plugin publishes its state as an `IntelBTIdle` dictionary on IOResources (`ioreg -rc IOResources -w0 -d1 | grep '"IntelBTIdle"'`). It doesn't depend on boot logs, and it's only rebuilt when something changes.

| Key | Meaning |
|---|---|
| `Version`, `IdleTimeoutMs` | plugin version and the timeout in use |
| `IOUSBHostFamilySeen` | Lilu handed IOUSBHostFamily to the plugin |
| `HookRouted` / `RouteError` | the `copyPipe` route (`RouteError` 0 = no error) |
| `OpenHookRouted` / `OpenRouteError` | the `open` route; without it the interface holder doesn't run |
| `CloseHookRouted` / `CloseRouteError` | the `close` route; without it the holder checks every 5 s |
| `PolicyApplied` | how many times a Bluetooth idle policy was set |
| `InterfaceFoundZero` / `PipeFoundZero` | policies found reset to 0 before being set again (a few after each Bluetooth start or wake are normal; a steadily rising count means something keeps resetting them) |
| `LastResult` | the last Bluetooth policy change and its return codes |
| `FwPMDetached` / `FwPMSkipReason` | IntelBluetoothFirmware instances taken out of the power tree, and the result or the reason it wasn't done |
| `CamInterfacePolicySet` / `CamPipePolicySet` / `CamLastResult` | camera policies set, and the last change |
| `BTInterface0` / `BTInterface1` | who has each Bluetooth interface open (`held by IntelBTIdle`, `open by bluetoothd (…)`, `free`, `handed over`) and its current idle policy |
| `BTInterfaceLast` | the holder's last event |
| `BTInterfaceProbes` | Bluetooth interfaces offered to the holder (Intel or not). 0 means it never matched. |
| `BTInterfacesOpened` / `BTInterfaceYielded` | interfaces the holder opened, and how often it handed one over |
| `BTInterfaceOtherOpens` / `BTInterfaceOtherCloses` | opens and closes of a Bluetooth interface by other clients, seen by the routes |

## History

| Version | Change |
|---|---|
| 1.0.x | Idle policy on the Bluetooth interfaces and the `0x81`/`0x82` pipes; diagnostics dictionary |
| 1.1.0 | IntelBluetoothFirmware power-tree detach |
| 1.2.0 | Filter for `bluetoothd`'s idle assertions (never triggered; removed in 1.8.0) |
| 1.3.0 | Test driver holding interface 0 of the Goodix fingerprint reader (`27c6:5125`) |
| 1.4.x | Internal camera |
| 1.5.0 | Diagnostics-only routes (idle recalculation counter, device-opener list; removed in 1.8.0) |
| 1.6.0 | First interface holder. Never matched: vendor + class isn't a matching combination IOUSBHostFamily accepts (Apple QA1076). |
| 1.6.1 | Matched, but held the interfaces with no handover, so `bluetoothd` couldn't open them and Bluetooth didn't start. **Don't use.** |
| 1.7.0 | Holder only takes free interfaces and hands them over on open (`open` route) |
| 1.8.0 | `close` route instead of 5 s polling (60 s safety check). Goodix test driver removed: the fingerprint daemon now suspends the reader itself. 1.2.0 filter and 1.5.0 diagnostics routes removed. Diagnostics trimmed and only published on changes. |

## Credits and license

- Idle-policy logic: rodgod-rr, [lshbluesky/IntelBluetoothFirmware PR #3](https://github.com/lshbluesky/IntelBluetoothFirmware/pull/3)
- IntelBTPatcher / IntelBluetoothFirmware: zxystd, OpenIntelWireless, lshbluesky
- Project and CI template: acidanthera (Lilu, MacKernelSDK)

GPL-3.0-only. See [LICENSE](LICENSE).
