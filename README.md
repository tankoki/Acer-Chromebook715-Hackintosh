# Acer Chromebook 715 (`nami` / `CB715-1W`) Hackintosh — macOS Sequoia 15.8.5

OpenCore EFI, custom audio driver (`KblAVSAudio`), and Chromebook keyboard/backlight utilities for **Acer Chromebook 715 (`nami`)** running **MrChromebox EDK II UEFI** firmware on **macOS Sequoia 15.8.5 (Build `24H350`)**.

---

## Hardware Specifications

| Component | Model / Details |
| :--- | :--- |
| **Board / Firmware** | Google `nami` (`CB715-1W`), MrChromebox coreboot EDK II UEFI |
| **CPU** | Intel Core i5-8250U (Kaby Lake-R, 4C/8T) |
| **iGPU** | Intel UHD Graphics 620 (`0x59160000`, 2048 MB VRAM, Metal 3) |
| **Display** | 15.6" 1920×1080 IPS (`AUO B156HAN02.1`, eDP) |
| **RAM** | 16 GB DDR4-2400 (soldered) |
| **Storage** | 64 GB eMMC (`8086:9d2b`, driven by `EmeraldSDHC.kext`) |
| **Wi-Fi** | Intel Wireless-AC 7265 (`8086:095a`, soldered) |
| **Bluetooth** | Intel USB Bluetooth (`8087:0a2a`, `HS05`) |
| **Audio** | Intel SPT-LP cAVS 1.5 (`8086:9d71`) + `MAX98357A` speaker amp (`GPP_A23`) + `DA7219` headset codec (`I2C3 0x1A`) + 2ch DMIC |
| **Trackpad** | `ELAN0000` (`I2C1`, `VoodooI2C` + `VoodooI2CELAN`) |
| **SMBIOS** | `MacBookPro15,2` |

---

## Working Status

- **Display & Brightness**: Built-in 1080p panel, 2048 MB VRAM, brightness slider & keys (`F6/F7`), display sleep/wake (`pmset displaysleepnow`).
- **Wi-Fi**: Native macOS Wi-Fi via OCLP-Mod (`Modern Wireless` root patch) + `AirportItlwm.kext` (v2.3.0 Ventura) + `IOSkywalkFamily` + `IO80211FamilyLegacy` + `AMFIPass`.
- **Bluetooth**: `IntelBluetoothFirmware` + `IntelBTPatcher` (v2.5.0) + `BlueToolFixup` (v2.7.2).
- **Audio**: Ported [`KblAVSAudio`](https://github.com/DexterSLamb/KblAVSAudio) for `nami` (`I2C3 0x9d63` for `DA7219`, `GPP_A23` GPIO for `MAX98357A`, official `nami` 48-BCLK `max98357-render-2ch-48khz-24b.bin` NHLT blob, `-10.0 dB` safe speaker gain).
- **Battery & EC**: `SSDT-EC-LAPTOP.aml` (keeps dummy `EC` `ACID0001` without disabling real `EC0`) + `ECEnabler.kext` + `SMCBatteryManager.kext`.
- **Keyboard & Backlight**:
  - `VoodooPS2Keyboard` remaps: `Search` → `Caps Lock`, `Left Alt` → `Left Command`, Numpad `Delete` → `Num Lock`, `F6/F7` → Brightness, `F8–F10` → Mute / Volume.
  - `CrosEC.kext` + `SSDT-ALS0.aml` enables `AppleLMUController` keyboard backlight (`kblight` / `kblightd` via `Ctrl + =` / `Ctrl + -`).
- **Trackpad**: Works with `-vi2c-force-polling` (`QuietTimeAfterTyping = 100`).

### Known Limitations
- **System Sleep (S3)**: `EmeraldSDHC.kext` (experimental eMMC driver) frequently fails `setPowerState` on S3 wake. Recommended `pmset` policy: disable system sleep (`sleep 0`, `disablesleep 1`, `disksleep 0`, `hibernatemode 0`) and use display sleep only.
- **HiDPI on 1080p**: macOS 15 Sequoia restricts native 2× HiDPI overrides on 1080p Intel panels; use **BetterDisplay** if virtual HiDPI scaling is needed.
- **3.5mm / Multi-client Audio**: Rare, brief transient pop may occur if multiple clients mix simultaneously (mitigated by 10 ms soft fade-in and `SafetyOffset = 1024` in `KblAVSAudioPlugin`).

---

## Post-Install Setup

1. **Before Uploading / Sharing**: Replace `SystemSerialNumber`, `MLB`, `SystemUUID`, and `ROM` in `EFI/OC/config.plist` with your own generated SMBIOS values.
2. **Wi-Fi (macOS Sequoia 15)**: Install **OCLP-Mod** and apply the **Modern Wireless** root patch.
3. **Audio HAL Plugin**:
   ```bash
   sudo cp -R KblAVSAudio/plugin/KblAVSAudioPlugin.driver /Library/Audio/Plug-Ins/HAL/
   sudo chown -R root:wheel /Library/Audio/Plug-Ins/HAL/KblAVSAudioPlugin.driver
   sudo codesign --force --deep --sign - /Library/Audio/Plug-Ins/HAL/KblAVSAudioPlugin.driver
   sudo cp com.local.kblavs-audio-kickstart.plist /Library/LaunchDaemons/
   sudo chown root:wheel /Library/LaunchDaemons/com.local.kblavs-audio-kickstart.plist
   sudo chmod 644 /Library/LaunchDaemons/com.local.kblavs-audio-kickstart.plist
   sudo launchctl kickstart -kp system/com.apple.audio.coreaudiod
   ```
4. **Prevent eMMC Sleep-Wake Freeze**:
   ```bash
   sudo pmset -a hibernatemode 0 standby 0 autopoweroff 0 powernap 0 proximitywake 0 womp 0 tcpkeepalive 0 sleep 0 disksleep 0 disablesleep 1
   sudo pmset -b displaysleep 15
   sudo pmset -c displaysleep 30
   ```
5. **Keyboard Backlight Hotkeys (`Ctrl + =` / `Ctrl + -`)**:
   ```bash
   clang -O2 -Wall -fobjc-arc -framework Cocoa -framework Carbon -framework IOKit kblightd.m -o kblightd
   ```

---

## Credits

- [Acidanthera](https://github.com/acidanthera) — OpenCore, Lilu, VirtualSMC, WhateverGreen, VoodooPS2, EmeraldSDHC, BrcmPatchRAM
- [DexterSLamb/KblAVSAudio](https://github.com/DexterSLamb/KblAVSAudio) — Base Intel AVS DSP audio driver
- [1Revenger1](https://github.com/1Revenger1) — `ECEnabler` & `CrosEC`
- [OpenIntelWireless](https://github.com/OpenIntelWireless) — `AirportItlwm` & `IntelBluetoothFirmware`
- [laobamac/OCLP-Mod](https://github.com/laobamac/OCLP-Mod) — Modern Wireless root patch for macOS Sequoia
- [MrChromebox](https://mrchromebox.tech/) — Coreboot EDK II UEFI firmware
