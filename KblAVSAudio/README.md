<p align="center">
  <img src="docs/banner.svg" alt="KblAVSAudio — macOS AVS audio driver for the Google Pixelbook Go" width="760">
</p>

# KblAVSAudio

A macOS audio driver for the **Google Pixelbook Go** (codename *Atlas*, Intel
Amber/Kaby Lake-Y) running as a Hackintosh. It drives the machine's Intel **AVS**
(Audio DSP, the pre-SOF cAVS 1.5 generation) directly over IPC4, plus its I²C
codecs — there is no vendor macOS driver for this hardware, so it was written from
scratch, porting the register and IPC4 sequences from the open-source Linux AVS
stack (and building on the sibling
[CmlSOFAudio](https://github.com/DexterSLamb/CmlSOFAudio) platform skeleton).

> ⚠️ **Experimental / community project.** This is an unofficial driver for
> unofficial (Hackintosh) macOS installs. It is not affiliated with Apple, Intel,
> Google, Maxim, Dialog, or the AVS/SOF projects. Use at your own risk.

## What works

- 🔊 **Speakers** (2× Maxim MAX98373 smart amps, SSP0)
- 🎧 **Headphone** (Dialog DA7219, SSP1) with **jack hot-swap** — auto-switches
  between speaker and headphone on plug/unplug
- 🎙️ **Internal microphone** (DMIC, 2-channel PDM)
- 🔉 **Volume control** (software, via the CoreAudio HAL)

The MAX98373 amps are safety-critical (a bad init can damage the speakers): their
brownout / thermal / limiter protection is armed and read-back-verified *before*
the amp is ever enabled, and the amp is never driven un-gated.

## Hardware

| Path | Codec / device | Interface |
|------|----------------|-----------|
| Speakers | 2× Maxim MAX98373 (smart amp, V/I-sense) | SSP0 (I²S) + I²C |
| Headphone | Dialog DA7219 | SSP1 (I²S) + I²C |
| Microphone | DMIC array (2-channel PDM) | PDM |
| DSP | Intel AVS (Kaby/Amber Lake-Y), IPC4 | HDA / BAR4 |

## Architecture

Two components, mirroring how CoreAudio expects a driver to be layered:

- **`kext/`** — `KblAVSAudio.kext`, a kernel driver (IOKit/IOService). Boots the
  AVS DSP, loads the base firmware, sets up the HDA DMA + IPC4 pipelines, and does
  the I²C codec initialization (DA7219 + MAX98373). The DSP firmware and the NHLT
  gateway blobs are embedded into the kext binary at build time.
- **`plugin/`** — `KblAVSAudioPlugin.driver`, a CoreAudio **AudioServerPlugIn**
  (HAL plugin, user space) derived from Apple's *NullAudio* sample. It exposes the
  device to CoreAudio and talks to the kext over an `IOUserClient` + shared memory.

## Requirements

- A working OpenCore Hackintosh on a Google Pixelbook Go (Atlas).
- macOS 12 (Monterey) — the kext and plugin are built with a macOS 12.0 deployment
  target (this is the macOS version the Pixelbook Go runs here).
- Xcode Command Line Tools (to build). The Makefiles cross-compile from Apple
  Silicon to `x86_64` out of the box.

## Build

```sh
make -C kext        # -> kext/KblAVSAudio.kext
make -C plugin      # -> plugin/KblAVSAudioPlugin.driver
```

Prebuilt binaries are attached to each GitHub **Release**.

## Install

**Easy path — `install.sh`** (from a release zip, or after `make`):

```sh
sudo ./install.sh
```

It installs the HAL plugin, finds your OpenCore EFI (by content — the partition
that holds `EFI/OC/config.plist`), copies `KblAVSAudio.kext` into `EFI/OC/Kexts/`,
and restarts `coreaudiod`. It does **not** edit `config.plist` — add the kext under
`Kernel → Add` yourself, then reboot.

**Manual:**

1. **Kext** — copy `KblAVSAudio.kext` to `EFI/OC/Kexts/`, add it under
   `Kernel → Add` in `config.plist`, reboot.
2. **HAL plugin** — `sudo cp -R plugin/KblAVSAudioPlugin.driver /Library/Audio/Plug-Ins/HAL/`
   then `sudo launchctl kickstart -kp system/com.apple.audio.coreaudiod`
   (or `make -C plugin install`).

> **Signing note.** The binaries are **not code-signed**. Loading an unsigned kext
> requires the usual Hackintosh kernel-integrity settings (`SecureBootModel`
> disabled, SIP relaxed — OpenCore already handles these). The HAL plugin loads
> under a normal macOS with no extra steps once `coreaudiod` is restarted. If macOS
> refuses to load either binary, verify your SIP / `csrutil` configuration.

## Uninstall

```sh
sudo rm -rf /Library/Audio/Plug-Ins/HAL/KblAVSAudioPlugin.driver
sudo launchctl kickstart -kp system/com.apple.audio.coreaudiod
# remove KblAVSAudio.kext from EFI/OC/Kexts and your config.plist
```

## How it was built

There was no reference macOS driver, so the approach was: get audio fully working
on Linux first (the AVS driver + ALSA UCM) as ground truth, capture the codec
register state and the IPC4 / topology traffic while audio was actually playing,
then port that register-for-register into an IOKit kext + CoreAudio HAL plugin.
Comments in the source cite the exact upstream Linux register values and sequences
they came from.

## Credits

- **Intel AudioDSP (AVS) firmware** (`dsp_basefw.bin`), © Intel, redistributed from
  linux-firmware under Intel's Binary Firmware Release Licence.
- **Apple** — the HAL plugin derives from Apple's *NullAudio* AudioServerPlugIn sample.
- The Linux kernel **AVS** and codec (DA7219 / MAX98373) drivers, used as the
  authoritative reference for register values and the IPC4 wire format.
- [**CmlSOFAudio**](https://github.com/DexterSLamb/CmlSOFAudio) — the sibling C1030
  driver whose macOS platform skeleton this project builds on.

## License

- Original project code: **BSD-3-Clause** (see [`LICENSE`](LICENSE)).
- `plugin/KblAVSAudioPlugin.c`: Apple sample-code license (header in the file).
- `kext/KblAVSAudio/Firmware/dsp_basefw.bin`: Intel Binary Firmware Release Licence
  (see [`LICENSE.intel-avs`](LICENSE.intel-avs)).

See [`NOTICE`](NOTICE) for full attributions.
