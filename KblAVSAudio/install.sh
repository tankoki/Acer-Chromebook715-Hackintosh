#!/bin/bash
# KblAVSAudio installer — Google Pixelbook Go (Atlas) Hackintosh sound driver.
#
# Installs the CoreAudio HAL plugin AND copies the kext into your OpenCore
# EFI/OC/Kexts folder (it finds the EFI partition that actually holds
# EFI/OC/config.plist). It never edits config.plist — you must add
# KblAVSAudio.kext under Kernel > Add yourself. Only specific, named paths are
# ever written or replaced.
#
# Usage (from a release zip, or after `make -C kext && make -C plugin`):
#   sudo ./install.sh
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"

# Locate the bundles — works for the flat release zip and for the source tree.
KEXT="$HERE/KblAVSAudio.kext"
[ -d "$KEXT" ] || KEXT="$HERE/kext/KblAVSAudio.kext"
PLUGIN="$HERE/KblAVSAudioPlugin.driver"
[ -d "$PLUGIN" ] || PLUGIN="$HERE/plugin/KblAVSAudioPlugin.driver"

[ "$(id -u)" -eq 0 ] || { echo "Error: run with sudo:  sudo ./install.sh"; exit 1; }
if [ ! -d "$KEXT" ] || [ ! -d "$PLUGIN" ]; then
    echo "Error: KblAVSAudio.kext / KblAVSAudioPlugin.driver not found."
    echo "       Build them first:  make -C kext && make -C plugin"
    exit 1
fi

echo "=== KblAVSAudio installer (Google Pixelbook Go / Atlas) ==="

# --- HAL plugin (fixed path on macOS) ---
HAL_DIR="/Library/Audio/Plug-Ins/HAL"
mkdir -p "$HAL_DIR"
if [ -e "$HAL_DIR/KblAVSAudioPlugin.driver" ]; then rm -rf "$HAL_DIR/KblAVSAudioPlugin.driver"; fi
ditto "$PLUGIN" "$HAL_DIR/KblAVSAudioPlugin.driver"
echo "[OK] plugin -> $HAL_DIR/KblAVSAudioPlugin.driver"

# --- Kext: find the OpenCore EFI BY CONTENT (not by label; disk numbers and EFI
#     volume labels vary). Pick the EFI partition that holds EFI/OC/config.plist. ---
EFI_MP=""
EFI_DEVS="$(diskutil list 2>/dev/null | grep -i ' EFI ' | grep -oE 'disk[0-9]+s[0-9]+' || true)"
for dev in $EFI_DEVS; do
    diskutil mount "$dev" >/dev/null 2>&1 || true
    mp="$(diskutil info "$dev" 2>/dev/null | awk -F': +' '/Mount Point/{print $2}' | sed 's/[[:space:]]*$//')" || true
    if [ -n "$mp" ] && [ -f "$mp/EFI/OC/config.plist" ] && [ -d "$mp/EFI/OC/Kexts" ]; then
        EFI_MP="$mp"; break
    fi
done

if [ -n "$EFI_MP" ]; then
    DEST_KEXT="$EFI_MP/EFI/OC/Kexts/KblAVSAudio.kext"
    case "$DEST_KEXT" in
        */EFI/OC/Kexts/KblAVSAudio.kext) ;;
        *) echo "Error: refusing unexpected kext destination: $DEST_KEXT"; exit 1 ;;
    esac
    if [ -e "$DEST_KEXT" ]; then rm -rf "$DEST_KEXT"; fi
    ditto "$KEXT" "$DEST_KEXT"
    echo "[OK] kext   -> $DEST_KEXT"
    if ! grep -q "KblAVSAudio.kext" "$EFI_MP/EFI/OC/config.plist" 2>/dev/null; then
        echo "[!!] KblAVSAudio.kext is NOT in config.plist (Kernel > Add) — add it, or it won't load at boot."
    fi
else
    echo "[!!] No EFI/OC/Kexts found — copy KblAVSAudio.kext to your OpenCore Kexts folder manually."
fi

launchctl kickstart -kp system/com.apple.audio.coreaudiod >/dev/null 2>&1 || true
echo "[OK] coreaudiod restarted"

echo ""
echo "Done. The HAL plugin is active now; reboot for the kext to load."
echo "NOTE: make sure KblAVSAudio.kext is listed in config.plist  Kernel > Add."
