#!/bin/bash
# Install TriCapture.driver system-wide and restart the macOS audio service.
# Run with: sudo ./install.sh       Remove with: sudo ./install.sh --uninstall
#
# Restarting the audio service interrupts all sound for a second or two.
set -euo pipefail
cd "$(dirname "$0")"

DEST="/Library/Audio/Plug-Ins/HAL/TriCapture.driver"

if [[ $EUID -ne 0 ]]; then
    echo "Please run with sudo: sudo ./install.sh" >&2
    exit 1
fi

if [[ "${1:-}" == "--uninstall" ]]; then
    rm -rf "$DEST"
    killall coreaudiod
    echo "Removed $DEST and restarted the audio service."
    exit 0
fi

if [[ ! -d build/TriCapture.driver ]]; then
    echo "build/TriCapture.driver not found. Run ./build.sh first (without sudo)." >&2
    exit 1
fi

rm -rf "$DEST"
cp -R build/TriCapture.driver "$DEST"
chown -R root:wheel "$DEST"
killall coreaudiod
echo "Installed $DEST and restarted the audio service."
echo "TRI-CAPTURE should now appear in System Settings > Sound."
