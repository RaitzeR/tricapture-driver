#!/bin/bash
# Build TriCapture.driver (the CoreAudio plug-in) and the test harness.
set -euo pipefail
cd "$(dirname "$0")"

LIBUSB_INC=/opt/homebrew/include/libusb-1.0
LIBUSB_A=/opt/homebrew/lib/libusb-1.0.a
BUNDLE=build/TriCapture.driver

rm -rf build
mkdir -p "$BUNDLE/Contents/MacOS"
cp driver/Info.plist "$BUNDLE/Contents/Info.plist"

# libusb is linked statically: the sandboxed audio host may only load code
# from the bundle itself and from system libraries.
cc -O2 -Wall -Wextra -bundle -fvisibility=hidden \
   -o "$BUNDLE/Contents/MacOS/TriCapture" driver/TriCapture.c \
   -I"$LIBUSB_INC" "$LIBUSB_A" \
   -framework CoreAudio -framework CoreFoundation -framework IOKit -framework Security

codesign --force --sign - "$BUNDLE"

cc -O2 -Wall -o build/driver_test driver/driver_test.c \
   -framework CoreAudio -framework CoreFoundation

cc -O2 -Wall -o build/hal_test driver/hal_test.c \
   -framework CoreAudio -framework CoreFoundation

echo "Built $BUNDLE, build/driver_test and build/hal_test"
