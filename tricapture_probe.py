"""Probe a Roland TRI-CAPTURE (UA-33) over libusb.

Usage:
  uv run --with pyusb tricapture_probe.py            # read descriptors only
  uv run --with pyusb tricapture_probe.py --configure  # also send SET_CONFIGURATION
"""
import sys

import usb.backend.libusb1
import usb.core
import usb.util

VID, PID = 0x0582, 0x0132

backend = usb.backend.libusb1.get_backend(
    find_library=lambda _: "/opt/homebrew/lib/libusb-1.0.dylib"
)
dev = usb.core.find(idVendor=VID, idProduct=PID, backend=backend)
if dev is None:
    sys.exit("TRI-CAPTURE not found on USB")

print(f"Device {dev.idVendor:04x}:{dev.idProduct:04x}  bcdUSB={dev.bcdUSB:04x} "
      f"class={dev.bDeviceClass} sub={dev.bDeviceSubClass} proto={dev.bDeviceProtocol} "
      f"configs={dev.bNumConfigurations}")

try:
    current = dev.ctrl_transfer(0x80, 0x08, 0, 0, 1)[0]  # GET_CONFIGURATION
    print(f"Current configuration value: {current}")
except usb.core.USBError as e:
    print(f"GET_CONFIGURATION failed: {e}")

XFER = {0: "control", 1: "isochronous", 2: "bulk", 3: "interrupt"}
SYNC = {0: "no-sync", 1: "async", 2: "adaptive", 3: "sync"}

for cfg in dev:
    print(f"\nConfiguration {cfg.bConfigurationValue}: interfaces={cfg.bNumInterfaces} "
          f"attrs=0x{cfg.bmAttributes:02x} maxPower={cfg.bMaxPower * 2} mA "
          f"totalLength={cfg.wTotalLength}")
    for intf in cfg:
        print(f"  Interface {intf.bInterfaceNumber} alt {intf.bAlternateSetting}: "
              f"class={intf.bInterfaceClass} sub={intf.bInterfaceSubClass} "
              f"proto={intf.bInterfaceProtocol} endpoints={intf.bNumEndpoints}")
        if intf.extra_descriptors:
            print(f"    class-specific bytes: {bytes(intf.extra_descriptors).hex(' ')}")
        for ep in intf:
            ttype = ep.bmAttributes & 3
            line = (f"    EP 0x{ep.bEndpointAddress:02x} "
                    f"{'IN ' if ep.bEndpointAddress & 0x80 else 'OUT'} {XFER[ttype]}")
            if ttype == 1:
                line += f" {SYNC[(ep.bmAttributes >> 2) & 3]}"
            line += f" maxPacket={ep.wMaxPacketSize} interval={ep.bInterval}"
            print(line)
            if ep.extra_descriptors:
                print(f"      class-specific bytes: {bytes(ep.extra_descriptors).hex(' ')}")

if "--configure" in sys.argv:
    cfg_value = dev[0].bConfigurationValue
    print(f"\nSending SET_CONFIGURATION({cfg_value}) ...")
    dev.set_configuration(cfg_value)
    current = dev.ctrl_transfer(0x80, 0x08, 0, 0, 1)[0]
    print(f"Configuration is now: {current}")
