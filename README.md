# TRI-CAPTURE driver for modern macOS

A user-space CoreAudio driver for the Roland TRI-CAPTURE (UA-33) USB audio
interface. Roland's last Mac driver targets macOS 10.14, so on current macOS
and Apple silicon the unit is detected on USB but never switches on. This
driver makes it work again as a normal audio device.

This is an unofficial community project, not affiliated with Roland.

## What it does

- Publishes a "TRI-CAPTURE" device with stereo input and output that any
  CoreAudio app can use (System Settings, Ableton Live, and so on).
- Follows the unit's hardware switches: 44.1, 48 or 96 kHz, and at 96 kHz the
  MODE switch (PLAY gives outputs only, REC gives inputs only).
- Appears when the unit is plugged in and disappears when it is unplugged.
- Powers the unit on by configuring it over USB.

Limits:

- The sample rate cannot be changed from the Mac. Move the switch on the unit,
  then unplug and replug the USB cable.
- There is no software volume control. Use the knobs on the unit.

## Requirements

- macOS on Apple silicon (developed on macOS 26)
- Xcode Command Line Tools
- libusb from Homebrew: `brew install libusb`

libusb is linked statically, so nothing from Homebrew is needed at run time.

## Build and install

```bash
./build.sh
sudo ./install.sh
```

`install.sh` copies `build/TriCapture.driver` to `/Library/Audio/Plug-Ins/HAL/`
and restarts the macOS audio service, which interrupts all sound for a moment.

To remove it:

```bash
sudo ./install.sh --uninstall
```

## How it works

The unit speaks USB Audio 1.0 style streaming but labels its interfaces as
vendor-specific, so Apple's class driver ignores it and never configures it.
The driver is an AudioServerPlugIn that talks to the unit with libusb
isochronous transfers:

- The capture endpoint is the master clock. The number of captured frames is
  the device's sample time, and a small delay-locked loop turns packet arrival
  times into smooth timestamps for CoreAudio.
- Playback sends as many frames as were captured, so both directions stay
  locked to the unit's clock.
- In playback-only mode (96 kHz PLAY) the frames sent to the unit are the
  clock instead.

Source layout:

| Path | Purpose |
|---|---|
| `driver/TriCapture.c` | The driver |
| `driver/Info.plist` | Plug-in bundle manifest |
| `driver/driver_test.c` | Loads the built driver in a normal process and drives it like CoreAudio would; needs no install |
| `driver/hal_test.c` | Plays a quiet tone through the installed device via CoreAudio |
| `tricapture_probe.py` | Dumps the unit's USB descriptors (`uv run --with pyusb tricapture_probe.py`) |
| `tricapture_tone.c`, `tricapture_record.c` | Early stand-alone playback and capture experiments |

## Testing

With the unit connected and no app using it:

```bash
build/driver_test build/TriCapture.driver/Contents/MacOS/TriCapture 5
```

Set `TRICAPTURE_FORCE=play` or `TRICAPTURE_FORCE=rec` to exercise the
one-direction modes without switching the unit to 96 kHz.

After installing:

```bash
build/hal_test 3
```

Both tests play a quiet 440 Hz tone.

## Licence

MIT, see [LICENSE](LICENSE). The driver links [libusb](https://libusb.info),
which is licensed under the LGPL 2.1.
