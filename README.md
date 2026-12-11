# RallyControl

A small macOS menu bar app for the Logi Rally camera (USB 046d:0881).

- Locks focus at a saved value, so the camera stops hunting between you and
  the background. Every 3 seconds it puts the saved focus back if a video app
  or the camera turned autofocus on.
- After the camera is plugged in (it homes itself on every USB plug-in), it
  waits for homing to finish and recalls a camera preset - the same presets
  as the remote's preset buttons.
- Pan/tilt arrows, zoom and preset save/recall sit in a collapsed
  "Position and zoom" section.
- "Focus on me": scores sharpness inside a circle in the middle of the picture
  (where your face is), sweeps focus and locks the sharpest value. The panel
  shows a live sharpness reading, 100% = as sharp as right after the last
  Focus on me or Save.
- Optional auto-refocus (gear menu): during calls, refocuses when the middle
  stays below 70% for 6 seconds.
- Opens at login (gear menu, on by default).

Camera access: focus, zoom and presets use the camera's USB controls only.
Video is read (and macOS asks for camera permission) only for the sharpness
reading and Focus on me: while the panel is open, during a search, and with
auto-refocus on, only while another app is already using the camera. It
never changes the camera's video format, so it can run alongside Zoom or Meet.

## Build and install

Needs Apple's command line tools (`xcode-select --install`) and macOS 12+.

    bash build.sh

This builds `~/Applications/RallyControl.app`, signs it ad hoc and starts it.
Run it again after any change; settings are kept. Because each build has a
new ad hoc signature, macOS may ask for camera permission again after a rebuild.

## Using it

Click the camera icon in the top bar.

- Focus: drag the slider or use `--` `-` `+` `++` (steps of 10 and 1; hold to
  repeat), then Save. Closing the panel without saving restores the saved
  focus. Or click Focus on me (takes about 5-8 seconds; the picture visibly
  refocuses while it searches). The button reads Cancel during the search;
  cancelling puts the saved focus back.
- Position and zoom: hold an arrow to move. Go to preset / Save as preset use
  the camera's stored preset (choose which one in the gear menu).
- Gear menu: open at login, autofocus instead of locked focus, refocus on me
  when I move (during calls), preset number,
  go to preset after plug-in, wait for homing (default 10 s), reverse arrows,
  quit.

## How it talks to the camera

All requests are USB class control requests to the VideoControl interface,
sent through IOKit's IOUSBInterfaceInterface.

| What | Unit | Selector | Data |
| --- | --- | --- | --- |
| Autofocus on/off | camera terminal | 0x08 | 1 byte |
| Focus position (0-255) | camera terminal | 0x06 | 2 bytes |
| Zoom (100-1000) | camera terminal | 0x0B | 2 bytes |
| Pan/tilt move/stop | camera terminal | 0x0E | 4 bytes: pan dir, speed, tilt dir, speed |
| Preset command | Logitech peripheral unit {ffe52d21-8030-4e2c-82d9-f587d00540bd} | 0x02 | 1 byte |

The Rally has no standard absolute pan/tilt and does not report its position,
so positions come from the camera's own presets. Preset command values:
3 = home, 3+N = save preset N, 11+N = go to preset N (N = 1..8).

The preset command is undocumented by Logitech. The values come from
[PTZControl](https://github.com/xMRi/PTZControl) (ExtensionUnit.cpp) and
Chromium's v4l2_webcam.cc, and were confirmed on a Rally.

## Sharpness score

Mean squared brightness gradient inside a centered circle (diameter 30% of the
frame height), divided by mean brightness squared so exposure changes matter
little. Focus on me does a coarse sweep (steps of 10 around the current value,
extended while it keeps improving), then a fine sweep (steps of 2).

## Test tools

`tools/` holds the command line probes used while building this:

- `rally_test.c` - lists the camera's controls and ranges, tests focus lock
  and zoom.
- `rally_test3.c` - read-only snapshot of every Logitech extension value,
  used to look for a position readout.

Build either with:

    clang -o rally_test tools/rally_test.c -framework IOKit -framework CoreFoundation
