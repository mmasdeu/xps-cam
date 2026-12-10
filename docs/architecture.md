# Architecture

The camera stack has five parts.

1. `int346f.ko` controls the INT346F power rails, clock, reset line, and privacy LED.
2. `ov01a10-i346f.ko` controls the OV01A10 image sensor.
3. `intel-ipu4p.ko` loads and authenticates the Intel IPU4P firmware.
4. `intel-ipu4p-isys.ko` receives CSI-2 data and exposes packed RAW10 frames.
5. `ipu4-softisp` converts RAW10 Bayer frames into YUYV frames for `v4l2loopback`.
   The pipeline is described at the top of `softisp/ipu4-softisp.c`.

## Data path

```text
OV01A10 sensor
  -> MIPI CSI-2
  -> Intel IPU4P ISYS
  -> 1280x800 packed RAW10
  -> ipu4-softisp
  -> 1280x720 YUYV
  -> v4l2loopback /dev/video57
  -> browser or video-call application
```

## Hardware-specific settings

The Dell firmware describes camera port 6. Firmware source 6 maps to receiver `s1p0`.
The driver uses IPU4P receiver index 1 and MMIO base `0x6c000`.

The receiver needs the Windows PHY table values for building block 8.
It also needs port configuration `0x2e95` and a general-purpose reset pulse.

The sensor uses continuous MIPI clock mode with register `0x4800 = 0x04`.
The IPU6-derived iwake and LTR writes remain disabled because they stall IPU4P DMA.

## On-demand streaming

`ipu4-softisp` writes one black frame to the loopback device at startup and keeps
its writer handle open. With `exclusive_caps=1` this makes v4l2loopback announce a
capture device, so applications list **XPS Front Camera** while the sensor is off.

The program subscribes to the v4l2loopback client usage event. When a reader starts
streaming, it opens the IPU4P capture node and starts the stream. When the reader
stops, it stops the stream, closes the node and writes a black frame. Stopping the
stream powers the sensor off and turns the privacy LED off.

If the loopback module lacks the event, or `SOFTISP_ALWAYS_ON` is set, the program
streams continuously.

## Sensor timing limits

The sensor must run with the default frame length of 896 lines (vertical
blanking 96). With any longer frame, about a third of the IPU4P captures hold
only a few rows followed by `0xff` padding; this also happens with the sensor
test pattern, so the data is lost between the sensor and memory.

The Windows driver (`ov01a.sys`, register tables of 16-byte entries
`{u32 register, u32 value, u32 0, u32 1}`) makes its 30 fps modes by doubling
the line length (`0x380c` = `0x05d0`) and keeping the 896-line frame. The
sensor driver exposes this as a writable `V4L2_CID_HBLANK` (208 = 60 fps,
1696 = 30 fps). `ipu4-softisp` uses 30 fps when available and falls back to
60 fps if truncated frames appear.

Analogue gain is valid from 256 (1x) to 4095 (16x). Larger values wrap.

The driver writes each control inside its own sensor group hold. A second group
written before the next frame boundary replaces the first, so changing exposure
and gain together loses the exposure change. `ipu4-softisp` changes one control
per frame.

## Recovery

Some failed CSI sessions return a valid prefix followed by `0xff` padding.
The software ISP rejects these frames and restarts the capture stream inside the
process, so the loopback device stays available to the application.
Firmware STOP or CLOSE failures cause an ISYS power cycle before the next stream.
