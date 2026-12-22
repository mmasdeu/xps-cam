# Linux webcam driver for the Dell XPS 13 7390 2-in-1

This project enables the internal webcam on the **Dell XPS 13 7390 2-in-1**.
It supports the Ice Lake Intel IPU4P camera controller with PCI ID `8086:8a19`.
The laptop uses an OV01A10 sensor and an INT346F camera power controller.

Mainline Linux does not provide a complete driver for this camera stack.
Without this project, Linux usually shows no internal webcam device.

This repository is a fork of
[MaximeRivest/xps-13-7390-2-in-1-webcam-linux](https://github.com/MaximeRivest/xps-13-7390-2-in-1-webcam-linux),
which did the original IPU4P port. See [Changes in this fork](#changes-in-this-fork).

## Current status

- Real 1280×800 RAW10 capture at 30 frames per second with long exposures
  (the Windows driver's sensor mode), or at 60 frames per second.
- A software ISP provides 1280×720 YUYV video (30 fps by default) to normal
  applications, with full-resolution demosaicing, motion-adaptive temporal and
  edge-preserving spatial noise reduction, and defect pixel correction. It uses
  about 60% of one CPU core while the camera is on, and nothing when it is off.
- Browsers and video-call applications see **XPS Front Camera** at `/dev/video57`.
- Automatic exposure and gain, white balance, black level, gamma, contrast,
  sharpening, temporal noise reduction and anti-flicker. Image settings are
  in `/etc/xps7390-webcam.conf`.
- Stream failure detection and automatic recovery are included.
- The sensor streams only while an application uses the camera. It powers off,
  and the privacy LED turns off, when the last application stops.
- Linux 6.18.x and 7.3.x are the tested kernel series.
- This fork is tested on Arch Linux (`linux-lts` 6.18) with the DKMS
  installer. The NixOS module comes from the original project and has not
  been tested with the changes in this fork.

This driver is experimental. It currently supports only the exact laptop model above.

## Hardware check

Run this command before installation:

```bash
./scripts/check-hardware.sh
```

The check must find all four items:

- Dell XPS 13 7390 2-in-1
- Intel IPU4P `8086:8a19`
- OV01A10 sensor `OVTI01A0`
- INT346F camera power controller

## Firmware

The Intel camera firmware is proprietary. This repository does not distribute it.
Extract it locally from Dell driver package **4PY3P**:

1. Open the [Dell XPS 13 7390 2-in-1 driver page](https://www.dell.com/support/home/product-support/product/xps-13-7390-2-in-1-laptop/drivers).
2. Download `7390 2in1-win11-A00-4PY3P.CAB`.
3. Install `cabextract` from your distribution.
4. Run:

```bash
./scripts/extract-firmware.sh ~/Downloads/7390\ 2in1-win11-A00-4PY3P.CAB
```

The script verifies the known firmware SHA-256 value. It does not modify the Dell package.

## Install on a systemd distribution

Install these requirements with your distribution package manager:

- C compiler and `make`
- Headers for the running kernel
- `dkms` (recommended)
- `v4l-utils`
- `v4l2loopback`
- `cabextract`
- `pciutils`

Examples of common package names:

| Distribution | Packages |
| --- | --- |
| Debian or Ubuntu | `build-essential linux-headers-$(uname -r) dkms v4l-utils v4l2loopback-dkms cabextract pciutils` |
| Arch Linux | `base-devel linux-headers dkms v4l-utils v4l2loopback-dkms cabextract pciutils` |
| Fedora | `gcc make kernel-devel dkms v4l-utils cabextract pciutils` plus a packaged `v4l2loopback` module |

Then install the driver:

```bash
git clone https://github.com/mmasdeu/xps-cam.git
cd xps-cam
./scripts/check-hardware.sh
./scripts/extract-firmware.sh ~/Downloads/7390\ 2in1-win11-A00-4PY3P.CAB
sudo ./install.sh
sudo reboot
```

Secure Boot blocks unsigned external modules. Disable Secure Boot or sign all four modules.

## Install on NixOS

First extract `ipu4p_cpd.bin` with the firmware script. Copy it into your NixOS configuration directory.
Then add this repository as a flake input:

```nix
{
  inputs.xps7390-webcam.url =
    "github:mmasdeu/xps-cam";

  outputs = { nixpkgs, xps7390-webcam, ... }: {
    nixosConfigurations.my-laptop = nixpkgs.lib.nixosSystem {
      system = "x86_64-linux";
      modules = [
        xps7390-webcam.nixosModules.default
        ({ ... }: {
          hardware.xps7390Webcam = {
            enable = true;
            firmwareFile = ./ipu4p_cpd.bin;
          };
        })
      ];
    };
  };
}
```

Rebuild NixOS and reboot.

## Test the camera

Confirm that both services run:

```bash
systemctl status xps7390-webcam-setup.service xps7390-webcam.service
```

View the camera with mpv:

```bash
mpv av://v4l2:/dev/video57 --profile=low-latency --untimed
```

Applications must select **XPS Front Camera**.

## Image settings

Edit `/etc/xps7390-webcam.conf` as root. Each setting is explained in the file.
The file is read each time the camera turns on, so close the camera in all
applications and open it again to apply a change.

The most useful settings:

- `brightness`: overall brightness (1.0 normal, 1.5 brighter)
- `denoise`: temporal noise reduction strength
- `spatial_denoise`: smoothing of grain within each frame
- `sensor_fps`: 30 (default) doubles the exposure time, as on Windows
- `fps`: output frame rate; lower values use less CPU
- `sharpness`: detail versus visible noise
- `max_gain`: lower values reduce noise but darken dim scenes
- `saturation`: colour intensity
- `flicker`: 50 in Europe, 60 in the Americas, 0 for 1.7x less noise when the
  lights do not cause rolling bands

To test settings without the service, stop it and run the ISP by hand:

```bash
sudo systemctl stop xps7390-webcam
SOFTISP_CONFIG=./my.conf SOFTISP_DEBUG=1 ipu4-softisp /dev/video-ipu4-raw - |
  ffplay -f rawvideo -pixel_format yuyv422 -video_size 1280x720 -
sudo systemctl start xps7390-webcam
```

## Troubleshooting

Read [`docs/troubleshooting.md`](docs/troubleshooting.md). Include the diagnostic output in bug reports:

```bash
./scripts/diagnose.sh > webcam-diagnostics.txt 2>&1
```

Review the file before you attach it. The report includes the computer model and kernel log.

## Remove the driver

```bash
sudo ./uninstall.sh
sudo reboot
```

## Changes in this fork

Camera detection:

- The setup service finds the sensor's media entity by name. The original
  script hard-coded `ov01a10 3-0036`; the I2C bus number differs between
  machines (`2-0036` on some), and the camera was not detected.

Sensor driver (`ov01a10-i346f`):

- Analogue gain is limited to its valid range (1x to 16x). Larger values
  wrap around (8192 acts as 1x), which made the picture very dark.
- A writable horizontal blanking control enables the Windows driver's 30 fps
  mode: twice as long lines, the same 896-line frame. Longer frames made with
  vertical blanking break IPU4P captures (truncated, white frames), but long
  lines do not, so exposure can be twice as long.

Software ISP (`ipu4-softisp`):

- On-demand streaming: the sensor and the privacy LED are on only while an
  application uses the camera.
- 1280×720 output with Malvar-He-Cutler demosaicing, motion-adaptive temporal
  noise reduction, guided-filter spatial noise reduction, defect pixel
  correction, contrast curve, cored sharpening and smoothed chroma.
- Auto exposure changes one sensor control per frame. The driver's group hold
  drops the exposure change when exposure and gain change in the same frame.
- Image settings in `/etc/xps7390-webcam.conf`, read each time the camera
  turns on.

Kernel and installer compatibility:

- The INT346F driver supports both the pre-7.1 `skl_int3472_register_pled()` API
  and the 7.1+ `skl_int3472_register_led()` API, covering Linux 6.18.x and 7.3.x.

Details are in [`docs/architecture.md`](docs/architecture.md) and at the top
of [`softisp/ipu4-softisp.c`](softisp/ipu4-softisp.c).

## Design and source history

Read [`docs/architecture.md`](docs/architecture.md) and [`docs/provenance.md`](docs/provenance.md).
The kernel modules use GPL-2.0-only code. Each source file keeps its original SPDX identifier.

## Contributing

Test changes on the exact supported model. Report the kernel version and complete diagnostics.
Do not submit Dell or Intel firmware, Windows drivers, or other proprietary files.
