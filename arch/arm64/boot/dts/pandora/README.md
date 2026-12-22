# Xiaomi 17 Pro (`pandora`)

| | |
| --- | --- |
| Device | Xiaomi 17 Pro |
| SoC | Snapdragon 8 Elite Gen 5 (sm8850); `soc.dtsi`, a copy of popsicle's |
| State | Never started on a pandora. Written on 2026-12-22 from public sources only, to be tried first from RAM (`fastboot boot`). |

The Xiaomi 17 Pro is the Xiaomi 17 Pro Max's (popsicle) sister: one SoC, one memory map, the same main touch controller
and backlight. What differs is the panels, the rear screen and its touch controller, and the cameras.

## Where the values come from

[data-a-live](https://github.com/yechenan/data-a-live) ran iOS 16 on a pandora (2026-10) and wrote down what it read off
that phone: `device/DT_FINDINGS.md`, `PLAN.md`, `wsl/pandora_*.c`. Each section of `board.dts` names its source there.
No value was read off a pandora for this package.

| What | pandora (data-a-live) | popsicle | Here |
| --- | --- | --- | --- |
| Main panel | q200 42 02 0a, DSC command mode, 1220 x 2656, 120 Hz | p2 42 02 0a (or 0d 0b), 1200 x 2608 | the same driver; GOP size from the UEFI build |
| Framebuffer | 0xfc800000, stride 4880 | 0xfc800000, stride 4800 | told apart by `dt-model` |
| Backlight | DCS 0x51, 2 bytes MSB first, 7..0x1554 | the same | `backlight { }` as popsicle |
| Main touch | Synaptics S3910, SPI 0x1a80000, IRQ 158, reset 66, avdd 117 | the same | `touch-s3910` |
| Keys | PON 0x1300 (PMK8850), volume up TLMM 101 | the same | `buttons-pmic` |
| GPU | Adreno 840, zap at 0x9959a000 | the same | `gpu-gen8` |
| Rear screen | q200 42 06 0a, 572 x 904 at 0xfd45c600, FocalTech touch on spi@1988000 (IRQ 201, reset 185) | 596 x 976 at 0xfd3f0400, Goodix GT9615 on the same bus and pins | off |
| Speakers | CS35L43 at 0x40 / 0x42, I2C 0x1980000 (GPIO 64/65), resets 10 / 54, TDM GPIO 122-125 | the same | off until the modem's feature (it carries the audio DSP) is checked |
| Wi-Fi | "cnss-peach", PCIe ID 0x110e | peach | off, to compare |
| Cameras, haptics, flash LED | not in data-a-live | popsicle's parts | off |

## What a pandora owner can read (read only, from HyperOS with root)

```sh
adb shell getprop ro.product.device                         # pandora
adb shell cat /sys/firmware/devicetree/base/model; echo      # the loader's dt-model word
adb shell cat /proc/cmdline                                  # the panel: msm_drm.dsi_display0=
adb shell su -c 'cat /sys/firmware/fdt' > pandora.dtb        # the whole tree (never committed)
adb shell su -c 'cat /proc/iomem' > pandora-iomem.txt        # free RAM for the payload at 0xe0600000
adb shell su -c 'cat /sys/kernel/debug/gpio' > pandora-gpio.txt
```

## Notes

Tried on no phone. The first run is the boot menu alone from RAM; the plan for a tester is in the port's notes.
