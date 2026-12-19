<p align="center">
  <img src="Images/img3.png" alt="LAKRobo6 6-axis desktop robot arm" width="100%">
</p>

<h1 align="center">LAKRobo6</h1>

<p align="center">
  <b>6-axis 3D-printed desktop robot arm powered by STM32F103VET6.</b><br>
  Custom STM32F103VET6 control hardware and firmware built on the open-source PAROL6 mechanical platform.
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/hardware-CERN--OHL--S--2.0-143952?style=flat-square" alt="Hardware licence"></a>
  <img src="https://img.shields.io/badge/MCU-STM32F103VET6-143952?style=flat-square" alt="MCU STM32F103VET6">
  <img src="https://img.shields.io/badge/framework-PlatformIO%20%2F%20Arduino-143952?style=flat-square" alt="PlatformIO Arduino">
</p>

<div align="center">

| **6 axes** | **408 mm** | **0.5 to 1 kg** | **0.1 mm** | **STM32F103VET6** |
|:-:|:-:|:-:|:-:|:-:|
| stepper motors | reach | payload | repeatability | controller MCU |

</div>

## Overview

**LAKRobo6** (`LAKRobo6-Firmware`) is a standalone 6-DOF desktop robotic arm repository customized for an **STM32F103VET6** control board. It keeps the proven 3D-printed mechanical design, BOM, print settings, and assembly manuals (derived from PAROL6 under CERN-OHL-S-2.0) while replacing the original controller electronics and firmware with a custom PlatformIO-based STM32F103VET6 firmware.

## Repository Structure

| Folder / File | Description |
|---|---|
| [`LAKRobo6_STM32F103VET6_Firmware/`](LAKRobo6_STM32F103VET6_Firmware/) | PlatformIO firmware for STM32F103VET6 (`src/`, `test_usb/`, `build_output/`) |
| [`STL/`](STL/) | 3D-printable mechanical parts, small print bed replacements, and gripper mounts |
| [`BOM/`](BOM/) | Bill of materials and reference images |
| [`Building instructions/`](Building%20instructions/) | Mechanical assembly manuals (PDF) and printing notes |
| [`Print table/`](Print%20table/) | Recommended print settings per part |
| [`lakrobo6_description/`](lakrobo6_description/) | URDF/MuJoCo simulation model guide and previews |
| [`Extras/`](Extras/) | Optional Leap Motion control scripts |
| [`en.stsw-link009.zip`](en.stsw-link009.zip) | ST-Link USB driver package for Windows |
| [`NOTICE.md`](NOTICE.md) | Upstream attribution and modification log |
| [`VERSIONS.md`](VERSIONS.md) | Release notes and version overview |

## STM32F103VET6 Firmware

Firmware lives in [`LAKRobo6_STM32F103VET6_Firmware/`](LAKRobo6_STM32F103VET6_Firmware/) and uses PlatformIO (`ststm32`, `genericSTM32F103VE`, Arduino framework) with USB CDC serial (`115200` baud) and a `25 kHz` `TIM2` hardware timer step generator.

### Pin Mapping (`src/iodefs.h`)

| Joint | STEP | DIR | EN (shared pair) | Limit Sensor |
|---|---|---|---|---|
| J1 | `PB5` | `PB8` | `PB4` (`EN_PAIR_1_2`) | `PE6` |
| J2 | `PB9` | `PE0` | `PB4` (`EN_PAIR_1_2`) | `PE5` |
| J3 | `PD3` | `PD4` | `PD0` (`EN_PAIR_3_4`) | `PE4` |
| J4 | `PD1` | `PD2` | `PD0` (`EN_PAIR_3_4`) | `PE3` |
| J5 | `PC11` | `PC12` | `PC9` (`EN_PAIR_5_6`) | `PE2` |
| J6 | `PA15` | `PC10` | `PC9` (`EN_PAIR_5_6`) | `PE1` |

- **Status LED:** `PC13` (300 ms blink with 8 MHz HSE crystal / 80 ms on HSI fallback)
- **Debug / Flash:** SWD (`PA13`/`PA14`) via ST-Link; JTAG is disabled in software to free `PA15`, `PB3`, `PB4`
- **USB CDC:** `PA12` is pulsed LOW for 250 ms at boot for clean Windows USB re-enumeration
- **Default Polarity:** `EN_ACTIVE_LEVEL = LOW`, `LIMIT_INPUT_MODE = INPUT_PULLUP`, `LIMIT_ACTIVE_STATE = LOW`
- **Default Homing Order:** `J3 -> J2 -> J6 -> J5 -> J4 -> J1`

### Build & Flash

```bash
cd LAKRobo6_STM32F103VET6_Firmware
pio run -e genericSTM32F103VE
pio run -e genericSTM32F103VE -t upload
```

To build the standalone USB CDC test firmware:

```bash
pio run -e test_usb
```

Post-build exports `.bin` and `.hex` to `LAKRobo6_STM32F103VET6_Firmware/build_output/` (`LAKRobo6_STM32F103VET6.bin`, `LAKRobo6_STM32F103VET6.hex`).

### USB Serial Protocol

On boot, the controller prints:

```text
LAKRobo6 STM32F103VET6 READY
```

| Command | Description |
|---|---|
| `$MJ,j1,j2,j3,j4,j5,j6,speed` | Direct coordinated joint move (degrees, speed %) |
| `G0 J1=... J2=... J3=... J4=... J5=... J6=... F...` | G-code style coordinated joint move |
| `G28 [F...]` | Run multi-axis homing sequence |
| `M114` / `STATUS` / `S` | Report positions, limit sensor states, and enable state |
| `M17` / `M18` (`M84`) | Enable / disable stepper motors |
| `M112` / `M999` | Emergency stop / clear E-stop |
| `$DWELL,ms` / `G4 P<ms>` | Pause execution |
| `$CFG,STEPS,...` | Set steps per degree for J1–J6 |
| `$CFG,DIR,...` | Set direction invert flags (0/1) for J1–J6 |
| `$CFG,LIMINV,...` | Set limit invert flags (0/1) for J1–J6 |
| `$CFG,LEVEL,en,limit` | Set enable & limit active logic levels (0=LOW, 1=HIGH) |
| `$CFG,ACCEL,acc,maxSteps` | Set acceleration and max step rate cap |
| `$CFG,HOME,backoffDeg,timeoutMs[,speedPct]` | Configure homing backoff and speed |
| `$CFG,SPEED,...` | Set max speed (steps/s) for J1–J6 |
| `$CFG,HORDER,...` | Set homing sequence order (1–6) |

## Safety, Liability & Disclaimer

> [!WARNING]
> THIS PROJECT INVOLVES LETHAL VOLTAGES AND OTHER SERIOUS HAZARDS THAT CAN CAUSE SEVERE INJURY. READ [SAFETY_WARNING_AND_DISCLAIMER.md](SAFETY_WARNING_AND_DISCLAIMER.md) IN FULL BEFORE USING ANY PROJECT FILES. YOU USE THIS PROJECT ENTIRELY AT YOUR OWN RESPONSIBILITY.

## Attribution & Licensing

The mechanical hardware files (`STL/`, `BOM/`, `Building instructions/`, `Print table/`, `lakrobo6_description/`) are derived from **PAROL6** by Source Robotics / Petar Crnjak and remain under the [CERN Open Hardware Licence Version 2 - Strongly Reciprocal (CERN-OHL-S-2.0)](LICENSE). See [NOTICE.md](NOTICE.md) for full attribution and modification details.
