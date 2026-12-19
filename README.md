<p align="center">
  <img src="Images/img3.png" alt="LAKRobo6 6-axis desktop robot arm" width="100%">
</p>

<h1 align="center">LAKRobo6</h1>

<p align="center">
  <b>6-axis 3D-printed desktop robot arm with multi-MCU STM32 firmware (STM32F103 / STM32F407).</b><br>
  Modular PlatformIO control firmware built on the open-source PAROL6 mechanical platform.
</p>

<p align="center">
  <a href="LICENSE"><img src="https://img.shields.io/badge/hardware-CERN--OHL--S--2.0-143952?style=flat-square" alt="Hardware licence"></a>
  <img src="https://img.shields.io/badge/MCU-STM32F103%20%7C%20STM32F407-143952?style=flat-square" alt="MCU STM32F103 / STM32F407">
  <img src="https://img.shields.io/badge/framework-PlatformIO%20%2F%20Arduino-143952?style=flat-square" alt="PlatformIO Arduino">
</p>

<div align="center">

| **6 axes** | **408 mm** | **0.5 to 1 kg** | **0.1 mm** | **STM32F103 / F407** |
|:-:|:-:|:-:|:-:|:-:|
| stepper motors | reach | payload | repeatability | controller MCU |

</div>

## Overview

**LAKRobo6** (`LAKRobo6-Firmware`) is a standalone 6-DOF desktop robotic arm repository with modular **PlatformIO multi-MCU firmware** supporting **STM32F103VET6** (default) as well as **STM32F407VET6 / STM32F407VGT6**. It keeps the proven 3D-printed mechanical design, BOM, print settings, and assembly manuals (derived from PAROL6 under CERN-OHL-S-2.0) while providing a clean, real-time, safety-hardened stepper controller architecture.

## Repository Structure

| Folder / File | Description |
|---|---|
| [`LAKRobo6_STM32F103VET6_Firmware/`](LAKRobo6_STM32F103VET6_Firmware/) | Multi-MCU PlatformIO firmware (`include/boards/`, `src/`, `test_usb/`, `build_output/`) |
| [`STL/`](STL/) | 3D-printable mechanical parts, small print bed replacements, and gripper mounts |
| [`BOM/`](BOM/) | Bill of materials and reference images |
| [`Building instructions/`](Building%20instructions/) | Mechanical assembly manuals (PDF) and printing notes |
| [`Print table/`](Print%20table/) | Recommended print settings per part |
| [`lakrobo6_description/`](lakrobo6_description/) | URDF/MuJoCo simulation model guide and previews |
| [`Extras/`](Extras/) | Optional Leap Motion control scripts |
| [`en.stsw-link009.zip`](en.stsw-link009.zip) | ST-Link USB driver package for Windows |
| [`NOTICE.md`](NOTICE.md) | Upstream attribution and modification log |
| [`VERSIONS.md`](VERSIONS.md) | Release notes and version overview |

## Firmware Architecture (`v2.0.0`)

```text
LAKRobo6_STM32F103VET6_Firmware/
├── platformio.ini                 # Multi-MCU environments (F103VE, F407VE, F407VG, USB tests)
├── build_hex_bin.py               # Exports <BOARD>.bin / <BOARD>.hex to build_output/
├── include/
│   ├── config.h                   # Firmware metadata, defaults & safety constants
│   ├── board_config.h             # Board selector via -DBOARD_... build flags
│   └── boards/
│       ├── board_stm32f103ve.h    # STM32F103VET6 (72 MHz, 25 kHz step timer)
│       ├── board_stm32f407ve.h    # STM32F407VET6 (168 MHz, 50 kHz step timer, FPU)
│       └── board_stm32f407vg.h    # STM32F407VGT6 (168 MHz, 50 kHz step timer, FPU)
├── src/
│   ├── hal/hal_mcu.*              # Clock (F1/F4), fast BSRR GPIO, IWDG, Flash storage
│   ├── config_store/              # Runtime config + CRC32 Flash persistence
│   ├── safety/                    # State machine, debounced limits, E-stop, non-blocking dwell
│   ├── motion/                    # Coordinated 6-axis Bresenham + trapezoidal accel/decel
│   ├── homing/                    # Multi-stage homing with strict timeout fault handling
│   ├── protocol/                  # Zero-heap fixed-buffer serial parser
│   └── main.cpp                   # Thin entry point & non-blocking superloop
└── test_usb/test_usb.cpp          # Multi-MCU USB CDC smoke test
```

### Default Pin Mapping (`include/boards/board_stm32f103ve.h`)

| Joint | STEP | DIR | EN (shared pair) | Limit Sensor |
|---|---|---|---|---|
| J1 | `PB5` | `PB8` | `PB4` (`EN_PAIR_1_2`) | `PE6` |
| J2 | `PB9` | `PE0` | `PB4` (`EN_PAIR_1_2`) | `PE5` |
| J3 | `PD3` | `PD4` | `PD0` (`EN_PAIR_3_4`) | `PE4` |
| J4 | `PD1` | `PD2` | `PD0` (`EN_PAIR_3_4`) | `PE3` |
| J5 | `PC11` | `PC12` | `PC9` (`EN_PAIR_5_6`) | `PE2` |
| J6 | `PA15` | `PC10` | `PC9` (`EN_PAIR_5_6`) | `PE1` |

- **Status LED:** `PC13` on F103VE, `PA6` on F407VE, `PD12` on F407VG (blink rate indicates clock/state)
- **Debug / Flash:** SWD (`PA13`/`PA14`) via ST-Link; JTAG disabled automatically on F103 to free `PA15`/`PB3`/`PB4`
- **USB CDC:** `PA12` soft re-enumeration pulse enabled on F103 only; OTG_FS used natively on F407
- **Default Polarity:** `EN_ACTIVE_LEVEL = LOW`, `LIMIT_INPUT_MODE = INPUT_PULLUP`, `LIMIT_ACTIVE_STATE = LOW`
- **Default Homing Order:** `J3 -> J2 -> J6 -> J5 -> J4 -> J1`

### Build & Flash (Switching MCU Targets)

```bash
cd LAKRobo6_STM32F103VET6_Firmware

# STM32F103VET6 (default)
pio run -e genericSTM32F103VE
pio run -e genericSTM32F103VE -t upload

# STM32F407VET6 (168 MHz, 512 KB Flash, FPU)
pio run -e genericSTM32F407VET6
pio run -e genericSTM32F407VET6 -t upload

# STM32F407VGT6 (168 MHz, 1 MB Flash, FPU)
pio run -e genericSTM32F407VGT6
pio run -e genericSTM32F407VGT6 -t upload

# Standalone USB CDC smoke test
pio run -e test_usb
pio run -e test_usb_f407ve
```

> [!NOTE]
> For STM32F407 boards using a **25 MHz crystal** instead of 8 MHz, add `-D BOARD_HSE_HZ=25000000UL` to the corresponding environment's `build_flags` in `platformio.ini`, and verify the pin mapping in `include/boards/board_stm32f407ve.h` (or `board_stm32f407vg.h`) matches your PCB before powering motors.

Post-build exports `<BOARD>.bin` and `<BOARD>.hex` to `LAKRobo6_STM32F103VET6_Firmware/build_output/`.

### USB Serial Protocol (`PROTOCOL 2`)

On boot, the controller prints:

```text
LAKRobo6 STM32F103VET6 READY (FW 2.0.0, CFG=DEFAULT)
```

| Command | Description |
|---|---|
| `$MJ,j1,j2,j3,j4,j5,j6[,speed]` | Coordinated joint move (degrees, speed % default 100%) |
| `G0 J1=... ... F...` | G-code style coordinated joint move (partial axes allowed) |
| `G90` / `G91` | Absolute / relative positioning mode |
| `G28 [F...]` | Multi-axis homing sequence (debounced, strict timeout fault) |
| `M114` / `STATUS` / `S` | Report positions, limits, EN, `STATE`, `HOMED` mask & active `ERR` |
| `M115` | Report firmware version, board, MCU family, CPU Hz, FPU & timer Hz |
| `M119` | Report debounced endstop/limit states |
| `M400` | Check completion (`OK` if idle, `BUSY` otherwise) |
| `M17` / `M18` (`M84`) | Enable / disable stepper motors (`M17` requires `M999` after E-stop/fault) |
| `M112` / `M999` | Emergency stop / clear E-stop or fault |
| `$DWELL,ms` / `G4 P<ms>` | Non-blocking dwell (E-stop & status remain responsive) |
| `$CFG,STEPS,...` | Set steps per degree for J1–J6 |
| `$CFG,SPEED,...` | Set max speed (steps/s) for J1–J6 |
| `$CFG,ACCEL,acc,maxSteps` | Set trapezoidal acceleration (steps/s²) and max step rate cap |
| `$CFG,DIR,...` | Set direction invert flags (0/1) for J1–J6 |
| `$CFG,LIMINV,...` | Set limit invert flags (0/1) for J1–J6 |
| `$CFG,HDIR,...` | Set homing direction (`-1`/`1`) for J1–J6 |
| `$CFG,HORDER,...` | Set homing sequence order (1–6) |
| `$CFG,LIMITS,min1,max1,...,min6,max6` | Set software joint limits (deg) |
| `$CFG,LEVEL,en,limit` | Set enable & limit active logic levels (0=LOW, 1=HIGH) |
| `$CFG,HOME,backoffDeg,timeoutMs[,speedPct]` | Configure homing backoff and speed |
| `$CFG,HLIM,0\|1` | Enable/disable hardware limit stop during normal moves |
| `$CFG,REQHOME,0\|1` | Require `G28` homing before allowing motion commands |
| `$CFG,WDG,timeoutMs` | Host comms heartbeat timeout while moving (`0` = disabled) |
| `$CFG,SHOW` / `$CFG,SAVE` / `$CFG,LOAD` / `$CFG,RESET` | Inspect / persist (Flash + CRC32) / reload / reset config |

## Safety, Liability & Disclaimer

> [!WARNING]
> THIS PROJECT INVOLVES LETHAL VOLTAGES AND OTHER SERIOUS HAZARDS THAT CAN CAUSE SEVERE INJURY. READ [SAFETY_WARNING_AND_DISCLAIMER.md](SAFETY_WARNING_AND_DISCLAIMER.md) IN FULL BEFORE USING ANY PROJECT FILES. YOU USE THIS PROJECT ENTIRELY AT YOUR OWN RESPONSIBILITY.

## Attribution & Licensing

The mechanical hardware files (`STL/`, `BOM/`, `Building instructions/`, `Print table/`, `lakrobo6_description/`) are derived from **PAROL6** by Source Robotics / Petar Crnjak and remain under the [CERN Open Hardware Licence Version 2 - Strongly Reciprocal (CERN-OHL-S-2.0)](LICENSE). See [NOTICE.md](NOTICE.md) for full attribution and modification details.
