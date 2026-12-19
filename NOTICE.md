# Attribution & Modification Notice

## Upstream Origin

**LAKRobo6** is a hardware and firmware derivative based on the mechanical design, bill of materials, print files, assembly manual, and reference documentation of **PAROL6** by **Source Robotics** / **Petar Crnjak**.

- Original project: `PAROL6-Desktop-robot-arm`
- Original repository: https://github.com/Source-Robotics/PAROL6-Desktop-robot-arm
- Original hardware license: [CERN Open Hardware Licence Version 2 - Strongly Reciprocal (CERN-OHL-S-2.0)](LICENSE)

> This project is independent and is not endorsed by or affiliated with Source Robotics or Petar Crnjak.

## Modifications Made in LAKRobo6

- **Date:** 2026-12-19
- **Author:** khoa-lak
- **Summary of modifications:**
  - Renamed and reorganized the project as a standalone repository (`LAKRobo6-Firmware`).
  - Replaced the original PAROL6 control board firmware with custom **STM32F103VET6** 6-DOF stepper controller firmware (`LAKRobo6_STM32F103VET6_Firmware/`) featuring USB CDC serial protocol, hardware timer stepping (`TIM2`, 25 kHz), 3 shared enable pairs, 6 limit inputs, and configurable homing order.
  - Removed the original PAROL6 control board firmware and test code folders (`PAROL6 control board main software`, `PAROL6 control board test code`) and PlatformIO build cache (`.pio/`).
  - Renamed documentation, firmware ready banner (`LAKRobo6 STM32F103VET6 READY`), build outputs, preview assets, and extras scripts to `LAKRobo6`.
  - Updated `README.md`, `BOM/README.md`, `VERSIONS.md`, `CITATION.cff`, and `lakrobo6_description/README.md` to reflect the STM32F103VET6 hardware and standalone repository structure.
  - Mechanical STL files, print table, and PDF building instructions remain derived from the upstream CERN-OHL-S-2.0 design.

## Licensing

- **Hardware files** (`STL/`, `BOM/`, `Building instructions/`, `Print table/`, `lakrobo6_description/`): licensed under [CERN-OHL-S-2.0](LICENSE).
- **Custom STM32F103VET6 firmware** (`LAKRobo6_STM32F103VET6_Firmware/`): developed by khoa-lak for STM32F103VET6; third-party dependencies (e.g., `waspinator/AccelStepper`) retain their own licenses.
