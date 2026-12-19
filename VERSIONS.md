# LAKRobo6 Versions

| Version | Date | Description | Firmware | Base Mechanics |
|---|---|---|---|---|
| **v1.0.0** | 2026-12-19 | Initial standalone LAKRobo6 release with custom STM32F103VET6 control firmware, cleaned repository structure, and updated documentation | `LAKRobo6_STM32F103VET6_Firmware` | Derived from PAROL6 V1.1 (CERN-OHL-S-2.0) |

## Notes

- Mechanical STL parts, BOM hardware (screws, belts, bearings, gearboxes, NEMA 17 steppers), print table, and assembly PDF manuals match the base 6-axis mechanical geometry.
- Control electronics and firmware are customized for **STM32F103VET6** with 6 external stepper drivers (shared enable pairs) and 6 limit/inductive sensors. See [README.md](README.md) for pinout and serial commands.
