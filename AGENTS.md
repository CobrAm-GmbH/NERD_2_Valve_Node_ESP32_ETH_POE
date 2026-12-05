# AGENTS.md — N.E.R.D. 2 Valve Node ESP32 Ethernet/PoE

## Project overview

This repository contains the ESP32-S3 Valve Node firmware
for the N.E.R.D. 2 Advanced Watermakers Controller.

Developed by CobrAm GmbH / BlueGold Watermakers.

Hardware:
- ESP32-S3
- W5500 SPI Ethernet interface
- TMC2209 stepper motor driver
- Motorized watermaker pressure regulation valve
- ESP-IDF 5.5.4

The node communicates with the ESP32-P4 controller
through Ethernet.

## Firmware baseline

The imported firmware is based on the validated
Valve Node v1.0.1 implementation.

Preserve all existing functionality.

Do not modify working code without explicit authorization.
Avoid unrelated refactoring, dependency upgrades,
or changes to formatting.

The imported source is a reference baseline.
Do not claim that a new build or release has passed
hardware validation without physical testing.

## Valve mechanics

Current firmware parameters:

- MAX_TURNS = 6.5
- HOME_OVERRUN_TURNS = 1.0
- STALLGUARD_DISABLE_PRESSURE_BAR = 20.0

Startup homing:
- Open the valve until the mechanical reference is detected.
- Use StallGuard according to the existing pressure logic.
- Reset the position counter at the open reference.
- Close 0.50 turns from the open stop.

Do not modify:
- Maximum valve travel
- Step count calibration
- Homing sequence
- StallGuard thresholds and behavior
- Movement speeds
- Motor current configuration
- Position reference handling

without explicit authorization.

The firmware must not be assumed compatible with
different valve mechanics without physical verification.

## Pressure-aware homing

Version v1.0.1 includes pressure-aware StallGuard handling.

Preserve the current behavior around the 20 bar threshold.

Do not bypass safety-related movement restrictions
or alter high-pressure handling without approval.

## Ethernet communication

Preserve:
- W5500 GPIO assignments
- Static IP configuration
- HTTP API endpoints
- JSON data formats
- Valve position commands
- Status reporting
- Communication error handling

The ESP32-P4 controller is the network client.

Do not introduce RS485 or Modbus communication unless
explicitly requested.

## Safety-critical restrictions

The Valve Node operates equipment associated with
high-pressure reverse-osmosis watermakers.

Incorrect movement can cause excessive pressure
or mechanical damage.

Never remove:
- Movement limits
- Homing protections
- Pressure-related safeguards
- Error handling
- Motor control interlocks

Do not flash hardware or command valve movement
without explicit user authorization.

## Development workflow

Before changing firmware:
1. Inspect relevant source files.
2. Explain the proposed modification.
3. Identify safety implications.
4. Preserve existing interfaces.
5. Apply minimal, reversible changes.

After changing firmware:
1. Review the Git diff.
2. Build with ESP-IDF 5.5.4.
3. Report build results.
4. Verify compatibility with the P4 controller.
5. Require physical validation before release.

## Git and documentation

- Preserve the imported production baseline.
- Use descriptive commit messages.
- Do not rewrite production history.
- Do not publish without explicit approval.
- Do not archive or delete other repositories automatically.
- Keep documentation consistent with verified behavior.

The repository is initially PRIVATE.
