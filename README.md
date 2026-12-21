# ME5305-Sisyphus-Table
ME 5305 Project: Sisyphus Table
Ellie Hintzman

Parthiv Keshav
Aiden Theocheung
# Sisyphus Sand Table

## Project Overview

The Sisyphus table is a kinetic sand art installation that uses a moving steel ball to create patterns in a layer of sand. A magnet attached to a motorized carriage beneath the table surface guides the ball, allowing it to draw continuously changing designs.

The system supports two operating modes:

- **Manual Mode:** Two rotary knobs control the ball's X and Y position, allowing the user to create custom paths.
- **Automatic Mode:** The table generates programmed patterns, including a spiral, rose, spirograph, and star. A knob adjusts the drawing speed, and a button cycles through the patterns.

## System Architecture

The project integrates three primary subsystems:

- **Mechanical:** A CoreXY gantry and belt-driven carriage move a magnet beneath the table surface.
- **Electrical:** A custom-designed PCB houses the STM32 microcontroller, stepper motor drivers, power regulation, and user-input connections.
- **Firmware:** Embedded C coordinates system operation, reads user inputs, generates motion commands, and controls the stepper motors.

## Mechanical Design

The motion system uses a CoreXY configuration with two NEMA 17 stepper motors and a system of tensioned belts. The motors work together to position a magnetic carriage beneath the sand surface.

The magnet couples with a steel ball above the table, allowing the ball to follow the carriage without a mechanical connection through the table surface.

## PCB and Electronics

A custom PCB was designed in Autodesk Fusion Electronics to integrate the microcontroller, motor drivers, power circuitry, and user interfaces.

The board uses an STM32G431RBT6 microcontroller and two TMC2209 stepper motor drivers. The PCB was designed to consolidate the system's electrical connections and provide a central interface between the firmware and hardware.

## Firmware

The firmware was developed in Embedded C using STM32CubeIDE. A finite state machine manages initialization, homing, manual operation, automatic pattern generation, and fault handling.

Manual inputs are read through the microcontroller's ADC, while automatic paths are generated using CORDIC-based calculations. Motion commands are translated into CoreXY motor movements to control the magnetic carriage.


## Project Information

ME 5305 – Mechatronics 3
California Polytechnic State University, San Luis Obispo
Fall 2026

## Repository Contents

- `Firmware/` – STM32 firmware project and source code
- `Hardware/` – PCB design files, schematics, and manufacturing outputs
- `Images/` – Project photographs and documentation
