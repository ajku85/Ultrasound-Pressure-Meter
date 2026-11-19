# Industrial Ultrasonic Measurement System — Hardware Design

## Overview
Hardware architecture, 4-layer PCB layout, and power/analog front-end (AFE) simulations for an industrial ultrasonic sensing instrument designed for predictive machine maintenance and occupational acoustic exposure monitoring.

**Author:** Andrés Guevara Gamboa  
**Institution:** University of Pécs — Faculty of Engineering and Information Technology (BSc Electrical Engineering Diploma Project)  
**Status:** Schematic capture, 4-layer PCB routing, and LTspice power verification completed. Embedded C firmware (ESP-IDF) in active development.

---

## System Architecture & Key Components
The hardware is partitioned into isolated low-noise analog acquisition, power regulation, and high-speed digital processing stages:

* **Microcontroller & Wireless SoC:** `ESP32-S3-WROOM-1-N16R8-M` (Dual-core Xtensa LX7, SPI master interface, DMA data buffering).
* **Acoustic Transducer:** `IM73A135V01` MEMS microphone selected for high-frequency ultrasonic response and high SNR.
* **Analog Front-End (AFE):** `OPA2392DR` precision, low-noise operational amplifier configured for band-pass filtering and signal conditioning prior to digitization.
* **External Analog-to-Digital Converter:** `ADS7042IDCUR` 12-bit, 1 MSPS SAR ADC communicating via high-speed SPI to capture ultrasonic spectral components without aliasing.
* **Power Management:** `TPS7A2028` ultra-low-noise linear regulator (LDO) isolating the analog rails (`3.3V_ANA`) from the `TPS63020` buck-boost digital supply (`3.3V_DIG`).
* **Timekeeping & Diagnostics:** `DS3231MZ` temperature-compensated RTC for deterministic timestamping of acoustic events, paired with an `ILI9341` TFT display interface.

---

## PCB Stackup & Signal Integrity Decisions
Designed in **EasyEDA Pro** as a **4-layer PCB** to ensure electromagnetic compatibility (EMC) and analog signal integrity:

1. **Layer 1 (Top Layer):** High-density component placement, short controlled-impedance SPI traces between the `ADS7042` and `ESP32-S3`, and isolated analog input routing.
2. **Layer 2 (Inner 1 — Solid GND Plane):** Continuous, uninterrupted ground reference plane directly beneath the top signal layer to minimize return-path inductance and crosstalk.
3. **Layer 3 (Inner 2 — Power Plane):** Split power distribution separating clean analog supply rails (`3.3V_ANA`) from digital switching domains (`3.3V_DIG`).
4. **Layer 4 (Bottom Layer):** Low-speed control signals, auxiliary routing, and thermal relief vias.

### Hardware Visuals
![PCB 3D Top View](hardware/pcb_layout/PCB_3D_Top.png)
![PCB 3D Bottom View](hardware/pcb_layout/PCB_3D_Bottom.png)

---

## Verification & Simulation
Before finalizing the layout, the power distribution and rail isolation stages were modeled and verified in **LTspice** (including custom SPICE subcircuits `.sub`/`.lib` and symbols `.asy`):
* **Analog Power Rail (`TPS7A2028`):** Validated ultra-low-noise LDO regulation, output ripple attenuation, and load transient stability for the analog front-end (`3.3V_ANA`).
* **Digital Power Rail (`TPS63020`):** Simulated high-efficiency buck-boost conversion under dynamic digital switching loads (`3.3V_DIG`).
* **Power Path Handover:** Verified seamless power source switching and reverse-current protection without voltage droop during supply transitions.

---

## Repository Structure
* `hardware/schematics/` — Complete schematic in PDF format (`Schematic_Ultrasonic_Sensor_v1.pdf`).
* `hardware/pcb_layout/` — Individual 4-layer copper/drill plots (`PCB_Layers_4L_Stackup.pdf`) and 3D renders.
* `hardware/bom/` — Bill of Materials (`BOM_Ultrasonic_Sensor_v1.csv`).
* `simulations/` — LTspice circuit models (`.asc`), custom symbols (`.asy`), and SPICE libraries (`.sub`/`.lib`).
* `firmware/` — Reserved directory for deterministic C firmware built on **ESP-IDF** (in progress).
