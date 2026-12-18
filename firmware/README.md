# Industrial Ultrasonic Measurement Device Firmware (ESP32-S3)

![Pipeline Status](https://gitlab.com/ajguevaragamboa/ultrasonic-sensor-firmware/badges/main/pipeline.svg)
![Target](https://img.shields.io/badge/Target-ESP32--S3%20(Dual--Core)-blue.svg)
![Framework](https://img.shields.io/badge/ESP--IDF-v6.1%20%7C%20CI%20Latest-green.svg)
![Memory](https://img.shields.io/badge/Runtime%20Allocation-Zero%20Malloc-orange.svg)

Deterministic, dual-core embedded C firmware for a handheld **industrial ultrasonic condition-monitoring and leak-detection instrument**, engineered on **ESP-IDF** for the **ESP32-S3** microcontroller (Xtensa LX7 @ 160 MHz, FPU32, 16 MB Flash, 8 MB PSRAM).

---

## 1. System Overview & End-to-End Signal Chain

Mechanical wear (bearing degradation), pressurized gas leaks, and electrical partial discharges emit high-frequency ultrasound in the **20 kHz - 80 kHz** band before audible noise or thermal failure occurs. This instrument captures inaudible ultrasonic emissions, quantifies acoustic severity in calibrated decibels (**dB**), and downconverts the ultrasonic band into audible feedback for operator headphones.

**End-to-End Hardware-to-Firmware Pipeline:**
1. **Ultrasonic Transduction & Analog Conditioning (Hardware):** A **40 kHz** resonant MEMS microphone (`IM73A135V01`) captures airborne/structure-borne ultrasound. A differential `OPA2392DR` analog front-end rejects low-frequency audible plant noise (`fHP = 8,899 Hz`, `fLP = 97,086 Hz`) and applies **+5.56 dB** passband gain. Reference schematic: [`docs/hardware/Schematic_Ultrasonic_Sensor_v1.pdf`](docs/hardware/Schematic_Ultrasonic_Sensor_v1.pdf).
2. **1 MSPS DMA Digitization (`sensor_acq`):** An external 12-bit SAR ADC (`ADS7042IDCUR`) samples the conditioned signal at **1.0 MSPS** over isolated `SPI2_HOST` DMA (`20 MHz` SCLK) into a static `4,096-sample` ring buffer.
3. **Real-Time FPU32 DSP & Demodulation (`dsp_audio_engine`):** Single-precision FPU32 routines compute calibrated RMS sound pressure level (**dB**), classify equipment health (**GOOD / WARN / BAD** with hysteresis), and downconvert the 40 kHz band into an audible **16 kHz** audio stream via **Heterodyne** mixing or **Envelope** detection.
4. **Operator Interface & Telemetry (`display_ui`, `board_bsp`, `cli_service`):** Real-time severity bar graphs render on a **2.8-inch ILI9341 TFT** (`SPI3_HOST`), demodulated audio drives a **62.5 kHz** LEDC PWM headphone stage, a **DS3231MZ** RTC provides timestamps, and a zero-allocation UART CLI supports laboratory calibration.

---

## 2. Layered Software Architecture

The firmware is partitioned into **9 decoupled components** enforcing strict unidirectional dependencies and static compile-time memory allocation:

- `app_types`: System-wide enumerations (`app_status_t`, `app_condition_t`, `app_audio_mode_t`), defensive validation macros, and centralized hardware pinout (`board_pinout.h`).
- `sensor_acq`: High-throughput acquisition pipeline for the external **ADS7042IDCUR** 12-bit SAR ADC over `SPI2_HOST` DMA (`20 MHz` SCLK, `1 MSPS`), backed by a **4,096-sample static ring buffer** and static binary semaphore.
- `dsp_audio_engine`: Hardware FPU32 single-precision RMS and dB calculation (`uint64_t` squared-energy accumulator), Exponential Moving Average (EMA) smoothing, hysteresis threshold evaluation, and **16 kHz** audible demodulation (**Heterodyne** mixer and **Envelope** detector).
- `display_ui`: Hardware-agnostic UI state machine (`METER`, `CONFIG`, `DIAGNOSTICS` views) with a **20-segment bar graph**, microsecond frame-rate throttling, and bounded-timeout mutex protection.
- `board_bsp`: Low-level peripheral drivers for **ILI9341** TFT (`SPI3_HOST` @ 26 MHz, write-only), **DS3231MZ** RTC (`I2C0` @ 400 kHz), **LEDC** PWM audio stage (`62.5 kHz`, 10-bit), and quadrature rotary encoder / pushbuttons (`4 ms` firmware debounce).
- `config_manager`: Non-volatile Flash persistence (**NVS**) with strict mathematical bounds checking and automatic fallback to safe factory defaults.
- `cli_service`: Zero-allocation UART command-line interface for laboratory calibration and diagnostics (`STATUS`, `GET CFG`, `SET WARN`, `SET BAD`, `SET CAL`, `SET AUDIO`, `SET GAIN`, `FACTORY RESET`).
- `app_controller`: Lifecycle orchestrator with reverse-order partial teardown and static FreeRTOS worker task (`usm_ctrl_task`, `xTaskCreateStatic`).
- `testbench`: Built-in 4-stage automated verification suite validating defensive API boundaries, CLI/NVS fuzzing, dual-core (`Core 0` vs. `Core 1`) lock contention, and a 10,000-cycle memory leak soak test.

---

## 3. Real-Time Concurrency, Determinism & Fault Handling

- **DMA-Decoupled Acquisition vs. Control Loop Timing:** At `1.0 MSPS` (`1 us/sample`), the `4,096-sample` static ring buffer provides a **`4.096 ms` hardware-to-software buffering window**. Because `SPI2_HOST` transfers samples via DMA bursts while the worst-case DSP/UI control iteration completes in **`2.26 ms`**, the consumer task drains the ring buffer nearly **2x faster** than the worst-case fill window (`OVR=0`).
- **Static Allocation & Deadlock Prevention:** All RTOS tasks (`16,384-byte` static stack via `xTaskCreateStatic`), semaphores (`xSemaphoreCreateBinaryStatic`), mutexes, and ring buffers reside in `.bss` at link time. UI and configuration locks use bounded `TickType_t` timeouts rather than `portMAX_DELAY` to prevent cross-core deadlocks between `Core 0` and `Core 1`.
- **Graceful Degradation & Defensive Validation:** `config_manager` enforces strict bounds (`WARN < BAD`, gain and calibration limits) on every NVS load, falling back automatically to safe defaults on uninitialized or corrupted flash sectors without aborting boot. `SPI2_HOST` (ADC) and `SPI3_HOST` (TFT) operate on physically isolated SPI buses so display updates never block ADC sampling.
- **Compile-Time Testbench Gating:** The 4-stage automated testbench is gated via `Kconfig` (`main/Kconfig.projbuild`) to allow full self-verification during validation builds and instant-on boot in production builds.

---

## 4. Hardware Pinout & Signal Conditioning Alignment

| Schematic Subsystem | Bus / Peripheral | Net Label | ESP32-S3 GPIO | Electrical & Timing Parameters |
| :--- | :--- | :--- | :--- | :--- |
| External ADC (`ADS7042IDCUR`) | `SPI2_HOST` (FSPI) | `ADC_CS` / `SCLK` / `MISO` | `10` / `12` / `13` | `SCLK` = **20 MHz**, Mode 0, fs = **1.0 MSPS**, tacq = 300 ns |
| Display Stage (`ILI9341` TFT) | `SPI3_HOST` | `TFT_CS` / `DC` / `SCLK` / `MOSI` | `5` / `4` / `6` / `7` | Isolated SPI bus @ **26 MHz**, write-only, no touch controller |
| Display Control | `GPIO` / `PWM` | `TFT_RST` / `TFT_BL_PWM` | `15` / `16` | Active-low reset and PWM backlight control |
| User Controls | `GPIO` Input | `ENC_A` / `ENC_B` / `SW` / `BACK` | `1` / `2` / `3` / `14` | External RC filter (`10 kOhm` + `10 nF`) + **4 ms** firmware debounce |
| RTC & Backup (`DS3231MZ`) | `I2C_NUM_0` / `GPIO` | `SDA` / `SCL` / `RTC_INT` | `8` / `9` / `11` | **400 kHz** *Fast-Mode*, address `0x68`, external **4.7 kOhm** pull-ups |
| Audio Output Stage | `LEDC` PWM | `AUD_PWM` | `17` | **62.5 kHz** carrier (10-bit, mid-scale `512`) -> RC filter and headphone amp |

- **Analog Front-End Compensation:** Calibrated against the differential `OPA2392DR` conditioning chain (fHP = 8,899 Hz, fLP = 97,086 Hz, passband gain **+5.56 dB**) and anti-kickback charge bucket (tau = 20 Ohm x 1.5 nF = 30 ns, settling to 10 tau within the 300 ns SAR aperture).

---

## 5. Empirical Silicon Verification Metrics (ESP32-S3)

Verified on physical **ESP32-S3** hardware (`enable_hardware_spi = false` hardware-in-the-loop verification mode prior to final PCB bring-up):

| Audited Metric | Measured Value | Engineering Significance |
| :--- | :--- | :--- |
| Application Binary Size | `319,152 bytes` (`0x4deb0`) | Occupies **30%** of `1 MB` `factory` partition (**70% free**). |
| Dual-Core Contention (Stage 3) | `Core0=1500 (err=0), Core1=1500 (err=0)` | **3,000 concurrent cross-core operations** with zero synchronization faults. |
| Endurance Soak Test (Stage 4) | `10,000 cycles` passed | Zero resets or Task Watchdog (`TWDT`) triggers. |
| Minimum Free Heap (`MIN_HEAP`) | `343,772 bytes` (pre and post soak) | **0 bytes leaked** across 10,000 continuous DSP/UI cycles. |
| Worst-Case Loop Cycle | `2,260 us` (`2.26 ms`) | Less than 12% worst-case CPU load within a `20 ms` - `50 ms` period. |
| Worker Task Stack Headroom | `1,548 bytes` free (`STK_HWM`) | Measured via `uxTaskGetStackHighWaterMark()` on `16,384-byte` static stack. |
| Bus & Buffer Faults | `OVR=0`, `SPI_ERR=0` | Zero ring-buffer overruns and zero driver errors. |

---

## 6. Build, Flash & Documentation

- **Configure target and build:** `idf.py set-target esp32s3 && idf.py build`
- **Flash and monitor:** `idf.py -p /dev/ttyACM0 flash monitor`
- **Local API docs:** `doxygen Doxyfile`

Online Doxygen API documentation is automatically built and deployed via GitLab CI/CD to **GitLab Pages** on every push to `main`.
