# ESP32-Based Multi-Modal Edge Motor Health Analyzer

## Introduction
Electric motors—especially single-phase induction motors—are the workhorses of small factories, workshops, water-pumping systems, and commercial facilities. Because many of these environments lack automated maintenance systems, motors are typically run until they fail from overheating, bearing wear, mechanical imbalance, or sustained electrical overload. Unplanned breakdowns lead to costly downtime, ruined windings, and safety hazards.

The **ESP32-Based Multi-Modal Edge Motor Health Analyzer** is a standalone, offline diagnostic device built to catch early signs of motor stress directly on the edge. Rather than relying on cloud servers or expensive industrial PLCs, it continuously samples **current, vibration, and temperature** locally, evaluates motor condition in real time, and alerts the operator immediately through an onboard color display, status LEDs, and a buzzer.

---

## System Framework

### 1. Hardware Architecture
* **Core Controller:** ESP32-WROOM-32 dual-core microcontroller handling sensor acquisition, signal processing, fault classification, and UI updates.
* **Primary Current Channel:** SCT-013 split-core current transformer (with a 22 Ω burden resistor and 1.65 V midpoint bias) read via an **ADS1115** 16-bit ADC (`I2C`, address `0x48`) for high-resolution RMS current sensing.
* **Secondary Current Cross-Check:** **ACS712** Hall-effect sensor (5 V supply, resistor-divided down to ≤3.3 V) routed to ESP32 `GPIO 39 (VN / ADC1_CH3)` to cross-verify current readings.
* **Vibration & Motion Sensing:** **MPU-6050** 3-axis accelerometer/gyroscope (`I2C`, address `0x68`) sharing `GPIO 21 (SDA)` and `GPIO 22 (SCL)` to detect abnormal vibration and mechanical imbalance.
* **Thermal Monitoring:** **DS18B20** digital temperature probe (`1-Wire` on `GPIO 4` with a 4.7 kΩ pull-up resistor) to track winding or casing heat buildup.
* **Local Display & Alerts:**
  * **ILI9341** 320×240 SPI TFT display (`SCK → GPIO 18`, `MOSI → GPIO 23`, `CS → GPIO 5`, `DC → GPIO 2`, backlight `LED → +3.3 V` via 100 Ω resistor)
  * **Status LEDs:** Green (`GPIO 25` — Motor OK), Yellow (`GPIO 26` — Warning), Red (`GPIO 27` — Fault)
  * **Audible Alarm:** 5 V buzzer driven through a `2N2222` NPN transistor (`GPIO 32`)

### 2. Signal Processing & Edge Logic
* **Multi-Modal Data Acquisition:** Reads electrical load, mechanical vibration, and temperature concurrently so single-sensor noise does not trigger false alarms.
* **On-Device Threshold & State Logic:** Processes sampled values locally on the ESP32 and classifies operating condition into three clear states (**OK**, **WARNING**, **FAULT**) with immediate visual and audible feedback.
* **Offline Reliability:** Runs fully standalone with zero dependency on Wi-Fi, cellular networks, or external servers.

### 3. Repository Structure
* `firmware/` — ESP32 Arduino firmware sketches
* `hardware/kicad/` — Custom two-layer PCB schematics and layout files
* `hardware/schematic/` — Exported system schematic PDF and JPEG
* `hardware/Fabrication and gabers/` — Production Gerber files
* `images/` — Benchtop test-bed photos and PCB renders
* `read.me/README_Proper.docx` — Extended documentation draft

---

## Societal Impact
* **Preventing Downtime for SMEs and Utilities:** Gives small workshops, agro-processing units, and water-pumping stations an affordable early-warning tool so they can schedule maintenance before a motor burns out completely.
* **Lowering Repair & Replacement Costs:** Catching overload, misalignment, or overheating early reduces rewinding expenses, minimizes wasted electricity from struggling motors, and extends equipment lifespan.
* **Improving Workplace Safety:** Real-time fault alerts (visual + audible) reduce the risk of electrical fires, sudden mechanical seizure, and unsafe manual inspection of hot or vibrating machinery.
* **Accessible Local Innovation:** Built with widely available, low-cost components and open KiCad/ESP32 tooling, the design makes predictive maintenance practical in regions where imported industrial monitoring suites are prohibitively expensive or difficult to service.
* **Offline & Resilient Operation:** Because all diagnostics run on the edge without requiring continuous internet connectivity or subscription fees, the system remains dependable in off-grid or low-connectivity industrial environments.
