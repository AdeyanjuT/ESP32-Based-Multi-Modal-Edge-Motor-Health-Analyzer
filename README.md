# ESP32-Based Multi-Modal Edge Motor Health Analyzer

## Introduction
Electric motors—especially single-phase induction motors—power small factories, workshops, water-pumping systems, and commercial facilities. Without affordable monitoring tools, these motors are often run until they fail from overheating, abnormal vibration, or electrical overload, leading to costly downtime, damaged windings, and safety hazards.

The **ESP32-Based Multi-Modal Edge Motor Health Analyzer** is a standalone, offline diagnostic device that detects early signs of motor stress directly at the source. Instead of relying on cloud servers or expensive industrial systems, it continuously monitors **current, vibration, and temperature** locally and provides instant alerts through an onboard display, status LEDs, and a buzzer.

---

## System Framework

### Hardware Overview
* **Controller:** ESP32-WROOM-32 dual-core microcontroller for real-time sensing, local analysis, and display control.
* **Current Sensing:** Primary non-invasive current transformer (`SCT-013`) paired with an `ADS1115` 16-bit ADC, backed by an `ACS712` Hall-effect sensor for cross-verification.
* **Vibration & Temperature:** `MPU-6050` accelerometer/gyroscope for mechanical imbalance and vibration, and a `DS18B20` probe for thermal monitoring.
* **Display & Alerts:** `ILI9341` color TFT screen (320×240), three status LEDs (**OK**, **Warning**, **Fault**), and an audible buzzer.

### How It Works
1. **Multi-Modal Sensing:** Electrical load, vibration, and temperature are sampled together so isolated sensor noise does not trigger false alarms.
2. **Edge Diagnostics:** The ESP32 evaluates incoming readings locally and classifies motor status into **OK**, **WARNING**, or **FAULT**.
3. **Standalone Operation:** Runs completely offline with zero dependency on Wi-Fi, external servers, or subscriptions.

### Repository Structure
* `firmware/` — ESP32 Arduino firmware sketches
* `hardware/kicad/` — Custom two-layer PCB schematics and layout files
* `hardware/schematic/` — Exported system schematic PDF and JPEG
* `hardware/Fabrication and gabers/` — Production Gerber files
* `images/` — Benchtop test-bed photos and PCB renders
* `read.me/README_Proper.docx` — Extended documentation draft

---

## Societal Impact
* **Reduced Downtime:** Gives small businesses, agro-processing units, and water-pumping stations an early-warning tool to schedule maintenance before complete motor failure.
* **Lower Costs:** Catching overload, misalignment, or overheating early reduces rewinding expenses, cuts wasted energy, and extends equipment lifespan.
* **Safer Workplaces:** Immediate visual and audible alerts lower the risk of electrical fires, sudden mechanical seizure, and unsafe manual checks on hot or vibrating machinery.
* **Accessible Predictive Maintenance:** Built with low-cost, widely available components and open tooling, making motor health monitoring practical in low-connectivity or budget-constrained environments.
