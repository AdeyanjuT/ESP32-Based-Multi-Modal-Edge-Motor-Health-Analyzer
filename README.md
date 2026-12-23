# ESP32-Based Multi-Modal Edge Motor Health Analyzer

Standalone dual-core ESP32-WROOM-32 condition monitoring and fault diagnostics tool for single-phase induction motors.

## Hardware Stack
- **MCU:** ESP32-WROOM-32
- **Display:** ILI9341 SPI TFT (320x240)
- **Current Sensing:** SCT-013 CT (primary, via ADS1115) + ACS712 (cross-check)
- **Motion / Temp:** MPU-6050 (I2C) + DS18B20 (1-Wire)

## Repository Layout
- `firmware/` - ESP32 firmware sketches
- `hardware/kicad/` - KiCad schematic and PCB files
- `hardware/schematic/` - Exported schematic PDF and JPEG
- `hardware/Fabrication and gabers/` - Gerber production files
- `images/` - PCB renders, benchtop photos, and test-bed captures
- `read.me/README_Proper.docx` - Full written documentation draft
