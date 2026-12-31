# Agar Synthesizer

A portable synthesizer with ADSR control and a built-in keyboard.

![Image of assembled PCB](assembled_PCB.jpg)

**Status**: The first version of the PCB has been assembled and tested. Overall, it works! While keyboard, ADSR and waveform selection have been implemented, more functionality can be added in software such as an arpeggiator, polyphony, transposition, and sequencing. Additionally, not all user interface components have been programmed, such as potentiometers, some capacitive touch buttons, and some LEDs. The hardware could be improved in a future revision by routing traces for capacitive touch buttons farther from the pads, switching capacitive touch ICs to something like the AT42QT2120 (since the MPR121 is being discontinued), and considering UI while doing layout.


## Features & Specs
* **Microcontroller:** RP2354
* **Firmware:** Arduino IDE using the Mozzi audio library, Arduino-Pico library, and Adafruit MPR121 library
* **Power Input:** 5V USB-C (such as from a laptop port), or 9-16V from a battery
* **Interfaces:** 3.5mm audio jack, USB-C, buttons, rotary encoder, potentiometers, capacitive touch buttons
* **Dimensions:** 100mm × 90mm, 2-layer PCB
* **Audio Synthesis:** Waveform selection, ADSR envelope control with the rotary encoder, volume control, pitch control with the keyboard

## Repository Structure
```text
├── Ecl_AGAR_Final/     # KiCad project, schematic and layout
├── Eclectronics/       # Standard footprints and symbols for the PCB
├── main/               # Arduino code
├── Schematic/          # Copy of KiCAD project
├── AGAR_BOM.csv        # Bill of materials
├── assembled_PCB.jpg   # Image of assembled project
└── README              # Project Description
```

## Bill of Materials (BOM)
For the full component list with part numbers, see `AGAR_BOM.csv`

## Firmware & Setup
1. Open the project in `main/pcb_working/main_IC_Mozzi_Adsr_test.ino` using the Arduino IDE
2. Connect the board via USB-C (hold the `BOOTSEL` button if flashing for the first time).
3. Build and upload the firmware.

