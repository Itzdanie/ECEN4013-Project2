# ECEN 4013 Project 2: GPS / IMU Logger

A battery-powered logger that records GPS and 9-axis IMU data to microSD,
USB and Bluetooth at 5 Hz, with a Python app for live display.

## Hardware
- Adafruit Feather RP2040 Adalogger
- Adafruit PA1010D Mini GPS
- Adafruit LSM6DSOX + LIS3MDL 9-DoF IMU
- HC-06 Bluetooth module

## Folders
- `firmware/logger/` - main device code
- `firmware/tests/` - small test sketches: GPS, IMU, Bluetooth, SD card, battery
- `gui/` - Python display app
- `kicad/` - schematic, PCB layout, and project symbol/footprint libraries
- `Footprints/`, `data sheets/` - original part footprints and datasheets

## Arduino setup
1. Install Arduino IDE 2.
2. In File > Preferences > Additional Boards Manager URLs, add:
   `https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json`
3. In Boards Manager, install "Raspberry Pi Pico/RP2040" by Earle F. Philhower.
4. In Library Manager, install: Adafruit GPS Library, Adafruit LSM6DS,
   Adafruit LIS3MDL, Adafruit Unified Sensor, Adafruit BusIO,
   SdFat - Adafruit Fork, Adafruit NeoPixel.
5. Select the board "Adafruit Feather RP2040 Adalogger" and the COM port.
6. Open a sketch and click Upload.

Upload `firmware/logger` for normal use. After running a test sketch, upload the logger again.

## Python app setup
1. Install Python 3 and check "Add python.exe to PATH".
2. Run `pip install pyserial`.
3. Close the Arduino Serial Monitor (only one program can use the port).
4. From the `gui` folder, run `python gps_gui.py`.
5. Pick the COM port and click **Start Display**.

## Bluetooth (optional)
Pair with `ECEN4013-GPS` (PIN `1234`), then pick its Outgoing COM port in the app.
