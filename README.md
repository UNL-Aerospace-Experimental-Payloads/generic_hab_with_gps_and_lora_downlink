# HAB with GPS and LoRa downlink

Firmware for a high-altitude balloon payload on a Teensy 4.1. It reads a barometer, an
IMU with magnetometer, and a GPS, logs every reading to an SD card, and sends telemetry
to a LoRa ground station: telemetry every 2 s and a position packet every 10 s. It only
transmits; it does not receive commands. It is built on
[FlightKernel](https://github.com/UNL-Aerospace-Experimental-Payloads/flight_kernel).

## Parts

- Teensy 4.1
- BMP390 barometer breakout
- ICM-20948 IMU breakout (includes the magnetometer)
- u-blox NEO-M8N GPS breakout and antenna
- Adafruit RFM9x LoRa breakout (RFM95W, SX1276) and a 915 MHz antenna
- microSD card, formatted FAT32 or exFAT
- USB **data** cable (a charge-only cable will not work)

## Wiring

> **Before applying power**
> - **Teensy 4.1 pins are not 5 V tolerant.** Every signal must be 3.3 V logic.
> - **Attach the radio antenna first.** The firmware starts transmitting soon after boot.
>   A 7.8 cm wire works at 915 MHz.
> - Measure the GPS breakout's TXD pin before connecting it. It must not exceed 3.3 V.
> - Wire with the power off.

| Device | Device pin | Teensy 4.1 pin |
|---|---|---|
| BMP390 and ICM-20948 (shared I2C bus) | SDA | 18 |
| | SCL | 19 |
| NEO-M8N | TXD | 0 (RX1) |
| | RXD | 1 (TX1) |
| RFM9x | SCK | 13 |
| | MISO | 12 |
| | MOSI | 11 |
| | CS | 10 |
| | RST | 9 |
| | G0 | not connected |
| | EN | not connected (pulled high on the breakout) |
| All devices | GND | GND |

**Power.** Connect every ground together. Power the RFM9x from 3.3 V with at least 150 mA
to spare. Power the other breakouts as their own documentation says, with their I/O at
3.3 V. The bare ICM-20948 chip is a 1.8 V I/O part, so use a breakout that handles 3.3 V.

**I2C addresses.** The firmware expects the addresses below. If a breakout is strapped the
other way, change the address in [src/devices.cpp](src/devices.cpp).

| Device | Address | Strap |
|---|---|---|
| BMP390 | `0x77` | SDO high (`0x76` if low) |
| ICM-20948 | `0x69` | AD0 high (`0x68` if low) |
| Magnetometer (inside the ICM-20948) | `0x0C` | fixed |

The bus runs at 400 kHz and needs pull-ups to 3.3 V. Many breakouts include them.

**GPS.** GPS TXD goes to Teensy RX, and GPS RXD to Teensy TX. Give the antenna a clear view
of the sky.

**SD card.** Use the Teensy's built-in slot and insert the card before power-on. It is
checked only at boot.

**LED.** Pin 13 is also the onboard LED, so it flickers while the radio is in use.

Pins for the radio's CS and RST are set in [src/mission_config.h](src/mission_config.h).

## Flashing the Teensy

### 1. Install the tools

Install [VS Code](https://code.visualstudio.com/) and its **PlatformIO IDE** extension, and
[Git](https://git-scm.com/). PlatformIO downloads the Teensy toolchain, libraries, and
uploader on the first build, so you need an internet connection for that.

On Linux, also install the
[Teensy udev rules](https://www.pjrc.com/teensy/00-teensy.rules) in `/etc/udev/rules.d/`.

### 2. Get the code

This repository and FlightKernel are private, and PlatformIO downloads FlightKernel over
HTTPS. Your GitHub account needs access to both, and Git must be signed in to GitHub over
HTTPS.

```
git clone https://github.com/UNL-Aerospace-Experimental-Payloads/generic_hab_with_gps_and_lora_downlink.git
cd generic_hab_with_gps_and_lora_downlink
```

Open the folder in VS Code.

### 3. Check the settings

In [src/mission_config.h](src/mission_config.h):

- **`LINK_...`**: frequency, spreading factor, coding rate, preamble, and sync word must match
  the ground station. Bandwidth is always 500 kHz. Sync word `0x12` is commonly `0x1424` on an
  SX1262 ground station.
- **`VEHICLE_ID`**: identifies this payload in every packet.

### 4. Build and upload

Connect the Teensy by USB. In VS Code, click **Upload** (the arrow) in the PlatformIO
toolbar. Or, in a PlatformIO terminal:

```
pio run -t upload
```

If the upload waits or cannot find the board, press the Teensy's program button once. If it
still fails, try another USB port or cable.

### 5. Check that it is working

Open the serial monitor:

```
pio device monitor -b 115200
```

At boot it prints `Kernel init OK`. The firmware waits up to 3 s for the monitor, so if you
opened it late, unplug and reconnect the Teensy, then reopen the monitor. Without USB it
starts after the 3 s wait.

A status line follows every 5 s. On a healthy payload:

- `radio ok`, with `telem sent` and `pos sent` increasing
- a sensible `baro` pressure and temperature
- `gps fix 3` once it has a 3D fix. A cold start needs open sky and can take minutes
- `faults` and the `dropped` counts not increasing

## Troubleshooting

| Message | Check |
|---|---|
| `baro OFFLINE` | BMP390 power, SDA, SCL, and address |
| `imu OFFLINE`, `mag OFFLINE` | ICM-20948 power, SDA, SCL, and address |
| `Wire DOWN` | SDA or SCL shorted or stuck, or missing pull-ups |
| `gps OFFLINE` | GPS power, and TXD and RXD swapped |
| `radio init failed; trying again in 1 s` | RFM9x power, SPI wires, CS, and RST |
| `transmission never finished`, `radio OFFLINE` | RFM9x power supply and wiring |
| `sd MISSING` | Card inserted before power-on, and its format. Reset after inserting it |
| `... NO LOG FILE` | SD card problem, or too many log files |
| `Kernel init FAILED` | The messages that follow name the part |

If the radio never initializes and its wiring is right, see the comment above
`reset_radio()` in [src/devices.cpp](src/devices.cpp): Adafruit's guide and the chip's
datasheet disagree about RST polarity.

## Reading the SD card

| File | Contents |
|---|---|
| `imu.bin`, `baro.bin`, `mag.bin`, `gps.bin` | Every sensor reading |
| `telem.bin`, `pos.bin` | Every frame handed to the radio |
| `faults.bin` | Every fault |

Turn the payload off before removing the card. Decode the files with Python 3 and
FlightKernel's `tools/decode_log.py`, which is here after the first build:

```
python .pio/libdeps/teensy41/FlightKernel/tools/decode_log.py gps.bin --csv
python .pio/libdeps/teensy41/FlightKernel/tools/decode_log.py telem.bin --hex
python .pio/libdeps/teensy41/FlightKernel/tools/decode_log.py faults.bin --faults
```
