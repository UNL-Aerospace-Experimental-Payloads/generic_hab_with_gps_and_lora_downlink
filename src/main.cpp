/*====================================================================================
Purpose: A payload that sends its telemetry to the LoRa ground station. A BMP390
barometer and an ICM-20948 with its magnetometer on Wire, a u-blox NEO-M8N GPS on
Serial1, and an Adafruit RFM9x (RFM95W, SX1276) radio on SPI. The kernel reads and logs
every sensor; a radio job sends, as frames of the packet ICD
(docs/design/downlink-phase1-design.md section 4):
  - telemetry layout 1 every 2 s: pressure, temperature, acceleration, magnetic field,
    and the GPS solution (69 bytes on air)
  - the kernel-standard position packet every 10 s: the current fix, or the last one and
    its age, for recovery (39 bytes on air)
and stores each frame on the SD card exactly as sent (SWR06.17). The ground station's
phase 1 firmware decodes both (LoRa-Ground-Station docs/design/phase1-hab-link-design.md).

The radio job (radio_task.cpp) is a small stand-in for the kernel's downlink service (design doc
section 9), which isn't built yet: it numbers, frames, and sends packets, keeps only the
newest of each kind, takes the radio offline after 5 failures in a row, and retries. It
transmits only; it never listens for commands.

Wiring (this sketch only; the kernel takes pins as configuration). All at 3.3 V logic:
Teensy 4.1 pins are not 5 V tolerant.
  BMP390, ICM-20948  SDA to 18, SCL to 19 (Wire)
  NEO-M8N            TXD to 0 (RX1), RXD to 1 (TX1) (Serial1)
  RFM9x              VIN to 3.3 V with 150 mA to spare, GND to GND
                     SCK to 13, MISO to 12, MOSI to 11 (SPI, the Teensy's first SPI port)
                     CS to 10, RST to 9. G0 unused
                     Antenna attached before the first transmission: 7.8 cm of wire at 915 MHz
  SD card            the Teensy's built-in slot
Pin 13 is also the onboard LED, so it flickers while the radio is in use.

The ground station must use the same LINK settings (mission_config.h). Sync word 0x12 is commonly
0x1424 on the ground station's SX1262 (LoRa radio design doc section 9).

Files on the SD card: /imu.bin, /baro.bin, /mag.bin, and /gps.bin have every reading,
/telem.bin and /pos.bin every frame sent, and /faults.bin every fault. Read them with
tools/decode_log.py:
  decode_log.py gps.bin --csv
  decode_log.py telem.bin --hex
  decode_log.py faults.bin --faults

File: main.cpp
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <FlightKernel.h>
#include "devices.h"
#include "downlink.h"
#include "mission_config.h"
#include "radio_task.h"
#include "status_task.h"

/*------------------------------------------------------------------------
JOBS
------------------------------------------------------------------------*/
/* neither is ever disabled: the mission can't lose its downlink, and status prints over Serial,
   which can exceed the default budget. Overruns are still recorded. Sensor jobs are the kernel's */
static IntervalJob radioJob( "radio", radio_task, RADIO_INTERVAL_TICKS, 0, nullptr, FailurePolicy().neverDisable() );
static IntervalJob statusJob( "status", status_task, STATUS_INTERVAL_TICKS, 0, nullptr, FailurePolicy().neverDisable() );
static Job* const  JOBS[] = { &radioJob, &statusJob };

/*------------------------------------------------------------------------
PROCESSES
------------------------------------------------------------------------*/
static constexpr MissionConfig MISSION = {
  JOBS, ARRAY_LEN( JOBS ),
  sensors, ARRAY_LEN( sensors ),

};  /* MISSION */


void setup() {
  Serial.begin( 115200 );
  while ( !Serial && millis() < SERIAL_WAIT_MS ) {}

  reset_radio();

  bool ok = init_i2c_port( Wire, I2C_CLOCK_HZ );
  ok &= init_serial_port( Serial1, NEOM8_DEFAULT_BAUD );
  ok &= init_spi_port( SPI );               /* its own pins: SCK 13, MOSI 11, MISO 12 */
  ok &= init_flight_kernel( MISSION );

  /* after init_flight_kernel(): both record a fault if they fail, so the fault file must be open */
  start_session( SESSION_EEPROM_ADDRESS );
  telemetryLink.logId = open_log_file( telemetryLink.name, TELEMETRY_FRAME_SIZE );
  positionLink.logId  = open_log_file( positionLink.name, frame_size( POSITION_PAYLOAD_SIZE ) );

  Serial.println( ok ? "Kernel init OK" : "Kernel init FAILED" );
  Serial.print( "Session " );
  Serial.print( get_session_id() );
  Serial.print( ", telemetry " );
  Serial.print( radio.timeOnAirUs( TELEMETRY_FRAME_SIZE ) );
  Serial.print( " us on air, position " );
  Serial.print( radio.timeOnAirUs( frame_size( POSITION_PAYLOAD_SIZE ) ) );
  Serial.println( " us" );

} /* setup() */


void loop() {
  run_kernel_processes();

  /* "sd MISSING", "baro OFFLINE", and so on, when they happen. A problem handed over is gone, so
     only ask once a monitor is there and has room, or it would be lost or hold up this loop */
  if ( Serial && Serial.availableForWrite() >= KRNL_PROBLEM_SIZE ) {
    const char* problem = next_krnl_problem();
    if ( problem != nullptr ) {
      Serial.println( problem );
    }
  }

} /* loop() */
