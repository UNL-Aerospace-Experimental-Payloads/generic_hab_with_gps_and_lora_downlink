/*====================================================================================
File: devices.cpp
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <FlightKernel.h>
#include "devices.h"
#include "mission_config.h"

/*------------------------------------------------------------------------
SENSORS
------------------------------------------------------------------------*/
/* the ranges are wide so burst and landing stay in range, at the cost of resolution in calm air */
Bmp390      barometer( I2CDevice( Wire, BMP390_DEFAULT_ADDRESS ), "baro" );
Icm20948    imu( I2CDevice( Wire, ICM20948_DEFAULT_ADDRESS ), "imu", ICM20948_16G, ICM20948_2000DPS );
Icm20948Mag magnetometer( I2CDevice( Wire, ICM20948_MAG_DEFAULT_ADDRESS ), "mag" );

/* airborne < 1 g keeps a fix to 50 km; the receiver's default model loses it above about 12 km */
NeoM8       gps( SerialDevice( Serial1 ), "gps", NeoM8Options().rateHz( GPS_RATE_HZ ).dynamicModel( UBX_DYN_AIRBORNE_1G ) );

/* every reading of every sensor is logged to /<name>.bin */
SensorEntry sensors[SENSOR_COUNT] = {
  { &imu,           IMU_INTERVAL_TICKS  },    /* before the magnetometer: it opens the bypass the magnetometer is read through */
  { &barometer,     BARO_INTERVAL_TICKS },
  { &magnetometer,  IMU_INTERVAL_TICKS  },
  { &gps,           GPS_INTERVAL_TICKS  },

};  /* sensors */

/*------------------------------------------------------------------------
RADIO
------------------------------------------------------------------------*/
static Sx1276Options link_options() {
  Sx1276Options options;
  options.frequencyHz = LINK_FREQUENCY_HZ;
  options.spreadingFactor = LINK_SF;
  options.codingRate = LINK_CODING_RATE;
  options.powerDbm = LINK_POWER_DBM;
  options.preamble = LINK_PREAMBLE;
  options.syncWord = LINK_SYNC_WORD;
  return options;
}

Sx1276 radio( SpiDevice( SPI, RADIO_CS_PIN, SX1276_CLOCK_HZ ), "lora", link_options() );


/* [DS] p. 116: NRESET low for at least 100 us resets the SX1276; released, it runs after 5 ms.
   Adafruit's guide describes RST the other way round. LoRa_bench.ino's test 2 settles which this
   board does; if it is active high, hold RST low here instead */
void reset_radio() {
  pinMode( RADIO_RST_PIN, OUTPUT );
  digitalWrite( RADIO_RST_PIN, LOW );
  delayMicroseconds( 100 );
  pinMode( RADIO_RST_PIN, INPUT );          /* released: NRESET floats, as [DS] p. 117 has it */
  delay( 10 );

} /* reset_radio() */
