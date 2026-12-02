/*====================================================================================
File: mission_config.h
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#pragma once

/*------------------------------------------------------------------------
WIRING
------------------------------------------------------------------------*/
#define RADIO_CS_PIN              ( 10 )
#define RADIO_RST_PIN             ( 9 )

/*------------------------------------------------------------------------
LINK: the ground station must match
------------------------------------------------------------------------*/
#define LINK_FREQUENCY_HZ         ( 915000000 )
#define LINK_SF                   ( 9 )
#define LINK_CODING_RATE          ( 5 )       /* 4/5 */
#define LINK_POWER_DBM            ( 17 )
#define LINK_PREAMBLE             ( 8 )
#define LINK_SYNC_WORD            ( 0x12 )    /* bandwidth is always 500 kHz (SWR05.16) */

/*------------------------------------------------------------------------
MISSION CONFIGURATION
------------------------------------------------------------------------*/
#define VEHICLE_ID                ( 1 )       /* SWR06.12: in every frame's header */
#define TELEMETRY_LAYOUT_ID       ( 1 )       /* the first payload byte; change it whenever the fields change */
#define SESSION_EEPROM_ADDRESS    ( 0 )       /* 4 bytes of EEPROM for the session counter */

/*------------------------------------------------------------------------
TIMING CONFIGURATION
------------------------------------------------------------------------*/
#define IMU_INTERVAL_TICKS        ( 1 )       /* serviced at 50 Hz              */
#define BARO_INTERVAL_TICKS       ( 5 )       /* serviced at 10 Hz              */
#define GPS_INTERVAL_TICKS        ( 1 )       /* every tick, so each 1 Hz solution is read within 20 ms of arriving */
#define GPS_RATE_HZ               ( 1 )       /* solutions per second, 1 to 5   */
#define TELEMETRY_INTERVAL_TICKS  ( 100 )     /* 2 s: keeps a flight day inside the IoT Hub free tier */
#define POSITION_INTERVAL_TICKS   ( 500 )     /* 10 s                           */
#define RADIO_INTERVAL_TICKS      ( 1 )       /* polled every tick              */
#define RADIO_FAILURE_LIMIT       ( 5 )       /* failures in a row before it goes offline (SWR05.15) */
#define RADIO_RETRY_TICKS         ( 50 )      /* 1 s between init() attempts while offline */
#define TX_MARGIN_US              ( 50000 )   /* past its time on air, a transmission has failed */
#define STATUS_INTERVAL_TICKS     ( 250 )     /* 5 s                            */
#define SERIAL_WAIT_MS            ( 3000 )    /* with no USB, boot waits this long */
#define I2C_CLOCK_HZ              ( 400000 )  /* the fastest the ICM-20948 allows */
