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

The radio job here is a small stand-in for the kernel's downlink service (design doc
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

The ground station must use the same LINK settings below. Sync word 0x12 is commonly
0x1424 on the ground station's SX1262 (LoRa radio design doc section 9).

Files on the SD card: /imu.bin, /baro.bin, /mag.bin, and /gps.bin have every reading,
/telem.bin and /pos.bin every frame sent, and /faults.bin every fault. Read them with
tools/decode_log.py:
  decode_log.py gps.bin --csv
  decode_log.py telem.bin --hex
  decode_log.py faults.bin --faults

File: telemetry_example.ino
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <FlightKernel.h>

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

/*------------------------------------------------------------------------
SENSORS
------------------------------------------------------------------------*/
/* the ranges are wide so burst and landing stay in range, at the cost of resolution in calm air */
static Bmp390      barometer( I2CDevice( Wire, BMP390_DEFAULT_ADDRESS ), "baro" );
static Icm20948    imu( I2CDevice( Wire, ICM20948_DEFAULT_ADDRESS ), "imu", ICM20948_16G, ICM20948_2000DPS );
static Icm20948Mag magnetometer( I2CDevice( Wire, ICM20948_MAG_DEFAULT_ADDRESS ), "mag" );

/* airborne < 1 g keeps a fix to 50 km; the receiver's default model loses it above about 12 km */
static NeoM8       gps( SerialDevice( Serial1 ), "gps", NeoM8Options().rateHz( GPS_RATE_HZ ).dynamicModel( UBX_DYN_AIRBORNE_1G ) );

/* every reading of every sensor is logged to /<name>.bin */
static SensorEntry sensors[] = {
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

static Sx1276 radio( SpiDevice( SPI, RADIO_CS_PIN, SX1276_CLOCK_HZ ), "lora", link_options() );

/*------------------------------------------------------------------------
DATA PACKETS
------------------------------------------------------------------------*/
/* telemetry layout 1 (packet ICD section 4.3). No sequence number and no CRC: the frame has both */
static constexpr PacketField TELEMETRY_FIELDS[] = {
  field<float>( barometer.pressure ).maxAge( 100 ),                       /* Pa */
  field<int16_t>( barometer.temperature ).scaledBy( 100 ).maxAge( 100 ),  /* 23.45 C is sent as 2345 */
  field<float>( imu.accel[0] ).maxAge( 10 ),                              /* m/s^2 */
  field<float>( imu.accel[1] ).maxAge( 10 ),
  field<float>( imu.accel[2] ).maxAge( 10 ),
  field<float>( magnetometer.field[0] ).maxAge( 10 ),                     /* T */
  field<float>( magnetometer.field[1] ).maxAge( 10 ),
  field<float>( magnetometer.field[2] ).maxAge( 10 ),

  /* the GPS sends a solution a second; 100 ticks (2 s) without one is stale */
  field<int32_t>( gps.latitude ).scaledBy( 1e7 ).maxAge( 100 ),           /* 40.8202456 deg is sent as 408202456 */
  field<int32_t>( gps.longitude ).scaledBy( 1e7 ).maxAge( 100 ),
  field<float>( gps.altitudeMsl ).maxAge( 100 ),                          /* m */
  field<float>( gps.velocityDown ).maxAge( 100 ),                         /* m/s, negative while ascending */
  field<uint8_t>( gps.satellites ).maxAge( 100 ),
  field<uint8_t>( gps.fixType ).maxAge( 100 ),
  field<uint32_t>( gps.utcTime ).maxAge( 100 ),                           /* s since 1970, 0 until the GPS knows it */

};  /* TELEMETRY_FIELDS */

/* STALE_ZERO, so one dead sensor doesn't silence the rest; HAB_example explains what that sends */
static constexpr PacketConfig TELEMETRY = packet_config( TELEMETRY_FIELDS, NO_CRC, STALE_ZERO );
static_assert( packet_size( TELEMETRY ) == 52, "layout 1 is 52 bytes after its layout ID" );
static_assert( frame_size( 1 + packet_size( TELEMETRY ) ) == 69, "and 69 on air, as the ground station expects" );

/* the kernel-standard position packet (packet ICD section 4.4) reads the GPS directly */
static PositionSource POSITION = { &gps.latitude, &gps.longitude, &gps.altitudeMsl, &gps.velocityDown,
                                   &gps.satellites, &gps.fixType, &gps.utcTime };

/*------------------------------------------------------------------------
DOWNLINK
------------------------------------------------------------------------*/
/* one kind of packet the radio job sends: how to build it, how often, and the newest one built */
struct Downlink {
  const char* name;                         /* its log file, /<name>.bin              */
  uint8_t     type;                         /* PacketType, in the frame header        */
  uint32_t    everyTicks;
  bool        ( *build )( uint32_t tick, uint8_t* out, size_t* len );

  /* the radio job's */
  bool        everBuilt = false;
  uint32_t    lastBuiltTick = 0;
  bool        waiting = false;              /* payload holds a packet not yet sent    */
  uint32_t    builtTick = 0;
  uint8_t     payload[FRAME_MAX_PAYLOAD] = {};
  size_t      payloadLen = 0;
  int8_t      logId = -1;
  uint32_t    sent = 0;
  uint32_t    replaced = 0;                 /* built again before the last one was sent */
  uint32_t    buildFailures = 0;
};

static bool build_telemetry( uint32_t tick, uint8_t* out, size_t* len ) {
  size_t fieldsLen = 0;
  out[0] = TELEMETRY_LAYOUT_ID;
  if ( build_packet( TELEMETRY, tick, out + 1, FRAME_MAX_PAYLOAD - 1, &fieldsLen ) != PACKET_OK ) {
    return false;
  }
  *len = 1 + fieldsLen;
  return true;
}

static bool build_pos( uint32_t tick, uint8_t* out, size_t* len ) {
  return build_position( POSITION, tick, out, FRAME_MAX_PAYLOAD, len ) == PACKET_OK;
}

static Downlink telemetryLink = { "telem", PACKET_TELEMETRY, TELEMETRY_INTERVAL_TICKS, build_telemetry };
static Downlink positionLink  = { "pos",   PACKET_POSITION,  POSITION_INTERVAL_TICKS,  build_pos };

/* position first when both are waiting: it is what recovery needs */
static Downlink* const LINKS[] = { &positionLink, &telemetryLink };

/*------------------------------------------------------------------------
STATIC VARIABLES
------------------------------------------------------------------------*/
enum RadioState { RADIO_OFFLINE, RADIO_IDLE, RADIO_SENDING };

/* the radio job's state; only the radio job writes these */
static RadioState  radioState = RADIO_OFFLINE;
static bool        triedInit = false;
static uint32_t    lastInitTick = 0;
static uint32_t    failuresInARow = 0;
static uint32_t    sequence = 0;                /* SWR06.14: the next frame's, from 0 each session */
static uint8_t     txFrame[FRAME_MAX_SIZE];
static size_t      txLength = 0;
static uint32_t    txStartUs = 0;

/* counts, for the status line */
static uint32_t    radioFailures = 0;
static uint32_t    txTimeouts = 0;
static uint32_t    longestRadioUs = 0;
static const char* radioNews = nullptr;         /* printed by the status job: the radio job never prints */

/*------------------------------------------------------------------------
TASKS
------------------------------------------------------------------------*/
/* a failure counts toward going offline; SWR05.15 in miniature */
static void radio_failed( uint32_t tick ) {
  radioFailures++;
  if ( ++failuresInARow >= RADIO_FAILURE_LIMIT ) {
    radioState = RADIO_OFFLINE;
    lastInitTick = tick;
    radioNews = "radio OFFLINE";
  }
}

/* build each kind that is due; a newer one replaces one still waiting (SWR06.20) */
static void build_due( uint32_t tick ) {
  for ( Downlink* link : LINKS ) {
    if ( link->everBuilt && tick - link->lastBuiltTick < link->everyTicks ) {
      continue;
    }
    link->everBuilt = true;
    link->lastBuiltTick = tick;
    if ( link->waiting ) {
      link->replaced++;
    }
    link->waiting = link->build( tick, link->payload, &link->payloadLen );
    link->builtTick = tick;
    if ( !link->waiting ) {
      link->buildFailures++;                /* no frame, so no sequence number used */
    }
  }
}

/* frame the first waiting packet and hand it to the radio; a number is used only if it went (SWR06.14) */
static void send_next( uint32_t tick ) {
  for ( Downlink* link : LINKS ) {
    if ( !link->waiting ) {
      continue;
    }
    FrameHeader header = { link->type, VEHICLE_ID, get_session_id(), sequence, link->builtTick };
    if ( frame_packet( header, link->payload, link->payloadLen, txFrame, sizeof( txFrame ), &txLength ) != PACKET_OK ) {
      link->waiting = false;
      link->buildFailures++;
      return;
    }

    RadioResult result = radio.startTransmit( txFrame, (uint8_t)txLength );
    if ( result == RADIO_OK ) {
      sequence++;
      link->waiting = false;
      link->sent++;
      if ( link->logId >= 0 ) {
        log_push( (uint8_t)link->logId, tick, txFrame );  /* the exact bytes sent (SWR06.17) */
      }
      txStartUs = micros();
      radioState = RADIO_SENDING;
    } else if ( result != RADIO_BUSY ) {
      radio_failed( tick );                 /* it stays waiting for the next try */
    }
    return;
  }
}

static void radio_task( void* ) {
  const uint32_t startUs = micros();
  const uint32_t tick = get_mission_tick();

  build_due( tick );

  switch ( radioState ) {
    case RADIO_OFFLINE:
      if ( !triedInit || tick - lastInitTick >= RADIO_RETRY_TICKS ) {
        triedInit = true;
        lastInitTick = tick;
        if ( radio.init() ) {
          failuresInARow = 0;
          radioState = RADIO_IDLE;
          radioNews = "radio online";
        } else {
          radioNews = "radio init failed; trying again in 1 s";
        }
      }
      break;

    case RADIO_IDLE:
      send_next( tick );
      break;

    case RADIO_SENDING: {
      RadioResult result = radio.transmitDone();
      if ( result == RADIO_OK ) {
        failuresInARow = 0;
        radioState = RADIO_IDLE;
        send_next( tick );                  /* anything else waiting goes now, not a tick later */
      } else if ( result == RADIO_FAILED ) {
        radioState = RADIO_IDLE;
        radio_failed( tick );
      } else if ( micros() - txStartUs > radio.timeOnAirUs( (uint8_t)txLength ) + TX_MARGIN_US ) {
        txTimeouts++;                       /* the driver can't time out a send: the caller does */
        radioFailures++;
        radioState = RADIO_OFFLINE;         /* the chip's state is unknown: configure it again now */
        triedInit = false;
        radioNews = "transmission never finished; radio OFFLINE";
      }
      break;
    }
  }

  const uint32_t tookUs = micros() - startUs;
  if ( tookUs > longestRadioUs ) {
    longestRadioUs = tookUs;
  }

} /* radio_task() */


static void status_task( void* ) {
  if ( radioNews != nullptr ) {
    Serial.println( radioNews );
    radioNews = nullptr;
  }

  Serial.print( "tick " );
  Serial.print( get_mission_tick() );
  Serial.print( "  session " );
  Serial.print( get_session_id() );
  Serial.print( "  seq " );
  Serial.print( sequence );
  Serial.print( "  telem sent " );
  Serial.print( telemetryLink.sent );
  Serial.print( " replaced " );
  Serial.print( telemetryLink.replaced );
  Serial.print( " failed " );
  Serial.print( telemetryLink.buildFailures );
  Serial.print( "  pos sent " );
  Serial.print( positionLink.sent );
  Serial.print( "  radio " );
  Serial.print( radioState == RADIO_OFFLINE ? "OFFLINE" : "ok" );
  Serial.print( " failures " );
  Serial.print( radioFailures );
  Serial.print( " timeouts " );
  Serial.print( txTimeouts );
  Serial.print( " longest " );
  Serial.print( longestRadioUs );
  Serial.print( " us  baro " );
  Serial.print( barometer.pressure.value() );
  Serial.print( " Pa " );
  Serial.print( barometer.temperature.value() );
  Serial.print( " C  gps fix " );
  Serial.print( (int)gps.fixType.value() );
  Serial.print( " sats " );
  Serial.print( (int)gps.satellites.value() );
  Serial.print( " " );
  Serial.print( gps.latitude.value(), 6 );
  Serial.print( "," );
  Serial.print( gps.longitude.value(), 6 );
  Serial.print( "," );
  Serial.print( gps.altitudeMsl.value() );
  Serial.print( " m  faults " );
  Serial.print( fault_total() );
  Serial.print( "  dropped records " );
  Serial.print( log_dropped_records() );
  Serial.print( "  dropped tasks " );
  Serial.println( dropped_tasks() );

} /* status_task() */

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


/* [DS] p. 116: NRESET low for at least 100 us resets the SX1276; released, it runs after 5 ms.
   Adafruit's guide describes RST the other way round. LoRa_bench.ino's test 2 settles which this
   board does; if it is active high, hold RST low here instead */
static void reset_radio() {
  pinMode( RADIO_RST_PIN, OUTPUT );
  digitalWrite( RADIO_RST_PIN, LOW );
  delayMicroseconds( 100 );
  pinMode( RADIO_RST_PIN, INPUT );          /* released: NRESET floats, as [DS] p. 117 has it */
  delay( 10 );

} /* reset_radio() */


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
  telemetryLink.logId = open_log_file( telemetryLink.name, frame_size( 1 + packet_size( TELEMETRY ) ) );
  positionLink.logId  = open_log_file( positionLink.name, frame_size( POSITION_PAYLOAD_SIZE ) );

  Serial.println( ok ? "Kernel init OK" : "Kernel init FAILED" );
  Serial.print( "Session " );
  Serial.print( get_session_id() );
  Serial.print( ", telemetry " );
  Serial.print( radio.timeOnAirUs( frame_size( 1 + packet_size( TELEMETRY ) ) ) );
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
