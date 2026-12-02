/*====================================================================================
File: downlink.cpp
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#include <FlightKernel.h>
#include "devices.h"
#include "downlink.h"
#include "mission_config.h"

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
static_assert( frame_size( 1 + packet_size( TELEMETRY ) ) == TELEMETRY_FRAME_SIZE, "and 69 on air, as the ground station expects" );

/* the kernel-standard position packet (packet ICD section 4.4) reads the GPS directly */
static PositionSource POSITION = { &gps.latitude, &gps.longitude, &gps.altitudeMsl, &gps.velocityDown,
                                   &gps.satellites, &gps.fixType, &gps.utcTime };

/*------------------------------------------------------------------------
DOWNLINK
------------------------------------------------------------------------*/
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

Downlink telemetryLink = { "telem", PACKET_TELEMETRY, TELEMETRY_INTERVAL_TICKS, build_telemetry };
Downlink positionLink  = { "pos",   PACKET_POSITION,  POSITION_INTERVAL_TICKS,  build_pos };
