/*====================================================================================
File: status_task.cpp
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#include <Arduino.h>
#include <FlightKernel.h>
#include "devices.h"
#include "downlink.h"
#include "radio_task.h"
#include "status_task.h"

/*------------------------------------------------------------------------
PROCEDURES
------------------------------------------------------------------------*/
void status_task( void* ) {
  const char* news = take_radio_news();
  if ( news != nullptr ) {
    Serial.println( news );
  }

  const RadioStatus status = radio_status();

  Serial.print( "tick " );
  Serial.print( get_mission_tick() );
  Serial.print( "  session " );
  Serial.print( get_session_id() );
  Serial.print( "  seq " );
  Serial.print( status.sequence );
  Serial.print( "  telem sent " );
  Serial.print( telemetryLink.sent );
  Serial.print( " replaced " );
  Serial.print( telemetryLink.replaced );
  Serial.print( " failed " );
  Serial.print( telemetryLink.buildFailures );
  Serial.print( "  pos sent " );
  Serial.print( positionLink.sent );
  Serial.print( "  radio " );
  Serial.print( status.offline ? "OFFLINE" : "ok" );
  Serial.print( " failures " );
  Serial.print( status.failures );
  Serial.print( " timeouts " );
  Serial.print( status.timeouts );
  Serial.print( " longest " );
  Serial.print( status.longestUs );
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
