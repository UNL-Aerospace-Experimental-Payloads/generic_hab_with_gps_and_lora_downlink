/*====================================================================================
File: downlink.h
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#pragma once
#include <FlightKernel.h>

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

constexpr size_t TELEMETRY_FRAME_SIZE = 69;  /* bytes on air; downlink.cpp asserts it matches layout 1 */

extern Downlink telemetryLink;
extern Downlink positionLink;
