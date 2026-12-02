/*====================================================================================
File: radio_task.cpp
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#include <Arduino.h>
#include <FlightKernel.h>
#include "devices.h"
#include "downlink.h"
#include "mission_config.h"
#include "radio_task.h"

/*------------------------------------------------------------------------
STATIC VARIABLES
------------------------------------------------------------------------*/
/* position first when both are waiting: it is what recovery needs */
static Downlink* const LINKS[] = { &positionLink, &telemetryLink };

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

/* counts, for radio_status() */
static uint32_t    radioFailures = 0;
static uint32_t    txTimeouts = 0;
static uint32_t    longestRadioUs = 0;
static const char* radioNews = nullptr;         /* handed over by take_radio_news() */

/*------------------------------------------------------------------------
PROCEDURES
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

/* a started send failed or never finished. The chip's state is unknown, and the driver may still think it
   is sending and answer RADIO_BUSY from now on, so unless this takes it offline, configure it again now.
   Success doesn't reset the run of failures: only a finished send does, or coming back online */
static void send_failed( uint32_t tick ) {
  radioState = RADIO_IDLE;
  radio_failed( tick );
  if ( radioState == RADIO_IDLE && !radio.init() ) {
    radio_failed( tick );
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

void radio_task( void* ) {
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
        send_failed( tick );
      } else if ( micros() - txStartUs > radio.timeOnAirUs( (uint8_t)txLength ) + TX_MARGIN_US ) {
        txTimeouts++;                       /* the driver can't time out a send: the caller does */
        radioNews = "transmission never finished";
        send_failed( tick );                /* replaces the news if this one takes it offline */
      }
      break;
    }
  }

  const uint32_t tookUs = micros() - startUs;
  if ( tookUs > longestRadioUs ) {
    longestRadioUs = tookUs;
  }

} /* radio_task() */


RadioStatus radio_status() {
  return { radioState == RADIO_OFFLINE, sequence, radioFailures, txTimeouts, longestRadioUs };
}


const char* take_radio_news() {
  const char* news = radioNews;
  radioNews = nullptr;
  return news;
}
