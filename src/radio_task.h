/*====================================================================================
File: radio_task.h
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#pragma once
#include <stdint.h>

/*------------------------------------------------------------------------
TYPES
------------------------------------------------------------------------*/
/* the radio job's state, for the status line */
struct RadioStatus {
  bool        offline;
  uint32_t    sequence;                     /* the next frame's                       */
  uint32_t    failures;
  uint32_t    timeouts;
  uint32_t    longestUs;                    /* the radio job's longest execution      */
};

/*------------------------------------------------------------------------
PROCEDURES
------------------------------------------------------------------------*/
void radio_task( void* );
RadioStatus radio_status();

/* what last changed, or nullptr. Handed over once: the radio job never prints, so the status job does */
const char* take_radio_news();
