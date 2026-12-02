/*====================================================================================
File: devices.h
Author: Luke Doughty

Copyright (c) 2026 University of Nebraska Aerospace eXperimental Payloads (AXP)
====================================================================================*/
#pragma once
#include <FlightKernel.h>

/*------------------------------------------------------------------------
DEVICES
------------------------------------------------------------------------*/
extern Bmp390      barometer;
extern Icm20948    imu;
extern Icm20948Mag magnetometer;
extern NeoM8       gps;
extern Sx1276      radio;

#define SENSOR_COUNT              ( 4 )       /* devices.cpp won't compile if its table differs in size */
extern SensorEntry sensors[SENSOR_COUNT];

void reset_radio();
