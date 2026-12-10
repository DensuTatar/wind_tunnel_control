#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include "config.h"


// ============================================================
// SENSOR READING FUNCTIONS
// ============================================================
//
// These functions provide a simple interface for reading
// the sensors connected to the ESP32.
//
// The actual reading and calibration logic is written
// in sensors.cpp.
// ============================================================


// ------------------------------------------------------------
// AIR SPEED
// ------------------------------------------------------------
//
// Returns the FS7 output voltage U in volts (divider already
// undone). The conversion to m/s is done on the PC.

float readAirVoltage();


// ------------------------------------------------------------
// PRESSURE
// ------------------------------------------------------------
//
// Returns pressure in Pa.

float readPressure();


// ------------------------------------------------------------
// TEMPERATURE
// ------------------------------------------------------------
//
// Returns temperature in degrees Celsius.

float readTemperature();


// ------------------------------------------------------------
// READ ALL SENSORS
// ------------------------------------------------------------
//
// Reads all available sensors in one function.
//
// The measured values are returned through the variables
// voltage (FS7 output, V), pressure and temperature.

void readAll(
    float &voltage,
    float &pressure,
    float &temperature
);


#endif