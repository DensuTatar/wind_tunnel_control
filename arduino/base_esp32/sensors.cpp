// ============================================================
// SENSOR READING - BASE ESP32
// ============================================================
//
// This file contains the actual sensor-reading functions.
//
// The final sensor interfaces and calibration equations are
// going to be put in once determined.
//
// DEMO_SENSOR_MODE can be used while developing the rest of
// the software without treating placeholder values as real data.
// ============================================================


#include "sensors.h"
#include <math.h>


// ============================================================
// AIR SPEED
// ============================================================

float readAirSpeed()
{
    if (DEMO_SENSOR_MODE) return 0.0f;
    if (AIR_SPEED_SENSOR_PIN < 0) return NAN;

    // One MEASURE = SENSOR_ADC_OVERSAMPLE quick ADC conversions, averaged.
    // The ADC noise is random from sample to sample, so averaging N of them cuts it by ~sqrt(N).
    // Millivolts are summed as integers and divided as a float, so the average keeps sub-mV resolution.
    // The PC still takes the n readings per node/baseline on top of this.
    uint32_t sumMilliVolts = 0;
    for (int i = 0; i < SENSOR_ADC_OVERSAMPLE; i++)
    {
        sumMilliVolts += analogReadMilliVolts(AIR_SPEED_SENSOR_PIN);
    }
    const float adcV = (float(sumMilliVolts) / SENSOR_ADC_OVERSAMPLE) / 1000.0f;
    const float U = adcV * VOLTAGE_DIVIDER_RATIO;
    const float q = (U - FS7_U0_V) * (U + FS7_U0_V) /
                    (FS7_K * FS7_U0_V * FS7_U0_V);
    // Below the fitted zero-flow offset the fractional power is undefined.
    // Report zero, not a negative or complex velocity.
    const float velocity = q <= 0.0f ? 0.0f : powf(q, 1.0f / FS7_N);

    if (DEBUG_SENSOR_SERIAL)
    {
        Serial.printf("DEBUG,SENSOR,ADC_V=%.6f,U=%.6f,Q=%.6f,V=%.6f\n", adcV, U, q, velocity);
    }

    return velocity;
}


// ============================================================
// PRESSURE
// ============================================================

float readPressure()
{
    if (DEMO_SENSOR_MODE)
    {
        return 0.0;
    }


    if (PRESSURE_SENSOR_PIN < 0)
    {
        return NAN;
    }


    // --------------------------------------------------------
    // TODO: REAL PRESSURE SENSOR
    // --------------------------------------------------------
    //
    // Eventually:
    //
    // 1. Read raw pressure-sensor signal
    // 2. Convert ADC value to voltage if required
    // 3. Apply the pressure calibration equation
    // 4. Return pressure in Pa


    return NAN;
}


// ============================================================
// TEMPERATURE
// ============================================================

float readTemperature()
{
    if (DEMO_SENSOR_MODE)
    {
        return 0.0;
    }


    if (TEMPERATURE_SENSOR_PIN < 0)
    {
        return NAN;
    }


    // --------------------------------------------------------
    // TODO: REAL TEMPERATURE SENSOR
    // --------------------------------------------------------
    //
    // The exact implementation depends on the final
    // temperature sensor.
    //
    // Eventually this function should return temperature
    // in degrees Celsius.


    return NAN;
}


// ============================================================
// READ ALL SENSORS
// ============================================================

void readAll(
    float &speed,
    float &pressure,
    float &temperature
)
{
    speed =
        readAirSpeed();

    pressure =
        readPressure();

    temperature =
        readTemperature();
}