// ============================================================
// SENSOR READING - BASE ESP32
// ============================================================
//
// This file contains the actual sensor-reading functions.
//
// The air-speed sensor is read as a raw voltage; the calibration
// to m/s is done on the PC. Pressure and temperature are not
// implemented yet.
//
// DEMO_SENSOR_MODE can be used while developing the rest of
// the software without treating placeholder values as real data.
// ============================================================


#include "sensors.h"
#include <math.h>


// ============================================================
// AIR SPEED SENSOR (FS7 EvaKit) - raw voltage only
// ============================================================
//
// The ESP32 does NOT convert to m/s. It reports the sensor output
// voltage U [V]; the PC applies the calibration formula
// (UI/wind_tunnel_ui/backend/measurement/fs7.py), so the raw voltage
// is always available for noise checks.

float readAirVoltage()
{
    if (DEMO_SENSOR_MODE) return 0.0f;
    if (AIR_SPEED_SENSOR_PIN < 0) return NAN;

    // One MEASURE = SENSOR_ADC_OVERSAMPLE quick ADC conversions, averaged.
    // Millivolts are summed as integers and divided as a float, so the average keeps sub-mV resolution.
    // The PC still takes the n readings per node/baseline on top of this.
    // Note: these conversions happen within ~1 ms, so they do not remove 50/100 Hz mains pickup.
    uint32_t sumMilliVolts = 0;
    for (int i = 0; i < SENSOR_ADC_OVERSAMPLE; i++)
    {
        sumMilliVolts += analogReadMilliVolts(AIR_SPEED_SENSOR_PIN);
    }
    const float adcV = (float(sumMilliVolts) / SENSOR_ADC_OVERSAMPLE) / 1000.0f;
    // Undo the resistor divider: U is the voltage at the sensor output.
    const float U = adcV * VOLTAGE_DIVIDER_RATIO;

    if (DEBUG_SENSOR_SERIAL)
    {
        Serial.printf("DEBUG,SENSOR,ADC_V=%.6f,U=%.6f\n", adcV, U);
    }

    return U;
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
    float &voltage,
    float &pressure,
    float &temperature
)
{
    voltage =
        readAirVoltage();

    pressure =
        readPressure();

    temperature =
        readTemperature();
}