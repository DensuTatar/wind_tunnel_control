#include "sensors.h"
#include <cassert>
#include <cmath>
#include <iostream>

// sensors.cpp prints through Serial (debug flag), so this test binary needs its own mock instance.
SerialMock Serial;
int SerialMock::available() { return 0; }
int SerialMock::read() { return 0; }

static uint32_t mvEven, mvOdd;
static int adcCalls;
uint32_t analogReadMilliVolts(int pin) { assert(pin == 34); return (adcCalls++ % 2) ? mvOdd : mvEven; }
static void setMv(uint32_t even, uint32_t odd) { mvEven = even; mvOdd = odd; adcCalls = 0; }

int main() {
    // The ESP32 reports the raw sensor voltage U = ADC voltage x divider ratio, in volts. No m/s conversion here.
    setMv(430, 430);  assert(std::fabs(readAirVoltage() - 1.290f) < 1e-4f);   // below U0: still reported, NOT clamped
    setMv(0, 0);      assert(readAirVoltage() == 0.0f);
    setMv(1000, 1000); assert(std::fabs(readAirVoltage() - 3.0f) < 1e-4f);    // 1.000 V at the pin -> 3.000 V at the sensor
    assert(VOLTAGE_DIVIDER_RATIO == 3.0f);

    // Averaging: exactly SENSOR_ADC_OVERSAMPLE ADC conversions per reading, averaged.
    // Alternating 990/1010 mV averages to 1000 mV -> U = 3.0 V.
    setMv(990, 1010);
    float u = readAirVoltage();
    assert(adcCalls == SENSOR_ADC_OVERSAMPLE);
    assert(std::fabs(u - 3.0f) < 1e-4f);

    // Sub-millivolt resolution: 1000 and 1001 mV average to 1000.5 mV -> U = 3.0015 V.
    setMv(1000, 1001);
    assert(std::fabs(readAirVoltage() - 3.0015f) < 1e-4f);

    // The debug line must stay off with the shipped config.
    assert(!DEBUG_SENSOR_SERIAL);
    assert(Serial.output.empty());

    setMv(500, 500);
    float v, p, t; readAll(v, p, t);
    assert(std::fabs(v - 1.5f) < 1e-4f && std::isnan(p) && std::isnan(t));
    std::cout << "FS7 sensor host test passed\n";
}
