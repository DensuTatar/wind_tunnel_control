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
    setMv(430, 430); assert(readAirSpeed() == 0.0f);                 // below U0: reported as zero
    setMv(532, 532); assert(readAirSpeed() < 0.001f);                // just at U0
    for (float v : {1.0f, 10.0f, 20.0f}) {
        uint32_t mv = static_cast<uint32_t>(std::lround(1000 * FS7_U0_V * std::sqrt(1 + FS7_K * std::pow(v, FS7_N)) / 3));
        setMv(mv, mv);
        assert(std::fabs(readAirSpeed() - v) < 0.08f);
    }

    // Averaging: exactly SENSOR_ADC_OVERSAMPLE ADC conversions per reading, averaged before the calibration.
    // Alternating 990/1010 mV averages to 1000 mV -> U = 3.0 V -> 13.6206 m/s. A single 990 mV conversion would give ~12.9.
    setMv(990, 1010);
    float v = readAirSpeed();
    assert(adcCalls == SENSOR_ADC_OVERSAMPLE);
    assert(std::fabs(v - 13.6206f) < 0.01f);

    // Sub-millivolt resolution: 1000 and 1001 mV average to 1000.5 mV (3.0015 V), above the 1000 mV result.
    setMv(1000, 1001);
    assert(readAirSpeed() > 13.6206f + 0.005f);

    // The debug line must stay off with the shipped config.
    assert(!DEBUG_SENSOR_SERIAL);
    assert(Serial.output.empty());

    float s, p, t; readAll(s, p, t); assert(std::isfinite(s) && std::isnan(p) && std::isnan(t));
    std::cout << "FS7 sensor host test passed\n";
}
