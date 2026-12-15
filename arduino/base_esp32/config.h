#pragma once
// Hardware values based on the verified FluidNC config(3).yaml and measured travel.
// This is CUSTOM firmware; none of the FluidNC code executes here.
// Leave false for initial bench testing (PING, LIMITS, MODE, MEASURE).
// Enable only after verifying DIR levels, driver wiring, switch states and physical stop.
constexpr bool MOTION_ENABLED = true;
constexpr int MOTOR_STEPS_PER_REV = 400;
constexpr int MICROSTEP = 16; // inferred from measured 160 steps/mm; check driver DIP table
constexpr float BELT_PITCH_MM = 2.0f;
constexpr int DRIVE_PULLEY_TEETH = 20;
constexpr float STEPS_PER_MM = MOTOR_STEPS_PER_REV * MICROSTEP / (BELT_PITCH_MM * DRIVE_PULLEY_TEETH);
constexpr float X_MAX_MM = 344.0f, Z_MAX_MM = 310.0f;
constexpr float X_POSITION_CALIBRATION = 1.0f, Z_POSITION_CALIBRATION = 1.0f;
// Positive logical direction drives DIR HIGH when inversion is false. Verify with drivers disconnected.
constexpr bool MOTOR_A_DIR_INVERT = false, MOTOR_B_DIR_INVERT = false;
constexpr int MOTOR_A_STEP_PIN = 26, MOTOR_A_DIR_PIN = 27;
constexpr int MOTOR_B_STEP_PIN = 32, MOTOR_B_DIR_PIN = 33;
constexpr int X_MIN_LIMIT_PIN = 18, Z_MIN_LIMIT_PIN = 19;
constexpr int X_MAX_LIMIT_PIN = -1, Z_MAX_LIMIT_PIN = -1; // optional, not installed
constexpr bool LIMIT_ACTIVE_LOW = true;
constexpr float MAX_FEED_MM_MIN = 12400.0f;
constexpr float DEFAULT_FEED_MM_MIN = 4000.0f;
constexpr float ACCELERATION_MM_S2 = 600.0f;
constexpr float HOME_SEEK_MM_MIN = 1000.0f, HOME_FEED_MM_MIN = 300.0f;
constexpr float HOME_PULLOFF_MM = 3.0f;
// Unhomed recovery only: conservative starting values; verify on hardware.
constexpr float RECOVERY_MAX_MM = 100.0f;
constexpr float RECOVERY_FEED_MM_MIN = 1000.0f;
constexpr unsigned HOME_SETTLE_MS = 250;
constexpr unsigned STEP_PULSE_US = 10, DIR_SETUP_US = 1000;
constexpr unsigned HEARTBEAT_TIMEOUT_MS = 2000; // host sends '~' while moving
constexpr bool HEARTBEAT_ENABLED = false;
// No ENA toggling: drivers remain enabled/holding. Mechanically secure vertical load.
// FS7 EvaKit analog output, wired through the measured 3:1 divider. MEASURE reports U = ADC voltage x ratio, in volts.
constexpr int AIR_SPEED_SENSOR_PIN = 34, PRESSURE_SENSOR_PIN = -1, TEMPERATURE_SENSOR_PIN = -1;
constexpr float VOLTAGE_DIVIDER_RATIO = 3.0f;
constexpr int SENSOR_ADC_OVERSAMPLE = 16;     // ADC conversions averaged into ONE voltage reading (reduces uncorrelated ADC noise ~sqrt(16) = 4x; not mains pickup)
constexpr bool DEBUG_SENSOR_SERIAL = false;   // true: print a DEBUG,SENSOR line before every MEASURE reply (slows readings ~6 ms each)
// FS7 calibration constants live on the PC (measurement_settings.py); the ESP32 only reports the voltage.
constexpr bool DEMO_SENSOR_MODE = false;
