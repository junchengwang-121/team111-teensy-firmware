#pragma once
// Set true ONLY after verifying wiring, scale, polarity and limits.
constexpr bool HARDWARE_VERIFIED = false;
constexpr int STEP_PIN[2] = {2, 5};
constexpr int DIR_PIN[2] = {3, 6};
constexpr int ENABLE_PIN[2] = {4, 7};
constexpr bool ENABLE_LEVEL = false; // provisional, verify CL57T/interface polarity
constexpr bool DIR_INVERT[2] = {false, false};
// Replace placeholders with measured transmission / microstep configuration.
constexpr double STEPS_PER_UNIT[2] = {100.0, 100.0}; // pulses/degree, pulses/mm
constexpr double MIN_POS[2] = {-180.0, 0.0};
constexpr double MAX_POS[2] = {180.0, 78.74};
constexpr double MAX_SPEED[2] = {5.0, 2.0}; // degree/s, mm/s
constexpr double MAX_ACCEL[2] = {10.0, 4.0};
constexpr unsigned HEARTBEAT_MS = 1500;
