#pragma once

// V4 stage 3. All angles in rad, time in s. Initial gains for simulation
// and bench validation, not a measured tuning for a particular vehicle.
#define WHEEL_RADIUS_M      0.03275f  // provisional V4 value, measure under load
#define MAX_SPEED_REF       0.10f     // m/s
#define MAX_TURN_REF        1.0f      // rad/s per side
#define SPEED_KP            0.39f     // rad / (m/s)
#define SPEED_KI            0.16f     // rad / m
#define SPEED_I_LIMIT       0.008f    // rad
#define PITCH_TRIM_LIMIT    0.05236f  // rad (3 deg)
#define PITCH_FILTER_S      0.070f
#define UPRIGHT_KP          225.0f    // (rad/s) / rad
#define UPRIGHT_KI          20.0f
#define UPRIGHT_KD          8.125f
#define UPRIGHT_I_LIMIT     0.30f     // rad/s
#define WHEEL_REF_LIMIT     6.0f      // rad/s, below filtered overspeed guard
#define WHEEL_KP            0.016f    // normalized q / (rad/s)
#define WHEEL_KI            0.020f
#define WHEEL_I_LIMIT       0.012f    // normalized q
#define Q_LIMIT             0.075f
#define SATURATION_TIME_S   0.095f
#define FALL_PITCH_RAD      0.5235987756f  // pi/6: stop at +/-30 deg from fixed upright
