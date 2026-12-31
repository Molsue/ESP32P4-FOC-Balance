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
#define RECOVERY_KP         0.014f    // extra wheel P gain at high upright demand
#define RECOVERY_RISE_S     0.020f
#define RECOVERY_FULL_RAD_S 18.0f     // upright PID before wheel speed allocation
#define WHEEL_KI            0.020f
#define WHEEL_I_LIMIT       0.012f    // normalized q
#define PHASE_SOFT_MA       400.0f  // begin reducing both wheel commands together
#define PHASE_STOP_MA       600.0f  // measured phase, independent hard trip
#define SCALE_RECOVERY_S    0.10f   // time to restore full authority from zero
#define STALL_ERROR_RAD_S   4.5f
#define STALL_SPEED_RAD_S   0.25f
#define STALL_TIME_S        0.25f
#define ASSIST_PITCH_RAD    0.1047197551f // 6 degrees, offline only
#define ASSIST_DWELL_US     40000u
#define ASSIST_RATE_RAD_S   0.20f
#define ASSIST_WHEEL_RAD_S  0.75f
#define DOWN_DWELL_US       150000u
#define REST_DWELL_US       500000u
#define PITCH_RATE_STOP     2.5f
#define RETURN_RATE_STOP    3.0f
#define RETURN_GRACE_US     20000u
#define FALL_PITCH_RAD      0.5235987756f  // pi/6: stop at +/-30 deg from fixed upright
