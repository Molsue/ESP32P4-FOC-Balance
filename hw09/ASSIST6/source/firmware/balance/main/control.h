#pragma once
#include <stdbool.h>

typedef struct {
    float zero[2];   // electrical phase offsets, radians
    float axis[3];   // positive wheel rotation axis in sensor coordinates
    float up[3];     // accelerometer direction at mechanical upright
} mounting_t;

typedef struct {
    mounting_t mount;
    float pitch, rate, speed[2], travel[2], q[2];
    float phase_peak_ma;                  // input: max abs phase across both wheels this frame
    float recovery, current_scale, stall_s[2];
    bool assisted;
    unsigned down_us, rest_us, returning_us;
    float origin[2];   // wheel travel at last confirmed rest, never the IMU reference
    // V4 state, SI units. pitch is P4-positive, theta is diagram-positive.
    float speed_ref, turn_ref;             // m/s, differential rad/s
    float velocity, theta, theta_ref;
    float wheel_ref[2], q_request[2];
    float speed_i, upright_i, wheel_i[2];  // integrator contributions
} balance_t;

float electrical(int i, float raw_rad, float zero);
float dot(const float a[3], const float b[3]);
bool balance_init(balance_t *b, const mounting_t *m, const float accel[3]);
bool balance_init_assisted(balance_t *b, const mounting_t *m, const float accel[3]);
// STAND and HOLD keep both references at zero. No new remote actuator commands.
bool balance_set_reference(balance_t *b, float speed_m_s, float turn_rad_s);
const char *balance_step(balance_t *b, float dt, const float a[3], const float g[3],
                         float w1, float w2);
