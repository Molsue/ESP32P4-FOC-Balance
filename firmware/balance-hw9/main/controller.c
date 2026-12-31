#include "control.h"
// HW9 begin
#include "experiment.h"
// HW9 end
#include "cascade_config.h"
#include <math.h>
#include <stddef.h>

float dot(const float a[3], const float b[3])
{
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}

static float clamp(float x, float max)
{
    return fminf(max, fmaxf(-max, x));
}

float electrical(int i, float raw_rad, float zero)
{
    // A positive field sweep decreases M1 counts and increases M2 counts.
    return (i ? 7.0f : -7.0f)*raw_rad + zero;
}

static float tilt(const mounting_t *m, const float a[3])
{
    const float *u = m->up, *e = m->axis;
    const float cross[] = {a[1]*u[2]-a[2]*u[1], a[2]*u[0]-a[0]*u[2], a[0]*u[1]-a[1]*u[0]};
    return atan2f(dot(e,cross), dot(a,u)-dot(a,e)*dot(u,e));
}

static bool init_pose(balance_t *b, const mounting_t *m, const float a[3], bool assisted)
{
    if (!(fabsf(dot(m->up,m->up)-1) < 0.01f && fabsf(dot(m->axis,m->axis)-1) < 0.01f &&
          fabsf(dot(m->axis,m->up)) < 0.15f && fabsf(m->zero[0]) <= 3.142f &&
          fabsf(m->zero[1]) <= 3.142f && fabsf(sqrtf(dot(a,a))-9.81f) < 0.6f &&
          fabsf(dot(a,m->axis)/9.81f-dot(m->up,m->axis)) < 0.05f)) return false;
    float pitch = tilt(m,a);
    if (!(fabsf(pitch) < (assisted ? ASSIST_PITCH_RAD : 0.02618f))) return false;
    *b = (balance_t){.mount=*m, .pitch=pitch, .theta=-pitch, .current_scale=1,
                     .assisted=assisted};
    return true;
}

bool balance_init(balance_t *b, const mounting_t *m, const float a[3])
{
    return init_pose(b,m,a,false);
}

bool balance_init_assisted(balance_t *b, const mounting_t *m, const float a[3])
{
    return init_pose(b,m,a,true);
}

bool balance_set_reference(balance_t *b, float speed_m_s, float turn_rad_s)
{
    if (!(fabsf(speed_m_s) <= MAX_SPEED_REF && fabsf(turn_rad_s) <= MAX_TURN_REF)) {
        b->speed_ref = b->turn_ref = 0;
        return false;
    }
    b->speed_ref = speed_m_s;
    b->turn_ref = turn_rad_s;
    return true;
}

// Freeze integration into an active limit, but always allow unwinding.
static float integrate(float state, float change, float bound, bool blocked)
{
    if (blocked && state*change >= 0) return state;
    return clamp(state + change, bound);
}

static const char *cascade(balance_t *b, float dt)
{
    // 1. Use relative encoder speeds, exactly as in the V4 diagram.
    b->velocity = WHEEL_RADIUS_M * 0.5f * (b->speed[0]+b->speed[1]);
    float ev = b->velocity - b->speed_ref;
    float trim = SPEED_KP*ev + b->speed_i;
    b->theta_ref += dt/(PITCH_FILTER_S+dt) *
                    (clamp(trim,PITCH_TRIM_LIMIT) - b->theta_ref);

    // 2. Fixed mechanical up is theta0=0. P4 positive pitch requires
    // positive wheel effort. D on measurement avoids reference kicks.
    b->theta = -b->pitch;
    float ep = b->theta_ref - b->theta;
    float requested = UPRIGHT_KP*ep + b->upright_i + UPRIGHT_KD*b->rate;
// HW9 begin
    // Common-mode input before allocation, limits, anti-windup and recovery.
    requested+=h9_injection;
// HW9 end
    float common = clamp(requested,WHEEL_REF_LIMIT);
    float turn = clamp(b->turn_ref,WHEEL_REF_LIMIT-fabsf(common));
    b->wheel_ref[0] = common + turn;
    b->wheel_ref[1] = common - turn;

    // 3. Schedule extra wheel P gain only when upright demand exceeds
    // available speed. Drop it immediately when the PID backs off.
    float demand = (fabsf(requested)-WHEEL_REF_LIMIT)/(RECOVERY_FULL_RAD_S-WHEEL_REF_LIMIT);
    b->recovery = fminf(b->recovery+dt/RECOVERY_RISE_S,fmaxf(0,fminf(1,demand)));

    // Reduce both commands together as measured phase current rises.
    // Recover gradually so a single low reading cannot restore full drive.
    float headroom = (PHASE_STOP_MA-b->phase_peak_ma)/(PHASE_STOP_MA-PHASE_SOFT_MA);
    b->current_scale = fminf(headroom,fminf(1,b->current_scale+dt/SCALE_RECOVERY_S));
    bool blocked = b->current_scale < 1 || fabsf(requested) >= WHEEL_REF_LIMIT;
    bool stalled = false;
    for (int i=0; i<2; ++i) {
        float ew = b->wheel_ref[i] - b->speed[i];
        float q = WHEEL_KP*ew + b->wheel_i[i]
                + RECOVERY_KP*b->recovery*clamp(ew,WHEEL_REF_LIMIT);
        if (!(fabsf(q) <= 0.4f)) return "output"; // p4_wheel_set_dq, d=0
        b->q_request[i] = q;
        bool stuck = fabsf(ew) >= STALL_ERROR_RAD_S && fabsf(b->speed[i]) < STALL_SPEED_RAD_S;
        b->stall_s[i] = stuck ? b->stall_s[i]+dt : 0;
        stalled |= b->stall_s[i] >= STALL_TIME_S;
        b->wheel_i[i] = integrate(b->wheel_i[i],WHEEL_KI*ew*dt,
                                  WHEEL_I_LIMIT,blocked || stuck);
    }
    if (stalled) return "stall";
    b->upright_i = integrate(b->upright_i,UPRIGHT_KI*ep*dt,UPRIGHT_I_LIMIT,blocked);
    b->speed_i = integrate(b->speed_i,SPEED_KI*ev*dt,SPEED_I_LIMIT,
                           blocked || fabsf(trim) >= PITCH_TRIM_LIMIT);
    for (int i=0; i<2; ++i) b->q[i] = b->q_request[i]*b->current_scale;
    return NULL;
}

const char *balance_step(balance_t *b, float dt, const float a[3], const float g[3],
                         float w1, float w2)
{
    b->q[0] = b->q[1] = 0;
    if (!(b->phase_peak_ma >= 0 && b->phase_peak_ma < PHASE_STOP_MA)) return "current";
    if (!(dt > 0 && dt <= 0.012f)) return "dt";
    float norm = sqrtf(dot(a,a));
    float gyro_sq = dot(g,g);
    if (!(norm > 3 && norm < 20 && gyro_sq < 16 &&
          fabsf(dot(a,b->mount.axis)/norm-dot(b->mount.up,b->mount.axis)) < 0.40f))
        return "imu";
    unsigned us = (unsigned)(dt*1e6f+0.5f);
    bool gravity = fabsf(norm-9.81f) < 1.4f;
    if (b->assisted) {
        // Independent gravity check if fused pitch lags a stationary fallen body.
        bool down = gravity && gyro_sq < 0.25f && dot(a,b->mount.up) <= 0.5f*norm;
        b->down_us = down ? b->down_us+us : 0;
        if (b->down_us >= DOWN_DWELL_US) return "down";
    }
    float last_pitch = b->pitch;
    b->rate = dot(g,b->mount.axis);
    b->pitch += dt*b->rate;
    // Gyro dominates during acceleration. Bound the correction from apparent gravity.
    if (gravity)
        b->pitch += dt/(0.65f+dt)*clamp(tilt(&b->mount,a)-b->pitch, 0.12f);
    if (!(fabsf(b->pitch) < FALL_PITCH_RAD)) return "fall";
    // A high rate away from upright always trips immediately. Only a brief
    // inward transient can continue, and never past the upright crossing.
    if (fabsf(b->rate) >= PITCH_RATE_STOP) {
        if (!b->assisted || fabsf(b->rate) >= RETURN_RATE_STOP ||
            b->pitch*b->rate >= 0 || fabsf(b->pitch) >= fabsf(last_pitch))
            return "pitch_rate";
        b->returning_us += us;
        if (b->returning_us >= RETURN_GRACE_US) return "pitch_rate";
    } else {
        b->returning_us = 0;
    }
    const float relative[] = {-w1,w2};
    float excursion[2];
    for (int i=0; i<2; ++i) {
        if (!(fabsf(relative[i]) < 15)) return "encoder";
        b->speed[i] += dt/(0.025f+dt)*(relative[i]-b->speed[i]);
        b->travel[i] += dt*relative[i];
        if (fabsf(b->speed[i]) > 7) return "overspeed";
        excursion[i] = b->travel[i]-b->origin[i];
        if (fabsf(excursion[i]) > 3.5f) return "travel";
    }
    if (fabsf(b->speed[0]-b->speed[1]) > 4 || fabsf(excursion[0]-excursion[1]) > 0.7f)
        return "mismatch";
    if (b->assisted) {
        // Rebase only after both encoders stop. Continuous rolling never qualifies.
        bool rest = gravity && dot(a,b->mount.up) > 0.999f*norm &&
                    fabsf(b->pitch) < 0.0174533f && gyro_sq < 0.01f &&
                    relative[0] == 0 && relative[1] == 0 &&
                    fabsf(b->speed[0]) < 0.10f && fabsf(b->speed[1]) < 0.10f;
        b->rest_us = rest ? b->rest_us+us : 0;
        if (b->rest_us >= REST_DWELL_US) {
            for (int i=0; i<2; ++i) b->origin[i] = b->travel[i];
            b->rest_us = REST_DWELL_US;
        }
    }
    if (b->down_us) {
        // No corrective drive while gravity indicates a stationary fallen body.
        b->theta = -b->pitch;
        b->velocity = WHEEL_RADIUS_M * 0.5f * (b->speed[0]+b->speed[1]);
        b->wheel_ref[0] = b->wheel_ref[1] = 0;
        b->q_request[0] = b->q_request[1] = 0;
        return NULL;
    }
    return cascade(b,dt);
}
