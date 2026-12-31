#pragma once
#include "control.h"
#include <math.h>
#include <stdint.h>

// Owner-provided radius. No controller feedback constants are used.
#define DIAG_RADIUS_MM 31.2f
#define DIAG_RAD_PER_COUNT (6.28318530718f / 4096.0f)

static inline float diag_dot(const float *a, const float *b)
{
    return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
}

// Same signed pitch and fixed gravity reference as controller.c.
static inline float diag_pitch(const mounting_t *m, const float a[3])
{
    const float *u=m->up, *e=m->axis;
    const float cross[]={a[1]*u[2]-a[2]*u[1], a[2]*u[0]-a[0]*u[2], a[0]*u[1]-a[1]*u[0]};
    return atan2f(diag_dot(e,cross),diag_dot(a,u)-diag_dot(a,e)*diag_dot(u,e));
}

static inline int diag_delta(int now, int prev)
{
    int d=now-prev;
    return d>2048 ? d-4096 : d < -2048 ? d+4096 : d;
}

// Both counts already use the unified direction (-M1, +M2).
static inline float diag_distance(int64_t left, int64_t right, float delta_pitch)
{
    return DIAG_RADIUS_MM*(0.5f*(left+right)*DIAG_RAD_PER_COUNT+delta_pitch);
}
