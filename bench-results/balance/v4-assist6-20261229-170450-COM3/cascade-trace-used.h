#pragma once

#include <stdint.h>
#include <stdio.h>
#include "control.h"

// Once per boot. Keep the high-rate loop free of formatting and serial I/O.
// The final requested q may have triggered a stop before it reached the PWM.
typedef struct {
    int64_t us;
    float v, theta_ref, theta, ref[2], speed[2], request[2];
    float recovery, ma, scale, q[2], stall[2], rate;
} cascade_record_t;

enum { CASCADE_SAMPLES = 200 };
static cascade_record_t cascade_log[CASCADE_SAMPLES];
static unsigned cascade_count, cascade_next;

static void capture_cascade(int64_t us, const balance_t *b)
{
    cascade_log[cascade_next] = (cascade_record_t){
        us, b->velocity, b->theta_ref, b->theta,
        {b->wheel_ref[0],b->wheel_ref[1]}, {b->speed[0],b->speed[1]},
        {b->q_request[0],b->q_request[1]}, b->recovery, b->phase_peak_ma,
        b->current_scale, {b->q[0],b->q[1]}, {b->stall_s[0],b->stall_s[1]}, b->rate
    };
    cascade_next = (cascade_next+1) % CASCADE_SAMPLES;
    if (cascade_count<CASCADE_SAMPLES) ++cascade_count;
}

static void dump_cascade(void)
{
    if (!cascade_count) return;
    puts("CASCADE us,v_m_s,theta_ref_rad,theta_rad,w1_ref,w1,w2_ref,w2,q1_req,q2_req,"
         "recovery,phase_ma,scale,q1_cmd,q2_cmd,stall1_s,stall2_s,pitch_rate");
    for (unsigned i=0; i<cascade_count; ++i) {
        unsigned k=(cascade_next+CASCADE_SAMPLES-cascade_count+i)%CASCADE_SAMPLES;
        const cascade_record_t *r=&cascade_log[k];
        if (!(i%8)) vTaskDelay(1);
        printf("C,%lld,%.5f,%.6f,%.6f,%.4f,%.4f,%.4f,%.4f,%.5f,%.5f,"
               "%.3f,%.1f,%.3f,%.5f,%.5f,%.4f,%.4f,%.4f\n",
               (long long)r->us,r->v,r->theta_ref,r->theta,
               r->ref[0],r->speed[0],r->ref[1],r->speed[1],
               r->request[0],r->request[1],r->recovery,r->ma,r->scale,
               r->q[0],r->q[1],r->stall[0],r->stall[1],r->rate);
    }
}
