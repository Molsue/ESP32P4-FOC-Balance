#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
#include "experiment.h"
#include "cascade_config.h"

static record_t records[H9_CAPACITY];
static const mounting_t mount={.axis={0,1,0},.up={0,0,1}};
static const float accel[]={0,0,9.81f},gyro[]={0,0,0};
static void line(const char *s) { puts(s); }

static void check_guards(void)
{
    trial_t t;
    balance_t b;
    assert(balance_init_assisted(&b,&mount,accel));
    assert(!h9_init(&t,-1,0) && !h9_init(&t,MODES,0));
    assert(h9_init(&t,PULSE,0)==(H9_PULSE_MRAD_S!=0));
    assert(h9_init(&t,SINE_050,0));
    b.pitch=.15f; b.rate=.5f; b.wheel_ref[0]=6; b.speed_i=SPEED_I_LIMIT;
    b.phase_peak_ma=430; b.current_scale=.85f; b.stall_s[0]=.02f;
    h9_record(&t,records,15000000,&b,-1,1);
    assert(t.state==RECORDING && t.count==1 && records[0].us==0);
    h9_record(&t,records,15009000,&b,-1,1);
    assert(t.state==RECORDING && t.count==2 && records[1].phase_ma==430);
    assert(records[0].w[0]==1 && records[0].w[1]==1);
    b.current_scale=1; b.wheel_ref[0]=0;
    h9_record(&t,records,15014000,&b,-1,1);
    h9_input(&t,17500000);
    assert(t.ref>0);
    b.wheel_ref[0]=6;
    for (int k=0;k<=50;k++) h9_record(&t,records,17500000+5000*k,&b,0,0);
    h9_input(&t,17755000);
    assert(t.ref==0 && t.state==RECORDING && t.count==54 && !strcmp(t.failure,"excitation_cut"));
    t.count=H9_CAPACITY;
    h9_record(&t,records,18000000,&b,0,0);
    assert(t.state==BUFFER_FULL);
    assert(balance_init_assisted(&b,&mount,accel));
    h9_injection=0.25f;
    assert(!balance_step(&b,0.005f,accel,gyro,0,0));
    assert(b.wheel_ref[0]==0.25f && b.wheel_ref[1]==0.25f && b.speed_ref==0);
    b.pitch=0.04f;
    assert(!balance_step(&b,0.005f,accel,gyro,0,0));
    assert(b.wheel_ref[0]==WHEEL_REF_LIMIT);
    b.phase_peak_ma=PHASE_STOP_MA;
    assert(balance_step(&b,0.005f,accel,gyro,0,0) && b.q[0]==0 && b.q[1]==0);
    h9_injection=0;
}

static int diagnostic_test(unsigned mask, unsigned warmup)
{
    balance_t b;
    trial_t t;
    const float ma[]={151,252}, tilt[]={-0.51f,0,9.797f};
    assert(h9_init(&t,BASE,0));
    assert(balance_init_assisted(&b,&mount,accel));
    for (unsigned j=0;j<warmup;j++) {
        assert(!balance_step(&b,.005f,accel,gyro,0,0));
        diag_capture(5000LL*(j+1),&b,0,0,ma)->sent=3;
    }
    if (mask) {
        assert(balance_init_assisted(&b,&mount,tilt));
        float raw1=(mask&1)?0:-1, raw2=(mask&2)?0:1;
        for (unsigned j=0;j<60;j++) {
            const char *err=balance_step(&b,.005f,tilt,gyro,raw1,raw2);
            diag_frame_t *r=diag_capture(5000LL*(j+warmup+1),&b,raw1,raw2,ma);
            assert(!r->sent);
            if (err) {
                assert(!strcmp(err,"stall") && r->tripped==mask && (j==49 || j==50));
                assert(!r->q[0] && !r->q[1]);
                diag_dump(line);
                h9_dump(&t,records,err,line);
                return 0;
            }
            assert(!r->tripped);
            r->sent=3;
        }
        assert(0);
    }
    diag_dump(line);
    h9_dump(&t,records,"abort",line);
    return 0;
}

int main(int argc,char **argv)
{
    if (argc==4 && !strcmp(argv[1],"trace"))
        return diagnostic_test(atoi(argv[2]),atoi(argv[3]));
    check_guards();
    if (argc<2) return 0;
    int mode=atoi(argv[1]);
    trial_t t;
    assert(h9_init(&t,mode,0));
    int edges=0;
    float maxref=0,prev=0;
    // Synthetic controller steps, no plant or serial hardware.
    for (int64_t now=5000;now<20000000;now+=5000) {
        balance_t b;
        assert(balance_init_assisted(&b,&mount,accel));
        h9_input(&t,now);
        assert(balance_set_reference(&b,t.ref,0));
        h9_injection=t.pulse;
        assert(!balance_step(&b,0.005f,accel,gyro,0,0));
        if (!prev && t.pulse) edges++;
        prev=t.pulse;
        maxref=fmaxf(maxref,fabsf(t.ref));
        assert(!t.ref || !t.pulse);
        float raw=argc>3 ? 0.001f*atoi(argv[3]) : 0;
        h9_record(&t,records,now,&b,-raw,raw);
        if (t.state==COMPLETE) break;
    }
    assert(t.state==COMPLETE);
    assert(edges==(mode==PULSE?2:0));
    if (mode!=PULSE) assert(fabsf(maxref-t.amplitude)<0.00001f);
    assert(t.count==(PRE_US+t.active_us+POST_US)/5000+1);
    h9_input(&t,21000000);
    assert(!t.pulse && !t.ref);
    h9_dump(&t,records,argc>2 ? argv[2] : "abort",line);
    return 0;
}
