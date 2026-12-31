#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "control.h"
#include "cascade_config.h"

static const mounting_t mount = {.axis = {0,1,0}, .up = {1,0,0}};
static const float upright[] = {9.81f,0,0}, still[] = {0,0,0};

static void expect(const char *actual, const char *reason)
{
    assert(actual && !strcmp(actual, reason));
}

static void signs(void)
{
    for (int i=0; i<2; ++i) {
        float zero = i ? -0.3f : 0.4f, dir = i ? 1 : -1;
        assert(fabsf(electrical(i,0.1f,zero) - (zero + dir*0.7f)) < 1e-6f);
        const float tau = 6.28318530718f;
        assert(fabsf(remainderf(electrical(i,tau,zero)-zero,tau)) < 1e-5f);
    }
    for (int axis=-1; axis<=1; axis+=2) {
        mounting_t m = mount;
        m.axis[1] = axis;
        for (int s=-1; s<=1; s+=2) {
            // A positive rotation about +Y moves apparent gravity from +X towards +Z.
            const float p = s*0.01f;
            const float a[] = {9.81f*cosf(p),0,axis*9.81f*sinf(p)};
            const float g[] = {0,axis*s*0.1f,0};
            balance_t b;
            assert(balance_init(&b,&m,a) && fabsf(b.pitch-p) < 1e-6f);
            assert(!balance_step(&b,0.005f,a,still,0,0));
            assert(s*b.q[0] > 0 && b.q[0] == b.q[1]);
            assert(balance_init(&b,&m,upright));
            assert(!balance_step(&b,0.005f,upright,g,0,0));
            assert(s*b.rate > 0 && s*b.pitch > 0 && s*b.q[0] > 0 && b.q[0] == b.q[1]);
        }
    }
    // Remounting the IMU swaps +Y pitch for +Z and changes the accelerometer sign.
    mounting_t rotated = {.axis = {0,0,1}, .up = {1,0,0}};
    balance_t b;
    assert(balance_init(&b,&rotated,(float[]){9.81f,-0.1f,0}) && b.pitch > 0);
    assert(!balance_step(&b,0.005f,upright,(float[]){0,-0.1f,0.1f},0,0));
    assert(b.rate > 0 && b.q[0] > 0);
}

static void guards(void)
{
    balance_t b;
    mounting_t bad = mount;
    bad.axis[0] = 1;
    assert(!balance_init(&b,&bad,upright));
    bad = mount;
    bad.zero[1] = NAN;
    assert(!balance_init(&b,&bad,upright));
    assert(!balance_init(&b,&mount,still));
    assert(!balance_init(&b,&mount,(float[]){9.81f,0,0.27f}));
    assert(balance_init(&b,&mount,(float[]){9.81f,0,0.25f}));
    assert(balance_init(&b,&mount,upright));
    assert(!balance_step(&b,0.012f,upright,still,0,0));
    assert(b.q[0] == 0 && b.q[1] == 0);
    expect(balance_step(&b,0,upright,still,0,0),"dt");
    expect(balance_step(&b,0.012001f,upright,still,0,0),"dt");
    expect(balance_step(&b,NAN,upright,still,0,0),"dt");
    expect(balance_step(&b,0.005f,still,still,0,0),"imu");
    expect(balance_step(&b,0.005f,(float[]){0,9.81f,0},still,0,0),"imu");
    expect(balance_step(&b,0.005f,upright,(float[]){NAN,0,0},0,0),"imu");
    expect(balance_step(&b,0.005f,upright,still,-15,0),"encoder");
    expect(balance_step(&b,0.005f,upright,still,0,NAN),"encoder");
    expect(balance_step(&b,0.005f,upright,(float[]){0,-2.5f,0},0,0),"pitch_rate");
    assert(balance_init(&b,&mount,upright));
    b.speed[0]=7;
    expect(balance_step(&b,0.005f,upright,still,-8,0),"overspeed");
    // Isolate the running pitch guard from the narrower arming gate.
    const float thirty = acosf(-1.0f)/6.0f;
    const float angles[] = {0.18f, nextafterf(thirty,0), thirty, nextafterf(thirty,1)};
    for (int sign=-1; sign<=1; sign+=2) {
        for (int i=0; i<4; ++i) {
            assert(balance_init(&b,&mount,upright));
            b.pitch = sign*angles[i];
            const float gravity[] = {9.81f*cosf(b.pitch),0,9.81f*sinf(b.pitch)};
            const char *reason = balance_step(&b,0.005f,gravity,still,0,0);
            if (i<2) assert(!reason);
            else expect(reason,"fall");
        }
    }

    assert(balance_init(&b,&mount,upright));
    assert(!balance_step(&b,0.005f,upright,still,-2,2));
    assert(b.speed[0] > 0 && b.speed[0] == b.speed[1]);
    assert(b.travel[0] > 0 && b.travel[0] == b.travel[1]);
    b.travel[0] = 0.72f;
    expect(balance_step(&b,0.005f,upright,still,0,0),"mismatch");
    b.travel[0] = b.travel[1] = 3.51f;
    expect(balance_step(&b,0.005f,upright,still,0,0),"travel");

}

static void assisted_guards(void)
{
    balance_t b;
    const float dt=.005f;
    for (int sign=-1;sign<=1;sign+=2) {
        float p=sign*.103f;
        float a[]={9.81f*cosf(p),0,9.81f*sinf(p)};
        assert(!balance_init(&b,&mount,a));
        assert(balance_init_assisted(&b,&mount,a));
        assert(fabsf(b.pitch-p)<1e-6f && b.mount.up[2]==0);
        assert(!balance_init_assisted(&b,&mount,(float[]){9.81f,0,sign*1.05f}));
        assert(balance_init_assisted(&b,&mount,a));
        expect(balance_step(&b,dt,a,(float[]){0,sign*2.5f,0},0,0),"pitch_rate");
        assert(balance_init_assisted(&b,&mount,a));
        expect(balance_step(&b,dt,a,(float[]){0,-sign*3.0f,0},0,0),"pitch_rate");
        assert(balance_init_assisted(&b,&mount,a));
        for (int i=0;i<3;++i)
            assert(!balance_step(&b,dt,a,(float[]){0,-sign*2.6f,0},0,0));
        expect(balance_step(&b,dt,a,(float[]){0,-sign*2.6f,0},0,0),"pitch_rate");
        assert(balance_init_assisted(&b,&mount,upright));
        b.pitch=sign*.53f;
        expect(balance_step(&b,dt,upright,still,0,0),"fall");
    }
    const float down[]={0,0,9.81f};
    assert(balance_init_assisted(&b,&mount,upright));
    for (int i=0;i<20;++i) {
        assert(!balance_step(&b,dt,down,still,0,0));
        assert(b.q[0]==0 && b.q[1]==0);
    }
    assert(!balance_step(&b,dt,upright,still,0,0) && !b.down_us);
    for (int i=0;i<29;++i) assert(!balance_step(&b,dt,down,still,0,0));
    expect(balance_step(&b,dt,down,still,0,0),"down");
    assert(balance_init_assisted(&b,&mount,upright));
    b.travel[0]=b.travel[1]=3.4f;
    for (int i=0;i<99;++i) assert(!balance_step(&b,dt,upright,still,0,0));
    assert(b.origin[0]==0);
    assert(!balance_step(&b,dt,upright,still,0,0));
    assert(b.origin[0]==3.4f && b.origin[1]==3.4f);
    assert(b.mount.up[0]==1 && b.mount.up[2]==0);
    for (int i=0;i<200;++i) assert(!balance_step(&b,dt,upright,still,-.2f,.2f));
    assert(b.travel[0]>3.5f && b.origin[0]==3.4f && b.rest_us==0);
    b.travel[0]=b.travel[1]=6.91f;
    expect(balance_step(&b,dt,upright,still,0,0),"travel");
    assert(balance_init_assisted(&b,&mount,upright));
    b.travel[0]=.71f;
    expect(balance_step(&b,dt,upright,still,0,0),"mismatch");
    assert(balance_init_assisted(&b,&mount,upright));
    b.phase_peak_ma=600;
    expect(balance_step(&b,dt,upright,still,0,0),"current");
    puts("Offline takeover, rate, rest, travel and down checks passed.");
}

static void recovery_guards(void)
{
    const float dt=.005f;
    balance_t b;
    for (int sign=-1; sign<=1; sign+=2) {
        // A loaded wheel which is making progress must outlast both timers.
        assert(balance_init(&b,&mount,upright));
        b.pitch=sign*.10f;
        const float a[]={9.81f*cosf(b.pitch),0,9.81f*sinf(b.pitch)};
        for (int n=0;n<70;++n) {
            assert(!balance_step(&b,dt,a,still,-sign,sign));
            assert(sign*b.q[0]>.075f && b.q[0]==b.q[1]);
            assert(b.q[0]==b.q_request[0]);
            assert(b.stall_s[0]==(n==0 ? dt : 0));  // filter starts at zero
        }
        assert(b.recovery==1 && b.speed_i==0 && b.upright_i==0);
        // Just one locked wheel must stop both, even if the other turns.
        for (int locked=0;locked<2;++locked) {
            assert(balance_init(&b,&mount,upright));
            b.pitch=sign*.10f;
            const char *reason=NULL;
            int steps=0;
            while (!reason && steps<60) {
                reason=balance_step(&b,dt,a,still,locked ? -sign : 0,locked ? 0 : sign);
                ++steps;
            }
            expect(reason,"stall");
            assert(steps>=50 && steps<=51 && b.stall_s[1-locked]==0);
            assert(b.q[0]==0 && b.q[1]==0);
        }
    }
    assert(balance_init(&b,&mount,upright));
    b.pitch=.01f;
    b.phase_peak_ma=500;
    assert(!balance_step(&b,dt,upright,still,-1,0));
    assert(b.current_scale==.5f && b.q[0]!=b.q[1]);
    for (int i=0;i<2;++i) assert(b.q[i]==.5f*b.q_request[i] && b.wheel_i[i]==0);
    assert(b.speed_i==0 && b.upright_i==0);
    b.phase_peak_ma=0;
    assert(!balance_step(&b,dt,upright,still,0,0));
    assert(b.current_scale>.5f && b.current_scale<.6f);
    for (int n=0;n<20;++n) assert(!balance_step(&b,dt,upright,still,0,0));
    assert(b.current_scale==1);
    b.phase_peak_ma=600;
    expect(balance_step(&b,dt,upright,still,0,0),"current");
    assert(b.q[0]==0 && b.q[1]==0);
    b.phase_peak_ma=NAN;
    expect(balance_step(&b,dt,upright,still,0,0),"current");
}

static void cascade_signals(void)
{
    balance_t b;
    const float dt=0.005f;
    assert(balance_init(&b,&mount,upright));
    assert(balance_set_reference(&b,0.02f,0));
    assert(!balance_step(&b,dt,upright,still,0,0));
    float expected=-0.02f*SPEED_KP*dt/(dt+PITCH_FILTER_S);
    assert(fabsf(b.theta_ref-expected)<1e-7f);
    assert(fabsf(b.wheel_ref[0]-UPRIGHT_KP*expected)<1e-6f);
    assert(fabsf(b.q[0]-WHEEL_KP*b.wheel_ref[0])<1e-7f);
    assert(b.speed_i<0 && b.upright_i<0 && b.wheel_i[0]<0 && b.q[0]==b.q[1]);
    assert(!balance_set_reference(&b,NAN,0));
    assert(!balance_set_reference(&b,0,MAX_TURN_REF+1));
    assert(b.speed_ref==0 && b.turn_ref==0);
    assert(balance_init(&b,&mount,upright));
    assert(b.theta_ref==0 && b.speed_i==0 && b.upright_i==0 && b.wheel_i[0]==0);
    assert(balance_set_reference(&b,0,0.4f));
    assert(!balance_step(&b,dt,upright,still,0,0));
    assert(b.q[0]>0 && b.q[1]==-b.q[0]);
    assert(b.wheel_i[0]==-b.wheel_i[1] && b.wheel_i[0]>0);

    assert(balance_init(&b,&mount,upright));
    assert(!balance_step(&b,dt,upright,still,-2,1));
    assert(fabsf(b.velocity-WHEEL_RADIUS_M*(b.speed[0]+b.speed[1])/2)<1e-7f);
    assert(b.theta_ref>0 && b.wheel_ref[0]==b.wheel_ref[1]);
    assert(b.q[0]<b.q[1] && b.wheel_i[0]<b.wheel_i[1]);
    assert(balance_init(&b,&mount,upright));
    assert(balance_set_reference(&b,0,MAX_TURN_REF));
    b.pitch=0.15f;
    for (int i=0; i<30; ++i) {
        assert(!balance_step(&b,dt,upright,still,0.2f,-0.2f));
        assert(b.wheel_ref[0]==WHEEL_REF_LIMIT && b.wheel_ref[1]==WHEEL_REF_LIMIT);
        assert(b.q_request[0]>.075f && b.q[0]==b.q_request[0]);
        assert(b.recovery==fminf(1,(i+1)*.25f));
        assert(b.speed_i==0 && b.upright_i==0 && b.wheel_i[0]==0 && b.wheel_i[1]==0);
    }
    b.pitch=-0.004f;
    assert(!balance_step(&b,dt,upright,still,0,0));
    assert(b.recovery==0 && b.stall_s[0]==0 && b.q[1]<0);
}

// Illustrative coupled wheel/body dynamics, not an identified vehicle.
// Encoder counts include body rotation. Apply one sample of IMU latency.
static void response(float mass, float pitch, float rate, float v, float ref)
{
    const float dt=0.005f, h=0.065f, radius=0.03275f, count=6.2831853f/4096;
    const float total=mass+0.24f, coupling=mass*h;
    const float inertia=mass*(h*h+0.05f*0.05f);
    const float det=total*inertia-coupling*coupling;
    float dist=0, prev=roundf(-pitch/count)*count;
    float acc[]={9.81f,0,9.81f*pitch}, gyro[]={0,0,0};
    float peak=0, max_q=0, cruise=0;
    balance_t b;
    assert(balance_init(&b,&mount,acc));
    for (int n=0; n<3000; ++n) {
        float rotor=roundf((dist/radius-pitch)/count)*count;
        float measured=(rotor-prev)/dt;
        prev=rotor;
        assert(balance_set_reference(&b,n<800 ? ref : 0,0));
        const char *fault=balance_step(&b,dt,acc,gyro,-measured,measured);
        if (fault) fprintf(stderr,"response step %d: %s\n",n,fault);
        assert(!fault);
        peak=fmaxf(peak,fabsf(pitch));
        max_q=fmaxf(max_q,fabsf(b.q[0]));
        if (n>=600 && n<800) cruise+=v/200;
        float speed=v/radius-rate;
        float torque=2*(0.09f/5.5f)*(12*b.q[0]-0.06f*speed);
        float force=torque/radius;
        float moment=coupling*9.81f*pitch-torque;
        float accel=(force*inertia-coupling*moment)/det;
        float alpha=(total*moment-coupling*force)/det;
        gyro[1]=rate;
        acc[2]=9.81f*pitch-accel-0.07f*alpha;
        pitch+=dt*(rate+0.5f*dt*alpha);
        dist+=dt*(v+0.5f*dt*accel);
        rate+=dt*alpha;
        v+=dt*accel;
    }
    printf("model m=%.2f peak=%.3f deg max_q=%.4f cruise=%.4f end_v=%.5f\n",
           mass,peak*57.29578f,max_q,cruise,v);
    fflush(stdout);
    assert(peak>0.0001f && peak<0.04f && max_q<=.075f);
    assert(fabsf(pitch)<0.002f && fabsf(v)<0.003f);
    if (ref) assert(fabsf(cruise-ref)<0.004f);
}

int main(void)
{
    signs();
    guards();
    assisted_guards();
    recovery_guards();
    cascade_signals();
    for (int s=-1; s<=1; s+=2) {
        response(0.75f,0,s*0.12f,0,0);
        response(1.5f,0,0,s*0.04f,0);
        response(1.0f,0,0,0,s*0.012f);
        response(1.0f,s*0.015f,0,0,0);
    }
    puts("Balance orientation, electrical angle, wheel signs and stop guards passed.");
    return 0;
}
