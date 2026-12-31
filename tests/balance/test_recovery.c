// Nonlinear disturbance after arming. Parameters are illustrative, not a
// measurement of the P4 vehicle. Both directions use the production controller.
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "control.h"
#include "cascade_config.h"

static const char *release(float deg, float initial_rate)
{
    const float dt=.005f, g=9.81f, h=.065f, r=WHEEL_RADIUS_M, count=6.2831853f/4096;
    const float mass=1, total=mass+.24f, inertia=mass*(h*h+.05f*.05f);
    const mounting_t m={.axis={0,1,0},.up={1,0,0}};
    balance_t b;
    assert(balance_init_assisted(&b,&m,(float[]){g,0,0}));
    // The axle starts at rest, the body may still be rotating outward.
    float p=deg*0.01745329252f, rate=initial_rate, v=0, x=0, amps=0;
    b.pitch=p-dt*rate;
    float prev=roundf(-b.pitch/count)*count, peak=0, travel=0;
    float acc[]={g*cosf(p),0,g*sinf(p)}, gyro[]={0,rate,0};
    const char *result=NULL;
    int n=0, settled=0;
    for (; n<1200; ++n) {
        float encoder=roundf((x/r-p)/count)*count;
        float w=(encoder-prev)/dt;
        prev=encoder;
        // Use the model current magnitude as an approximation of phase peak.
        b.phase_peak_ma=1000*fabsf(amps);
        result=balance_step(&b,dt,acc,gyro,-w,w);
        if (result) break;
        peak=fmaxf(peak,fabsf(b.q[0]));
        float s=sinf(p), c=cosf(p), coupling=mass*h*c;
        float det=total*inertia-coupling*coupling;
        amps=(12*b.q[0]-.06f*(v/r-rate))/5.5f;
        float torque=2*.09f*amps;
        float force=torque/r+mass*h*s*rate*rate;
        float moment=mass*g*h*s-torque;
        float accel=(force*inertia-coupling*moment)/det;
        float alpha=(total*moment-coupling*force)/det;
        gyro[1]=rate;
        acc[0]=g*c+accel*s-.07f*rate*rate;
        acc[2]=g*s-accel*c-.07f*alpha;
        p+=dt*(rate+.5f*dt*alpha);
        x+=dt*(v+.5f*dt*accel);
        travel=fmaxf(travel,fabsf(x));
        rate+=dt*alpha;
        v+=dt*accel;
        settled=(fabsf(p)<.002f && fabsf(v)<.003f && fabsf(rate)<.03f) ? settled+1 : 0;
    }
    if (!result) result=settled>=100 ? "ok" : "unsettled";
    printf("%+.1f deg %s initial_rate=%+.2f t=%.3f q_peak=%.4f max_x=%.3f end_deg=%.2f w=%.2f rate=%.2f\n",
           deg,result,initial_rate,n*dt,peak,travel,p*57.29578f,b.speed[0],rate);
    return result;
}

int main(void)
{
    const float angles[]={1,1.3f,1.5f,2,2.5f,3,4,5,6,7,8,9,10,15,20,25,29.9f,30};
    for (unsigned k=0;k<sizeof angles/sizeof *angles;++k) {
        const char *pos=release(angles[k],0), *neg=release(-angles[k],0);
        assert(!strcmp(pos,neg));
        if (angles[k]<=8) assert(!strcmp(pos,"ok"));
        if (angles[k]==30) assert(!strcmp(pos,"fall"));
    }
    for (int k=1;k<=4;++k) {
        const char *pos=release(3,k*.5f), *neg=release(-3,-k*.5f);
        assert(!strcmp(pos,neg));
        if (k==1) assert(!strcmp(pos,"ok"));
    }
    for (int sign=-1;sign<=1;sign+=2) {
        assert(!strcmp(release(sign*5.9f,sign*.19f),"ok"));
        assert(!strcmp(release(sign*5.9f,-sign*.19f),"ok"));
    }
    return 0;
}
