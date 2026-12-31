#include <assert.h>
#include <stdio.h>
#include "passive_math.h"

int main(void)
{
    mounting_t mount={.axis={0,-1,0},.up={1,0,0}};
    float a=100*DIAG_RAD_PER_COUNT;
    float tilt[]={9.81f*cosf(a),0,-9.81f*sinf(a)};
    float p=diag_pitch(&mount,tilt);
    assert(fabsf(diag_pitch(&mount,mount.up))<1e-6f);
    assert(fabsf(p-a)<1e-6f);
    assert(diag_delta(2,4094)==4 && diag_delta(4094,2)==-4);
    assert(diag_delta(0,0)==0 && diag_delta(2048,0)==2048);
    assert(fabsf(diag_distance(-100,-100,p))<0.0001f);
    assert(fabsf(diag_distance(4096,4096,0)-196.03538f)<0.0001f);
    assert(fabsf(diag_distance(0,0,1.0f)-31.2f)<0.0001f);
    assert(fabsf(diag_distance(-127,127,0))<1e-6f);
    printf("PASS fixed zero, signed tilt, wrap, roll compensation, R=31.2 mm, one turn %.5f mm\n",
           diag_distance(4096,4096,0));
}
