#include "experiment.h"
#include "cascade_config.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

float h9_injection;

const char *h9_mode(int mode)
{
    if (mode==CENTER_25 || mode==CENTER_50) return "stroke";
    return mode == BASE ? "base" : mode == PULSE ? "pulse" : "sine";
}

bool h9_init(trial_t *t, int mode, int64_t now)
{
    static const float freq[MODES]={0,0.5f,0.75f,1,1.5f,0,0.5f,0.5f};
    *t=(trial_t){.mode=mode,.boot=now,.state=BUFFER_FULL,.failure="config"};
    if (mode<BASE || mode>=MODES || (mode==PULSE && !H9_PULSE_MRAD_S)) return false;
    t->hz=freq[mode];
    t->width_ms=H9_WIDTH_MS;
    t->gap_ms=H9_GAP_MS;
    t->amplitude=(mode==PULSE ? H9_PULSE_MRAD_S : mode==BASE ? 0 : H9_SINE_MM_S)/1000.0f;
    t->active_us=mode==BASE ? 3000000u : mode==PULSE ?
        (2*H9_WIDTH_MS+H9_GAP_MS)*1000u : (unsigned)(6000000.0f/t->hz+0.5f);
    if (mode==CENTER_25 || mode==CENTER_50) {
        if (!H9_CENTER_TEST) return false;
        // Ideal reference travel about the starting point, not position feedback.
        const float metres=mode==CENTER_25 ? 0.0025f : 0.005f;
        t->amplitude=6.28318530718f*t->hz*metres;
        if (t->amplitude>0.020f) return false;
        t->active_us=14000000u; // 1 s lead, 6 cycles at 0.50 Hz, 1 s return
        t->width_ms=t->gap_ms=0;
    }
    t->state=START_RECORD;
    t->failure=NULL;
    return true;
}

static void stop_full(trial_t *t)
{
    t->failure="capacity";
    t->state=BUFFER_FULL;
    t->ref=t->pulse=0;
}

void h9_input(trial_t *t, int64_t now)
{
    t->ref=t->pulse=0;
    if (t->state!=RECORDING || t->failure) return;
    if (t->count>=H9_CAPACITY) { stop_full(t); return; }
    int64_t elapsed=now-t->origin-PRE_US;
    if (elapsed<0 || elapsed>=t->active_us) return;
    if (t->mode==CENTER_25 || t->mode==CENTER_50) {
        // Negative half-sine to -A, six cycles from -A to +A, then return to 0.
        float scale=1.0f;
        if (elapsed<1000000) scale=-0.5f;
        else if (elapsed<13000000) elapsed=(elapsed-1000000)%2000000;
        else { elapsed-=13000000; scale=0.5f; }
        t->ref=scale*t->amplitude*sinf(3.14159265359f*(float)elapsed*1e-6f);
    } else if (t->mode==PULSE) {
        const int width=H9_WIDTH_MS*1000;
        if (elapsed<width || elapsed>=width+H9_GAP_MS*1000)
            t->pulse=t->amplitude;
    } else if (t->hz>0) {
        t->ref=t->amplitude*sinf(6.28318530718f*t->hz*(float)elapsed*1e-6f);
    }
}

// Called only after both PWM writes succeeded. No formatting or I/O during drive.
void h9_record(trial_t *t, record_t *buf, int64_t now, const balance_t *b,
               float raw1, float raw2)
{
    if (t->state==START_RECORD) {
        t->origin=now;
        t->state=RECORDING;
    }
    if (t->state!=RECORDING) return;
    if (t->count>=H9_CAPACITY) { stop_full(t); return; }
    uint32_t us=(uint32_t)(now-t->origin);
    buf[t->count++]=(record_t){us,b->speed_ref,t->pulse,
        {b->wheel_ref[0],b->wheel_ref[1]},{-raw1,raw2},b->pitch,b->rate,
        {.phase_ma=b->phase_peak_ma}};

    // Homework safety: remove the disturbance on sustained saturation, never
    // stop the balance controller or discard/shorten a trace for this reason.
    if (t->mode!=BASE && !t->failure && us<PRE_US+t->active_us) {
        bool limited=fabsf(b->wheel_ref[0])>=WHEEL_REF_LIMIT ||
                     fabsf(b->wheel_ref[1])>=WHEEL_REF_LIMIT || b->current_scale<1;
        if (!limited) t->limit_since=0;
        else if (!t->limit_since) t->limit_since=now;
        else if (us>=PRE_US && now-t->limit_since>=SATURATION_US)
            t->failure="excitation_cut";
    }
    if (us>=PRE_US+t->active_us+POST_US) t->state=COMPLETE;
}

// CRC-32 over the respective ASCII data lines only, without line endings.
uint32_t h9_crc_update(uint32_t crc, const void *data, size_t len)
{
    const unsigned char *s=data;
    while (len--) {
        crc^=*s++;
        for (int i=0;i<8;i++) crc=(crc>>1)^((crc&1)?0xedb88320u:0u);
    }
    return crc;
}

static diag_frame_t history[DIAG_HEAD+DIAG_TAIL];
static unsigned frames;
diag_frame_t *diag_storage(void) { return history; }
unsigned diag_total(void) { return frames; }

static unsigned slot(unsigned seq)
{
    return seq<DIAG_HEAD ? seq : DIAG_HEAD+(seq-DIAG_HEAD)%DIAG_TAIL;
}

diag_frame_t *diag_capture(int64_t us, const balance_t *b, float w1, float w2,
                           const float peak_ma[2])
{
    diag_frame_t *r=&history[slot(frames++)];
    *r=(diag_frame_t){.us=us,.theta=b->theta,.ref=b->theta_ref,.rate=b->rate,
                      .raw={-w1,w2},.scale=b->current_scale};
    for (int i=0;i<2;i++) {
        r->speed[i]=b->speed[i];
        r->target[i]=b->wheel_ref[i];
        r->request[i]=b->q_request[i];
        r->q[i]=b->q[i];
        r->stall[i]=b->stall_s[i];
        r->ma[i]=peak_ma[i];
        if (b->stall_s[i]>=STALL_TIME_S) r->tripped|=1u<<i;
    }
    return r;
}

void diag_dump(void (*emit)(const char *))
{
    diag_replay(frames,emit);
}

void diag_replay(unsigned total, void (*emit)(const char *))
{
    char line[416];
    unsigned count=total>DIAG_HEAD+DIAG_TAIL ? DIAG_HEAD+DIAG_TAIL : total;
    snprintf(line,sizeof line,"H9DBEGIN,%u,%u",total,count);
    emit(line);
    uint32_t crc=0xffffffffu;
    for (unsigned j=0;j<count;j++) {
        unsigned seq=j<DIAG_HEAD ? j : total-count+j;
        const diag_frame_t *r=&history[slot(seq)];
        int n=snprintf(line,sizeof line,
            "H9D,%u,%lld,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,%.8g,"
            "%.8g,%.8g,%.8g,%.8g,%.9g,%.9g,%.6g,%.6g,%.8g,%u,%u",
            seq,(long long)r->us,r->theta,r->ref,r->rate,r->raw[0],r->raw[1],
            r->speed[0],r->speed[1],r->target[0],r->target[1],
            r->request[0],r->request[1],r->q[0],r->q[1],
            r->stall[0],r->stall[1],r->ma[0],r->ma[1],r->scale,r->sent,r->tripped);
        if (n<0 || n>=(int)sizeof line) return;
        crc=h9_crc_update(crc,line,(size_t)n);
        emit(line);
    }
    snprintf(line,sizeof line,"H9DEND,%u,%08lx",count,(unsigned long)~crc);
    emit(line);
}

void h9_dump(const trial_t *t, const record_t *buf, const char *stop,
             void (*emit)(const char *))
{
    char line[224];
    bool manual=!strcmp(stop,"abort") || !strcmp(stop,"stop");
    const char *status=t->failure ? t->failure :
        t->state!=COMPLETE ? "incomplete" : !manual ? "fault" : "complete";
    snprintf(line,sizeof line,"H9META,%s,%.2f,%.6f,%d,%d,%s,%s",h9_mode(t->mode),
             t->hz,t->amplitude,t->width_ms,t->gap_ms,status,stop);
    emit(line);
    if (!t->count) { emit("H9EMPTY"); return; }
    snprintf(line,sizeof line,"H9BEGIN,%u",t->count);
    emit(line);
    uint32_t crc=0xffffffffu;
    for (unsigned j=0;j<t->count;j++) {
        const record_t *r=&buf[j];
        if (t->legacy && r->legacy_flags) {
            snprintf(line,sizeof line,"H9FLAGS,%u,%u",j,r->legacy_flags);
            emit(line);
        }
        int n=snprintf(line,sizeof line,
            "%s,%u,%u.%06u,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g",
            t->legacy ? "H9" : "H94",
            j,(unsigned)(r->us/1000000),(unsigned)(r->us%1000000),r->ref,r->pulse,
            r->u[0],r->u[1],r->w[0],r->w[1],r->pitch,r->rate,t->legacy ? (float)!r->legacy_flags : r->phase_ma);
        if (n<0 || n>=(int)sizeof line) return;
        crc=h9_crc_update(crc,line,(size_t)n);
        emit(line);
    }
    snprintf(line,sizeof line,"H9END,%u,%08lx",t->count,(unsigned long)~crc);
    emit(line);
}
