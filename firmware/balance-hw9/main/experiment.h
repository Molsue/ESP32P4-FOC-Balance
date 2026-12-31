#pragma once
#include <stdint.h>
#include <stddef.h>
#include "control.h"

// Trial settings, NOT identified vehicle parameters.
#ifndef H9_SINE_MM_S
#define H9_SINE_MM_S 5
#endif
#ifndef H9_PULSE_MRAD_S
#define H9_PULSE_MRAD_S 0
#endif
#ifndef H9_WIDTH_MS
#define H9_WIDTH_MS 100
#endif
#ifndef H9_GAP_MS
#define H9_GAP_MS 300
#endif
_Static_assert(H9_SINE_MM_S >= 1 && H9_SINE_MM_S <= 20, "sine outside experiment bounds");
_Static_assert(H9_PULSE_MRAD_S >= 0 && H9_PULSE_MRAD_S <= 500, "pulse outside experiment bounds");
_Static_assert(H9_WIDTH_MS >= 30 && H9_WIDTH_MS <= 500 && H9_GAP_MS >= 30 && H9_GAP_MS <= 2000,
               "pulse timing outside experiment bounds");

#ifndef H9_CENTER_TEST
#define H9_CENTER_TEST 0
#endif
_Static_assert(H9_CENTER_TEST==0 || H9_CENTER_TEST==1, "invalid centered profile option");
_Static_assert(!H9_CENTER_TEST || H9_PULSE_MRAD_S==0, "no pulse in centered test");
// Preserve the original IDs of the six archive profiles.
enum { BASE, SINE_050, SINE_075, SINE_100, SINE_150, PULSE, CENTER_25, CENTER_50, MODES };
enum { START_RECORD, RECORDING, COMPLETE, BUFFER_FULL };
// Continuous actuator saturation stops only the injected signal. All samples remain.
enum { SATURATION_US=250000 };
enum { H9_CAPACITY=4200, PRE_US=2000000, POST_US=2500000 };
typedef struct {
    uint32_t us;
    float ref, pulse, u[2], w[2], pitch, rate;
    union { unsigned legacy_flags; float phase_ma; };
} record_t;
typedef struct {
    int mode, state;
    unsigned count, active_us;
    int width_ms, gap_ms;
    int64_t boot, origin, limit_since;
    bool legacy;
    float hz, amplitude, ref, pulse;
    const char *failure;
} trial_t;
bool h9_init(trial_t *t, int mode, int64_t now);
void h9_input(trial_t *t, int64_t now);
void h9_record(trial_t *t, record_t *buf, int64_t now, const balance_t *b,
               float raw1, float raw2);
const char *h9_mode(int mode);
void h9_dump(const trial_t *t, const record_t *buf, const char *stop,
             void (*emit)(const char *));
// Written by the single control task. No host or interrupt can request drive.
extern float h9_injection;

// A separate flight record for one powered session. Keep startup and the
// most recent history even on an early motor fault.
enum { DIAG_HEAD=120, DIAG_TAIL=160 };
typedef struct {
    int64_t us;
    float theta, ref, rate, raw[2], speed[2], target[2], request[2], q[2];
    float stall[2], ma[2], scale;
    unsigned sent, tripped;
} diag_frame_t;
diag_frame_t *diag_capture(int64_t us, const balance_t *b, float w1, float w2,
                           const float peak_ma[2]);
diag_frame_t *diag_storage(void);
unsigned diag_total(void);
void diag_replay(unsigned total, void (*emit)(const char *));
uint32_t h9_crc_update(uint32_t crc, const void *data, size_t len);
void diag_dump(void (*emit)(const char *));
