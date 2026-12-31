// Offline balance for a single calibrated vehicle. Faults and powered stops latch.
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_mac.h"
#include "calibration.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "p4_devices.h"
#include "p4_panel.h"
#include "control.h"
#include "cascade_config.h"
#include "experiment.h"
#include "archive.h"

enum { EN1=28, EN2=33, BUTTON=4, PERIOD_MS=5 };
static const float tau = 6.28318530718f;
static float peak[2], frame_peak_ma, wheel_peak_ma[2];
static int max_dt;
static p4_sample_t frame;
static TickType_t tick;
static int64_t last;
// HW9 begin

static int selection=H9_CENTER_TEST ? CENTER_25 : SINE_050;
static trial_t trial;
static record_t records[H9_CAPACITY];
static TaskHandle_t leds;
enum { SIGNAL_DONE=1, SIGNAL_FULL, SIGNAL_OFF, SIGNAL_SAVING, SIGNAL_SAVED };
static bool enabled_session;

static void show_profile(void)
{
    static const p4_rgb_t colors[MODES]={
        {0,6,6},{0,0,14},{6,0,14},{12,0,6},{14,5,0},{12,12,12},
        {0,0,14},{6,0,14}
    };
    trial_t selected;
    bool available=h9_init(&selected,selection,0);
    p4_panel_show((p4_rgb_t){0,6,6},colors[selection]);
    printf("HW9 SELECT %d %s hz=%.2f amplitude=%.6f %s %s EN=0,0\n",selection,
           h9_mode(selection),selected.hz,selected.amplitude,selection==PULSE?"rad/s":"m/s",
           available?"available":"LOCKED");
}

// After enable only this task may touch the RMT panel. The controller never
// waits on the LEDs, including at the end of a recording.
static void indicator(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t value=0;
        xTaskNotifyWait(0,UINT32_MAX,&value,portMAX_DELAY);
        if (value>=SIGNAL_OFF) {
            p4_rgb_t c=value==SIGNAL_SAVED ? (p4_rgb_t){0,0,18} :
                       value==SIGNAL_SAVING ? (p4_rgb_t){14,7,0} : (p4_rgb_t){14,0,0};
            p4_panel_show(c,c);
            continue;
        }
        p4_panel_show((p4_rgb_t){0,18,0},value==SIGNAL_DONE ?
                      (p4_rgb_t){0,0,18} : (p4_rgb_t){14,0,0});
    }
}

static void serial_line(const char *s)
{
    puts(s);
    static unsigned lines;
    if (!(++lines%16)) vTaskDelay(1);
}
// HW9 end

static bool gates(int level)
{
    return gpio_get_level(EN1)==level && gpio_get_level(EN2)==level;
}

static void light(p4_rgb_t c)
{
    p4_panel_show(c,c);
}

static bool disabled(void) { return gates(0); }

// Never return to the arming path after borrowing recording RAM for export.
static void downloads(void)
{
    while (gates(0)) {
        flash_log_poll(records,serial_line);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Require a fresh press after a stable release. A stuck button cannot arm.
static bool arm(void)
{
    show_profile();
    int released=0;
    int64_t since=0;
    bool ready=false;
    for (;;) {
        p4_panel_sample_t panel;
        if (!gates(0) || p4_panel_poll(&panel)!=ESP_OK) return false;
        if (flash_log_poll(records,serial_line)) {
            light((p4_rgb_t){0,0,12});
            downloads();
            return false;
        }
        int64_t now=esp_timer_get_time();
        if (released<100) {
            released=gpio_get_level(BUTTON) && !panel.pressed ? released+1 : 0;
        } else if (panel.pressed) {
            if (!since) since=now;
            if (now-since>5000000) {
                // Cancel an overlong press. Require a full release and a new press.
                released=0;
                since=0;
                ready=false;
                show_profile();
            } else if (!ready && now-since>=2000000) {
                ready=true;
                light((p4_rgb_t){16,8,0});
            }
        } else if (ready) {
            if (now-since<=5000000 && gpio_get_level(BUTTON) &&
                h9_init(&trial,selection,0)) return true;
            show_profile();
            released=0;
            ready=false;
            since=0;
        } else {
            if (since && now-since>=80000 && now-since<=650000) {
                if (H9_CENTER_TEST) selection=selection==CENTER_25 ? CENTER_50 : CENTER_25;
                else selection=(selection+1)%(PULSE+1);
                show_profile();
            }
            since=0;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

static void begin_sampling(void)
{
    tick=xTaskGetTickCount();
    last=0;
}

static const char *sample(int enabled, float *dt)
{
    vTaskDelayUntil(&tick,pdMS_TO_TICKS(PERIOD_MS));
    if (!gates(enabled)) return "gate";
    if (!gpio_get_level(BUTTON)) return "abort";
    frame_peak_ma=0;
    for (int i=0; i<2; ++i) {
        p4_wheel_sample_t *w=&frame.wheel[i];
        if (p4_wheel_read(i,w)!=ESP_OK) return i ? "M2" : "M1";
        if (last && !w->speed_valid) return "speed";
        wheel_peak_ma[i]=0;
        for (int p=0; p<3; ++p) {
            float ma=fabsf(w->current_ma[p]);
            peak[i]=fmaxf(peak[i],ma);
            if (!(ma < (enabled ? PHASE_STOP_MA : 100))) return "current";
            frame_peak_ma=fmaxf(frame_peak_ma,ma);
            wheel_peak_ma[i]=fmaxf(wheel_peak_ma[i],ma);
        }
    }
    if (p4_devices_read_imu_fresh(&frame.imu)!=ESP_OK) return "imu_read";
    int64_t now=frame.imu.timestamp_us;
    int elapsed=last ? (int)(now-last) : PERIOD_MS*1000;
    if (elapsed>max_dt) max_dt=elapsed;
    *dt=elapsed*1e-6f;
    last=now;
    if (elapsed<=0 || elapsed>12000 || now-frame.wheel[0].timestamp_us>6000) return "timeout";
    if (!gates(enabled)) return "gate";
    if (!gpio_get_level(BUTTON)) return "abort";
    return NULL;
}

// Require both the filtered and the latest raw pose to agree with the
// fixed reference. A lagging filter must never arm a rolling chassis.
static bool slow_start(void)
{
    const float *g=frame.imu.gyro_rad_s;
    return dot(g,g)<ASSIST_RATE_RAD_S*ASSIST_RATE_RAD_S &&
           frame.wheel[0].speed_valid && frame.wheel[1].speed_valid &&
           fabsf(frame.wheel[0].speed_rad_s)<ASSIST_WHEEL_RAD_S &&
           fabsf(frame.wheel[1].speed_rad_s)<ASSIST_WHEEL_RAD_S;
}

static const char *wait_upright(const mounting_t *m, balance_t *b)
{
    unsigned stable_us=0, best_us=0, frames=0;
    float dt, a[3]={0}, closest=180;
    begin_sampling();
    for (int n=0;n<1600;++n) {
        const char *err=sample(0,&dt);
        if (err) return err;
        const float *raw=frame.imu.accel_m_s2;
        float norm=sqrtf(dot(raw,raw));
        if (!(norm>3 && norm<20)) return "imu";
        for (int j=0;j<3;++j)
            a[j]=n ? a[j]+dt/(0.015f+dt)*(raw[j]-a[j]) : raw[j];
        float distance=acosf(fminf(1,fmaxf(-1,dot(raw,m->up)/norm)))*360/tau;
        closest=fminf(closest,distance);
        balance_t instant;
        bool ok=slow_start() && distance<10.0f &&
                balance_init_assisted(&instant,m,raw) && balance_init_assisted(b,m,a) &&
                fabsf(instant.pitch-b->pitch)<=0.014f;
        if (!ok) {
            stable_us=frames=0;
            continue;
        }
        stable_us+=(unsigned)(dt*1e6f+0.5f);
        if (stable_us>best_us) best_us=stable_us;
        ++frames;
        if (frames>=8 && stable_us>=ASSIST_DWELL_US) {
            printf("V4 fixed_zero theta_deg=%.3f pitch_deg=%.3f\n",
                   b->theta*360/tau,b->pitch*360/tau);
            // Recheck on a fresh frame after the serial print, still disabled.
            begin_sampling();
            err=sample(0,&dt);
            if (err) return err;
            bool slow=slow_start();
            bool pose=balance_init_assisted(&instant,m,frame.imu.accel_m_s2);
            if (!slow || !pose || fabsf(instant.pitch-b->pitch)>0.014f) {
                printf("HW9 RECHECK slow=%d pose=%d delta_rad=%.6f w=%.4f,%.4f gyro=%.4f\n",
                       slow,pose,pose ? instant.pitch-b->pitch : NAN,
                       frame.wheel[0].speed_rad_s,frame.wheel[1].speed_rad_s,
                       sqrtf(dot(frame.imu.gyro_rad_s,frame.imu.gyro_rad_s)));
                return "start_pose";
            }
            return NULL;
        }
    }
    printf("WAIT closest_deg=%.2f stable_ms=%u\n",closest,best_us/1000u);
    return "upright";
}

static const char *run(void)
{
    const mounting_t mount=VEHICLE_MOUNT;
    const float bias[3]=VEHICLE_BIAS;
    if (!(dot(bias,bias)<0.0064f) || p4_devices_set_gyro_bias(bias)!=ESP_OK) return "bias";
    puts("HW9 READY EN=0,0");
    printf("V4 ASSIST6 fixed_zero HW9.4 pulse_mrad_s=%d width_ms=%d gap_ms=%d\n",
           H9_PULSE_MRAD_S,H9_WIDTH_MS,H9_GAP_MS);
    balance_t b;
    float dt;
    const char *err;
    for (;;) {
        if (!arm()) return "arm";
        light((p4_rgb_t){10,0,12});
        err=wait_upright(&mount,&b);
        if (!err) break;
        // Only a failed pose check or cancellation may retry before enable.
        if (!gates(0) || (strcmp(err,"upright") && strcmp(err,"abort") &&
                          strcmp(err,"start_pose"))) return err;
        show_profile();
        printf("RETRY %s EN=0,0\n",err);
    }
    if (!gpio_get_level(BUTTON) || p4_wheel_enable(P4_M1)!=ESP_OK ||
        !gpio_get_level(BUTTON) || p4_wheel_enable(P4_M2)!=ESP_OK) return "enable";
    if (!gates(1) || !gpio_get_level(BUTTON)) return "abort";
    enabled_session=true;
    light((p4_rgb_t){0,18,0});
    trial.boot=esp_timer_get_time();
    tick+=pdMS_TO_TICKS(4);
    for (;;) {
        err=sample(1,&dt);
        if (err) return err;
        h9_input(&trial,last);
        if (!balance_set_reference(&b,trial.ref,0)) return "reference";
        h9_injection=trial.pulse;
        b.phase_peak_ma=frame_peak_ma;
        err=balance_step(&b,dt,frame.imu.accel_m_s2,frame.imu.gyro_rad_s,
                         frame.wheel[0].speed_rad_s,frame.wheel[1].speed_rad_s);
        // An early controller failure has no valid new wheel targets. A stall
        // does have both new targets and timers, but neither PWM was written.
        if (err && strcmp(err,"stall")) return err;
        diag_frame_t *trace=diag_capture(last-trial.boot,&b,frame.wheel[0].speed_rad_s,
                                         frame.wheel[1].speed_rad_s,wheel_peak_ma);
        if (err) return err;
        for (int i=0;i<2;++i) {
            if (!gpio_get_level(BUTTON)) return "stop";
            float angle=electrical(i,frame.wheel[i].angle_rad,mount.zero[i]);
            if (p4_wheel_set_dq(i,angle,0,b.q[i])!=ESP_OK) return "pwm";
            trace->sent|=1u<<i;
        }
        if (trial.state==START_RECORD || trial.state==RECORDING)
            h9_record(&trial,records,last,&b,frame.wheel[0].speed_rad_s,
                      frame.wheel[1].speed_rad_s);
        static bool signalled;
        if (!signalled && (trial.state==COMPLETE || trial.state==BUFFER_FULL)) {
            signalled=true;
            xTaskNotify(leds,trial.state==COMPLETE ? SIGNAL_DONE : SIGNAL_FULL,eSetValueWithOverwrite);
        }
    }
}

void app_main(void)
{
    const uint8_t expected[6]=VEHICLE_MAC;
    uint8_t mac[6];
    if (p4_devices_init()!=ESP_OK || gpio_input_enable(EN1)!=ESP_OK ||
        gpio_input_enable(EN2)!=ESP_OK || !gates(0) || p4_panel_init()!=ESP_OK ||
        p4_devices_imu_id()!=VEHICLE_IMU || esp_efuse_mac_get_default(mac)!=ESP_OK ||
        memcmp(mac,expected,sizeof(mac))!=0) {
        p4_devices_stop();
        puts("INIT failed");
        return;
    }
    int id=flash_log_init(disabled);
    if (id<=0) {
        p4_devices_stop();
        light((p4_rgb_t){14,0,0});
        puts(id==0 ? "HW9 FULL EN disabled" : "HW9 STORAGE ERROR, no arming");
        downloads();
        return;
    }
    if (xTaskCreate(indicator,"h9_led",3072,NULL,1,&leds)!=pdPASS) {
        p4_devices_stop();
        puts("HW9 indicator failed");
        return;
    }
    const char *reason=run();
    p4_devices_stop();
    xTaskNotify(leds,enabled_session && gates(0) ? SIGNAL_SAVING : SIGNAL_OFF,eSetValueWithOverwrite);
    printf("OFF %s EN=%d,%d peak_mA=%.1f,%.1f dt_max=%d\n",reason,
           gpio_get_level(EN1),gpio_get_level(EN2),peak[0],peak[1],max_dt);
    if (gates(0)) {
        if (enabled_session) {
            bool saved=flash_log_save(id,&trial,records,reason,peak,max_dt);
            xTaskNotify(leds,saved ? SIGNAL_SAVED : SIGNAL_OFF,eSetValueWithOverwrite);
            printf("HW9 %s id=%d\n",saved ? "SAVED" : "SAVE_FAILED",id);
        }
        // Keep the original live USB capture path even if saving failed.
        diag_dump(serial_line);
        h9_dump(&trial,records,reason,serial_line);
        downloads();
    }
}
