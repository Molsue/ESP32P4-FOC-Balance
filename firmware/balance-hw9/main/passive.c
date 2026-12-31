// Dedicated sensor-only entry point. No input parser, arm state or Flash writes.
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "calibration.h"
#include "p4_devices.h"
#include "p4_panel.h"
#include "passive_math.h"

enum { EN1=28, EN2=33 };
static const mounting_t mount=VEHICLE_MOUNT;
static const float degrees=57.295779513f;

static bool off(void)
{
    return gpio_get_level(EN1)==0 && gpio_get_level(EN2)==0;
}

static const char *monitor(void)
{
    const uint8_t expected[6]=VEHICLE_MAC;
    const float bias[3]=VEHICLE_BIAS;
    uint8_t mac[6];
    if (p4_devices_init()!=ESP_OK || gpio_input_enable(EN1)!=ESP_OK ||
        gpio_input_enable(EN2)!=ESP_OK || !off()) return "init";
    p4_devices_stop();
    if (p4_devices_imu_id()!=VEHICLE_IMU || esp_efuse_mac_get_default(mac)!=ESP_OK ||
        memcmp(mac,expected,sizeof mac) || p4_devices_set_gyro_bias(bias)!=ESP_OK)
        return "vehicle";
    if (p4_panel_init()!=ESP_OK ||
        p4_panel_show((p4_rgb_t){0,6,6},(p4_rgb_t){12,12,12})!=ESP_OK) return "panel";
    if (!off()) return "gate";
    printf("HW9 PASSIVE_ONLY R_mm=%.2f fixed_zero EN=0,0\n",DIAG_RADIUS_MM);
    puts("P0,t_us,theta_deg,theta_acc_deg,pitch_rate_rad_s,norm_m_s2,left_count,right_count,left_rad_s,right_rad_s,wheel_mm,comp_mm,en1,en2");
    int64_t last=0,start=0,counts[2]={0};
    int prev[2]={0};
    float pitch=0,origin=0;
    TickType_t tick=xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&tick,pdMS_TO_TICKS(25));
        p4_sample_t s;
        if (!off()) return "gate";
        if (p4_devices_read(&s)!=ESP_OK) return "sensor";
        if (!off()) return "gate";
        const float *a=s.imu.accel_m_s2;
        float norm=sqrtf(diag_dot(a,a));
        float angle=diag_pitch(&mount,a);
        float rate=diag_dot(mount.axis,s.imu.gyro_rad_s);
        if (!isfinite(angle) || !isfinite(rate) || !(norm>3 && norm<20)) return "imu";
        int64_t now=s.imu.timestamp_us;
        if (!last) {
            start=now;
            pitch=origin=angle; // Displacement starts at zero. Tilt remains absolute.
        } else {
            if (now<=last || now-last>50000) return "timing";
            float dt=(now-last)*1e-6f;
            pitch+=dt*rate;
            if (fabsf(norm-9.81f)<1.4f) {
                float error=remainderf(angle-pitch,6.28318530718f);
                pitch+=dt/(0.65f+dt)*fminf(0.12f,fmaxf(-0.12f,error));
            }
        }
        for (int i=0;i<2;++i) {
            int raw=s.wheel[i].raw_angle;
            if (last) {
                int d=diag_delta(raw,prev[i]);
                if (!s.wheel[i].speed_valid || d==2048 || d==-2048) return "encoder";
                counts[i]+=i ? d : -d;
            }
            prev[i]=raw;
        }
        last=now;
        printf("P0,%lld,%.5f,%.5f,%.6f,%.5f,%lld,%lld,%.6f,%.6f,%.5f,%.5f,%d,%d\n",
               (long long)(now-start),-pitch*degrees,-angle*degrees,rate,norm,
               (long long)counts[0],(long long)counts[1],
               -s.wheel[0].speed_rad_s,s.wheel[1].speed_rad_s,
               diag_distance(counts[0],counts[1],0),
               diag_distance(counts[0],counts[1],pitch-origin),
               gpio_get_level(EN1),gpio_get_level(EN2));
    }
}

void app_main(void)
{
    const char *err=monitor();
    p4_devices_stop();
    printf("PASSIVE FAULT %s EN=%d,%d\n",err,gpio_get_level(EN1),gpio_get_level(EN2));
}
