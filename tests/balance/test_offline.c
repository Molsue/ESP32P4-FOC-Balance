// Simulated button, sensor and gate signals. No serial or physical devices.
#include <assert.h>
#include <math.h>
#include <string.h>
#include "p4_devices.h"
#include "p4_panel.h"

typedef int TickType_t;
#define pdMS_TO_TICKS(x) (x)
#define gpio_input_enable(...) ESP_OK
static int now, cyan_at, cyan_count, purple_count, waiting, outputs, en[2], enables;
static int purple_at, frames;
static const char *mode;
static int wide(void) { return !strcmp(mode,"wide") || !strcmp(mode,"negative"); }
static int64_t esp_timer_get_time(void) { return (int64_t)now*1000; }
static int xTaskGetTickCount(void) { return now; }
static void vTaskDelay(int ms) { now+=ms; assert(now<20000); }
static void vTaskDelayUntil(int *t, int ms) { now=(*t+=ms); assert(now<20000); }
static int esp_efuse_mac_get_default(uint8_t *mac) { memset(mac,0,6); return ESP_OK; }
static int pressing(void)
{
    int elapsed=now-cyan_at;
    // An overlong press must remain disarmed until a fresh release and press.
    if (!strcmp(mode,"long") && cyan_count==2 && elapsed<300) return 1;
    return elapsed>=600 && elapsed<(!strcmp(mode,"long") && cyan_count==1 ? 5800 : 2700);
}
static int gpio_get_level(int pin)
{
    if (pin==4) {
        if (outputs>=2 || (waiting && purple_count==1 && !strcmp(mode,"abort"))) return 0;
        return waiting || !pressing();
    }
    if (waiting && !strcmp(mode,"gate")) return 1;
    return en[pin==33];
}
#include "offline.c"

esp_err_t p4_devices_init(void) { return ESP_OK; }
esp_err_t p4_panel_init(void) { return ESP_OK; }
esp_err_t p4_panel_poll(p4_panel_sample_t *panel)
{
    assert(!enables);
    panel->pressed=pressing();
    return ESP_OK;
}
esp_err_t p4_panel_show(p4_rgb_t a,p4_rgb_t b)
{
    (void)b;
    waiting=a.r==10 && a.b==12;
    if (waiting) { ++purple_count; purple_at=now; frames=0; }
    if (a.g==5 && a.b==5) {
        assert(!enables);
        ++cyan_count;
        cyan_at=now;
    }
    return ESP_OK;
}
esp_err_t p4_devices_set_gyro_bias(const float bias[3]) { (void)bias; return ESP_OK; }
uint8_t p4_devices_imu_id(void) { return 0x70; }
void p4_devices_stop(void) { en[0]=en[1]=0; }
esp_err_t p4_wheel_enable(p4_wheel_id_t i)
{
    assert(cyan_count==(wide() ? 1 : 2) && now-cyan_at>=2700);
    if (!enables) assert(now-purple_at==45 && frames==9);
    ++enables;
    en[i]=1;
    now+=2;
    return ESP_OK;
}
esp_err_t p4_wheel_read(p4_wheel_id_t i, p4_wheel_sample_t *w)
{
    (void)i;
    *w=(p4_wheel_sample_t){.timestamp_us=esp_timer_get_time(),.speed_valid=true};
    if (purple_count==1 && !strcmp(mode,"rolling") && i==1) w->speed_rad_s=1;
    if (!strcmp(mode,"current")) w->current_ma[0]=100;
    return ESP_OK;
}
esp_err_t p4_devices_read_imu_fresh(p4_imu_sample_t *s)
{
    ++frames;
    float p=.01f;
    if (wide()) p=(!strcmp(mode,"negative") ? -1 : 1)*.103f;
    if (purple_count==1 && (!strcmp(mode,"upright") ||
        (!strcmp(mode,"start_pose") && frames==9))) p=.106f;
    *s=(p4_imu_sample_t){.timestamp_us=esp_timer_get_time(),
        .accel_m_s2={9.81f*cosf(p),0,9.81f*sinf(p)}};
    if (purple_count==1 && !strcmp(mode,"moving")) s->gyro_rad_s[1]=.25f;
    return ESP_OK;
}
esp_err_t p4_wheel_set_dq(p4_wheel_id_t i,float angle,float d,float q)
{
    (void)i; (void)angle; (void)d;
    // A real offset relative to the fixed reference must produce a correction.
    assert(gates(1));
    if (wide()) assert((!strcmp(mode,"negative") ? -q : q)>.09f);
    else assert(fabsf(q-.036f)<.0001f);
    ++outputs;
    return ESP_OK;
}
int main(int argc,char **argv)
{
    assert(argc==2);
    mode=argv[1];
    app_main();
    assert(gates(0));
    if (!strcmp(mode,"gate") || !strcmp(mode,"current"))
        assert(!enables && !outputs && cyan_count==1);
    else
        assert(enables==2 && outputs==2 && cyan_count==(wide() ? 1 : 2));
}
