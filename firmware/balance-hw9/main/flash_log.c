#include "archive.h"
#include "esp_app_desc.h"
#include "esp_flash.h"
#include "esp_partition.h"
#include "esp_rom_uart.h"
#include <stdio.h>

static const esp_partition_t *log_part;
static bool (*safe)(void);
static bool read_log(size_t off, void *buf, size_t len)
{
    return log_part && safe() && esp_partition_read(log_part,off,buf,len)==ESP_OK;
}
static bool write_log(size_t off, const void *buf, size_t len)
{
    return log_part && safe() && esp_partition_write(log_part,off,buf,len)==ESP_OK;
}
static const archive_io_t io={read_log,write_log};

int flash_log_init(bool (*disabled)(void))
{
    safe=disabled;
    uint32_t bytes=0;
    const esp_partition_t *p=esp_partition_find_first(ESP_PARTITION_TYPE_DATA,0x40,"hw9log");
    if (!safe() || !p || p->address!=LOG_BASE || p->size!=LOG_BYTES || p->encrypted ||
        p->readonly || esp_flash_get_physical_size(esp_flash_default_chip,&bytes)!=ESP_OK ||
        bytes<LOG_BASE+LOG_BYTES) return -1;
    log_part=p;
    int id=archive_next(&io);
    printf("HW9 FLASH physical=%lu next=%d slots=%d\n",(unsigned long)bytes,id,SLOT_COUNT);
    return id;
}

bool flash_log_save(int id, const trial_t *t, const record_t *data, const char *reason,
                    const float peak[2], int max_dt)
{
    char build[17];
    esp_app_get_elf_sha256(build,sizeof build);
    return safe() && archive_save(&io,id,t,data,reason,build,peak,max_dt);
}

// Only called before arming or after a latched stop. No drive, erase or reset command.
bool flash_log_poll(record_t *scratch, void (*emit)(const char *))
{
    static char line[32];
    static unsigned used;
    static bool discard;
    if (!log_part || !safe()) return false;
    for (int n=0;n<32;n++) {
        uint8_t ch;
        if (esp_rom_output_rx_one_char(&ch)!=0) break;
        if (ch=='\r' || ch=='\n') {
            line[used]=0;
            bool valid=!discard && used>0;
            used=0;
            discard=false;
            if (valid && archive_serve(&io,line,scratch,emit)) return true;
        } else if (ch<32 || ch>126 || used==sizeof line-1) discard=true;
        else if (!discard) line[used++]=(char)ch;
    }
    return false;
}
