#pragma once
#include "experiment.h"

// Append only. Slot numbers are one-based and persist through reset.
enum { LOG_BASE=0x620000, LOG_BYTES=0x400000, SLOT_BYTES=192*1024,
       SLOT_COUNT=LOG_BYTES/SLOT_BYTES, DATA_OFFSET=256 };
typedef struct {
    bool (*read)(size_t offset, void *buf, size_t n);
    bool (*write)(size_t offset, const void *buf, size_t n);
} archive_io_t;
typedef struct {
    uint32_t magic, format, id, mode, count, state, frames, width_ms, gap_ms;
    float hz, amplitude, peak[2];
    int32_t max_dt;
    char reason[24], failure[24], build[17];
    uint32_t data_crc, header_crc;
} archive_header_t;
int archive_next(const archive_io_t *io);
bool archive_save(const archive_io_t *io, int id, const trial_t *trial, const record_t *data,
                  const char *reason, const char *build, const float peak[2], int max_dt);
bool archive_serve(const archive_io_t *io, const char *cmd, record_t *scratch,
                   void (*emit)(const char *));
int flash_log_init(bool (*disabled)(void));
bool flash_log_save(int id, const trial_t *trial, const record_t *data, const char *reason,
                    const float peak[2], int max_dt);
bool flash_log_poll(record_t *scratch, void (*emit)(const char *));
