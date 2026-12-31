#include "archive.h"
#include <stdio.h>
#include <string.h>

// Versions 1 (legacy flags) and 2 (phase peak mA), ESP32-P4 little endian. No pointers or unstored trial state on flash.
#define MAGIC 0x39335748u
_Static_assert(sizeof(record_t)==40 && sizeof(diag_frame_t)==88,"Record ABI changed");
_Static_assert(sizeof(archive_header_t)<=DATA_OFFSET && sizeof(archive_header_t)%4==0,"Header");
_Static_assert(DATA_OFFSET+H9_CAPACITY*sizeof(record_t)+
               (DIAG_HEAD+DIAG_TAIL)*sizeof(diag_frame_t)<=SLOT_BYTES,"Slot too small");

static size_t offset(int id) { return (size_t)(id-1)*SLOT_BYTES; }
static size_t history_bytes(unsigned frames)
{
    return (frames>DIAG_HEAD+DIAG_TAIL ? DIAG_HEAD+DIAG_TAIL : frames)*sizeof(diag_frame_t);
}
static uint32_t header_crc(const archive_header_t *h)
{
    return ~h9_crc_update(~0u,h,offsetof(archive_header_t,header_crc));
}

// Never reuse an interrupted or foreign slot, including a torn payload with FF header.
static int empty(const archive_io_t *io, int id)
{
    uint32_t block[256];
    for (size_t pos=0;pos<SLOT_BYTES;pos+=sizeof block) {
        if (!io->read(offset(id)+pos,block,sizeof block)) return -1;
        for (unsigned j=0;j<256;j++) if (block[j]!=UINT32_MAX) return 0;
    }
    return 1;
}

int archive_next(const archive_io_t *io)
{
    for (int id=1;id<=SLOT_COUNT;id++) {
        int available=empty(io,id);
        if (available) return available>0 ? id : -1;
    }
    return 0;
}

static bool valid_header(const archive_header_t *h, int id)
{
    return h->magic==MAGIC && (h->format==1 || h->format==2) && h->id==(unsigned)id &&
           h->count<=H9_CAPACITY && h->mode<MODES && h->state<=BUFFER_FULL &&
           !h->reason[sizeof h->reason-1] && !h->failure[sizeof h->failure-1] &&
           !h->build[sizeof h->build-1] && h->header_crc==header_crc(h);
}

static bool verify(const archive_io_t *io, size_t pos, size_t len, uint32_t expected)
{
    uint8_t block[1024];
    uint32_t crc=~0u;
    while (len) {
        size_t n=len<sizeof block ? len : sizeof block;
        if (!io->read(pos,block,n)) return false;
        crc=h9_crc_update(crc,block,n);
        len-=n;
        pos+=n;
    }
    return ~crc==expected;
}

bool archive_save(const archive_io_t *io, int id, const trial_t *t, const record_t *data,
                  const char *reason, const char *build, const float peak[2], int max_dt)
{
    if (id<1 || id>SLOT_COUNT || t->count>H9_CAPACITY || empty(io,id)!=1) return false;
    archive_header_t h={0}, readback;
    h.magic=MAGIC; h.format=2; h.id=id; h.mode=t->mode; h.count=t->count;
    h.state=t->state; h.frames=diag_total(); h.width_ms=t->width_ms; h.gap_ms=t->gap_ms;
    h.hz=t->hz; h.amplitude=t->amplitude;
    h.peak[0]=peak[0]; h.peak[1]=peak[1]; h.max_dt=max_dt;
    snprintf(h.reason,sizeof h.reason,"%s",reason);
    snprintf(h.failure,sizeof h.failure,"%s",t->failure ? t->failure : "");
    snprintf(h.build,sizeof h.build,"%.16s",build);
    size_t pos=offset(id)+DATA_OFFSET, n=h.count*sizeof(*data), m=history_bytes(h.frames);
    h.data_crc=~h9_crc_update(h9_crc_update(~0u,data,n),diag_storage(),m);
    h.header_crc=header_crc(&h);
    if (!valid_header(&h,id)) return false;
    // Commit the small header only AFTER a full readback of both payloads.
    if ((n && !io->write(pos,data,n)) || (m && !io->write(pos+n,diag_storage(),m)) ||
        !verify(io,pos,n+m,h.data_crc)) return false;
    return io->write(offset(id),&h,sizeof h) &&
           io->read(offset(id),&readback,sizeof h) && !memcmp(&h,&readback,sizeof h);
}

static void (*send_line)(const char *);
static uint32_t wire;
static void checked_line(const char *s)
{
    wire=h9_crc_update(wire,s,strlen(s));
    send_line(s);
}

static void list(const archive_io_t *io, void (*emit)(const char *))
{
    unsigned found=0;
    char line[160];
    emit("H9LISTBEGIN,1");
    for (int id=1;id<=SLOT_COUNT;id++) {
        archive_header_t h;
        if (!io->read(offset(id),&h,sizeof h)) { emit("H9ERR,read"); return; }
        if (!valid_header(&h,id)) {
            int free_slot=empty(io,id);
            if (free_slot<0) { emit("H9ERR,read"); return; }
            if (!free_slot) { snprintf(line,sizeof line,"H9DIRTY,%d",id); emit(line); }
            continue;
        }
        snprintf(line,sizeof line,"H9ITEM,%d,%08lx,%s,%.2f,%u,%s,%s,%s",id,
                 (unsigned long)h.header_crc,h9_mode(h.mode),h.hz,(unsigned)h.count,
                 h.reason,h.failure[0]?h.failure:"-",h.build);
        emit(line);
        found++;
    }
    snprintf(line,sizeof line,"H9LISTEND,%u",found);
    emit(line);
}

// Only used in a latched, disabled download state. Reuse the existing two RAM buffers.
static void get(const archive_io_t *io, int id, record_t *data, void (*emit)(const char *))
{
    archive_header_t h;
    if (!io->read(offset(id),&h,sizeof h) || !valid_header(&h,id)) {
        emit("H9ERR,header"); return;
    }
    size_t pos=offset(id)+DATA_OFFSET, n=h.count*sizeof(*data), m=history_bytes(h.frames);
    if ((n && !io->read(pos,data,n)) || (m && !io->read(pos+n,diag_storage(),m)) ||
        ~h9_crc_update(h9_crc_update(~0u,data,n),diag_storage(),m)!=h.data_crc) {
        emit("H9ERR,data"); return;
    }
    trial_t t={.legacy=h.format==1,.mode=h.mode,.count=h.count,.state=h.state,.width_ms=h.width_ms,
               .gap_ms=h.gap_ms,.hz=h.hz,.amplitude=h.amplitude,
               .failure=h.failure[0]?h.failure:NULL};
    char line[160];
    snprintf(line,sizeof line,"H9FILE,%d,%08lx",id,(unsigned long)h.header_crc);
    emit(line);
    send_line=emit; wire=~0u;
    snprintf(line,sizeof line,"HW9.%d id=%d build=%s OFF %s EN=0,0 peak_mA=%.1f,%.1f dt_max=%d",
             t.legacy ? 3 : 4,id,h.build,h.reason,h.peak[0],h.peak[1],(int)h.max_dt);
    checked_line(line);
    diag_replay(h.frames,checked_line);
    h9_dump(&t,data,h.reason,checked_line);
    snprintf(line,sizeof line,"H9EOF,%d,%08lx",id,(unsigned long)~wire);
    emit(line);
}

bool archive_serve(const archive_io_t *io, const char *cmd, record_t *scratch,
                   void (*emit)(const char *))
{
    if (!strcmp(cmd,"H9LIST")) { list(io,emit); return true; }
    if (strncmp(cmd,"H9GET ",6)) return false;
    int id=0;
    for (const char *p=cmd+6;*p;p++) {
        if (*p<'0' || *p>'9' || (id=id*10+(*p-'0'))>SLOT_COUNT) {
            emit("H9ERR,id"); return true;
        }
    }
    if (id) get(io,id,scratch,emit);
    else emit("H9ERR,id");
    return true;
}
