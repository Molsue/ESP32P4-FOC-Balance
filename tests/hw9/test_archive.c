// No device access. Simulate erased NOR, reset by process restart and torn writes.
#include "archive.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint8_t flash[LOG_BYTES];
static record_t buf[H9_CAPACITY];
static int budget=-1;
static unsigned writes;
static bool fail_read;
static bool read_page(size_t pos,void *dst,size_t n)
{
    assert(pos+n<=LOG_BYTES);
    if (fail_read) return false;
    memcpy(dst,flash+pos,n);
    return true;
}
static bool write_page(size_t pos,const void *src,size_t n)
{
    assert(pos+n<=LOG_BYTES);
    writes++;
    size_t len=budget<0 || n<=(size_t)budget ? n : (size_t)budget;
    for (size_t i=0;i<len;i++) assert(flash[pos+i]==0xff);
    memcpy(flash+pos,src,len);
    if (budget>=0) budget-=(int)len;
    return n==len;
}
static const archive_io_t io={read_page,write_page};
static void emit(const char *s) { puts(s); }
static const float peaks[]={230,120};
static bool save(int id,trial_t *t,const char *reason)
{
    return archive_save(&io,id,t,buf,reason,"1234567890abcdef",peaks,5900);
}
static void setup(trial_t *t,int mode)
{
    assert(h9_init(t,mode,0));
    balance_t b={.current_scale=1};
    for (int64_t now=5000;now<20000000;now+=5000) {
        h9_input(t,now);
        b.speed_ref=t->ref;
        h9_record(t,buf,now,&b,0,0);
        if (t->state==COMPLETE) return;
    }
    assert(0);
}
int main(int argc,char **argv)
{
    trial_t t;
    if (argc==3 && !strcmp(argv[1],"read")) {
        FILE *f=fopen(argv[2],"rb");
        assert(f && fread(flash,1,LOG_BYTES,f)==LOG_BYTES);
        fclose(f);
        char cmd[80];
        while (fgets(cmd,sizeof cmd,stdin)) {
            cmd[strcspn(cmd,"\r\n")]=0;
            if (!archive_serve(&io,cmd,buf,emit)) puts("IGNORED");
        }
        assert(!writes);
        return 0;
    }
    memset(flash,0xff,sizeof flash);
    fail_read=true;
    assert(archive_next(&io)==-1);
    fail_read=false;
    setup(&t,SINE_050);
    assert(t.count==3301 && archive_next(&io)==1);
    balance_t b={.current_scale=1};
    for (int n=1;n<=320;n++) diag_capture(5000LL*n,&b,0,0,peaks)->sent=3;
    const int bytes=t.count*sizeof(record_t)+(DIAG_HEAD+DIAG_TAIL)*sizeof(diag_frame_t);
    int cuts[]={0,1,128,bytes-1,bytes,bytes+4,bytes+sizeof(archive_header_t)-1};
    for (size_t i=0;i<sizeof cuts/sizeof cuts[0];i++) {
        memset(flash,0xff,SLOT_BYTES);
        budget=cuts[i];
        assert(!save(1,&t,"stop"));
        assert(archive_next(&io)==(budget==0 && cuts[i]==0 ? 1 : 2));
    }
    // Leave the torn header in slot 1.
    budget=-1;
    assert(save(2,&t,"stop"));
    assert(!save(2,&t,"stop") && !save(0,&t,"stop") && !save(22,&t,"stop"));
    setup(&t,BASE);
    assert(save(3,&t,"abort"));
    assert(h9_init(&t,BASE,0));
    assert(save(4,&t,"stall"));  // no steady window
    if (argc==2) {
        FILE *f=fopen(argv[1],"wb");
        assert(f && fwrite(flash,1,LOG_BYTES,f)==LOG_BYTES);
        fclose(f);
    }
    t.count=H9_CAPACITY;
    for (int id=5;id<=SLOT_COUNT;id++) {
        assert(archive_next(&io)==id);
        assert(save(id,&t,"stop"));
    }
    assert(archive_next(&io)==0);
    for (unsigned i=SLOT_COUNT*SLOT_BYTES;i<LOG_BYTES;i++) assert(flash[i]==0xff);
    puts("PASS full storage, max payload, no overwrite, unreadable, 7 interrupted writes");
    return 0;
}
