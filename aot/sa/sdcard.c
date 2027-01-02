/* A high-capacity SD card backed by an image file, at the command level the host controller uses. */
#include "qshim.h"
#include <unistd.h>
#include <fcntl.h>
#include <sys/stat.h>

static struct {
    int fd; uint64_t blocks;
    bool app; uint32_t rca; int state;      /* 0 idle 1 ready 2 ident 3 stby 4 tran 5 data 6 rcv */
    uint64_t pos; uint8_t data[512]; uint32_t data_len, data_off;
    int mode;                               /* 0 none, 1 read blocks, 2 write blocks, 3 fixed buffer */
    bool multi;
} sd = { .fd = -1 };

bool qshim_sd_open(const char *path)
{
    struct stat st;
    sd.fd = open(path, O_RDWR);
    if (sd.fd < 0 || fstat(sd.fd, &st) < 0) { perror(path); return false; }
    sd.blocks = st.st_size / 512;
    return true;
}
bool sdbus_get_inserted(SDBus *bus) { return sd.fd >= 0; }
bool sdbus_data_ready(SDBus *bus) { return sd.mode == 1 || sd.mode == 3; }

static uint32_t status(void) { return (sd.state << 9) | 0x100 | (sd.app ? 0x20 : 0); }
static size_t r1(uint8_t *resp) { stl_be_p(resp, status()); return 4; }
static void fixed(const uint8_t *p, uint32_t n) { memset(sd.data, 0, sizeof sd.data); if (p) memcpy(sd.data, p, n); sd.data_len = n; sd.data_off = 0; sd.mode = 3; sd.state = 5; }

size_t sdbus_do_command(SDBus *bus, SDRequest *req, uint8_t *resp, size_t respsz)
{
    bool app = sd.app;
    uint32_t csize = sd.blocks / 1024 - 1;
    uint8_t csd[16] = { 0x40, 0x0e, 0x00, 0x32, 0x5b, 0x59, 0x00, (csize >> 16) & 0x3f, csize >> 8, csize,
                        0x7f, 0x80, 0x0a, 0x40, 0x00, 0x01 };
    static const uint8_t cid[16] = { 0xaa, 'X', 'Y', 'C', 'A', 'R', 'D', ' ', 0x01, 0xde, 0xad, 0xbe, 0xef, 0x00, 0x62, 0x01 };
    if (sd.fd < 0) return 0;
    sd.app = false;
    if (app) {
        switch (req->cmd) {
        case 6: return r1(resp);                                   /* bus width */
        case 13: fixed(NULL, 64); return r1(resp);                 /* SD status */
        case 22: fixed(NULL, 4); return r1(resp);
        case 23: return r1(resp);
        case 41:
            if (req->arg & 0x00ffffff) sd.state = 1;
            stl_be_p(resp, 0xc0ff8000); return 4;                   /* powered up, high capacity */
        case 42: return r1(resp);
        case 51: { static const uint8_t scr[8] = { 0x02, 0x35, 0x80, 0x03, 0, 0, 0, 0 }; fixed(scr, 8); return r1(resp); }
        }
    }
    switch (req->cmd) {
    case 0: sd.state = 0; sd.mode = 0; sd.rca = 0; return 0;
    case 2: sd.state = 2; memcpy(resp, cid, 16); return 16;
    case 3: sd.rca = 0x4567; sd.state = 3; stl_be_p(resp, (sd.rca << 16) | (status() & 0x1fff)); return 4;
    case 6: { uint8_t sw[64] = { 0x00, 0x64, 0x80, 0x01, 0x80, 0x01, 0x80, 0x01, 0x80, 0x01, 0x80, 0x01, 0x80, 0x03 };
              if (req->arg & 0x80000000u) sw[16] = req->arg & 0xf;
              fixed(sw, 64); return r1(resp); }
    case 7: sd.state = (req->arg >> 16) == sd.rca ? 4 : 3; return r1(resp);
    case 8: stl_be_p(resp, req->arg & 0xfff); return 4;
    case 9: memcpy(resp, csd, 16); return 16;
    case 10: memcpy(resp, cid, 16); return 16;
    case 12: sd.mode = 0; sd.state = 4; return r1(resp);
    case 13: return r1(resp);
    case 16: return r1(resp);
    case 17: case 18:
        if (req->arg >= sd.blocks) { stl_be_p(resp, status() | 0x80000000u); return 4; }
        sd.pos = req->arg; sd.mode = 1; sd.multi = req->cmd == 18; sd.data_off = 512; sd.state = 5; return r1(resp);
    case 23: return r1(resp);
    case 24: case 25:
        if (req->arg >= sd.blocks) { stl_be_p(resp, status() | 0x80000000u); return 4; }
        sd.pos = req->arg; sd.mode = 2; sd.multi = req->cmd == 25; sd.data_off = 0; sd.state = 6; return r1(resp);
    case 55: sd.app = true; return r1(resp);
    }
    stl_be_p(resp, status() | 0x00400000u);                        /* illegal command */
    return 4;
}

void sdbus_read_data(SDBus *bus, void *buf, size_t len)
{
    uint8_t *b = buf;
    for (size_t i = 0; i < len; i++) {
        if (sd.mode == 3) {
            b[i] = sd.data_off < sd.data_len ? sd.data[sd.data_off] : 0;
            if (++sd.data_off >= sd.data_len) { sd.mode = 0; sd.state = 4; }
        } else if (sd.mode == 1) {
            if (sd.data_off == 512) {
                if (pread(sd.fd, sd.data, 512, sd.pos * 512) != 512) memset(sd.data, 0, 512);
                sd.data_off = 0;
            }
            b[i] = sd.data[sd.data_off++];
            if (sd.data_off == 512) {
                sd.pos++;
                if (!sd.multi || sd.pos >= sd.blocks) { sd.mode = 0; sd.state = 4; }
            }
        } else {
            b[i] = 0;
        }
    }
}

void sdbus_write_data(SDBus *bus, const void *buf, size_t len)
{
    const uint8_t *b = buf;
    for (size_t i = 0; i < len && sd.mode == 2; i++) {
        sd.data[sd.data_off++] = b[i];
        if (sd.data_off == 512) {
            if (pwrite(sd.fd, sd.data, 512, sd.pos * 512) != 512) { }
            sd.data_off = 0; sd.pos++;
            if (!sd.multi || sd.pos >= sd.blocks) { sd.mode = 0; sd.state = 4; }
        }
    }
}
