// SPDX-License-Identifier: GPL-2.0-or-later
//
// fakechip_test: the library against a stand-in chip on a pty, no hardware:
// arlink_devfd, arlink_post and arlink_set_heartbeat. The chip answers the
// hello and echoes the heartbeat, and counts the frames it is sent.
//
//   make -C lib test        (on the build machine, not cross-compiled)
#define _GNU_SOURCE
#include "arlink.h"

#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define LINK_HELLO     0xff000000u
#define LINK_HEARTBEAT 0xff000002u
#define POSTED         0x0b0000eeu   // a request code the chip never answers

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static int chip;                         // the pty's master: the chip's end
static pthread_mutex_t m = PTHREAD_MUTEX_INITIALIZER;
static int heartbeats, posts;
static uint32_t post_msgid;
static uint8_t post_data[16];
static uint32_t post_len;

static double now_s(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec + t.tv_nsec / 1e9;
}

static void chip_send_sta(uint32_t reqid, uint32_t msgid, int32_t sta, const void *p, uint32_t n);
static void chip_send(uint32_t reqid, const void *p, uint32_t n) {
    uint8_t f[64];
    f[0] = 0xAA;
    f[1] = n; f[2] = n >> 8; f[3] = n >> 16; f[4] = n >> 24;
    f[5] = reqid >> 24; f[6] = reqid >> 16; f[7] = reqid >> 8; f[8] = reqid;
    memset(f + 9, 0, 8);
    uint8_t x = 0xFF;
    for (int i = 0; i < 17; i++) x ^= f[i];
    f[17] = x;
    memcpy(f + 18, p, n);
    f[18 + n] = 0xBB;
    if (write(chip, f, 19 + n) != (ssize_t)(19 + n)) perror("chip write");
}

static void chip_send_sta(uint32_t reqid, uint32_t msgid, int32_t sta, const void *p, uint32_t n) {
    uint8_t f[64];
    f[0] = 0xAA;
    f[1] = n; f[2] = n >> 8; f[3] = n >> 16; f[4] = n >> 24;
    f[5] = reqid >> 24; f[6] = reqid >> 16; f[7] = reqid >> 8; f[8] = reqid;
    f[9] = msgid >> 24; f[10] = msgid >> 16; f[11] = msgid >> 8; f[12] = msgid;
    f[13] = (uint32_t)sta >> 24; f[14] = (uint32_t)sta >> 16; f[15] = (uint32_t)sta >> 8; f[16] = (uint32_t)sta;
    uint8_t x = 0xFF;
    for (int i = 0; i < 17; i++) x ^= f[i];
    f[17] = x;
    memcpy(f + 18, p, n);
    f[18 + n] = 0xBB;
    if (write(chip, f, 19 + n) != (ssize_t)(19 + n)) perror("chip write");
}

// A socket on the chip: an open is taken, a write answered -262 at once and
// with its count WRITE_DELAY_US later (the chip's way), or refused while
// `refuse` is set (-263, its queue full).
#define SOCK_OPEN  0x04000003u
#define SOCK_WRITE 0x04010003u
#define WRITE_DELAY_US 60000
static struct { uint32_t msgid, len; double at; } due[16];
static int ndue, writes, refuse, refused;
static uint64_t wbytes;
static void *answer_thread(void *arg) {
    (void)arg;
    for (;;) {
        usleep(2000);
        pthread_mutex_lock(&m);
        while (ndue && now_s() >= due[0].at) {
            uint8_t pos[8] = { 0 };
            chip_send_sta(SOCK_WRITE, due[0].msgid, (int32_t)due[0].len, pos, 8);
            memmove(due, due + 1, (size_t)--ndue * sizeof due[0]);
        }
        pthread_mutex_unlock(&m);
    }
    return NULL;
}

// The frames as the library frames them (../docs/protocol.md).
static void *chip_thread(void *arg) {
    (void)arg;
    static uint8_t acc[1 << 16];
    size_t have = 0;
    for (;;) {
        ssize_t r = read(chip, acc + have, sizeof acc - have);
        if (r <= 0) return NULL;
        have += r;
        size_t o = 0;
        while (have - o >= 19) {
            const uint8_t *f = acc + o;
            if (f[0] != 0xAA) { o++; continue; }
            uint32_t n = f[1] | f[2] << 8 | f[3] << 16 | (uint32_t)f[4] << 24;
            if (n > sizeof acc - 19) { o++; continue; }
            if (have - o < 19 + (size_t)n) break;
            uint32_t reqid = (uint32_t)f[5] << 24 | f[6] << 16 | f[7] << 8 | f[8];
            uint32_t msgid = (uint32_t)f[9] << 24 | f[10] << 16 | f[11] << 8 | f[12];
            static const uint8_t hello[8];
            pthread_mutex_lock(&m);
            if (reqid == LINK_HELLO) chip_send(LINK_HELLO, hello, sizeof hello);
            else if (reqid == LINK_HEARTBEAT) { heartbeats++; chip_send(LINK_HEARTBEAT, NULL, 0); }
            else if (reqid == SOCK_OPEN) chip_send_sta(SOCK_OPEN, msgid, 0, NULL, 0);
            else if (reqid == SOCK_WRITE && n >= 8) {
                uint8_t r[16] = { 0 };
                memcpy(r, f + 18, 8);
                if (refuse) { refused++; chip_send_sta(SOCK_WRITE, msgid, -263, r, 16); }
                else if (ndue < 16) {
                    writes++;
                    wbytes += n - 8;
                    chip_send_sta(SOCK_WRITE, msgid, -262, r, 16);
                    due[ndue++] = (typeof(due[0])){ msgid, n - 8, now_s() + WRITE_DELAY_US / 1e6 };
                }
            }
            else if (reqid == POSTED) {
                posts++;
                post_msgid = msgid;
                post_len = n;
                memcpy(post_data, f + 18, n < sizeof post_data ? n : sizeof post_data);
            }
            pthread_mutex_unlock(&m);
            o += 19 + n;
        }
        memmove(acc, acc + o, have - o);
        have -= o;
    }
}

// Whether the chip's count *n gets to `want` within a second.
static int chip_has(const int *n, int want) {
    for (int i = 0; i < 200; i++) {
        pthread_mutex_lock(&m);
        const int v = *n;
        pthread_mutex_unlock(&m);
        if (v >= want) return v == want;
        usleep(5000);
    }
    return 0;
}

static int answered, answered_bytes;
static void on_write(int fd, uint32_t len, int32_t taken, uint64_t ns, void *user) {
    (void)fd; (void)len; (void)ns; (void)user;
    answered++;
    if (taken > 0) answered_bytes += taken;
}

// Heartbeats the chip gets in `s` seconds.
static int heartbeats_in(double s) {
    pthread_mutex_lock(&m);
    int h0 = heartbeats;
    pthread_mutex_unlock(&m);
    usleep((useconds_t)(s * 1e6));
    pthread_mutex_lock(&m);
    int h = heartbeats - h0;
    pthread_mutex_unlock(&m);
    return h;
}

int main(void) {
    chip = posix_openpt(O_RDWR | O_NOCTTY);
    if (chip < 0 || grantpt(chip) || unlockpt(chip)) { perror("pty"); return 2; }
    const char *dev = ptsname(chip);
    int slave = open(dev, O_RDWR | O_NOCTTY);   // kept open: raw, and the master never sees a hangup
    struct termios t;
    if (slave < 0 || tcgetattr(slave, &t)) { perror(dev); return 2; }
    cfmakeraw(&t);
    tcsetattr(slave, TCSANOW, &t);
    setenv("ARLINK_DEV", dev, 1);
    pthread_t th;
    pthread_create(&th, NULL, chip_thread, NULL);

    // arlink_devfd: -1, then the device the library opened, then -1 again
    CHECK(arlink_devfd() == -1);
    bb_host_t *host = NULL;
    CHECK(bb_host_connect(&host, "127.0.0.1", 50000) == 0);
    struct stat a, b;
    CHECK(arlink_devfd() >= 0 && fstat(arlink_devfd(), &a) == 0 && fstat(slave, &b) == 0 && a.st_rdev == b.st_rdev);

    // arlink_post: the request as given, msgid 0, and no wait for a reply
    double t0 = now_s();
    CHECK(arlink_post(POSTED, "post", 4) == 0);
    CHECK(now_s() - t0 < 0.1);
    for (int i = 0; i < 100 && !posts; i++) usleep(10000);
    pthread_mutex_lock(&m);
    CHECK(posts == 1 && post_msgid == 0 && post_len == 4 && memcmp(post_data, "post", 4) == 0);
    pthread_mutex_unlock(&m);

    // arlink_set_heartbeat: 120 ms by default (8 a second), none at 0, 20 a
    // second at 50 ms
    int h = heartbeats_in(1.0);
    CHECK(h >= 6 && h <= 10);
    arlink_set_heartbeat(0);
    usleep(300000);                          // (one already on its way)
    h = heartbeats_in(1.0);
    CHECK(h == 0);
    arlink_set_heartbeat(50);
    usleep(300000);                          // (the off loop's 200 ms)
    h = heartbeats_in(1.0);
    CHECK(h >= 15 && h <= 21);
    arlink_set_heartbeat(120);

    // arlink_socket_write_ahead: back at once, the replies collected by the
    // next write, which waits for them; what the chip refused told then
    pthread_t at;
    pthread_create(&at, NULL, answer_thread, NULL);
    bb_sock_opt_t opt = { .tx_buf_size = 0x8000, .rx_buf_size = 0x800 };
    int so = bb_socket_open(NULL, 0, 3, 0x23, &opt);
    CHECK(so >= 0);
    static uint8_t data[25000];
    uint32_t shortfall = 99;
    CHECK(arlink_socket_on_write(so, on_write, NULL) == 0);
    t0 = now_s();
    CHECK(arlink_socket_write_ahead(so, data, sizeof data, 1000, &shortfall) == (int)sizeof data);
    CHECK(now_s() - t0 < WRITE_DELAY_US / 1e6 / 2 && shortfall == 0 && answered == 0);
    t0 = now_s();
    CHECK(arlink_socket_write_ahead(so, data, 5000, 1000, &shortfall) == 5000);
    CHECK(now_s() - t0 > WRITE_DELAY_US / 1e6 / 2 && shortfall == 0);
    CHECK(answered == 3 && answered_bytes == (int)sizeof data);       // 10213 + 10213 + 4574
    CHECK(chip_has(&writes, 4));
    pthread_mutex_lock(&m);
    CHECK(wbytes == sizeof data + 5000);
    refuse = 1;
    pthread_mutex_unlock(&m);
    CHECK(arlink_socket_write_ahead(so, data, 3000, 1000, &shortfall) == 3000 && shortfall == 0);
    CHECK(chip_has(&refused, 1));
    pthread_mutex_lock(&m);
    refuse = 0;
    pthread_mutex_unlock(&m);
    CHECK(arlink_socket_write_ahead(so, data, 1000, 1000, &shortfall) == 1000 && shortfall == 3000);
    CHECK(bb_socket_write(so, data, 2000, 1000) == 2000);             // collects the last one first
    CHECK(answered_bytes == (int)sizeof data + 5000 + 1000 + 2000);
    CHECK(bb_socket_close(so) == 0);

    CHECK(bb_host_disconnect(host) == 0);
    CHECK(arlink_devfd() == -1);
    // a post with nothing connected fails
    CHECK(arlink_post(POSTED, "post", 4) < 0);

    if (fails) { printf("%d failure(s)\n", fails); return 1; }
    printf("fakechip_test: ok\n");
    return 0;
}
