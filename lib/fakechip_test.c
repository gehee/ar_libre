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

    CHECK(bb_host_disconnect(host) == 0);
    CHECK(arlink_devfd() == -1);
    // a post with nothing connected fails
    CHECK(arlink_post(POSTED, "post", 4) < 0);

    if (fails) { printf("%d failure(s)\n", fails); return 1; }
    printf("fakechip_test: ok\n");
    return 0;
}
