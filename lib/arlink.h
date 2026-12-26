// SPDX-License-Identifier: GPL-2.0-or-later
//
// libarlink: the AR8030 host client API, without Artosyn's daemon.
//
// The functions and types below are the subset of Artosyn's client API
// (libar8030_client.so) that applications use, with the same names and
// calling conventions, so a program built against the vendor library runs on
// this one unchanged. The handles are opaque here: callers only pass them back.
#ifndef ARLINK_H
#define ARLINK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct bb_host_t bb_host_t;
typedef struct bb_dev_t bb_dev_t;
typedef struct bb_dev_t *bb_dev_list_t;
typedef struct bb_dev_handle_t bb_dev_handle_t;

typedef struct bb_sock_opt_t {
    uint32_t tx_buf_size;
    uint32_t rx_buf_size;
} bb_sock_opt_t;

typedef void (*bb_event_callback)(void *arg, void *user);

// The input of the event-subscribe request: which event, and the callback to
// run with the event's payload.
typedef struct {
    int event;
    bb_event_callback callback;
    void *user;
} bb_set_event_callback_t;

int bb_host_connect(bb_host_t **phost, const char *addr, int port);
int bb_host_disconnect(bb_host_t *phost);
int bb_dev_getlist(bb_host_t *phost, bb_dev_list_t **plist);
int bb_dev_freelist(bb_dev_list_t *plist);
bb_dev_handle_t *bb_dev_open(bb_dev_t *dev);
int bb_dev_close(bb_dev_handle_t *handle);
int bb_init(bb_dev_handle_t *handle);
int bb_start(bb_dev_handle_t *handle);
int bb_ioctl(bb_dev_handle_t *dev, uint32_t request, const void *in, void *out);
int bb_ioctl_ex(bb_dev_handle_t *dev, uint32_t request, const void *in, void *out, int timeout_ms);
int bb_socket_open(bb_dev_handle_t *dev, int slot, uint32_t port, uint32_t flag, bb_sock_opt_t *opt);
int bb_socket_read(int sockfd, void *buf, uint32_t len, int timeout_ms);
int bb_socket_write(int sockfd, const void *buf, uint32_t len, int timeout_ms);
int bb_socket_close(int sockfd);

// ar_libre's own, not in Artosyn's library. A program that may also run on
// that library should declare them weak and check for NULL.
//
// "ar_libre <version>".
const char *arlink_version(void);
// CLOCK_MONOTONIC, in ns, when the last of the data the last bb_socket_read()
// on this socket returned came off USB (the completion of its transfer, in
// the kernel). 0 when not known: Artosyn's driver, or ARLINK_NOFAST.
uint64_t arlink_socket_rx_ns(int sockfd);
// bb_socket_read without the wait: what is queued (as much as fits), 0 at
// once if nothing is, -1 on an error or for a socket without its own file
// (ARLINK_NOFAST).
int arlink_socket_read_now(int sockfd, void *buf, uint32_t len);
// The socket's own file, to poll() for POLLIN together with other sockets
// (one read for several waits); -1 if it has none. Data already read off it
// but not yet returned does not show there: read with arlink_socket_read_now
// until it gives 0 before waiting.
int arlink_socket_poll_fd(int sockfd);
// All of buf, in as many writes as it takes, sent back to back instead of each
// after the reply to the one before (on SDIO ~0.4 ms sooner per piece). Returns
// the bytes the chip took, in order from the start: len, or fewer if it
// refused part (what follows that part may still have gone in); -1 if none.
int arlink_socket_write_all(int sockfd, const void *buf, uint32_t len, int timeout_ms);
// bb_socket_write until all of buf is in, but without waiting for the last
// write's reply: returns once it is sent (len; less, or -1, if a write failed
// or was refused). That reply is collected by the socket's next write or its
// close, which wait for it first if need be; the chip's count of what it took
// is what the next write follows. Earlier writes of buf each wait for their
// reply (the chip's send queue is one write deep: a write sent sooner is
// refused).
int arlink_socket_write_nowait(int sockfd, const void *buf, uint32_t len, int timeout_ms);
// All of buf in writes sent back to back, none of their replies waited for:
// returns once they are sent (len; fewer, or -1, if the bus did not take a
// write). The socket's next write or its close collects the replies, waiting
// for them first if need be, and *short_before (if not NULL) is then the bytes
// of the last such call that the chip refused or did not answer for. Only for
// a chip that queues what one call sends: Open8030's air unit takes five
// writes, the stock firmware one. A call of more than eight writes waits for
// the replies to each eight but the last.
int arlink_socket_write_ahead(int sockfd, const void *buf, uint32_t len, int timeout_ms,
                              uint32_t *short_before);
// Told, from the socket's own writing thread, of each write's reply as the
// next write (or close) collects it: the bytes the write carried; the bytes
// the chip took, or a negative status (the chip's refusal: -263 its send
// queue was full, -264 the byte count did not match; or -ETIMEDOUT); and ns
// from sending to the reply. For writes made through
// arlink_socket_write_nowait, arlink_socket_write_all and bb_socket_write.
// Called with the socket's write lock held: it must not write that socket.
typedef void (*arlink_write_cb)(int sockfd, uint32_t len, int32_t taken, uint64_t ns, void *user);
int arlink_socket_on_write(int sockfd, arlink_write_cb cb, void *user);
// Any request, sizes given rather than looked up: request_code is the wire
// reqid (domain << 24 | sub-command), in/inlen its payload, the reply's
// payload copied to out (up to outcap) and its length to *got. Returns the
// reply's status (>= 0 is the chip's), or a negative errno: -ETIMEDOUT when
// nothing came back.
int arlink_request(uint32_t request_code, const void *in, uint32_t inlen, void *out,
                   uint32_t outcap, uint32_t *got, int timeout_ms);
// An event's payload with its length (bb_set_event_callback_t's callback
// gets only the payload). Replaces any callback set for that event.
typedef void (*arlink_event_cb)(const uint8_t *data, uint32_t len, void *user);
int arlink_subscribe(int event, arlink_event_cb cb, void *user);
// A request without a reply: sent, not waited for.
int arlink_post(uint32_t request_code, const void *in, uint32_t inlen);
// The heartbeat's period in ms (120 by default); 0 sends none.
void arlink_set_heartbeat(int ms);
// The open frame pipe's descriptor (/dev/arlinkN), -1 when not connected.
int arlink_devfd(void);

#ifdef __cplusplus
}
#endif

#endif
