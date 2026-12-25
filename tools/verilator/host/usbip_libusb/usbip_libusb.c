// SPDX-License-Identifier: MIT
//
// libusb on top of USB/IP, in user space.
//
// A stand-in for the part of the libusb-1.0 API a typical asynchronous
// driver uses. Instead of the USB stack of the machine it talks USB/IP to the
// simulation daemon (vsim_<board> --usb), i.e. it takes the place of the
// kernel's vhci-hcd:
//
//   LD_PRELOAD=libusbip_libusb.so VSIM_USBIP=127.0.0.1:3240 <program>
//
// With it a host program reaches the simulated board over USB
//   * without root and without the vhci-hcd module,
//   * without the board showing up as a device of the machine,
//   * and it cannot open real USB hardware by accident: the only device the
//     program sees is the simulated one.
//
// As with vhci-hcd, libusb_reset_device() does not reach the device as a bus
// reset; the configuration is selected again, which is all the kernel does
// to a USB/IP device.
//
// Environment:
//   VSIM_USBIP            host:port of the daemon (default 127.0.0.1:3240)
//   VSIM_USBIP_TIMESCALE  multiply the timeouts of all transfers (default 1);
//                         the simulation is about 1000 times slower than a
//                         real device
//
// Not implemented: isochronous transfers, hotplug, more than one device,
// descriptor parsing helpers (libusb_get_config_descriptor and friends).

#define _GNU_SOURCE
#include <libusb.h>

#include <arpa/inet.h>
#include <errno.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

enum {
    USBIP_VERSION = 0x0111,
    OP_REQ_DEVLIST = 0x8005, OP_REP_DEVLIST = 0x0005,
    OP_REQ_IMPORT = 0x8003, OP_REP_IMPORT = 0x0003,
    CMD_SUBMIT = 1, CMD_UNLINK = 2, RET_SUBMIT = 3, RET_UNLINK = 4,
    HDR = 48,
    DEVREC = 312,
};

// Where the simulated device sits for libusb_get_bus_number() and friends
enum { SIM_BUS = 250, SIM_PORT = 1, SIM_ADDR = 2 };

struct libusb_context {
    pthread_mutex_t ev_lock;            // one thread reads the socket at a time
    struct libusb_device_handle* handles;
};

struct libusb_device {
    int      refs;
    char     busid[33];
    struct libusb_device_descriptor desc;
    uint8_t  config_value;
    int      speed;
};

struct xfer {
    struct xfer* next;
    struct libusb_device_handle* dh;
    uint32_t seq;
    bool     pending;
    bool     unlink_sent;
    bool     timed_out;
    int64_t  deadline_ms;               // 0: none
    bool     sync_done;                 // synchronous transfers
    struct libusb_transfer t;           // what the application sees; last
};

struct libusb_device_handle {
    struct libusb_device_handle* next;
    struct libusb_context* ctx;
    struct libusb_device* dev;
    int      fd;
    pthread_mutex_t lock;               // socket writes and the pending list
    struct xfer* pending;
    uint32_t seq;
};

static struct libusb_context s_default_ctx = { PTHREAD_MUTEX_INITIALIZER, NULL };
static pthread_mutex_t s_ctx_lock = PTHREAD_MUTEX_INITIALIZER;

#define XFER_OF(tr) ((struct xfer*)((char*)(tr) - offsetof(struct xfer, t)))

static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static unsigned timescale(void)
{
    const char* e = getenv("VSIM_USBIP_TIMESCALE");
    unsigned v = e ? (unsigned)strtoul(e, NULL, 0) : 1;
    return v ? v : 1;
}

static void put32(uint8_t* p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24); p[1] = (uint8_t)(v >> 16); p[2] = (uint8_t)(v >> 8); p[3] = (uint8_t)v;
}

static uint32_t get32(const uint8_t* p)
{
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) | p[3];
}

static int send_all(int fd, const void* data, size_t len)
{
    const uint8_t* p = data;
    while (len) {
        ssize_t n = send(fd, p, len, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        p += n;
        len -= (size_t)n;
    }
    return 0;
}

static int recv_all(int fd, void* data, size_t len)
{
    uint8_t* p = data;
    while (len) {
        ssize_t n = recv(fd, p, len, 0);
        if (n == 0)
            return -1;
        if (n < 0) {
            if (errno == EINTR)
                continue;
            return -1;
        }
        p += n;
        len -= (size_t)n;
    }
    return 0;
}

static int daemon_connect(void)
{
    char host[128] = "127.0.0.1";
    char port[16] = "3240";
    const char* e = getenv("VSIM_USBIP");

    if (e && *e) {
        const char* c = strrchr(e, ':');
        if (c) {
            snprintf(host, sizeof(host), "%.*s", (int)(c - e), e);
            snprintf(port, sizeof(port), "%s", c + 1);
        } else {
            snprintf(host, sizeof(host), "%s", e);
        }
    }

    struct addrinfo hints, *ai;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host, port, &hints, &ai))
        return -1;

    int fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
    if (fd >= 0 && connect(fd, ai->ai_addr, ai->ai_addrlen)) {
        close(fd);
        fd = -1;
    }
    freeaddrinfo(ai);
    if (fd >= 0) {
        int one = 1;
        setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    }
    return fd;
}

// The requests before the URB phase are answered at once or not at all
static void set_recv_timeout(int fd, int seconds)
{
    struct timeval tv = { seconds, 0 };
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
}

// ------------------------------------------------------------- context

int libusb_init(libusb_context** ctx)
{
    if (!ctx)
        return 0;

    struct libusb_context* c = calloc(1, sizeof(*c));
    if (!c)
        return LIBUSB_ERROR_NO_MEM;
    pthread_mutex_init(&c->ev_lock, NULL);
    *ctx = c;
    return 0;
}

void libusb_exit(libusb_context* ctx)
{
    if (ctx && ctx != &s_default_ctx) {
        pthread_mutex_destroy(&ctx->ev_lock);
        free(ctx);
    }
}

static struct libusb_context* ctx_of(libusb_context* ctx)
{
    return ctx ? ctx : &s_default_ctx;
}

// -------------------------------------------------------------- devices

ssize_t libusb_get_device_list(libusb_context* ctx, libusb_device*** list)
{
    (void)ctx;
    libusb_device** l = calloc(2, sizeof(*l));
    if (!l)
        return LIBUSB_ERROR_NO_MEM;
    *list = l;

    int fd = daemon_connect();
    if (fd < 0)
        return 0;                       // no daemon: no devices

    uint8_t req[8] = { USBIP_VERSION >> 8, USBIP_VERSION & 0xff, OP_REQ_DEVLIST >> 8, OP_REQ_DEVLIST & 0xff };
    uint8_t rep[12 + DEVREC];
    ssize_t count = 0;

    set_recv_timeout(fd, 10);
    if (send_all(fd, req, sizeof(req)) == 0 && recv_all(fd, rep, 12) == 0 && get32(rep + 8) >= 1 &&
        recv_all(fd, rep + 12, DEVREC) == 0) {
        const uint8_t* d = rep + 12;
        struct libusb_device* dev = calloc(1, sizeof(*dev));
        if (dev) {
            dev->refs = 1;
            memcpy(dev->busid, d + 256, 32);
            dev->speed = (int)get32(d + 296);
            dev->desc.bLength = 18;
            dev->desc.bDescriptorType = LIBUSB_DT_DEVICE;
            dev->desc.bcdUSB = 0x0200;
            dev->desc.bMaxPacketSize0 = 64;
            dev->desc.idVendor = (uint16_t)((d[300] << 8) | d[301]);
            dev->desc.idProduct = (uint16_t)((d[302] << 8) | d[303]);
            dev->desc.bcdDevice = (uint16_t)((d[304] << 8) | d[305]);
            dev->desc.bDeviceClass = d[306];
            dev->desc.bDeviceSubClass = d[307];
            dev->desc.bDeviceProtocol = d[308];
            dev->config_value = d[309];
            dev->desc.bNumConfigurations = d[310];
            l[0] = dev;
            count = 1;
        }
    }
    close(fd);
    return count;
}

void libusb_free_device_list(libusb_device** list, int unref_devices)
{
    if (!list)
        return;
    if (unref_devices) {
        for (libusb_device** d = list; *d; d++)
            libusb_unref_device(*d);
    }
    free(list);
}

libusb_device* libusb_ref_device(libusb_device* dev)
{
    __atomic_add_fetch(&dev->refs, 1, __ATOMIC_SEQ_CST);
    return dev;
}

void libusb_unref_device(libusb_device* dev)
{
    if (dev && __atomic_sub_fetch(&dev->refs, 1, __ATOMIC_SEQ_CST) == 0)
        free(dev);
}

int libusb_get_device_descriptor(libusb_device* dev, struct libusb_device_descriptor* desc)
{
    *desc = dev->desc;
    return 0;
}

uint8_t libusb_get_bus_number(libusb_device* dev) { (void)dev; return SIM_BUS; }
uint8_t libusb_get_port_number(libusb_device* dev) { (void)dev; return SIM_PORT; }
uint8_t libusb_get_device_address(libusb_device* dev) { (void)dev; return SIM_ADDR; }

int libusb_get_device_speed(libusb_device* dev)
{
    switch (dev->speed) {       // enum usb_device_speed of the kernel
    case 1:  return LIBUSB_SPEED_LOW;
    case 2:  return LIBUSB_SPEED_FULL;
    case 3:  return LIBUSB_SPEED_HIGH;
    default: return LIBUSB_SPEED_SUPER;
    }
}

libusb_device* libusb_get_device(libusb_device_handle* dh)
{
    return dh->dev;
}

// --------------------------------------------------------------- handle

static int select_configuration(libusb_device_handle* dh)
{
    int res = libusb_control_transfer(dh, 0x00, LIBUSB_REQUEST_SET_CONFIGURATION, dh->dev->config_value, 0, NULL, 0, 30000);
    return res < 0 ? res : 0;
}

int libusb_open(libusb_device* dev, libusb_device_handle** out)
{
    uint8_t req[8 + 32];
    uint8_t rep[8 + DEVREC];

    int fd = daemon_connect();
    if (fd < 0)
        return LIBUSB_ERROR_NO_DEVICE;

    memset(req, 0, sizeof(req));
    req[0] = USBIP_VERSION >> 8;
    req[1] = USBIP_VERSION & 0xff;
    req[2] = OP_REQ_IMPORT >> 8;
    req[3] = OP_REQ_IMPORT & 0xff;
    memcpy(req + 8, dev->busid, 32);
    set_recv_timeout(fd, 10);
    if (send_all(fd, req, sizeof(req)) || recv_all(fd, rep, 8) || get32(rep + 4) != 0 || recv_all(fd, rep + 8, DEVREC)) {
        close(fd);
        return LIBUSB_ERROR_BUSY;       // refused: another client has the device
    }

    set_recv_timeout(fd, 0);

    struct libusb_device_handle* dh = calloc(1, sizeof(*dh));
    if (!dh) {
        close(fd);
        return LIBUSB_ERROR_NO_MEM;
    }
    dh->ctx = &s_default_ctx;
    dh->dev = libusb_ref_device(dev);
    dh->fd = fd;
    pthread_mutex_init(&dh->lock, NULL);

    pthread_mutex_lock(&s_ctx_lock);
    dh->next = dh->ctx->handles;
    dh->ctx->handles = dh;
    pthread_mutex_unlock(&s_ctx_lock);

    // The kernel selects the configuration when it enumerates a device
    int res = select_configuration(dh);
    if (res) {
        libusb_close(dh);
        return LIBUSB_ERROR_IO;
    }
    *out = dh;
    return 0;
}

libusb_device_handle* libusb_open_device_with_vid_pid(libusb_context* ctx, uint16_t vid, uint16_t pid)
{
    libusb_device** list;
    libusb_device_handle* dh = NULL;

    if (libusb_get_device_list(ctx, &list) < 0)
        return NULL;
    for (libusb_device** d = list; *d; d++) {
        if ((*d)->desc.idVendor == vid && (*d)->desc.idProduct == pid) {
            if (libusb_open(*d, &dh))
                dh = NULL;
            break;
        }
    }
    libusb_free_device_list(list, 1);
    return dh;
}

void libusb_close(libusb_device_handle* dh)
{
    if (!dh)
        return;

    pthread_mutex_lock(&s_ctx_lock);
    for (struct libusb_device_handle** p = &dh->ctx->handles; *p; p = &(*p)->next) {
        if (*p == dh) {
            *p = dh->next;
            break;
        }
    }
    pthread_mutex_unlock(&s_ctx_lock);

    // Wait for a reader that still polls this socket
    pthread_mutex_lock(&dh->ctx->ev_lock);
    close(dh->fd);
    pthread_mutex_unlock(&dh->ctx->ev_lock);

    for (struct xfer* x = dh->pending; x; x = x->next)
        x->pending = false;
    libusb_unref_device(dh->dev);
    pthread_mutex_destroy(&dh->lock);
    free(dh);
}

int libusb_kernel_driver_active(libusb_device_handle* dh, int iface) { (void)dh; (void)iface; return 0; }
int libusb_detach_kernel_driver(libusb_device_handle* dh, int iface) { (void)dh; (void)iface; return 0; }
int libusb_attach_kernel_driver(libusb_device_handle* dh, int iface) { (void)dh; (void)iface; return 0; }
int libusb_set_auto_detach_kernel_driver(libusb_device_handle* dh, int on) { (void)dh; (void)on; return 0; }
int libusb_claim_interface(libusb_device_handle* dh, int iface) { (void)dh; (void)iface; return 0; }
int libusb_release_interface(libusb_device_handle* dh, int iface) { (void)dh; (void)iface; return 0; }

int libusb_set_configuration(libusb_device_handle* dh, int configuration)
{
    int res = libusb_control_transfer(dh, 0x00, LIBUSB_REQUEST_SET_CONFIGURATION, (uint16_t)configuration, 0, NULL, 0, 30000);
    return res < 0 ? res : 0;
}

int libusb_reset_device(libusb_device_handle* dh)
{
    return select_configuration(dh);
}

int libusb_clear_halt(libusb_device_handle* dh, unsigned char endpoint)
{
    int res = libusb_control_transfer(dh, 0x02, LIBUSB_REQUEST_CLEAR_FEATURE, 0, endpoint, NULL, 0, 30000);
    return res < 0 ? res : 0;
}

// ------------------------------------------------------------ transfers

struct libusb_transfer* libusb_alloc_transfer(int iso_packets)
{
    if (iso_packets < 0)
        return NULL;
    struct xfer* x = calloc(1, sizeof(*x) + (size_t)iso_packets * sizeof(struct libusb_iso_packet_descriptor));
    return x ? &x->t : NULL;
}

void libusb_free_transfer(struct libusb_transfer* tr)
{
    if (tr)
        free(XFER_OF(tr));
}

int libusb_submit_transfer(struct libusb_transfer* tr)
{
    struct xfer* x = XFER_OF(tr);
    struct libusb_device_handle* dh = tr->dev_handle;
    uint8_t hdr[HDR];
    bool control = tr->type == LIBUSB_TRANSFER_TYPE_CONTROL;
    bool in;
    const uint8_t* payload = tr->buffer;
    uint32_t len = (uint32_t)tr->length;

    if (!dh)
        return LIBUSB_ERROR_NO_DEVICE;
    if (x->pending)
        return LIBUSB_ERROR_BUSY;
    if (tr->type == LIBUSB_TRANSFER_TYPE_ISOCHRONOUS)
        return LIBUSB_ERROR_NOT_SUPPORTED;

    memset(hdr, 0, sizeof(hdr));
    if (control) {
        if (tr->length < 8)
            return LIBUSB_ERROR_INVALID_PARAM;
        in = (tr->buffer[0] & 0x80) != 0;
        memcpy(hdr + 40, tr->buffer, 8);
        payload = tr->buffer + 8;
        len -= 8;
    } else {
        in = (tr->endpoint & 0x80) != 0;
    }

    pthread_mutex_lock(&dh->lock);
    x->dh = dh;
    x->seq = ++dh->seq;
    x->pending = true;
    x->unlink_sent = false;
    x->timed_out = false;
    x->sync_done = false;
    x->deadline_ms = tr->timeout ? now_ms() + (int64_t)tr->timeout * timescale() : 0;
    tr->actual_length = 0;
    tr->status = LIBUSB_TRANSFER_COMPLETED;

    put32(hdr + 0, CMD_SUBMIT);
    put32(hdr + 4, x->seq);
    put32(hdr + 8, (SIM_BUS << 16) | SIM_ADDR);
    put32(hdr + 12, in ? 1 : 0);
    put32(hdr + 16, control ? 0 : (tr->endpoint & 0x0f));
    put32(hdr + 20, (tr->flags & LIBUSB_TRANSFER_ADD_ZERO_PACKET) ? 0x0040 : 0);
    put32(hdr + 24, len);

    int res = send_all(dh->fd, hdr, sizeof(hdr));
    if (res == 0 && !in && len)
        res = send_all(dh->fd, payload, len);
    if (res) {
        x->pending = false;
    } else {
        x->next = dh->pending;
        dh->pending = x;
    }
    pthread_mutex_unlock(&dh->lock);
    return res ? LIBUSB_ERROR_NO_DEVICE : 0;
}

// dh->lock held
static void send_unlink(struct libusb_device_handle* dh, struct xfer* x)
{
    uint8_t hdr[HDR];

    memset(hdr, 0, sizeof(hdr));
    put32(hdr + 0, CMD_UNLINK);
    put32(hdr + 4, ++dh->seq);
    put32(hdr + 8, (SIM_BUS << 16) | SIM_ADDR);
    put32(hdr + 20, x->seq);
    x->unlink_sent = true;
    send_all(dh->fd, hdr, sizeof(hdr));
}

int libusb_cancel_transfer(struct libusb_transfer* tr)
{
    struct xfer* x = XFER_OF(tr);
    struct libusb_device_handle* dh = x->dh;
    int res = LIBUSB_ERROR_NOT_FOUND;

    if (!dh)
        return res;
    pthread_mutex_lock(&dh->lock);
    if (x->pending && !x->unlink_sent) {
        send_unlink(dh, x);
        res = 0;
    } else if (x->pending) {
        res = 0;
    }
    pthread_mutex_unlock(&dh->lock);
    return res;
}

// dh->lock held. The transfer with this sequence number, taken off the list.
static struct xfer* take_pending(struct libusb_device_handle* dh, uint32_t seq)
{
    for (struct xfer** p = &dh->pending; *p; p = &(*p)->next) {
        if ((*p)->seq == seq) {
            struct xfer* x = *p;
            *p = x->next;
            x->pending = false;
            return x;
        }
    }
    return NULL;
}

static enum libusb_transfer_status status_of(int32_t st)
{
    switch (st) {
    case 0:          return LIBUSB_TRANSFER_COMPLETED;
    case -EPIPE:     return LIBUSB_TRANSFER_STALL;
    case -EOVERFLOW: return LIBUSB_TRANSFER_OVERFLOW;
    case -ETIMEDOUT:
    case -ETIME:     return LIBUSB_TRANSFER_TIMED_OUT;
    case -ENODEV:
    case -ESHUTDOWN: return LIBUSB_TRANSFER_NO_DEVICE;
    case -ECONNRESET:
    case -ENOENT:    return LIBUSB_TRANSFER_CANCELLED;
    default:         return LIBUSB_TRANSFER_ERROR;
    }
}

static void finish(struct xfer* x)
{
    x->sync_done = true;
    if (x->t.callback)
        x->t.callback(&x->t);
}

// One reply of the daemon. -1: the connection is gone.
static int read_reply(struct libusb_device_handle* dh)
{
    uint8_t hdr[HDR];

    if (recv_all(dh->fd, hdr, sizeof(hdr)))
        return -1;

    uint32_t cmd = get32(hdr);
    uint32_t seq = get32(hdr + 4);
    int32_t  status = (int32_t)get32(hdr + 20);
    struct xfer* x = NULL;

    if (cmd == RET_SUBMIT) {
        uint32_t actual = get32(hdr + 24);

        pthread_mutex_lock(&dh->lock);
        x = take_pending(dh, seq);
        pthread_mutex_unlock(&dh->lock);

        bool control = x && x->t.type == LIBUSB_TRANSFER_TYPE_CONTROL;
        bool in = x && (control ? (x->t.buffer[0] & 0x80) != 0 : (x->t.endpoint & 0x80) != 0);

        if (x && in && actual) {
            uint8_t* dst = x->t.buffer + (control ? 8 : 0);
            uint32_t room = (uint32_t)x->t.length - (control ? 8 : 0);
            uint32_t n = actual < room ? actual : room;
            if (recv_all(dh->fd, dst, n))
                return -1;
            for (uint32_t skip = actual - n; skip; skip--) {
                uint8_t b;
                if (recv_all(dh->fd, &b, 1))
                    return -1;
            }
            actual = n;
        } else if (!x && actual) {
            // Data of a transfer nobody waits for; an OUT reply carries none
            // (this client never loses the direction of a pending transfer)
        }
        if (x) {
            x->t.actual_length = (int)actual;
            x->t.status = status_of(status);
            if (x->t.status == LIBUSB_TRANSFER_COMPLETED && (x->t.flags & LIBUSB_TRANSFER_SHORT_NOT_OK) &&
                actual != (uint32_t)x->t.length - (control ? 8 : 0))
                x->t.status = LIBUSB_TRANSFER_ERROR;
            finish(x);
        }
    } else if (cmd == RET_UNLINK) {
        // Status 0: the transfer was already complete and its reply came first
        if (status != 0) {
            pthread_mutex_lock(&dh->lock);
            for (struct xfer** p = &dh->pending; *p; p = &(*p)->next) {
                if ((*p)->unlink_sent) {
                    // Unlink replies come in the order of the requests; the
                    // oldest unlinked transfer still pending is the one
                    x = *p;
                }
            }
            if (x)
                take_pending(dh, x->seq);
            pthread_mutex_unlock(&dh->lock);
            if (x) {
                x->t.actual_length = 0;
                x->t.status = x->timed_out ? LIBUSB_TRANSFER_TIMED_OUT : LIBUSB_TRANSFER_CANCELLED;
                finish(x);
            }
        }
    }
    return 0;
}

static void check_timeouts(struct libusb_device_handle* dh)
{
    int64_t t = now_ms();

    pthread_mutex_lock(&dh->lock);
    for (struct xfer* x = dh->pending; x; x = x->next) {
        if (x->deadline_ms && t >= x->deadline_ms && !x->unlink_sent) {
            x->timed_out = true;
            send_unlink(dh, x);
        }
    }
    pthread_mutex_unlock(&dh->lock);
}

static void fail_all(struct libusb_device_handle* dh)
{
    for (;;) {
        pthread_mutex_lock(&dh->lock);
        struct xfer* x = dh->pending;
        if (x)
            take_pending(dh, x->seq);
        pthread_mutex_unlock(&dh->lock);
        if (!x)
            break;
        x->t.status = LIBUSB_TRANSFER_NO_DEVICE;
        finish(x);
    }
}

// ev_lock held
static int pump(struct libusb_context* ctx, int timeout_ms)
{
    struct pollfd pfd[8];
    struct libusb_device_handle* dhs[8];
    int n = 0;

    pthread_mutex_lock(&s_ctx_lock);
    for (struct libusb_device_handle* dh = s_default_ctx.handles; dh && n < 8; dh = dh->next) {
        pfd[n].fd = dh->fd;
        pfd[n].events = POLLIN;
        pfd[n].revents = 0;
        dhs[n++] = dh;
    }
    pthread_mutex_unlock(&s_ctx_lock);
    (void)ctx;

    if (n == 0) {
        struct timespec ts = { timeout_ms / 1000, (timeout_ms % 1000) * 1000000L };
        nanosleep(&ts, NULL);
        return 0;
    }

    // Short slices: transfer timeouts are checked in between
    int slice = timeout_ms < 20 ? timeout_ms : 20;
    int res = poll(pfd, (nfds_t)n, slice);
    for (int i = 0; i < n; i++) {
        if (res > 0 && (pfd[i].revents & (POLLIN | POLLHUP | POLLERR))) {
            do {
                if (read_reply(dhs[i])) {
                    fail_all(dhs[i]);
                    return LIBUSB_ERROR_NO_DEVICE;
                }
                pfd[i].revents = 0;
            } while (poll(&pfd[i], 1, 0) > 0);
        }
        check_timeouts(dhs[i]);
    }
    return 0;
}

int libusb_handle_events_timeout_completed(libusb_context* ctx, struct timeval* tv, int* completed)
{
    struct libusb_context* c = ctx_of(ctx);
    int64_t end = now_ms() + (tv ? (int64_t)tv->tv_sec * 1000 + tv->tv_usec / 1000 : 60000);
    int res = 0;

    // All handles hang off the default context: one reader for all of them
    c = &s_default_ctx;
    do {
        if (completed && *completed)
            break;
        int64_t left = end - now_ms();
        if (left < 0)
            left = 0;
        pthread_mutex_lock(&c->ev_lock);
        res = pump(c, (int)(left > 1000 ? 1000 : left));
        pthread_mutex_unlock(&c->ev_lock);
    } while (res == 0 && now_ms() < end && !(completed && *completed) && s_default_ctx.handles);
    return res;
}

int libusb_handle_events_timeout(libusb_context* ctx, struct timeval* tv)
{
    return libusb_handle_events_timeout_completed(ctx, tv, NULL);
}

int libusb_handle_events(libusb_context* ctx)
{
    struct timeval tv = { 60, 0 };
    return libusb_handle_events_timeout_completed(ctx, &tv, NULL);
}

int libusb_handle_events_completed(libusb_context* ctx, int* completed)
{
    struct timeval tv = { 60, 0 };
    return libusb_handle_events_timeout_completed(ctx, &tv, completed);
}

// --------------------------------------------------- synchronous transfers

static int sync_transfer(libusb_device_handle* dh, struct libusb_transfer* tr, int* transferred)
{
    struct xfer* x = XFER_OF(tr);
    int res = libusb_submit_transfer(tr);
    if (res)
        return res;

    // Another thread may be in libusb_handle_events(): then it completes the
    // transfer, otherwise this one reads the socket itself.
    while (!__atomic_load_n(&x->sync_done, __ATOMIC_SEQ_CST)) {
        if (pthread_mutex_trylock(&s_default_ctx.ev_lock) == 0) {
            int r = 0;
            if (!x->sync_done)
                r = pump(&s_default_ctx, 20);
            pthread_mutex_unlock(&s_default_ctx.ev_lock);
            if (r)
                break;
        } else {
            usleep(1000);
        }
    }
    (void)dh;

    if (transferred)
        *transferred = tr->actual_length;
    switch (tr->status) {
    case LIBUSB_TRANSFER_COMPLETED: return 0;
    case LIBUSB_TRANSFER_TIMED_OUT: return LIBUSB_ERROR_TIMEOUT;
    case LIBUSB_TRANSFER_STALL:     return LIBUSB_ERROR_PIPE;
    case LIBUSB_TRANSFER_OVERFLOW:  return LIBUSB_ERROR_OVERFLOW;
    case LIBUSB_TRANSFER_NO_DEVICE: return LIBUSB_ERROR_NO_DEVICE;
    default:                        return LIBUSB_ERROR_IO;
    }
}

int libusb_control_transfer(libusb_device_handle* dh, uint8_t bmRequestType, uint8_t bRequest, uint16_t wValue,
                            uint16_t wIndex, unsigned char* data, uint16_t wLength, unsigned int timeout)
{
    struct libusb_transfer* tr = libusb_alloc_transfer(0);
    unsigned char* buf = malloc(8 + (size_t)wLength);
    int n = 0;

    if (!tr || !buf) {
        free(buf);
        libusb_free_transfer(tr);
        return LIBUSB_ERROR_NO_MEM;
    }
    buf[0] = bmRequestType;
    buf[1] = bRequest;
    buf[2] = (uint8_t)wValue;
    buf[3] = (uint8_t)(wValue >> 8);
    buf[4] = (uint8_t)wIndex;
    buf[5] = (uint8_t)(wIndex >> 8);
    buf[6] = (uint8_t)wLength;
    buf[7] = (uint8_t)(wLength >> 8);
    if (!(bmRequestType & 0x80) && wLength)
        memcpy(buf + 8, data, wLength);

    tr->dev_handle = dh;
    tr->type = LIBUSB_TRANSFER_TYPE_CONTROL;
    tr->endpoint = 0;
    tr->buffer = buf;
    tr->length = 8 + wLength;
    tr->timeout = timeout;

    int res = sync_transfer(dh, tr, &n);
    if (res == 0 && (bmRequestType & 0x80) && n)
        memcpy(data, buf + 8, (size_t)n);
    free(buf);
    libusb_free_transfer(tr);
    return res ? res : n;
}

static int sync_data(libusb_device_handle* dh, unsigned char type, unsigned char endpoint, unsigned char* data, int length,
                     int* transferred, unsigned int timeout)
{
    struct libusb_transfer* tr = libusb_alloc_transfer(0);
    if (!tr)
        return LIBUSB_ERROR_NO_MEM;

    tr->dev_handle = dh;
    tr->type = type;
    tr->endpoint = endpoint;
    tr->buffer = data;
    tr->length = length;
    tr->timeout = timeout;

    int res = sync_transfer(dh, tr, transferred);
    libusb_free_transfer(tr);
    return res;
}

int libusb_bulk_transfer(libusb_device_handle* dh, unsigned char endpoint, unsigned char* data, int length,
                         int* transferred, unsigned int timeout)
{
    return sync_data(dh, LIBUSB_TRANSFER_TYPE_BULK, endpoint, data, length, transferred, timeout);
}

int libusb_interrupt_transfer(libusb_device_handle* dh, unsigned char endpoint, unsigned char* data, int length,
                              int* transferred, unsigned int timeout)
{
    return sync_data(dh, LIBUSB_TRANSFER_TYPE_INTERRUPT, endpoint, data, length, transferred, timeout);
}
