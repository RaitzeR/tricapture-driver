/*
 * TriCapture.driver - a user-space CoreAudio driver (AudioServerPlugIn) for the
 * Roland TRI-CAPTURE (UA-33) on modern macOS.
 *
 * The unit speaks USB Audio 1.0 style streaming under a vendor-specific class,
 * so Apple's class driver ignores it. This plug-in talks to it with libusb.
 *
 * What the unit offers is decided by its hardware switches and read from its
 * USB descriptors when it is plugged in: the sample rate (44.1 / 48 / 96 kHz)
 * and which directions exist (at 96 kHz the MODE switch selects playback only
 * or recording only). The CoreAudio device mirrors that, and is only published
 * while the unit is connected.
 *
 * Clocking: when a capture endpoint exists it is the master clock. The count
 * of captured frames IS the device sample time; a small delay-locked loop
 * turns packet arrival times into smooth zero timestamps for the HAL, and
 * playback sends as many frames as were captured. In playback-only mode the
 * count of frames the USB host has sent is the clock instead.
 */
#include <CoreAudio/AudioServerPlugIn.h>
#include <CoreFoundation/CoreFoundation.h>
#include <libusb.h>
#include <mach/mach.h>
#include <mach/mach_time.h>
#include <mach/thread_policy.h>
#include <math.h>
#include <os/lock.h>
#include <os/log.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

/* ---------------------------------------------------------------- constants */

#define USB_VID 0x0582
#define USB_PID 0x0132

#define CHANNELS 2
#define USB_FRAME_BYTES (CHANNELS * 3) /* 24-bit packed */

#define RING_FRAMES 16384u /* power of two; also the zero timestamp period */
#define RING_MASK (RING_FRAMES - 1)

#define IN_TRANSFERS 8 /* read-ahead only; adds no latency */
/* Playback queue. libusb schedules each new packet at least 4 ms ahead of the
 * bus, so fewer than ~6 queued packets would leave gaps in the stream. */
#define OUT_TRANSFERS 6

/* Timing margins in microseconds; converted to frames at the current rate. */
#define STARTUP_MUTE_US 300000 /* the input starts with garbage */
#define INPUT_SAFETY_US 2000   /* slack for late capture packets */
#define OUTPUT_SAFETY_US 2500  /* slack for the USB thread reading the mix */
#define INPUT_LATENCY_US 2000  /* converter + USB packetisation */
#define OUTPUT_LATENCY_US (OUT_TRANSFERS * 1000 + 1000) /* queue + converter */
#define TX_RESYNC_US 50000

/* Delay-locked loop, ~0.5 Hz bandwidth at one update per millisecond. */
#define DLL_B 0.00444
#define DLL_C 9.87e-6

enum {
    kObjectID_PlugIn = kAudioObjectPlugInObject,
    kObjectID_Device = 2,
    kObjectID_Stream_Input = 3,
    kObjectID_Stream_Output = 4,
};

#define kDeviceUID "TriCaptureUA33_UID"
#define kModelUID "TriCaptureUA33_ModelUID"
#define kDeviceName "TRI-CAPTURE"
#define kManufacturer "Roland (community driver)"

static os_log_t gLog;
#define LOG(fmt, ...) os_log(gLog, fmt, ##__VA_ARGS__)
#define LOGE(fmt, ...) os_log_error(gLog, fmt, ##__VA_ARGS__)

/* What the connected unit offers, as set by its switches. */
typedef struct {
    int rate;
    bool has_in, has_out;
    uint8_t in_if, in_alt, in_ep;
    uint8_t out_if, out_alt, out_ep;
    int in_maxpkt, out_maxpkt;
} UnitConfig;

static inline UInt32 us_to_frames(int rate, int us)
{
    return (UInt32)(((int64_t)rate * us + 500000) / 1000000);
}

/* ------------------------------------------------- published device state */

static AudioServerPlugInHostRef gHost;
static os_unfair_lock gCfgLock = OS_UNFAIR_LOCK_INIT;
static UnitConfig gCfg = {.rate = 48000, .has_in = true, .has_out = true};
static UnitConfig gPending;
static bool gHavePending;
static bool gPresent;

static UnitConfig published_config(bool *present)
{
    os_unfair_lock_lock(&gCfgLock);
    UnitConfig c = gCfg;
    if (present)
        *present = gPresent;
    os_unfair_lock_unlock(&gCfgLock);
    return c;
}

static bool same_shape(const UnitConfig *a, const UnitConfig *b)
{
    return a->rate == b->rate && a->has_in == b->has_in && a->has_out == b->has_out;
}

/* ------------------------------------------------------------------- engine */

static struct {
    pthread_mutex_t state_lock; /* guards libusb handle use, start/stop, io_clients */
    UInt32 io_clients;

    libusb_context *ctx;
    libusb_device_handle *handle;
    UnitConfig cfg; /* configuration this streaming session runs with */
    pthread_t thread;
    bool thread_running;
    atomic_bool stopping;
    atomic_bool usb_alive;
    atomic_int active_transfers;
    struct libusb_transfer *in_xfer[IN_TRANSFERS];
    struct libusb_transfer *out_xfer[OUT_TRANSFERS];

    /* Clock. Written by the USB thread, read by the HAL under clock_lock. */
    os_unfair_lock clock_lock;
    bool clock_started;
    uint64_t rx_frames;     /* device sample time: frames captured (or sent) */
    double pred_ticks;      /* filtered host time at which rx_frames was reached */
    double ticks_per_frame; /* filtered */
    double nominal_ticks_per_frame;
    double frames_per_packet; /* nominal, per 1 ms USB frame */
    uint64_t zero_sample;
    uint64_t zero_host;

    /* Playback position, USB thread only. */
    bool tx_started;
    uint64_t tx_pos;
    uint32_t tx_acc; /* fractional frames carried between packets (44.1 kHz) */
    uint64_t mute_frames;

    /* Counters for diagnostics. */
    atomic_ulong in_ok, in_bad, out_ok, out_bad, resyncs;

    float in_ring[RING_FRAMES * CHANNELS];
    float out_ring[RING_FRAMES * CHANNELS];
} E = {
    .state_lock = PTHREAD_MUTEX_INITIALIZER,
    .clock_lock = OS_UNFAIR_LOCK_INIT,
};

static double host_ticks_per_frame(int rate)
{
    mach_timebase_info_data_t tb;
    mach_timebase_info(&tb);
    return (1e9 / rate) * tb.denom / tb.numer;
}

static void make_thread_realtime(void)
{
    mach_timebase_info_data_t tb;
    mach_timebase_info(&tb);
    double ticks_per_ms = 1e6 * tb.denom / tb.numer;
    thread_time_constraint_policy_data_t policy = {
        .period = (uint32_t)(1.0 * ticks_per_ms),
        .computation = (uint32_t)(0.2 * ticks_per_ms),
        .constraint = (uint32_t)(1.0 * ticks_per_ms),
        .preemptible = 1,
    };
    thread_policy_set(mach_thread_self(), THREAD_TIME_CONSTRAINT_POLICY,
                      (thread_policy_t)&policy, THREAD_TIME_CONSTRAINT_POLICY_COUNT);
}

/* Advance the device clock by n frames observed at host time `now`. */
static void clock_advance(uint32_t n, uint64_t now)
{
    os_unfair_lock_lock(&E.clock_lock);
    uint64_t before = E.rx_frames;
    E.rx_frames += n;
    if (!E.clock_started) {
        E.clock_started = true;
        E.pred_ticks = (double)now;
        E.zero_sample = 0;
        E.zero_host = (uint64_t)(E.pred_ticks - E.rx_frames * E.ticks_per_frame);
    } else {
        E.pred_ticks += n * E.ticks_per_frame;
        double err = (double)now - E.pred_ticks;
        E.pred_ticks += DLL_B * err;
        E.ticks_per_frame += DLL_C * err / E.frames_per_packet;
        double lo = E.nominal_ticks_per_frame * 0.998, hi = E.nominal_ticks_per_frame * 1.002;
        if (E.ticks_per_frame < lo) E.ticks_per_frame = lo;
        if (E.ticks_per_frame > hi) E.ticks_per_frame = hi;
        if ((E.rx_frames / RING_FRAMES) != (before / RING_FRAMES)) {
            uint64_t z = (E.rx_frames / RING_FRAMES) * RING_FRAMES;
            E.zero_sample = z;
            E.zero_host = (uint64_t)(E.pred_ticks - (double)(E.rx_frames - z) * E.ticks_per_frame);
        }
    }
    os_unfair_lock_unlock(&E.clock_lock);
}

static void LIBUSB_CALL on_in_transfer(struct libusb_transfer *t)
{
    uint64_t now = mach_absolute_time();
    if (t->status == LIBUSB_TRANSFER_COMPLETED) {
        struct libusb_iso_packet_descriptor *d = &t->iso_packet_desc[0];
        uint32_t frames;
        uint64_t pos = E.rx_frames; /* only this thread writes rx_frames */
        if (d->status == LIBUSB_TRANSFER_COMPLETED) {
            frames = d->actual_length / USB_FRAME_BYTES;
            const unsigned char *p = t->buffer;
            bool mute = pos < E.mute_frames;
            for (uint32_t i = 0; i < frames; i++, pos++) {
                float *dst = &E.in_ring[(pos & RING_MASK) * CHANNELS];
                for (int ch = 0; ch < CHANNELS; ch++, p += 3) {
                    int32_t v = p[0] | (p[1] << 8) | ((int32_t)(int8_t)p[2] << 16);
                    dst[ch] = mute ? 0.0f : (float)v * (1.0f / 8388608.0f);
                }
            }
            atomic_fetch_add(&E.in_ok, 1);
        } else {
            /* Lost packet: keep time moving with a millisecond of silence. */
            frames = (uint32_t)lround(E.frames_per_packet);
            for (uint32_t i = 0; i < frames; i++, pos++)
                memset(&E.in_ring[(pos & RING_MASK) * CHANNELS], 0, sizeof(float) * CHANNELS);
            atomic_fetch_add(&E.in_bad, 1);
        }
        if (frames)
            clock_advance(frames, now);
    } else {
        atomic_fetch_add(&E.in_bad, 1);
        if (!atomic_load(&E.stopping)) {
            LOGE("capture transfer failed (status %d); device unplugged?", t->status);
            atomic_store(&E.usb_alive, false);
        }
    }
    if (atomic_load(&E.stopping) || !atomic_load(&E.usb_alive) ||
        libusb_submit_transfer(t) != 0)
        atomic_fetch_sub(&E.active_transfers, 1);
}

static inline void put_s24(unsigned char *p, float s)
{
    if (s > 1.0f) s = 1.0f;
    if (s < -1.0f) s = -1.0f;
    int32_t v = (int32_t)lrintf(s * 8388607.0f);
    p[0] = (unsigned char)v;
    p[1] = (unsigned char)(v >> 8);
    p[2] = (unsigned char)(v >> 16);
}

/* Fill a one-packet playback transfer from the output ring. The packet size
 * follows the device clock so playback never drifts against it. */
static void fill_out_transfer(struct libusb_transfer *t)
{
    int adjust = 0;
    if (E.clock_started) {
        if (!E.tx_started) {
            E.tx_started = true;
            E.tx_pos = E.rx_frames;
        }
        int64_t err = (int64_t)E.rx_frames - (int64_t)E.tx_pos;
        int64_t limit = us_to_frames(E.cfg.rate, TX_RESYNC_US);
        if (err > limit || err < -limit) {
            E.tx_pos = E.rx_frames;
            err = 0;
            atomic_fetch_add(&E.resyncs, 1);
        }
        adjust = err > 8 ? 1 : (err < -8 ? -1 : 0);
    }
    E.tx_acc += (uint32_t)E.cfg.rate;
    int frames = (int)(E.tx_acc / 1000) + adjust;
    E.tx_acc %= 1000;
    int max_frames = E.cfg.out_maxpkt / USB_FRAME_BYTES;
    if (frames > max_frames) frames = max_frames;
    if (frames < 1) frames = 1;

    unsigned char *p = t->buffer;
    if (!E.tx_started) {
        memset(p, 0, frames * USB_FRAME_BYTES);
    } else {
        for (int f = 0; f < frames; f++, E.tx_pos++) {
            float *src = &E.out_ring[(E.tx_pos & RING_MASK) * CHANNELS];
            for (int ch = 0; ch < CHANNELS; ch++, p += 3) {
                put_s24(p, src[ch]);
                src[ch] = 0.0f; /* never replay stale audio */
            }
        }
    }
    t->iso_packet_desc[0].length = frames * USB_FRAME_BYTES;
    t->length = frames * USB_FRAME_BYTES;
}

static void LIBUSB_CALL on_out_transfer(struct libusb_transfer *t)
{
    uint64_t now = mach_absolute_time();
    bool ok = t->status == LIBUSB_TRANSFER_COMPLETED &&
              t->iso_packet_desc[0].status == LIBUSB_TRANSFER_COMPLETED;
    atomic_fetch_add(ok ? &E.out_ok : &E.out_bad, 1);

    if (t->status != LIBUSB_TRANSFER_COMPLETED && !atomic_load(&E.stopping) &&
        !E.cfg.has_in) {
        LOGE("playback transfer failed (status %d); device unplugged?", t->status);
        atomic_store(&E.usb_alive, false);
    }
    /* Playback-only mode: the frames the host has sent are the clock. */
    if (!E.cfg.has_in && t->status == LIBUSB_TRANSFER_COMPLETED)
        clock_advance((uint32_t)(t->length / USB_FRAME_BYTES), now);

    if (atomic_load(&E.stopping) || !atomic_load(&E.usb_alive) ||
        t->status != LIBUSB_TRANSFER_COMPLETED) {
        atomic_fetch_sub(&E.active_transfers, 1);
        return;
    }
    fill_out_transfer(t);
    if (libusb_submit_transfer(t) != 0)
        atomic_fetch_sub(&E.active_transfers, 1);
}

static void *usb_thread(void *arg)
{
    (void)arg;
    pthread_setname_np("TriCapture USB");
    make_thread_realtime();
    while (atomic_load(&E.active_transfers) > 0) {
        struct timeval tv = {0, 100000};
        libusb_handle_events_timeout(E.ctx, &tv);
    }
    return NULL;
}

/* Work out what the unit offers from its descriptors: every streaming
 * alternate setting has one isochronous endpoint and a FORMAT_TYPE_I
 * descriptor naming channels, sample size and the single sample rate. */
static bool parse_unit_config(libusb_device *dev, UnitConfig *c)
{
    struct libusb_config_descriptor *cfg = NULL;
    memset(c, 0, sizeof(*c));
    if (libusb_get_config_descriptor(dev, 0, &cfg) != 0)
        return false;
    bool consistent = true;
    for (int i = 0; i < cfg->bNumInterfaces; i++) {
        const struct libusb_interface *intf = &cfg->interface[i];
        for (int a = 0; a < intf->num_altsetting; a++) {
            const struct libusb_interface_descriptor *alt = &intf->altsetting[a];
            if (alt->bNumEndpoints != 1)
                continue;
            const struct libusb_endpoint_descriptor *ep = &alt->endpoint[0];
            if ((ep->bmAttributes & 3) != LIBUSB_TRANSFER_TYPE_ISOCHRONOUS)
                continue;
            int rate = 0, channels = 0, subframe = 0;
            const unsigned char *x = alt->extra;
            int len = alt->extra_length;
            for (int o = 0; o + 2 <= len && x[o] >= 2; o += x[o]) {
                if (o + 11 <= len && x[o] >= 11 && x[o + 1] == 0x24 && x[o + 2] == 0x02 &&
                    x[o + 3] == 0x01 && x[o + 7] >= 1) {
                    channels = x[o + 4];
                    subframe = x[o + 5];
                    rate = x[o + 8] | (x[o + 9] << 8) | (x[o + 10] << 16);
                    break;
                }
            }
            if (channels != CHANNELS || subframe != 3 ||
                (rate != 44100 && rate != 48000 && rate != 96000))
                continue;
            if (c->rate && c->rate != rate)
                consistent = false;
            c->rate = rate;
            bool is_in = (ep->bEndpointAddress & 0x80) != 0;
            if (is_in && !c->has_in) {
                c->has_in = true;
                c->in_if = alt->bInterfaceNumber;
                c->in_alt = alt->bAlternateSetting;
                c->in_ep = ep->bEndpointAddress;
                c->in_maxpkt = ep->wMaxPacketSize & 0x7ff;
            } else if (!is_in && !c->has_out) {
                c->has_out = true;
                c->out_if = alt->bInterfaceNumber;
                c->out_alt = alt->bAlternateSetting;
                c->out_ep = ep->bEndpointAddress;
                c->out_maxpkt = ep->wMaxPacketSize & 0x7ff;
            }
        }
    }
    libusb_free_config_descriptor(cfg);

    /* Test hook: pretend the unit is in a one-direction (96 kHz style) mode. */
    const char *force = getenv("TRICAPTURE_FORCE");
    if (force && strcmp(force, "play") == 0)
        c->has_in = false;
    if (force && strcmp(force, "rec") == 0)
        c->has_out = false;

    return consistent && c->rate && (c->has_in || c->has_out);
}

static bool ensure_context_locked(void)
{
    if (E.ctx)
        return true;
    int rc = libusb_init(&E.ctx);
    if (rc != 0) {
        LOGE("libusb_init failed: %{public}s", libusb_error_name(rc));
        E.ctx = NULL;
        return false;
    }
    return true;
}

/* Open the unit and make sure it is configured (it stays dark until then). */
static bool usb_open_locked(void)
{
    int rc;
    if (!ensure_context_locked())
        return false;
    E.handle = libusb_open_device_with_vid_pid(E.ctx, USB_VID, USB_PID);
    if (!E.handle) {
        LOGE("TRI-CAPTURE not found on USB (or could not be opened)");
        return false;
    }
    int config = 0;
    libusb_get_configuration(E.handle, &config);
    if (config != 1 && (rc = libusb_set_configuration(E.handle, 1)) != 0) {
        LOGE("set_configuration failed: %{public}s", libusb_error_name(rc));
        libusb_close(E.handle);
        E.handle = NULL;
        return false;
    }
    return true;
}

static void free_transfers(void)
{
    for (int i = 0; i < IN_TRANSFERS; i++) {
        if (E.in_xfer[i]) {
            free(E.in_xfer[i]->buffer);
            libusb_free_transfer(E.in_xfer[i]);
            E.in_xfer[i] = NULL;
        }
    }
    for (int i = 0; i < OUT_TRANSFERS; i++) {
        if (E.out_xfer[i]) {
            free(E.out_xfer[i]->buffer);
            libusb_free_transfer(E.out_xfer[i]);
            E.out_xfer[i] = NULL;
        }
    }
}

static void usb_close_locked(void)
{
    if (!E.handle)
        return;
    if (E.cfg.has_out) {
        libusb_set_interface_alt_setting(E.handle, E.cfg.out_if, 0);
        libusb_release_interface(E.handle, E.cfg.out_if);
    }
    if (E.cfg.has_in) {
        libusb_set_interface_alt_setting(E.handle, E.cfg.in_if, 0);
        libusb_release_interface(E.handle, E.cfg.in_if);
    }
    libusb_close(E.handle);
    E.handle = NULL;
}

/* Start streaming. Returns false if the unit is unavailable; the device then
 * free-runs on the host clock and delivers silence, so apps keep working. */
static bool engine_start_locked(void)
{
    UnitConfig want = published_config(NULL);
    E.nominal_ticks_per_frame = host_ticks_per_frame(want.rate);
    E.frames_per_packet = want.rate / 1000.0;
    E.mute_frames = us_to_frames(want.rate, STARTUP_MUTE_US);

    memset(E.in_ring, 0, sizeof(E.in_ring));
    memset(E.out_ring, 0, sizeof(E.out_ring));
    os_unfair_lock_lock(&E.clock_lock);
    E.clock_started = false;
    E.rx_frames = 0;
    E.ticks_per_frame = E.nominal_ticks_per_frame;
    E.zero_sample = 0;
    E.zero_host = mach_absolute_time();
    os_unfair_lock_unlock(&E.clock_lock);
    E.tx_started = false;
    E.tx_pos = 0;
    E.tx_acc = 0;
    atomic_store(&E.stopping, false);
    atomic_store(&E.usb_alive, false);
    atomic_store(&E.active_transfers, 0);
    atomic_store(&E.in_ok, 0);
    atomic_store(&E.in_bad, 0);
    atomic_store(&E.out_ok, 0);
    atomic_store(&E.out_bad, 0);
    atomic_store(&E.resyncs, 0);
    memset(&E.cfg, 0, sizeof(E.cfg));

    if (!usb_open_locked())
        return false;

    UnitConfig now_cfg;
    if (!parse_unit_config(libusb_get_device(E.handle), &now_cfg) ||
        !same_shape(&now_cfg, &want)) {
        LOGE("unit's switches (%d Hz) do not match the published device (%d Hz); "
             "waiting for the device to be republished", now_cfg.rate, want.rate);
        libusb_close(E.handle);
        E.handle = NULL;
        return false;
    }
    E.cfg = now_cfg;

    int rc = 0;
    if (E.cfg.has_out && rc == 0 &&
        (rc = libusb_claim_interface(E.handle, E.cfg.out_if)) == 0)
        rc = libusb_set_interface_alt_setting(E.handle, E.cfg.out_if, E.cfg.out_alt);
    if (E.cfg.has_in && rc == 0 &&
        (rc = libusb_claim_interface(E.handle, E.cfg.in_if)) == 0)
        rc = libusb_set_interface_alt_setting(E.handle, E.cfg.in_if, E.cfg.in_alt);
    if (rc != 0) {
        LOGE("could not open streaming interfaces: %{public}s", libusb_error_name(rc));
        usb_close_locked();
        return false;
    }

    atomic_store(&E.usb_alive, true);
    int wanted = 0;
    if (E.cfg.has_in) {
        for (int i = 0; i < IN_TRANSFERS; i++, wanted++) {
            struct libusb_transfer *t = libusb_alloc_transfer(1);
            libusb_fill_iso_transfer(t, E.handle, E.cfg.in_ep, malloc(E.cfg.in_maxpkt),
                                     E.cfg.in_maxpkt, 1, on_in_transfer, NULL, 1000);
            libusb_set_iso_packet_lengths(t, E.cfg.in_maxpkt);
            E.in_xfer[i] = t;
            if (libusb_submit_transfer(t) == 0)
                atomic_fetch_add(&E.active_transfers, 1);
        }
    }
    if (E.cfg.has_out) {
        for (int i = 0; i < OUT_TRANSFERS; i++, wanted++) {
            struct libusb_transfer *t = libusb_alloc_transfer(1);
            libusb_fill_iso_transfer(t, E.handle, E.cfg.out_ep, calloc(1, E.cfg.out_maxpkt),
                                     E.cfg.out_maxpkt, 1, on_out_transfer, NULL, 1000);
            fill_out_transfer(t); /* silence until the clock has started */
            E.out_xfer[i] = t;
            if (libusb_submit_transfer(t) == 0)
                atomic_fetch_add(&E.active_transfers, 1);
        }
    }
    if (atomic_load(&E.active_transfers) != wanted)
        LOGE("only %d of %d USB transfers could be queued",
             atomic_load(&E.active_transfers), wanted);

    if (pthread_create(&E.thread, NULL, usb_thread, NULL) != 0) {
        LOGE("could not start USB thread");
        atomic_store(&E.usb_alive, false);
        return false;
    }
    E.thread_running = true;

    /* Wait for the first packet so sample time 0 has a real anchor. */
    for (int i = 0; i < 300; i++) {
        os_unfair_lock_lock(&E.clock_lock);
        bool started = E.clock_started;
        os_unfair_lock_unlock(&E.clock_lock);
        if (started)
            break;
        usleep(1000);
    }
    LOG("streaming started at %d Hz (in=%d out=%d)", E.cfg.rate, E.cfg.has_in, E.cfg.has_out);
    return true;
}

static void engine_stop_locked(void)
{
    atomic_store(&E.stopping, true);
    if (E.thread_running) {
        pthread_join(E.thread, NULL); /* exits once in-flight transfers finish */
        E.thread_running = false;
    }
    LOG("streaming stopped: capture ok=%lu bad=%lu, playback ok=%lu bad=%lu, resyncs=%lu",
        atomic_load(&E.in_ok), atomic_load(&E.in_bad), atomic_load(&E.out_ok),
        atomic_load(&E.out_bad), atomic_load(&E.resyncs));
    free_transfers();
    usb_close_locked();
    atomic_store(&E.usb_alive, false);
}

/* Exported for the test harness. */
__attribute__((visibility("default")))
void TriCapture_DebugStats(char *buf, size_t size)
{
    os_unfair_lock_lock(&E.clock_lock);
    double rate = E.ticks_per_frame > 0
                      ? E.nominal_ticks_per_frame / E.ticks_per_frame * E.cfg.rate : 0;
    uint64_t rx = E.rx_frames;
    os_unfair_lock_unlock(&E.clock_lock);
    snprintf(buf, size,
             "usb_alive=%d capture ok=%lu bad=%lu, playback ok=%lu bad=%lu, resyncs=%lu, "
             "frames=%llu, clock=%.1f Hz",
             atomic_load(&E.usb_alive), atomic_load(&E.in_ok), atomic_load(&E.in_bad),
             atomic_load(&E.out_ok), atomic_load(&E.out_bad), atomic_load(&E.resyncs),
             (unsigned long long)rx, rate);
}

/* ------------------------------------------------------------ plug monitor
 *
 * Polls USB twice a second. When the unit arrives it is switched on and its
 * switches are read; the CoreAudio device is published while it is connected
 * and withdrawn when it is unplugged, like any other USB audio device.
 */

static void notify_device_list_changed(void)
{
    if (!gHost)
        return;
    AudioObjectPropertyAddress changed[2] = {
        {kAudioPlugInPropertyDeviceList, kAudioObjectPropertyScopeGlobal,
         kAudioObjectPropertyElementMain},
        {kAudioObjectPropertyOwnedObjects, kAudioObjectPropertyScopeGlobal,
         kAudioObjectPropertyElementMain},
    };
    gHost->PropertiesChanged(gHost, kObjectID_PlugIn, 2, changed);
}

static void monitor_poll(void)
{
    static bool have_last;
    static uint32_t last_key;
    UnitConfig found;
    bool on_bus = false, probed = false;

    pthread_mutex_lock(&E.state_lock);
    if (ensure_context_locked()) {
        libusb_device **list = NULL;
        ssize_t n = libusb_get_device_list(E.ctx, &list);
        libusb_device *dev = NULL;
        for (ssize_t i = 0; i < n; i++) {
            struct libusb_device_descriptor d;
            if (libusb_get_device_descriptor(list[i], &d) == 0 && d.idVendor == USB_VID &&
                d.idProduct == USB_PID) {
                dev = list[i];
                break;
            }
        }
        if (dev) {
            on_bus = true;
            uint32_t key = ((uint32_t)libusb_get_bus_number(dev) << 8) |
                           libusb_get_device_address(dev);
            if (!E.handle && (!have_last || key != last_key)) {
                /* Newly arrived: switch it on, then read its switches. */
                libusb_device_handle *h = NULL;
                if (libusb_open(dev, &h) == 0) {
                    int config = 0;
                    libusb_get_configuration(h, &config);
                    if (config != 1)
                        libusb_set_configuration(h, 1);
                    libusb_close(h);
                }
                if (parse_unit_config(dev, &found)) {
                    probed = true;
                    have_last = true;
                    last_key = key;
                    LOG("TRI-CAPTURE connected: %d Hz, in=%d out=%d", found.rate, found.has_in,
                        found.has_out);
                } else {
                    LOGE("TRI-CAPTURE connected but its descriptors were not understood");
                }
            }
        } else {
            have_last = false;
        }
        if (n >= 0)
            libusb_free_device_list(list, 1);
    }
    pthread_mutex_unlock(&E.state_lock);

    bool presence_changed = false, request_change = false;
    os_unfair_lock_lock(&gCfgLock);
    bool was = gPresent;
    if (probed) {
        if (!was) {
            gCfg = found; /* not published right now: free to change */
        } else if (!same_shape(&gCfg, &found)) {
            gPending = found;
            gHavePending = true;
            request_change = true;
        }
    }
    bool now_present = on_bus && (was || probed);
    if (now_present != was) {
        gPresent = now_present;
        presence_changed = true;
    }
    if (request_change && !gHost) { /* test harness: no HAL to ask */
        gCfg = gPending;
        gHavePending = false;
        request_change = false;
    }
    os_unfair_lock_unlock(&gCfgLock);

    if (presence_changed) {
        if (!now_present)
            LOG("TRI-CAPTURE disconnected");
        notify_device_list_changed();
    }
    if (request_change)
        gHost->RequestDeviceConfigurationChange(gHost, kObjectID_Device, 0, NULL);
}

static void *monitor_thread(void *arg)
{
    (void)arg;
    pthread_setname_np("TriCapture monitor");
    for (;;) {
        monitor_poll();
        usleep(500000);
    }
    return NULL;
}

/* -------------------------------------------------------- plug-in interface */

static atomic_uint gRefCount = 1;
static bool gInputActive = true, gOutputActive = true;

static AudioStreamBasicDescription stream_format(int rate)
{
    AudioStreamBasicDescription f = {
        .mSampleRate = rate,
        .mFormatID = kAudioFormatLinearPCM,
        .mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagsNativeEndian |
                        kAudioFormatFlagIsPacked,
        .mBytesPerPacket = sizeof(float) * CHANNELS,
        .mFramesPerPacket = 1,
        .mBytesPerFrame = sizeof(float) * CHANNELS,
        .mChannelsPerFrame = CHANNELS,
        .mBitsPerChannel = 32,
    };
    return f;
}

static HRESULT TC_QueryInterface(void *drv, REFIID iid, LPVOID *out);
static ULONG TC_AddRef(void *drv);
static ULONG TC_Release(void *drv);
static OSStatus TC_Initialize(AudioServerPlugInDriverRef drv, AudioServerPlugInHostRef host);
static OSStatus TC_CreateDevice(AudioServerPlugInDriverRef, CFDictionaryRef,
                                const AudioServerPlugInClientInfo *, AudioObjectID *);
static OSStatus TC_DestroyDevice(AudioServerPlugInDriverRef, AudioObjectID);
static OSStatus TC_AddDeviceClient(AudioServerPlugInDriverRef, AudioObjectID,
                                   const AudioServerPlugInClientInfo *);
static OSStatus TC_RemoveDeviceClient(AudioServerPlugInDriverRef, AudioObjectID,
                                      const AudioServerPlugInClientInfo *);
static OSStatus TC_PerformConfigChange(AudioServerPlugInDriverRef, AudioObjectID, UInt64, void *);
static OSStatus TC_AbortConfigChange(AudioServerPlugInDriverRef, AudioObjectID, UInt64, void *);
static Boolean TC_HasProperty(AudioServerPlugInDriverRef, AudioObjectID, pid_t,
                              const AudioObjectPropertyAddress *);
static OSStatus TC_IsPropertySettable(AudioServerPlugInDriverRef, AudioObjectID, pid_t,
                                      const AudioObjectPropertyAddress *, Boolean *);
static OSStatus TC_GetPropertyDataSize(AudioServerPlugInDriverRef, AudioObjectID, pid_t,
                                       const AudioObjectPropertyAddress *, UInt32, const void *,
                                       UInt32 *);
static OSStatus TC_GetPropertyData(AudioServerPlugInDriverRef, AudioObjectID, pid_t,
                                   const AudioObjectPropertyAddress *, UInt32, const void *,
                                   UInt32, UInt32 *, void *);
static OSStatus TC_SetPropertyData(AudioServerPlugInDriverRef, AudioObjectID, pid_t,
                                   const AudioObjectPropertyAddress *, UInt32, const void *,
                                   UInt32, const void *);
static OSStatus TC_StartIO(AudioServerPlugInDriverRef, AudioObjectID, UInt32);
static OSStatus TC_StopIO(AudioServerPlugInDriverRef, AudioObjectID, UInt32);
static OSStatus TC_GetZeroTimeStamp(AudioServerPlugInDriverRef, AudioObjectID, UInt32,
                                    Float64 *, UInt64 *, UInt64 *);
static OSStatus TC_WillDoIOOperation(AudioServerPlugInDriverRef, AudioObjectID, UInt32, UInt32,
                                     Boolean *, Boolean *);
static OSStatus TC_BeginIOOperation(AudioServerPlugInDriverRef, AudioObjectID, UInt32, UInt32,
                                    UInt32, const AudioServerPlugInIOCycleInfo *);
static OSStatus TC_DoIOOperation(AudioServerPlugInDriverRef, AudioObjectID, AudioObjectID, UInt32,
                                 UInt32, UInt32, const AudioServerPlugInIOCycleInfo *, void *,
                                 void *);
static OSStatus TC_EndIOOperation(AudioServerPlugInDriverRef, AudioObjectID, UInt32, UInt32,
                                  UInt32, const AudioServerPlugInIOCycleInfo *);

static AudioServerPlugInDriverInterface gInterface = {
    NULL,
    TC_QueryInterface,
    TC_AddRef,
    TC_Release,
    TC_Initialize,
    TC_CreateDevice,
    TC_DestroyDevice,
    TC_AddDeviceClient,
    TC_RemoveDeviceClient,
    TC_PerformConfigChange,
    TC_AbortConfigChange,
    TC_HasProperty,
    TC_IsPropertySettable,
    TC_GetPropertyDataSize,
    TC_GetPropertyData,
    TC_SetPropertyData,
    TC_StartIO,
    TC_StopIO,
    TC_GetZeroTimeStamp,
    TC_WillDoIOOperation,
    TC_BeginIOOperation,
    TC_DoIOOperation,
    TC_EndIOOperation,
};
static AudioServerPlugInDriverInterface *gInterfacePtr = &gInterface;
static AudioServerPlugInDriverRef gDriverRef = &gInterfacePtr;

/* CFPlugIn factory, named in Info.plist. */
__attribute__((visibility("default")))
void *TriCapture_Create(CFAllocatorRef allocator, CFUUIDRef requestedTypeUUID)
{
    (void)allocator;
    if (!gLog)
        gLog = os_log_create("community.tricapture.driver", "driver");
    if (CFEqual(requestedTypeUUID, kAudioServerPlugInTypeUUID))
        return gDriverRef;
    return NULL;
}

static HRESULT TC_QueryInterface(void *drv, REFIID iid, LPVOID *out)
{
    if (drv != gDriverRef || !out)
        return kAudioHardwareBadObjectError;
    CFUUIDRef requested = CFUUIDCreateFromUUIDBytes(NULL, iid);
    HRESULT result = E_NOINTERFACE;
    if (CFEqual(requested, IUnknownUUID) ||
        CFEqual(requested, kAudioServerPlugInDriverInterfaceUUID)) {
        atomic_fetch_add(&gRefCount, 1);
        *out = gDriverRef;
        result = S_OK;
    }
    CFRelease(requested);
    return result;
}

static ULONG TC_AddRef(void *drv)
{
    (void)drv;
    return atomic_fetch_add(&gRefCount, 1) + 1;
}

static ULONG TC_Release(void *drv)
{
    (void)drv;
    UInt32 current = atomic_load(&gRefCount);
    if (current > 0)
        current = atomic_fetch_sub(&gRefCount, 1) - 1;
    return current;
}

static OSStatus TC_Initialize(AudioServerPlugInDriverRef drv, AudioServerPlugInHostRef host)
{
    if (drv != gDriverRef)
        return kAudioHardwareBadObjectError;
    gHost = host;
    LOG("TriCapture driver initialised");
    pthread_t t;
    if (pthread_create(&t, NULL, monitor_thread, NULL) == 0)
        pthread_detach(t);
    return 0;
}

static OSStatus TC_CreateDevice(AudioServerPlugInDriverRef d, CFDictionaryRef desc,
                                const AudioServerPlugInClientInfo *c, AudioObjectID *out)
{
    (void)d; (void)desc; (void)c; (void)out;
    return kAudioHardwareUnsupportedOperationError;
}

static OSStatus TC_DestroyDevice(AudioServerPlugInDriverRef d, AudioObjectID id)
{
    (void)d; (void)id;
    return kAudioHardwareUnsupportedOperationError;
}

static OSStatus TC_AddDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID id,
                                   const AudioServerPlugInClientInfo *c)
{
    (void)d; (void)id; (void)c;
    return 0;
}

static OSStatus TC_RemoveDeviceClient(AudioServerPlugInDriverRef d, AudioObjectID id,
                                      const AudioServerPlugInClientInfo *c)
{
    (void)d; (void)id; (void)c;
    return 0;
}

/* The HAL has stopped IO; adopt the configuration read from the unit. */
static OSStatus TC_PerformConfigChange(AudioServerPlugInDriverRef d, AudioObjectID id,
                                       UInt64 action, void *info)
{
    (void)d; (void)id; (void)action; (void)info;
    os_unfair_lock_lock(&gCfgLock);
    if (gHavePending) {
        gCfg = gPending;
        gHavePending = false;
    }
    os_unfair_lock_unlock(&gCfgLock);
    return 0;
}

static OSStatus TC_AbortConfigChange(AudioServerPlugInDriverRef d, AudioObjectID id,
                                     UInt64 action, void *info)
{
    (void)d; (void)id; (void)action; (void)info;
    return 0;
}

/* ---------------------------------------------------------------- properties
 *
 * One function answers size queries (out == NULL) and data queries alike.
 */

#define RETURN_VALUE(type, value)                                  \
    do {                                                           \
        *outSize = sizeof(type);                                   \
        if (out) {                                                 \
            if (inSize < sizeof(type))                             \
                return kAudioHardwareBadPropertySizeError;         \
            *(type *)out = (value);                                \
        }                                                          \
        return 0;                                                  \
    } while (0)

#define RETURN_ARRAY(type, items, count)                           \
    do {                                                           \
        UInt32 n_ = (count);                                       \
        if (out) {                                                 \
            if (n_ > inSize / sizeof(type))                        \
                n_ = inSize / sizeof(type);                        \
            memcpy(out, (items), n_ * sizeof(type));               \
        }                                                          \
        *outSize = n_ * sizeof(type);                              \
        return 0;                                                  \
    } while (0)

static OSStatus plugin_property(const AudioObjectPropertyAddress *a, UInt32 inQualSize,
                                const void *inQual, UInt32 inSize, UInt32 *outSize, void *out)
{
    static const AudioObjectID devices[] = {kObjectID_Device};
    bool present = false;
    published_config(&present);
    switch (a->mSelector) {
    case kAudioObjectPropertyBaseClass:
        RETURN_VALUE(AudioClassID, kAudioObjectClassID);
    case kAudioObjectPropertyClass:
        RETURN_VALUE(AudioClassID, kAudioPlugInClassID);
    case kAudioObjectPropertyOwner:
        RETURN_VALUE(AudioObjectID, kAudioObjectUnknown);
    case kAudioObjectPropertyManufacturer:
        RETURN_VALUE(CFStringRef, CFSTR(kManufacturer));
    case kAudioObjectPropertyOwnedObjects:
    case kAudioPlugInPropertyDeviceList:
        RETURN_ARRAY(AudioObjectID, devices, present ? 1 : 0);
    case kAudioPlugInPropertyBoxList:
        RETURN_ARRAY(AudioObjectID, devices, 0);
    case kAudioPlugInPropertyTranslateUIDToDevice: {
        AudioObjectID id = kAudioObjectUnknown;
        if (present && out && inQual && inQualSize == sizeof(CFStringRef) &&
            CFStringCompare(*(const CFStringRef *)inQual, CFSTR(kDeviceUID), 0) ==
                kCFCompareEqualTo)
            id = kObjectID_Device;
        RETURN_VALUE(AudioObjectID, id);
    }
    case kAudioPlugInPropertyTranslateUIDToBox:
        RETURN_VALUE(AudioObjectID, kAudioObjectUnknown);
    case kAudioPlugInPropertyResourceBundle:
        RETURN_VALUE(CFStringRef, CFSTR(""));
    }
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus device_property(const AudioObjectPropertyAddress *a, UInt32 inSize,
                                UInt32 *outSize, void *out)
{
    bool in = a->mScope == kAudioObjectPropertyScopeInput;
    bool outp = a->mScope == kAudioObjectPropertyScopeOutput;
    bool present = false;
    UnitConfig cfg = published_config(&present);
    switch (a->mSelector) {
    case kAudioObjectPropertyBaseClass:
        RETURN_VALUE(AudioClassID, kAudioObjectClassID);
    case kAudioObjectPropertyClass:
        RETURN_VALUE(AudioClassID, kAudioDeviceClassID);
    case kAudioObjectPropertyOwner:
        RETURN_VALUE(AudioObjectID, kObjectID_PlugIn);
    case kAudioObjectPropertyName:
        RETURN_VALUE(CFStringRef, CFSTR(kDeviceName));
    case kAudioObjectPropertyManufacturer:
        RETURN_VALUE(CFStringRef, CFSTR(kManufacturer));
    case kAudioDevicePropertyDeviceUID:
        RETURN_VALUE(CFStringRef, CFSTR(kDeviceUID));
    case kAudioDevicePropertyModelUID:
        RETURN_VALUE(CFStringRef, CFSTR(kModelUID));
    case kAudioDevicePropertyTransportType:
        RETURN_VALUE(UInt32, kAudioDeviceTransportTypeUSB);
    case kAudioDevicePropertyRelatedDevices: {
        AudioObjectID self = kObjectID_Device;
        RETURN_ARRAY(AudioObjectID, &self, 1);
    }
    case kAudioDevicePropertyClockDomain:
        RETURN_VALUE(UInt32, 0);
    case kAudioDevicePropertyDeviceIsAlive:
        RETURN_VALUE(UInt32, present ? 1 : 0);
    case kAudioDevicePropertyDeviceIsRunning: {
        pthread_mutex_lock(&E.state_lock);
        UInt32 running = E.io_clients > 0;
        pthread_mutex_unlock(&E.state_lock);
        RETURN_VALUE(UInt32, running);
    }
    case kAudioDevicePropertyDeviceCanBeDefaultDevice:
    case kAudioDevicePropertyDeviceCanBeDefaultSystemDevice:
        RETURN_VALUE(UInt32, 1);
    case kAudioDevicePropertyLatency:
        RETURN_VALUE(UInt32, us_to_frames(cfg.rate, in ? INPUT_LATENCY_US : OUTPUT_LATENCY_US));
    case kAudioDevicePropertySafetyOffset:
        RETURN_VALUE(UInt32, us_to_frames(cfg.rate, in ? INPUT_SAFETY_US : OUTPUT_SAFETY_US));
    case kAudioObjectPropertyOwnedObjects:
    case kAudioDevicePropertyStreams: {
        AudioObjectID ids[2];
        UInt32 n = 0;
        if (!outp && cfg.has_in)
            ids[n++] = kObjectID_Stream_Input;
        if (!in && cfg.has_out)
            ids[n++] = kObjectID_Stream_Output;
        RETURN_ARRAY(AudioObjectID, ids, n);
    }
    case kAudioObjectPropertyControlList: {
        AudioObjectID none = 0;
        RETURN_ARRAY(AudioObjectID, &none, 0);
    }
    case kAudioDevicePropertyNominalSampleRate:
        RETURN_VALUE(Float64, (Float64)cfg.rate);
    case kAudioDevicePropertyAvailableNominalSampleRates: {
        /* Only the rate chosen with the unit's own switch. */
        AudioValueRange r = {cfg.rate, cfg.rate};
        RETURN_ARRAY(AudioValueRange, &r, 1);
    }
    case kAudioDevicePropertyIsHidden:
        RETURN_VALUE(UInt32, 0);
    case kAudioDevicePropertyZeroTimeStampPeriod:
        RETURN_VALUE(UInt32, RING_FRAMES);
    case kAudioDevicePropertyPreferredChannelsForStereo: {
        UInt32 lr[2] = {1, 2};
        *outSize = sizeof(lr);
        if (out) {
            if (inSize < sizeof(lr))
                return kAudioHardwareBadPropertySizeError;
            memcpy(out, lr, sizeof(lr));
        }
        return 0;
    }
    case kAudioDevicePropertyPreferredChannelLayout: {
        UInt32 size = offsetof(AudioChannelLayout, mChannelDescriptions) +
                      CHANNELS * sizeof(AudioChannelDescription);
        *outSize = size;
        if (out) {
            if (inSize < size)
                return kAudioHardwareBadPropertySizeError;
            AudioChannelLayout *l = out;
            memset(l, 0, size);
            l->mChannelLayoutTag = kAudioChannelLayoutTag_UseChannelDescriptions;
            l->mNumberChannelDescriptions = CHANNELS;
            l->mChannelDescriptions[0].mChannelLabel = kAudioChannelLabel_Left;
            l->mChannelDescriptions[1].mChannelLabel = kAudioChannelLabel_Right;
        }
        return 0;
    }
    }
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus stream_property(AudioObjectID id, const AudioObjectPropertyAddress *a,
                                UInt32 inSize, UInt32 *outSize, void *out)
{
    bool input = id == kObjectID_Stream_Input;
    UnitConfig cfg = published_config(NULL);
    switch (a->mSelector) {
    case kAudioObjectPropertyBaseClass:
        RETURN_VALUE(AudioClassID, kAudioObjectClassID);
    case kAudioObjectPropertyClass:
        RETURN_VALUE(AudioClassID, kAudioStreamClassID);
    case kAudioObjectPropertyOwner:
        RETURN_VALUE(AudioObjectID, kObjectID_Device);
    case kAudioObjectPropertyOwnedObjects: {
        AudioObjectID none = 0;
        RETURN_ARRAY(AudioObjectID, &none, 0);
    }
    case kAudioStreamPropertyIsActive:
        RETURN_VALUE(UInt32, input ? gInputActive : gOutputActive);
    case kAudioStreamPropertyDirection:
        RETURN_VALUE(UInt32, input ? 1 : 0);
    case kAudioStreamPropertyTerminalType:
        RETURN_VALUE(UInt32, kAudioStreamTerminalTypeLine);
    case kAudioStreamPropertyStartingChannel:
        RETURN_VALUE(UInt32, 1);
    case kAudioStreamPropertyLatency:
        RETURN_VALUE(UInt32, 0);
    case kAudioStreamPropertyVirtualFormat:
    case kAudioStreamPropertyPhysicalFormat:
        RETURN_VALUE(AudioStreamBasicDescription, stream_format(cfg.rate));
    case kAudioStreamPropertyAvailableVirtualFormats:
    case kAudioStreamPropertyAvailablePhysicalFormats: {
        AudioStreamRangedDescription r = {
            .mFormat = stream_format(cfg.rate),
            .mSampleRateRange = {cfg.rate, cfg.rate},
        };
        RETURN_ARRAY(AudioStreamRangedDescription, &r, 1);
    }
    }
    return kAudioHardwareUnknownPropertyError;
}

static OSStatus get_property(AudioObjectID id, const AudioObjectPropertyAddress *a,
                             UInt32 inQualSize, const void *inQual, UInt32 inSize,
                             UInt32 *outSize, void *out)
{
    switch (id) {
    case kObjectID_PlugIn:
        return plugin_property(a, inQualSize, inQual, inSize, outSize, out);
    case kObjectID_Device:
        return device_property(a, inSize, outSize, out);
    case kObjectID_Stream_Input:
    case kObjectID_Stream_Output:
        return stream_property(id, a, inSize, outSize, out);
    }
    return kAudioHardwareBadObjectError;
}

static Boolean TC_HasProperty(AudioServerPlugInDriverRef d, AudioObjectID id, pid_t pid,
                              const AudioObjectPropertyAddress *a)
{
    (void)d; (void)pid;
    UInt32 size = 0;
    return get_property(id, a, 0, NULL, 0, &size, NULL) == 0;
}

static bool is_settable(AudioObjectID id, AudioObjectPropertySelector s)
{
    if (id == kObjectID_Device)
        return s == kAudioDevicePropertyNominalSampleRate;
    if (id == kObjectID_Stream_Input || id == kObjectID_Stream_Output)
        return s == kAudioStreamPropertyIsActive || s == kAudioStreamPropertyVirtualFormat ||
               s == kAudioStreamPropertyPhysicalFormat;
    return false;
}

static OSStatus TC_IsPropertySettable(AudioServerPlugInDriverRef d, AudioObjectID id, pid_t pid,
                                      const AudioObjectPropertyAddress *a, Boolean *outSettable)
{
    (void)d; (void)pid;
    UInt32 size = 0;
    OSStatus err = get_property(id, a, 0, NULL, 0, &size, NULL);
    if (err)
        return err;
    *outSettable = is_settable(id, a->mSelector);
    return 0;
}

static OSStatus TC_GetPropertyDataSize(AudioServerPlugInDriverRef d, AudioObjectID id, pid_t pid,
                                       const AudioObjectPropertyAddress *a, UInt32 inQualSize,
                                       const void *inQual, UInt32 *outSize)
{
    (void)d; (void)pid;
    return get_property(id, a, inQualSize, inQual, 0, outSize, NULL);
}

static OSStatus TC_GetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID id, pid_t pid,
                                   const AudioObjectPropertyAddress *a, UInt32 inQualSize,
                                   const void *inQual, UInt32 inSize, UInt32 *outSize, void *out)
{
    (void)d; (void)pid;
    if (!out || !outSize)
        return kAudioHardwareIllegalOperationError;
    return get_property(id, a, inQualSize, inQual, inSize, outSize, out);
}

static OSStatus TC_SetPropertyData(AudioServerPlugInDriverRef d, AudioObjectID id, pid_t pid,
                                   const AudioObjectPropertyAddress *a, UInt32 inQualSize,
                                   const void *inQual, UInt32 inSize, const void *in)
{
    (void)d; (void)pid; (void)inQualSize; (void)inQual;
    if (!is_settable(id, a->mSelector))
        return kAudioHardwareUnsupportedOperationError;
    UnitConfig cfg = published_config(NULL);
    switch (a->mSelector) {
    case kAudioDevicePropertyNominalSampleRate:
        /* The rate is chosen with the switch on the unit, not from software. */
        if (inSize != sizeof(Float64))
            return kAudioHardwareBadPropertySizeError;
        return *(const Float64 *)in == cfg.rate ? 0 : kAudioDeviceUnsupportedFormatError;
    case kAudioStreamPropertyIsActive:
        if (inSize != sizeof(UInt32))
            return kAudioHardwareBadPropertySizeError;
        if (id == kObjectID_Stream_Input)
            gInputActive = *(const UInt32 *)in != 0;
        else
            gOutputActive = *(const UInt32 *)in != 0;
        return 0;
    case kAudioStreamPropertyVirtualFormat:
    case kAudioStreamPropertyPhysicalFormat: {
        if (inSize != sizeof(AudioStreamBasicDescription))
            return kAudioHardwareBadPropertySizeError;
        const AudioStreamBasicDescription *f = in;
        AudioStreamBasicDescription ours = stream_format(cfg.rate);
        if (f->mFormatID != ours.mFormatID || f->mSampleRate != ours.mSampleRate ||
            f->mChannelsPerFrame != ours.mChannelsPerFrame ||
            f->mBitsPerChannel != ours.mBitsPerChannel)
            return kAudioDeviceUnsupportedFormatError;
        return 0;
    }
    }
    return kAudioHardwareUnknownPropertyError;
}

/* ----------------------------------------------------------------------- IO */

static OSStatus TC_StartIO(AudioServerPlugInDriverRef d, AudioObjectID id, UInt32 client)
{
    (void)d; (void)client;
    if (id != kObjectID_Device)
        return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&E.state_lock);
    if (E.io_clients == 0 && !engine_start_locked())
        LOGE("running without the unit: silent, free-running clock");
    E.io_clients++;
    pthread_mutex_unlock(&E.state_lock);
    return 0;
}

static OSStatus TC_StopIO(AudioServerPlugInDriverRef d, AudioObjectID id, UInt32 client)
{
    (void)d; (void)client;
    if (id != kObjectID_Device)
        return kAudioHardwareBadObjectError;
    pthread_mutex_lock(&E.state_lock);
    if (E.io_clients > 0 && --E.io_clients == 0)
        engine_stop_locked();
    pthread_mutex_unlock(&E.state_lock);
    return 0;
}

static OSStatus TC_GetZeroTimeStamp(AudioServerPlugInDriverRef d, AudioObjectID id, UInt32 client,
                                    Float64 *outSampleTime, UInt64 *outHostTime, UInt64 *outSeed)
{
    (void)d; (void)client;
    if (id != kObjectID_Device)
        return kAudioHardwareBadObjectError;
    os_unfair_lock_lock(&E.clock_lock);
    if (!atomic_load(&E.usb_alive)) {
        /* No unit: advance on the host clock so clients keep running. */
        uint64_t now = mach_absolute_time();
        uint64_t period = (uint64_t)(E.nominal_ticks_per_frame * RING_FRAMES);
        while (period && now >= E.zero_host + period) {
            E.zero_host += period;
            E.zero_sample += RING_FRAMES;
        }
    }
    *outSampleTime = (Float64)E.zero_sample;
    *outHostTime = E.zero_host;
    *outSeed = 1;
    os_unfair_lock_unlock(&E.clock_lock);
    return 0;
}

static OSStatus TC_WillDoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID id, UInt32 client,
                                     UInt32 op, Boolean *outWillDo, Boolean *outInPlace)
{
    (void)d; (void)id; (void)client;
    *outWillDo = op == kAudioServerPlugInIOOperationReadInput ||
                 op == kAudioServerPlugInIOOperationWriteMix;
    *outInPlace = true;
    return 0;
}

static OSStatus TC_BeginIOOperation(AudioServerPlugInDriverRef d, AudioObjectID id, UInt32 client,
                                    UInt32 op, UInt32 frames,
                                    const AudioServerPlugInIOCycleInfo *info)
{
    (void)d; (void)id; (void)client; (void)op; (void)frames; (void)info;
    return 0;
}

static OSStatus TC_DoIOOperation(AudioServerPlugInDriverRef d, AudioObjectID id,
                                 AudioObjectID stream, UInt32 client, UInt32 op, UInt32 frames,
                                 const AudioServerPlugInIOCycleInfo *info, void *mainBuffer,
                                 void *secondaryBuffer)
{
    (void)d; (void)client; (void)secondaryBuffer;
    if (id != kObjectID_Device)
        return kAudioHardwareBadObjectError;
    if (frames > RING_FRAMES)
        frames = RING_FRAMES;
    float *buf = mainBuffer;
    if (op == kAudioServerPlugInIOOperationReadInput && stream == kObjectID_Stream_Input) {
        uint64_t pos = (uint64_t)info->mInputTime.mSampleTime;
        for (UInt32 i = 0; i < frames; i++, pos++)
            memcpy(&buf[i * CHANNELS], &E.in_ring[(pos & RING_MASK) * CHANNELS],
                   sizeof(float) * CHANNELS);
    } else if (op == kAudioServerPlugInIOOperationWriteMix && stream == kObjectID_Stream_Output) {
        uint64_t pos = (uint64_t)info->mOutputTime.mSampleTime;
        for (UInt32 i = 0; i < frames; i++, pos++)
            memcpy(&E.out_ring[(pos & RING_MASK) * CHANNELS], &buf[i * CHANNELS],
                   sizeof(float) * CHANNELS);
    }
    return 0;
}

static OSStatus TC_EndIOOperation(AudioServerPlugInDriverRef d, AudioObjectID id, UInt32 client,
                                  UInt32 op, UInt32 frames,
                                  const AudioServerPlugInIOCycleInfo *info)
{
    (void)d; (void)id; (void)client; (void)op; (void)frames; (void)info;
    return 0;
}
