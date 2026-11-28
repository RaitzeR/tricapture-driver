/*
 * tricapture_tone - play a quiet test tone on a Roland TRI-CAPTURE (UA-33)
 * from user space, using libusb isochronous transfers.
 *
 * The device exposes USB Audio 1.0 style streaming under a vendor-specific
 * class. Playback is interface 0, alt setting 1, endpoint 0x01 (isochronous,
 * adaptive): stereo, 24-bit packed little-endian, 48 kHz. An adaptive sink
 * follows the host's packet rate, so we send exactly 48 frames per 1 ms.
 *
 * Build:
 *   cc -O2 -o tricapture_tone tricapture_tone.c \
 *      -I/opt/homebrew/include/libusb-1.0 -L/opt/homebrew/lib -lusb-1.0
 *
 * Usage: ./tricapture_tone [seconds=3] [frequency_hz=440] [level_dbfs=-30]
 */
#include <libusb.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define VID 0x0582
#define PID 0x0132
#define PLAY_INTERFACE 0
#define PLAY_ALT 1
#define PLAY_EP 0x01

#define SAMPLE_RATE 48000
#define CHANNELS 2
#define BYTES_PER_SAMPLE 3
#define FRAMES_PER_PACKET (SAMPLE_RATE / 1000) /* one packet per 1 ms */
#define PACKET_BYTES (FRAMES_PER_PACKET * CHANNELS * BYTES_PER_SAMPLE)

#define NUM_TRANSFERS 8
#define PACKETS_PER_TRANSFER 8
#define FADE_FRAMES (SAMPLE_RATE / 20) /* 50 ms fade in and out */

static double g_freq = 440.0;
static double g_amplitude;
static long g_total_frames;
static long g_frames_written;
static long g_packets_ok, g_packets_bad, g_transfer_errors;
static int g_active_transfers;
static int g_last_bad_status = 0;

static void fill(unsigned char *buf, int frames)
{
    for (int i = 0; i < frames; i++) {
        long n = g_frames_written++;
        double gain = 0.0;
        if (n < g_total_frames) {
            gain = g_amplitude;
            if (n < FADE_FRAMES)
                gain *= (double)n / FADE_FRAMES;
            if (g_total_frames - n < FADE_FRAMES)
                gain *= (double)(g_total_frames - n) / FADE_FRAMES;
        }
        double s = gain * sin(2.0 * M_PI * g_freq * (double)n / SAMPLE_RATE);
        int32_t v = (int32_t)lrint(s * 8388607.0);
        for (int ch = 0; ch < CHANNELS; ch++) {
            *buf++ = (unsigned char)(v & 0xff);
            *buf++ = (unsigned char)((v >> 8) & 0xff);
            *buf++ = (unsigned char)((v >> 16) & 0xff);
        }
    }
}

static void LIBUSB_CALL on_transfer(struct libusb_transfer *t)
{
    if (t->status != LIBUSB_TRANSFER_COMPLETED) {
        g_transfer_errors++;
        g_last_bad_status = t->status;
    }
    for (int i = 0; i < t->num_iso_packets; i++) {
        if (t->iso_packet_desc[i].status == LIBUSB_TRANSFER_COMPLETED) {
            g_packets_ok++;
        } else {
            g_packets_bad++;
            g_last_bad_status = t->iso_packet_desc[i].status;
        }
    }

    if (g_frames_written >= g_total_frames || t->status != LIBUSB_TRANSFER_COMPLETED) {
        g_active_transfers--;
        return;
    }
    fill(t->buffer, FRAMES_PER_PACKET * PACKETS_PER_TRANSFER);
    if (libusb_submit_transfer(t) != 0) {
        g_transfer_errors++;
        g_active_transfers--;
    }
}

int main(int argc, char **argv)
{
    double seconds = argc > 1 ? atof(argv[1]) : 3.0;
    if (argc > 2)
        g_freq = atof(argv[2]);
    double dbfs = argc > 3 ? atof(argv[3]) : -30.0;
    if (dbfs > -6.0)
        dbfs = -6.0; /* keep test tones from being loud by accident */
    g_amplitude = pow(10.0, dbfs / 20.0);
    g_total_frames = (long)(seconds * SAMPLE_RATE);

    libusb_context *ctx = NULL;
    int rc = libusb_init(&ctx);
    if (rc) {
        fprintf(stderr, "libusb_init: %s\n", libusb_error_name(rc));
        return 1;
    }
    libusb_device_handle *h = libusb_open_device_with_vid_pid(ctx, VID, PID);
    if (!h) {
        fprintf(stderr, "TRI-CAPTURE not found (or could not be opened)\n");
        return 1;
    }

    int config = 0;
    libusb_get_configuration(h, &config);
    if (config != 1) {
        rc = libusb_set_configuration(h, 1);
        if (rc) {
            fprintf(stderr, "set_configuration: %s\n", libusb_error_name(rc));
            return 1;
        }
        printf("Device was unconfigured; switched it on (configuration 1).\n");
    }
    rc = libusb_claim_interface(h, PLAY_INTERFACE);
    if (rc) {
        fprintf(stderr, "claim_interface: %s\n", libusb_error_name(rc));
        return 1;
    }
    rc = libusb_set_interface_alt_setting(h, PLAY_INTERFACE, PLAY_ALT);
    if (rc) {
        fprintf(stderr, "set_alt_setting: %s\n", libusb_error_name(rc));
        return 1;
    }

    printf("Playing %.0f Hz at %.0f dBFS for %.1f s (%d bytes per 1 ms packet)\n",
           g_freq, dbfs, seconds, PACKET_BYTES);

    struct libusb_transfer *transfers[NUM_TRANSFERS];
    int buf_len = PACKET_BYTES * PACKETS_PER_TRANSFER;
    for (int i = 0; i < NUM_TRANSFERS; i++) {
        struct libusb_transfer *t = libusb_alloc_transfer(PACKETS_PER_TRANSFER);
        unsigned char *buf = malloc(buf_len);
        fill(buf, FRAMES_PER_PACKET * PACKETS_PER_TRANSFER);
        libusb_fill_iso_transfer(t, h, PLAY_EP, buf, buf_len, PACKETS_PER_TRANSFER,
                                 on_transfer, NULL, 1000);
        libusb_set_iso_packet_lengths(t, PACKET_BYTES);
        transfers[i] = t;
        rc = libusb_submit_transfer(t);
        if (rc) {
            fprintf(stderr, "submit_transfer %d: %s\n", i, libusb_error_name(rc));
            break;
        }
        g_active_transfers++;
    }

    while (g_active_transfers > 0) {
        rc = libusb_handle_events(ctx);
        if (rc && rc != LIBUSB_ERROR_INTERRUPTED) {
            fprintf(stderr, "handle_events: %s\n", libusb_error_name(rc));
            break;
        }
    }

    printf("Packets delivered: %ld ok, %ld failed; transfer errors: %ld\n",
           g_packets_ok, g_packets_bad, g_transfer_errors);
    if (g_packets_bad || g_transfer_errors)
        printf("Last failure (libusb_transfer_status): %d\n", g_last_bad_status);

    for (int i = 0; i < NUM_TRANSFERS; i++) {
        free(transfers[i]->buffer);
        libusb_free_transfer(transfers[i]);
    }
    libusb_set_interface_alt_setting(h, PLAY_INTERFACE, 0);
    libusb_release_interface(h, PLAY_INTERFACE);
    libusb_close(h);
    libusb_exit(ctx);
    return (g_packets_bad || g_transfer_errors) ? 2 : 0;
}
