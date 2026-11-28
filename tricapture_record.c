/*
 * tricapture_record - capture audio from a Roland TRI-CAPTURE (UA-33)
 * from user space, using libusb isochronous transfers.
 *
 * Recording is interface 1, alt setting 1, endpoint 0x82 (isochronous,
 * asynchronous): stereo, 24-bit packed little-endian, 48 kHz. The device
 * runs on its own clock, so packets carry a varying number of frames
 * (around 48 per 1 ms); we take whatever arrives.
 *
 * Build:
 *   cc -O2 -Wall -o tricapture_record tricapture_record.c \
 *      -I/opt/homebrew/include/libusb-1.0 -L/opt/homebrew/lib -lusb-1.0
 *
 * Usage: ./tricapture_record [seconds=5] [output.wav=capture.wav]
 */
#include <libusb.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#define VID 0x0582
#define PID 0x0132
#define REC_INTERFACE 1
#define REC_ALT 1
#define REC_EP 0x82

#define SAMPLE_RATE 48000
#define CHANNELS 2
#define BYTES_PER_SAMPLE 3
#define FRAME_BYTES (CHANNELS * BYTES_PER_SAMPLE)
#define MAX_PACKET 320

#define NUM_TRANSFERS 8
#define PACKETS_PER_TRANSFER 8

static FILE *g_wav;
static long g_target_frames;
static long g_frames;
static long g_packets_ok, g_packets_bad, g_packets_empty, g_transfer_errors;
static int g_last_bad_status;
static int g_min_frames = 1 << 30, g_max_frames;
static int g_active_transfers;
static int32_t g_peak[CHANNELS];
static double g_sumsq[CHANNELS];

static void consume(const unsigned char *p, int bytes)
{
    int frames = bytes / FRAME_BYTES;
    if (frames < g_min_frames) g_min_frames = frames;
    if (frames > g_max_frames) g_max_frames = frames;
    if (g_frames + frames > g_target_frames)
        frames = (int)(g_target_frames - g_frames);
    if (frames <= 0)
        return;
    fwrite(p, FRAME_BYTES, frames, g_wav);
    for (int i = 0; i < frames; i++) {
        for (int ch = 0; ch < CHANNELS; ch++, p += 3) {
            int32_t v = p[0] | (p[1] << 8) | ((int32_t)(int8_t)p[2] << 16);
            int32_t a = v < 0 ? -v : v;
            if (a > g_peak[ch]) g_peak[ch] = a;
            g_sumsq[ch] += (double)v * v;
        }
    }
    g_frames += frames;
}

static void LIBUSB_CALL on_transfer(struct libusb_transfer *t)
{
    if (t->status != LIBUSB_TRANSFER_COMPLETED) {
        g_transfer_errors++;
        g_last_bad_status = t->status;
    } else {
        /* Stop counting once we have enough, so the stats cover only the
         * packets that contributed audio (not the in-flight tail). */
        for (int i = 0; i < t->num_iso_packets && g_frames < g_target_frames; i++) {
            struct libusb_iso_packet_descriptor *d = &t->iso_packet_desc[i];
            if (d->status != LIBUSB_TRANSFER_COMPLETED) {
                g_packets_bad++;
                g_last_bad_status = d->status;
                continue;
            }
            if (d->actual_length == 0) {
                g_packets_empty++;
                continue;
            }
            g_packets_ok++;
            consume(libusb_get_iso_packet_buffer_simple(t, i), d->actual_length);
        }
    }
    if (g_frames >= g_target_frames || t->status != LIBUSB_TRANSFER_COMPLETED ||
        libusb_submit_transfer(t) != 0)
        g_active_transfers--;
}

static void put_le(FILE *f, uint32_t v, int bytes)
{
    for (int i = 0; i < bytes; i++)
        fputc((v >> (8 * i)) & 0xff, f);
}

static void write_wav_header(FILE *f, uint32_t data_bytes)
{
    fseek(f, 0, SEEK_SET);
    fwrite("RIFF", 1, 4, f); put_le(f, 36 + data_bytes, 4);
    fwrite("WAVEfmt ", 1, 8, f); put_le(f, 16, 4);
    put_le(f, 1, 2); put_le(f, CHANNELS, 2);
    put_le(f, SAMPLE_RATE, 4); put_le(f, SAMPLE_RATE * FRAME_BYTES, 4);
    put_le(f, FRAME_BYTES, 2); put_le(f, BYTES_PER_SAMPLE * 8, 2);
    fwrite("data", 1, 4, f); put_le(f, data_bytes, 4);
}

static double dbfs(double x)
{
    return x > 0 ? 20.0 * log10(x / 8388608.0) : -INFINITY;
}

int main(int argc, char **argv)
{
    double seconds = argc > 1 ? atof(argv[1]) : 5.0;
    const char *path = argc > 2 ? argv[2] : "capture.wav";
    g_target_frames = (long)(seconds * SAMPLE_RATE);

    g_wav = fopen(path, "wb");
    if (!g_wav) {
        perror(path);
        return 1;
    }
    write_wav_header(g_wav, 0);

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
    if (config != 1 && (rc = libusb_set_configuration(h, 1))) {
        fprintf(stderr, "set_configuration: %s\n", libusb_error_name(rc));
        return 1;
    }
    if ((rc = libusb_claim_interface(h, REC_INTERFACE))) {
        fprintf(stderr, "claim_interface: %s\n", libusb_error_name(rc));
        return 1;
    }
    if ((rc = libusb_set_interface_alt_setting(h, REC_INTERFACE, REC_ALT))) {
        fprintf(stderr, "set_alt_setting: %s\n", libusb_error_name(rc));
        return 1;
    }

    printf("Recording %.1f s to %s ...\n", seconds, path);
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);

    struct libusb_transfer *transfers[NUM_TRANSFERS];
    int buf_len = MAX_PACKET * PACKETS_PER_TRANSFER;
    for (int i = 0; i < NUM_TRANSFERS; i++) {
        struct libusb_transfer *t = libusb_alloc_transfer(PACKETS_PER_TRANSFER);
        libusb_fill_iso_transfer(t, h, REC_EP, malloc(buf_len), buf_len,
                                 PACKETS_PER_TRANSFER, on_transfer, NULL, 1000);
        libusb_set_iso_packet_lengths(t, MAX_PACKET);
        transfers[i] = t;
        if ((rc = libusb_submit_transfer(t))) {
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
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double elapsed = (t1.tv_sec - t0.tv_sec) + (t1.tv_nsec - t0.tv_nsec) / 1e9;

    write_wav_header(g_wav, (uint32_t)(g_frames * FRAME_BYTES));
    fclose(g_wav);

    printf("Packets: %ld with audio, %ld empty, %ld failed; transfer errors: %ld\n",
           g_packets_ok, g_packets_empty, g_packets_bad, g_transfer_errors);
    if (g_packets_bad || g_transfer_errors)
        printf("Last failure (libusb_transfer_status): %d\n", g_last_bad_status);
    if (g_frames > 0) {
        /* One packet arrives per 1 ms USB frame, so frames per packet x 1000
         * is the device's sample rate as seen by the host clock. */
        printf("Frames: %ld in %.3f s wall time, %d-%d frames per packet, "
               "average %.3f (~%.0f Hz)\n",
               g_frames, elapsed, g_min_frames, g_max_frames,
               (double)g_frames / g_packets_ok,
               1000.0 * g_frames / g_packets_ok);
        for (int ch = 0; ch < CHANNELS; ch++)
            printf("Channel %d: peak %.1f dBFS, RMS %.1f dBFS\n", ch + 1,
                   dbfs(g_peak[ch]), dbfs(sqrt(g_sumsq[ch] / g_frames)));
    } else {
        printf("No audio frames received.\n");
    }

    for (int i = 0; i < NUM_TRANSFERS; i++) {
        free(transfers[i]->buffer);
        libusb_free_transfer(transfers[i]);
    }
    libusb_set_interface_alt_setting(h, REC_INTERFACE, 0);
    libusb_release_interface(h, REC_INTERFACE);
    libusb_close(h);
    libusb_exit(ctx);
    return (g_frames > 0 && !g_packets_bad && !g_transfer_errors) ? 0 : 2;
}
