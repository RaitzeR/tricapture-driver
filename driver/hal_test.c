/*
 * hal_test - talk to the INSTALLED TRI-CAPTURE device through CoreAudio, the
 * way any app would, without touching the system default devices. Plays a
 * quiet tone and reports what arrives on the inputs.
 *
 * Build: cc -O2 -Wall -o build/hal_test driver/hal_test.c -framework CoreAudio -framework CoreFoundation
 * Usage: build/hal_test [seconds=3]
 */
#include <CoreAudio/CoreAudio.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

static atomic_ulong g_callbacks, g_out_frames, g_in_frames;
static double g_phase;
static float g_peak[2];
static atomic_ulong g_nonzero;

static OSStatus io_proc(AudioObjectID dev, const AudioTimeStamp *now,
                        const AudioBufferList *in, const AudioTimeStamp *inTime,
                        AudioBufferList *out, const AudioTimeStamp *outTime, void *ctx)
{
    (void)dev; (void)now; (void)inTime; (void)outTime; (void)ctx;
    atomic_fetch_add(&g_callbacks, 1);
    if (out && out->mNumberBuffers > 0) {
        AudioBuffer *b = &out->mBuffers[0];
        UInt32 ch = b->mNumberChannels, frames = ch ? b->mDataByteSize / (sizeof(float) * ch) : 0;
        float *p = b->mData;
        for (UInt32 i = 0; i < frames; i++) {
            float s = 0.0316f * (float)sin(g_phase); /* -30 dBFS */
            g_phase += 2.0 * M_PI * 440.0 / 48000.0;
            for (UInt32 c = 0; c < ch; c++)
                p[i * ch + c] = s;
        }
        atomic_fetch_add(&g_out_frames, frames);
    }
    if (in && in->mNumberBuffers > 0) {
        const AudioBuffer *b = &in->mBuffers[0];
        UInt32 ch = b->mNumberChannels, frames = ch ? b->mDataByteSize / (sizeof(float) * ch) : 0;
        const float *p = b->mData;
        for (UInt32 i = 0; i < frames; i++)
            for (UInt32 c = 0; c < ch && c < 2; c++) {
                float v = fabsf(p[i * ch + c]);
                if (v > g_peak[c]) g_peak[c] = v;
                if (v != 0.0f) atomic_fetch_add(&g_nonzero, 1);
            }
        atomic_fetch_add(&g_in_frames, frames);
    }
    return 0;
}

int main(int argc, char **argv)
{
    double seconds = argc > 1 ? atof(argv[1]) : 3.0;

    AudioObjectPropertyAddress a = {kAudioHardwarePropertyTranslateUIDToDevice,
                                    kAudioObjectPropertyScopeGlobal,
                                    kAudioObjectPropertyElementMain};
    CFStringRef uid = CFSTR("TriCaptureUA33_UID");
    AudioObjectID dev = kAudioObjectUnknown;
    UInt32 size = sizeof(dev);
    OSStatus err = AudioObjectGetPropertyData(kAudioObjectSystemObject, &a, sizeof(uid), &uid,
                                              &size, &dev);
    if (err || dev == kAudioObjectUnknown) {
        fprintf(stderr, "TRI-CAPTURE device not found in CoreAudio (err %d)\n", (int)err);
        return 1;
    }

    AudioDeviceIOProcID proc = NULL;
    if ((err = AudioDeviceCreateIOProcID(dev, io_proc, NULL, &proc)) != 0 ||
        (err = AudioDeviceStart(dev, proc)) != 0) {
        fprintf(stderr, "could not start IO on the device (err %d)\n", (int)err);
        return 1;
    }
    usleep((useconds_t)(seconds * 1e6));
    AudioDeviceStop(dev, proc);
    AudioDeviceDestroyIOProcID(dev, proc);

    printf("IO callbacks: %lu, output frames: %lu, input frames: %lu\n",
           atomic_load(&g_callbacks), atomic_load(&g_out_frames), atomic_load(&g_in_frames));
    printf("Input non-zero samples: %lu; peak ch1 %.1f dBFS, ch2 %.1f dBFS\n",
           atomic_load(&g_nonzero), 20 * log10(g_peak[0] > 0 ? g_peak[0] : 1e-9),
           20 * log10(g_peak[1] > 0 ? g_peak[1] : 1e-9));
    return 0;
}
