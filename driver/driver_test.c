/*
 * driver_test - load TriCapture.driver in an ordinary process and drive it the
 * way the CoreAudio HAL would, without installing anything. It checks the
 * property model, then plays a quiet tone while measuring the input.
 *
 * Usage: build/driver_test build/TriCapture.driver/Contents/MacOS/TriCapture [seconds=4]
 */
#include <CoreAudio/AudioServerPlugIn.h>
#include <dlfcn.h>
#include <mach/mach_time.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define DEVICE 2
#define STREAM_IN 3
#define STREAM_OUT 4
#define BUF 256

static AudioServerPlugInDriverRef drv;

static UInt32 get_u32(AudioObjectID id, AudioObjectPropertySelector sel,
                      AudioObjectPropertyScope scope)
{
    AudioObjectPropertyAddress a = {sel, scope, kAudioObjectPropertyElementMain};
    UInt32 v = 0, size = 0;
    OSStatus err = (*drv)->GetPropertyData(drv, id, 0, &a, 0, NULL, sizeof(v), &size, &v);
    if (err)
        printf("  !! property '%.4s' on object %u failed: %d\n", (char *)&(UInt32){htonl(sel)},
               (unsigned)id, (int)err);
    return v;
}

int main(int argc, char **argv)
{
    if (argc < 2) {
        fprintf(stderr, "usage: %s <path to TriCapture binary> [seconds]\n", argv[0]);
        return 1;
    }
    double seconds = argc > 2 ? atof(argv[2]) : 4.0;

    void *lib = dlopen(argv[1], RTLD_NOW);
    if (!lib) {
        fprintf(stderr, "dlopen: %s\n", dlerror());
        return 1;
    }
    void *(*create)(CFAllocatorRef, CFUUIDRef) = dlsym(lib, "TriCapture_Create");
    void (*stats)(char *, size_t) = dlsym(lib, "TriCapture_DebugStats");
    if (!create || !stats) {
        fprintf(stderr, "factory symbols not found\n");
        return 1;
    }
    drv = create(NULL, kAudioServerPlugInTypeUUID);
    if (!drv || (*drv)->Initialize(drv, NULL) != 0) {
        fprintf(stderr, "driver failed to initialise\n");
        return 1;
    }

    usleep(900000); /* let the driver's plug monitor find and read the unit */

    /* Property model sanity checks. */
    AudioObjectPropertyAddress a = {kAudioObjectPropertyName, kAudioObjectPropertyScopeGlobal,
                                    kAudioObjectPropertyElementMain};
    CFStringRef name = NULL;
    UInt32 size = 0;
    char cname[64] = "?";
    if ((*drv)->GetPropertyData(drv, DEVICE, 0, &a, 0, NULL, sizeof(name), &size, &name) == 0)
        CFStringGetCString(name, cname, sizeof(cname), kCFStringEncodingUTF8);
    a.mSelector = kAudioDevicePropertyNominalSampleRate;
    Float64 rate = 0;
    (*drv)->GetPropertyData(drv, DEVICE, 0, &a, 0, NULL, sizeof(rate), &size, &rate);
    a.mSelector = kAudioDevicePropertyStreams;
    AudioObjectID streams[4];
    a.mScope = kAudioObjectPropertyScopeInput;
    (*drv)->GetPropertyData(drv, DEVICE, 0, &a, 0, NULL, sizeof(streams), &size, streams);
    int has_in = size > 0;
    a.mScope = kAudioObjectPropertyScopeOutput;
    (*drv)->GetPropertyData(drv, DEVICE, 0, &a, 0, NULL, sizeof(streams), &size, streams);
    int has_out = size > 0;
    a.mScope = kAudioObjectPropertyScopeGlobal;
    a.mSelector = kAudioPlugInPropertyDeviceList;
    (*drv)->GetPropertyData(drv, kAudioObjectPlugInObject, 0, &a, 0, NULL, sizeof(streams), &size, streams);
    int published = size > 0;
    a.mSelector = kAudioStreamPropertyVirtualFormat;
    AudioStreamBasicDescription fmt = {0};
    (*drv)->GetPropertyData(drv, has_out ? STREAM_OUT : STREAM_IN, 0, &a, 0, NULL, sizeof(fmt), &size, &fmt);
    UInt32 in_safety = get_u32(DEVICE, kAudioDevicePropertySafetyOffset, kAudioObjectPropertyScopeInput);
    UInt32 out_safety = get_u32(DEVICE, kAudioDevicePropertySafetyOffset, kAudioObjectPropertyScopeOutput);
    UInt32 period = get_u32(DEVICE, kAudioDevicePropertyZeroTimeStampPeriod, kAudioObjectPropertyScopeGlobal);
    printf("Device \"%s\" %s, %.0f Hz, input %s, output %s, %u ch %u-bit float\n", cname,
           published ? "published" : "NOT published", rate, has_in ? "yes" : "no",
           has_out ? "yes" : "no", (unsigned)fmt.mChannelsPerFrame, (unsigned)fmt.mBitsPerChannel);
    printf("Safety offsets: in %u, out %u frames; latency: in %u, out %u; period %u\n",
           (unsigned)in_safety, (unsigned)out_safety,
           (unsigned)get_u32(DEVICE, kAudioDevicePropertyLatency, kAudioObjectPropertyScopeInput),
           (unsigned)get_u32(DEVICE, kAudioDevicePropertyLatency, kAudioObjectPropertyScopeOutput),
           (unsigned)period);

    if ((*drv)->StartIO(drv, DEVICE, 1) != 0) {
        fprintf(stderr, "StartIO failed\n");
        return 1;
    }

    mach_timebase_info_data_t tb;
    mach_timebase_info(&tb);
    double ticks_per_frame = (1e9 / rate) * tb.denom / tb.numer;

    float out[BUF * 2], in[BUF * 2];
    AudioServerPlugInIOCycleInfo info = {0};
    uint64_t w = 0, r = 0, total = (uint64_t)(seconds * rate);
    double peak[2] = {0, 0}, sumsq[2] = {0, 0};
    uint64_t measured = 0, zero_changes = 0;
    Float64 last_zero = -1, first_zero_sample = 0;
    UInt64 first_zero_host = 0, last_zero_host = 0;
    int started = 0;

    while (r < total) {
        Float64 zs;
        UInt64 zh, seed;
        (*drv)->GetZeroTimeStamp(drv, DEVICE, 1, &zs, &zh, &seed);
        if (zs != last_zero) {
            if (zs > 0 && !started) {
                started = 1;
                first_zero_sample = zs;
                first_zero_host = zh;
            }
            last_zero = zs;
            last_zero_host = zh;
            zero_changes++;
        }
        uint64_t now = mach_absolute_time();
        double cur = zs + ((double)now - (double)zh) / ticks_per_frame;

        /* Output: stay written up to now + safety offset + one buffer. */
        while (has_out && (double)w < cur + out_safety + BUF) {
            for (int i = 0; i < BUF; i++) {
                uint64_t n = w + i;
                double g = 0.0316; /* -30 dBFS */
                if (n < 2400) g *= n / 2400.0;
                if (n + 2400 > total) g *= n < total ? (total - n) / 2400.0 : 0.0;
                float s = (float)(g * sin(2.0 * M_PI * 440.0 * n / rate));
                out[i * 2] = out[i * 2 + 1] = s;
            }
            info.mOutputTime.mSampleTime = (Float64)w;
            (*drv)->DoIOOperation(drv, DEVICE, STREAM_OUT, 1,
                                  kAudioServerPlugInIOOperationWriteMix, BUF, &info, out, NULL);
            w += BUF;
        }
        /* Input: read everything older than now - safety offset. */
        while ((double)(r + BUF) <= cur - in_safety && r < total) {
            info.mInputTime.mSampleTime = (Float64)r;
            if (has_in)
                (*drv)->DoIOOperation(drv, DEVICE, STREAM_IN, 1,
                                      kAudioServerPlugInIOOperationReadInput, BUF, &info, in, NULL);
            if (has_in && r >= rate / 2) { /* skip the muted start-up */
                for (int i = 0; i < BUF; i++)
                    for (int ch = 0; ch < 2; ch++) {
                        double v = fabs(in[i * 2 + ch]);
                        if (v > peak[ch]) peak[ch] = v;
                        sumsq[ch] += v * v;
                    }
                measured += BUF;
            }
            r += BUF;
        }
        usleep(2000);
    }

    char line[256];
    stats(line, sizeof(line));
    (*drv)->StopIO(drv, DEVICE, 1);

    printf("Engine: %s\n", line);
    if (started && last_zero > first_zero_sample) {
        double hz = (last_zero - first_zero_sample) /
                    (((double)last_zero_host - (double)first_zero_host) * tb.numer / tb.denom / 1e9);
        printf("Zero timestamps: %llu updates, rate from timestamps %.1f Hz\n",
               (unsigned long long)zero_changes, hz);
    }
    for (int ch = 0; ch < 2 && measured; ch++)
        printf("Input channel %d: peak %.1f dBFS, RMS %.1f dBFS\n", ch + 1,
               20 * log10(peak[ch] > 0 ? peak[ch] : 1e-9),
               20 * log10(sqrt(sumsq[ch] / measured) > 0 ? sqrt(sumsq[ch] / measured) : 1e-9));
    return 0;
}
