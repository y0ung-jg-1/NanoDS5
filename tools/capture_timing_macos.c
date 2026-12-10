/* Capture host HID timestamps and DualSense sensor ticks. Optionally include
 * controls or power status. Select the active USB gamepad by registry ID. */
#include <CommonCrypto/CommonDigest.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/hid/IOHIDManager.h>
#include <mach/mach_time.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static unsigned samples;
static int controls, power, report_counter, host_clock, device_clock;
static mach_timebase_info_data_t scale;
static uint64_t first, last, start;
static uint64_t ns(uint64_t ticks)
{
    return (ticks / scale.denom) * scale.numer + (ticks % scale.denom) * scale.numer / scale.denom;
}

static void input(void *ctx, IOReturn rc, void *sender, IOHIDReportType type,
                  uint32_t id, uint8_t *p, CFIndex len, uint64_t ticks)
{
    (void)ctx;
    (void)sender;
    if (rc || type != kIOHIDReportTypeInput || id != 1 || len != 64 || p[0] != 1)
        return;
    if (ticks < start) return;
    if (!samples) first = ticks;
    last = ticks;
    uint32_t sensor;
    memcpy(&sensor, p + 28, sizeof(sensor));
    printf("%" PRIu64 ",%" PRIu32,
           ns(ticks - first), sensor);
    if (controls) printf(",%u,%u", (unsigned)p[1], (unsigned)(p[8] >> 7));
    if (power) printf(",%u,%u,%u", (unsigned)p[53], (unsigned)p[54], (unsigned)((p[54] >> 6) & 1));
    /* Low half of Pico USBGetStateData.UNK_COUNTER. Record the raw word. */
    if (report_counter) printf(",%u", (unsigned)p[12] | ((unsigned)p[13] << 8));
    if (host_clock) printf(",%" PRIu64, ns(ticks));
    if (device_clock) {
        uint32_t raw;
        memcpy(&raw, p + 49, sizeof(raw));
        printf(",%" PRIu32, raw);
    }
    putchar('\n');
    ++samples;
}

int main(int argc, char **argv)
{
    char *end;
    int snapshot = 0;
    int features = argc == 3 && !strcmp(argv[2], "--features");
    int version = argc == 3 && !strcmp(argv[2], "--version");
    if (argc < 3) goto usage;
    for (int i = 3; i < argc; ++i) {
        if (!strcmp(argv[i], "--control")) snapshot = 1;
        else if (!strcmp(argv[i], "--buttons")) controls = 1;
        else if (!strcmp(argv[i], "--power")) power = 1;
        else if (!strcmp(argv[i], "--report-counter")) report_counter = 1;
        else if (!strcmp(argv[i], "--host-clock")) host_clock = 1;
        else if (!strcmp(argv[i], "--device-clock")) device_clock = 1;
        else goto usage;
    }
    uint64_t registry = strtoull(argv[1], &end, 0);
    if (!registry || *end) return 2;
    long seconds = strtol(argv[2], &end, 10);
    if (!features && !version && (*end || seconds < 1 || seconds > 3600)) return 2;
    io_service_t service = IOServiceGetMatchingService(kIOMainPortDefault,
                                                       IORegistryEntryIDMatching(registry));
    if (!service) return 3;
    IOHIDDeviceRef device = IOHIDDeviceCreate(NULL, service);
    IOObjectRelease(service);
    if (!device || !IOHIDDeviceConformsTo(device, 1, 5) ||
        IOHIDDeviceOpen(device, kIOHIDOptionsTypeNone)) return 3;
    uint8_t report[128];
    if (version) {
        CFIndex n = 64;
        IOReturn rc = IOHIDDeviceGetReport(device, kIOHIDReportTypeFeature, 0xf8, report, &n);
        IOHIDDeviceClose(device, 0);
        CFRelease(device);
        if (rc || n < 2 || n > 64 || report[0] != 0xf8) {
            fprintf(stderr, "Could not read firmware version (0x%08x)\n", (unsigned)rc);
            return 4;
        }
        while (n > 1 && !report[n-1]) --n;
        if (n == 1) return 4;
        for (CFIndex i = 1; i < n; ++i)
            if (report[i] < 0x20 || report[i] > 0x7e) return 4;
        printf("%.*s\n", (int)n - 1, (const char *)report + 1);
        return 0;
    }
    if (features) {
        const uint8_t ids[] = {0x09, 0x20, 0xf7, 0xf8, 0xfa, 0xfb};
        const uint8_t sizes[] = {20, 64, 64, 64, 64, 64};
        for (unsigned i = 0; i < sizeof(ids); i++) {
            CFIndex n = sizes[i];
            if (IOHIDDeviceGetReport(device, kIOHIDReportTypeFeature, ids[i], report, &n) ||
                n < 2 || n > sizes[i] || report[0] != ids[i]) continue;
            printf("%02x ", ids[i]);
            if (ids[i] == 0x09 && n == 20) {
                /* Stable across hosts. Do not export either Bluetooth address. */
                uint8_t hash[CC_SHA256_DIGEST_LENGTH];
                if (memcmp(report + 1, (uint8_t[6]){0}, 6)) {
                    CC_SHA256(report + 1, 6, hash);
                    for (unsigned j = 0; j < sizeof(hash); j++) printf("%02x", hash[j]);
                }
            } else if (ids[i] != 0x09) {
                for (CFIndex j = 1; j < n; j++) printf("%02x", report[j]);
            }
            putchar('\n');
        }
        IOHIDDeviceClose(device, 0);
        CFRelease(device);
        return 0;
    }
    mach_timebase_info(&scale);
    printf("host_ns,sensor_ticks%s%s%s%s%s\n", controls ? ",lx,triangle" : "",
           power ? ",status_0,status_1,dock" : "", report_counter ? ",counter_low16" : "",
           host_clock ? ",host_monotonic_ns" : "", device_clock ? ",device_time_raw" : "");
    unsigned failures = 0;
    if (snapshot) {
        /* Independent EP0 snapshots. Timestamp receipt here because GET_REPORT
         * has no kernel-supplied interrupt completion timestamp. */
        start = mach_absolute_time();
        uint64_t duration = (uint64_t)seconds * 1000000000u * scale.denom / scale.numer;
        while (mach_absolute_time() - start < duration) {
            CFIndex n = sizeof(report);
            IOReturn rc = IOHIDDeviceGetReport(device, kIOHIDReportTypeInput, 1, report, &n);
            if (rc || n != 64 || report[0] != 1) { ++failures; break; }
            input(NULL, 0, NULL, kIOHIDReportTypeInput, 1, report, n, mach_absolute_time());
            usleep(3000);
        }
    } else {
        IOHIDDeviceRegisterInputReportWithTimeStampCallback(device, report, sizeof(report), input, NULL);
        start = mach_absolute_time();
        IOHIDDeviceScheduleWithRunLoop(device, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
        CFRunLoopRunInMode(kCFRunLoopDefaultMode, seconds, false);
        uint64_t stop = mach_absolute_time();
        if (samples && stop >= last) {
            fprintf(stderr, "window_ns=%" PRIu64 " leading_ns=%" PRIu64 " trailing_ns=%" PRIu64 "\n",
                    ns(stop-start), ns(first-start), ns(stop-last));
        }
        IOHIDDeviceUnscheduleFromRunLoop(device, CFRunLoopGetCurrent(), kCFRunLoopDefaultMode);
    }
    IOHIDDeviceClose(device, 0);
    CFRelease(device);
    fprintf(stderr, "%u reports, %u failed reads\n", samples, failures);
    return samples >= 2 && !failures ? 0 : 4;
usage:
    fputs("Usage: capture_timing_macos registry_id seconds [--control] [--buttons] [--power] [--report-counter] [--host-clock] [--device-clock] | registry_id --features | registry_id --version\n", stderr);
    return 2;
}
