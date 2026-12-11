/*
 * rally_test - checks which controls a Logitech Rally camera offers on macOS,
 * and whether its focus can be locked. Nothing is installed.
 *
 * Build and run (Terminal):
 *   clang -o rally_test rally_test.c -framework IOKit -framework CoreFoundation
 *   ./rally_test
 *
 * Output also goes to rally_report.txt in the current folder.
 */
#include <errno.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>

#define GET_CUR 0x81
#define GET_MIN 0x82
#define GET_MAX 0x83
#define GET_RES 0x84
#define GET_LEN 0x85
#define GET_INFO 0x86
#define GET_DEF 0x87
#define SET_CUR 0x01

/* Camera terminal selectors (UVC 1.1) */
#define CT_FOCUS 0x06
#define CT_AUTOFOCUS 0x08
#define CT_ZOOM 0x0B
#define CT_PANTILT 0x0D

/* ------------------------------------------------------------- logging */

static FILE *g_report;
static volatile sig_atomic_t g_stop;

static void say(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    fflush(stdout);
    if (g_report) {
        va_start(ap, fmt);
        vfprintf(g_report, fmt, ap);
        va_end(ap);
        fflush(g_report);
    }
}

static void on_sigint(int s) { (void)s; g_stop = 1; }

/* Reads a line. Returns 0 on Ctrl-C or end of input. */
static int ask(const char *prompt, char *buf, size_t n) {
    say("%s", prompt);
    if (g_stop || !fgets(buf, (int)n, stdin)) { g_stop = 1; say("\n"); return 0; }
    buf[strcspn(buf, "\r\n")] = 0;
    if (g_report) fprintf(g_report, "%s\n", buf);
    return 1;
}

static void pause_ms(int ms) { usleep((useconds_t)ms * 1000); }

/* -------------------------------------------------------- USB back end */

typedef struct {
    char name[128];
    int vid, pid, ifnum;
} Cam;

#define MAX_CAMS 8

#ifndef MOCK
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>

static io_service_t g_svc[MAX_CAMS];
static IOUSBInterfaceInterface190 **g_intf;
static IOUSBDeviceInterface187 **g_dev;
static int g_path; /* 0: interface, 1: device, 2: interface opened per request */

static int prop_int(io_service_t s, CFStringRef key) {
    int v = -1;
    CFTypeRef r = IORegistryEntrySearchCFProperty(s, kIOServicePlane, key, kCFAllocatorDefault,
                      kIORegistryIterateRecursively | kIORegistryIterateParents);
    if (r) {
        if (CFGetTypeID(r) == CFNumberGetTypeID()) CFNumberGetValue((CFNumberRef)r, kCFNumberIntType, &v);
        CFRelease(r);
    }
    return v;
}

static int usb_find(Cam *cams) {
    io_iterator_t it = 0;
    io_service_t s;
    int n = 0;
    if (IOServiceGetMatchingServices(0, IOServiceMatching("IOUSBHostInterface"), &it) != KERN_SUCCESS)
        return 0;
    while ((s = IOIteratorNext(it))) {
        if (n < MAX_CAMS && prop_int(s, CFSTR("bInterfaceClass")) == 14 &&
            prop_int(s, CFSTR("bInterfaceSubClass")) == 1 && prop_int(s, CFSTR("idVendor")) == 0x046d) {
            Cam *c = &cams[n];
            c->vid = 0x046d;
            c->pid = prop_int(s, CFSTR("idProduct"));
            c->ifnum = prop_int(s, CFSTR("bInterfaceNumber"));
            strcpy(c->name, "(no name)");
            CFTypeRef r = IORegistryEntrySearchCFProperty(s, kIOServicePlane, CFSTR("USB Product Name"),
                              kCFAllocatorDefault, kIORegistryIterateRecursively | kIORegistryIterateParents);
            if (r) {
                if (CFGetTypeID(r) == CFStringGetTypeID())
                    CFStringGetCString((CFStringRef)r, c->name, sizeof c->name, kCFStringEncodingUTF8);
                CFRelease(r);
            }
            g_svc[n++] = s;
        } else {
            IOObjectRelease(s);
        }
    }
    IOObjectRelease(it);
    return n;
}

static void *plugin_query(io_service_t s, CFUUIDRef client, CFUUIDRef iface) {
    IOCFPlugInInterface **plug = NULL;
    SInt32 score = 0;
    void *out = NULL;
    kern_return_t kr = IOCreatePlugInInterfaceForService(s, client, kIOCFPlugInInterfaceID, &plug, &score);
    if (kr != KERN_SUCCESS || !plug) { say("  (plug-in error 0x%08x)\n", (unsigned)kr); return NULL; }
    (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(iface), (LPVOID *)&out);
    IODestroyPlugInInterface(plug);
    return out;
}

static int usb_open(int i) {
    io_service_t parent = 0;
    g_intf = plugin_query(g_svc[i], kIOUSBInterfaceUserClientTypeID, kIOUSBInterfaceInterfaceID190);
    if (IORegistryEntryGetParentEntry(g_svc[i], kIOServicePlane, &parent) == KERN_SUCCESS) {
        g_dev = plugin_query(parent, kIOUSBDeviceUserClientTypeID, kIOUSBDeviceInterfaceID187);
        IOObjectRelease(parent);
    }
    if (!g_intf) say("  Could not reach the camera's control interface.\n");
    if (!g_dev) say("  Could not reach the camera's USB device.\n");
    return g_intf && g_dev;
}

static const uint8_t *usb_config(int *len) {
    UInt8 cur = 0, count = 0;
    IOUSBConfigurationDescriptorPtr d = NULL;
    (*g_dev)->GetConfiguration(g_dev, &cur);
    (*g_dev)->GetNumberOfConfigurations(g_dev, &count);
    for (UInt8 i = 0; i < count; i++) {
        if ((*g_dev)->GetConfigurationDescriptorPtr(g_dev, i, &d) != kIOReturnSuccess || !d) continue;
        if (d->bConfigurationValue == cur || count == 1) {
            *len = ((const uint8_t *)d)[2] | ((const uint8_t *)d)[3] << 8;
            return (const uint8_t *)d;
        }
    }
    return NULL;
}

static unsigned usb_ctrl(uint8_t type, uint8_t req, uint16_t val, uint16_t idx, void *data, uint16_t len) {
    IOUSBDevRequest r;
    IOReturn rc;
    memset(&r, 0, sizeof r);
    r.bmRequestType = type;
    r.bRequest = req;
    r.wValue = val;
    r.wIndex = idx;
    r.wLength = len;
    r.pData = data;
    if (g_path == 1) {
        rc = (*g_dev)->DeviceRequest(g_dev, &r);
    } else if (g_path == 2) {
        rc = (*g_intf)->USBInterfaceOpen(g_intf);
        if (rc != kIOReturnSuccess) return (unsigned)rc;
        rc = (*g_intf)->ControlRequest(g_intf, 0, &r);
        (*g_intf)->USBInterfaceClose(g_intf);
    } else {
        rc = (*g_intf)->ControlRequest(g_intf, 0, &r);
    }
    if (rc == kIOReturnSuccess && r.wLenDone != len) return (unsigned)kIOReturnUnderrun;
    return (unsigned)rc;
}
#else
#include "mock.h"
#endif

/* ------------------------------------------------- UVC control helpers */

typedef struct { int unit; uint8_t guid[16]; uint8_t bm[8]; int bmlen; } ExtUnit;

typedef struct {
    int ifnum, ct, pu;
    uint32_t ctbm, pubm;
    ExtUnit xu[12];
    int nxu;
} Uvc;

static Uvc U;
static unsigned g_err; /* last USB error */

static uint32_t le(const uint8_t *p, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n && i < 4; i++) v |= (uint32_t)p[i] << (8 * i);
    return v;
}

static int32_t sle(const uint8_t *p, int n) {
    uint32_t v = le(p, n);
    return n == 2 ? (int16_t)v : n == 1 ? (int8_t)v : (int32_t)v;
}

/* Finds camera, processing and extension units of VideoControl interface ifnum. */
static void uvc_parse(const uint8_t *d, int len, int ifnum, Uvc *u) {
    int in = 0;
    memset(u, 0, sizeof *u);
    u->ifnum = ifnum;
    for (int i = 0; i + 2 <= len && d[i] >= 2 && i + d[i] <= len; i += d[i]) {
        const uint8_t *p = d + i;
        int n = p[0];
        if (p[1] == 4 && n >= 9) in = p[2] == ifnum && p[5] == 14 && p[6] == 1;
        if (!in || p[1] != 0x24 || n < 3) continue;
        if (p[2] == 2 && n >= 15 && le(p + 4, 2) == 0x0201 && 15 + p[14] <= n) {
            u->ct = p[3];
            u->ctbm = le(p + 15, p[14]);
        } else if (p[2] == 5 && n >= 8 && 8 + p[7] <= n) {
            u->pu = p[3];
            u->pubm = le(p + 8, p[7]);
        } else if (p[2] == 6 && n >= 22 && u->nxu < 12) {
            int pins = p[21];
            if (23 + pins > n || 23 + pins + p[22 + pins] > n) continue;
            ExtUnit *x = &u->xu[u->nxu++];
            x->unit = p[3];
            memcpy(x->guid, p + 4, 16);
            x->bmlen = p[22 + pins] > 8 ? 8 : p[22 + pins];
            memcpy(x->bm, p + 23 + pins, (size_t)x->bmlen);
        }
    }
}

static int uget(int unit, int sel, uint8_t req, uint8_t *buf, int len) {
    memset(buf, 0, (size_t)len);
    g_err = usb_ctrl(0xA1, req, (uint16_t)(sel << 8), (uint16_t)(unit << 8 | U.ifnum), buf, (uint16_t)len);
    return g_err == 0;
}

static int uset(int unit, int sel, uint8_t *buf, int len) {
    g_err = usb_ctrl(0x21, SET_CUR, (uint16_t)(sel << 8), (uint16_t)(unit << 8 | U.ifnum), buf, (uint16_t)len);
    return g_err == 0;
}

static int ct_get16(int sel, uint8_t req, int *v) {
    uint8_t b[2];
    if (!uget(U.ct, sel, req, b, 2)) return 0;
    *v = (int)le(b, 2);
    return 1;
}

static int ct_set16(int sel, int v) {
    uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    return uset(U.ct, sel, b, 2);
}

static int af_get(int *v) {
    uint8_t b[1];
    if (!uget(U.ct, CT_AUTOFOCUS, GET_CUR, b, 1)) return 0;
    *v = b[0];
    return 1;
}

static int af_set(int v) {
    uint8_t b[1] = { (uint8_t)v };
    return uset(U.ct, CT_AUTOFOCUS, b, 1);
}

static int pt_get(uint8_t req, int32_t v[2]) {
    uint8_t b[8];
    if (!uget(U.ct, CT_PANTILT, req, b, 8)) return 0;
    v[0] = sle(b, 4);
    v[1] = sle(b + 4, 4);
    return 1;
}

static int pt_set(const int32_t v[2]) {
    uint8_t b[8];
    for (int i = 0; i < 4; i++) {
        b[i] = (uint8_t)((uint32_t)v[0] >> (8 * i));
        b[4 + i] = (uint8_t)((uint32_t)v[1] >> (8 * i));
    }
    return uset(U.ct, CT_PANTILT, b, 8);
}

/* -------------------------------------------------------- control list */

typedef struct { const char *name; int sel, bit, len, parts; } Ctl;

/* len is total bytes; parts is how many equal values it holds */
static const Ctl CT[] = {
    { "Exposure mode", 0x02, 1, 1, 1 },      { "Exposure priority", 0x03, 2, 1, 1 },
    { "Exposure time", 0x04, 3, 4, 1 },      { "Focus position", 0x06, 5, 2, 1 },
    { "Focus, relative", 0x07, 6, 2, 2 },    { "Zoom position", 0x0B, 9, 2, 1 },
    { "Zoom, relative", 0x0C, 10, 3, 3 },    { "Pan/tilt position", 0x0D, 11, 8, 2 },
    { "Pan/tilt, relative", 0x0E, 12, 4, 4 },{ "Roll position", 0x0F, 13, 2, 1 },
    { "Autofocus on/off", 0x08, 17, 1, 1 },  { "Focus range preset", 0x12, 19, 1, 1 },
};

static const Ctl PU[] = {
    { "Brightness", 0x02, 0, 2, 1 },         { "Contrast", 0x03, 1, 2, 1 },
    { "Saturation", 0x07, 3, 2, 1 },         { "Sharpness", 0x08, 4, 2, 1 },
    { "White balance", 0x0A, 6, 2, 1 },      { "Backlight comp", 0x01, 8, 2, 1 },
    { "Gain", 0x04, 9, 2, 1 },               { "Power line freq", 0x05, 10, 1, 1 },
    { "Auto white bal", 0x0B, 12, 1, 1 },
};

static void show_value(int unit, const Ctl *c, uint8_t req, const char *label) {
    uint8_t b[8];
    int w = c->len / c->parts;
    if (!uget(unit, c->sel, req, b, c->len)) return;
    say("  %s=", label);
    for (int i = 0; i < c->parts; i++) say("%s%d", i ? "," : "", (int)sle(b + i * w, w));
}

static void show_controls(const char *title, int unit, uint32_t bm, const Ctl *t, size_t n) {
    say("\n%s (unit %d, capability bits 0x%06x)\n", title, unit, (unsigned)bm);
    for (size_t i = 0; i < n; i++) {
        uint8_t info;
        if (!(bm >> t[i].bit & 1)) { say("  %-20s not offered\n", t[i].name); continue; }
        say("  %-20s", t[i].name);
        if (!uget(unit, t[i].sel, GET_INFO, &info, 1)) { say(" offered, but read failed (0x%08x)\n", g_err); continue; }
        say(" info=0x%02x", info);
        show_value(unit, &t[i], GET_CUR, "now");
        show_value(unit, &t[i], GET_MIN, "min");
        show_value(unit, &t[i], GET_MAX, "max");
        show_value(unit, &t[i], GET_RES, "step");
        show_value(unit, &t[i], GET_DEF, "default");
        say("\n");
    }
}

/* Lists Logitech's own extra controls. Reads sizes and flags only. */
static void show_ext(void) {
    say("\nLogitech-specific units: %d\n", U.nxu);
    for (int i = 0; i < U.nxu; i++) {
        ExtUnit *x = &U.xu[i];
        say("  unit %d guid ", x->unit);
        for (int k = 0; k < 16; k++) say("%02x", x->guid[k]);
        say("\n   ");
        for (int sel = 1; sel <= x->bmlen * 8; sel++) {
            uint8_t l[2], info = 0;
            if (!(x->bm[(sel - 1) / 8] >> ((sel - 1) % 8) & 1)) continue;
            if (!uget(x->unit, sel, GET_LEN, l, 2)) { say(" %d:?", sel); continue; }
            uget(x->unit, sel, GET_INFO, &info, 1);
            say(" %d:len%u/0x%02x", sel, (unsigned)le(l, 2), info);
        }
        say("\n");
    }
}

/* -------------------------------------------------------------- tests */

static int clampi(int v, int lo, int hi) { return v < lo ? lo : v > hi ? hi : v; }

static void focus_test(void) {
    char buf[64];
    int af = -1, f = -1, lo, hi, step = 1, last, big;
    int hasaf = U.ctbm >> 17 & 1, hasf = U.ctbm >> 5 & 1;

    say("\n--- FOCUS TEST ---\n");
    if (!hasaf || !hasf) {
        say("Skipped: the camera does not offer %s over standard USB.\n",
            hasaf ? "a focus position" : "an autofocus switch");
        return;
    }
    if (!af_get(&af) || !ct_get16(CT_FOCUS, GET_CUR, &f) || !ct_get16(CT_FOCUS, GET_MIN, &lo) ||
        !ct_get16(CT_FOCUS, GET_MAX, &hi) || hi <= lo) {
        say("Could not read focus (0x%08x).\n", g_err);
        return;
    }
    if (!ct_get16(CT_FOCUS, GET_RES, &step) || step < 1) step = 1;
    say("Open Photo Booth (or any video app), pick the Rally, and sit where you\n"
        "normally sit, so you can see the focus change.\n");
    if (!ask("Press Enter when ready (or s + Enter to skip): ", buf, sizeof buf) || buf[0] == 's') return;

    say("\nWatching autofocus for 8 seconds...\n ");
    for (int i = 0; i < 16 && !g_stop; i++) {
        if (ct_get16(CT_FOCUS, GET_CUR, &f)) say(" %d", f); else say(" ?");
        pause_ms(500);
    }
    say("\nTurning autofocus off... ");
    if (!af_set(0)) { say("FAILED (0x%08x)\n", g_err); return; }
    pause_ms(500);
    if (!af_get(&af)) af = -1;
    say("done, camera reports autofocus=%d\n", af);

    ct_get16(CT_FOCUS, GET_CUR, &f);
    big = (hi - lo) / 20;
    if (big < step) big = step;
    say("\nFocus is %d (range %d to %d). Adjust until you are sharp:\n"
        "  + or -     small step     ++ or --   big step\n"
        "  a number   go there       ok         finished\n", f, lo, hi);
    while (!g_stop) {
        int want = f, got;
        char *end;
        if (!ask("focus> ", buf, sizeof buf) || !strcasecmp(buf, "ok")) break;
        if (!strcmp(buf, "+")) want += step;
        else if (!strcmp(buf, "-")) want -= step;
        else if (!strcmp(buf, "++")) want += big;
        else if (!strcmp(buf, "--")) want -= big;
        else {
            want = (int)strtol(buf, &end, 10);
            if (end == buf || *end) { say("  Type +, -, ++, --, a number, or ok.\n"); continue; }
        }
        want = clampi(want, lo, hi);
        if (!ct_set16(CT_FOCUS, want)) { say("  FAILED (0x%08x)\n", g_err); continue; }
        f = want;
        pause_ms(300);
        if (ct_get16(CT_FOCUS, GET_CUR, &got)) say("  set %d, camera reports %d\n", want, got);
        else say("  set %d, camera would not report back\n", want);
    }
    say("\nYour sharp focus value: %d\n", f);
    if (g_stop) return;

    say("Holding for 30 seconds. Move around, then close and reopen the video app.\n");
    last = f;
    ct_get16(CT_FOCUS, GET_CUR, &last);
    int changes = 0, lastaf = 0;
    for (int i = 0; i < 60 && !g_stop; i++) {
        int v = last, a = lastaf;
        pause_ms(500);
        if (!af_get(&a) || !ct_get16(CT_FOCUS, GET_CUR, &v)) {
            say("  %4.1fs read failed (0x%08x)\n", i * 0.5, g_err);
            changes++;
            continue;
        }
        if (a != lastaf || v != last) {
            say("  %4.1fs autofocus=%d focus=%d\n", i * 0.5, a, v);
            changes++;
            last = v;
            lastaf = a;
        }
    }
    say(changes ? "Result: focus did NOT stay locked (%d changes).\n" : "Result: focus stayed locked (%d changes).\n", changes);
    if (!g_stop && ask("Did the picture itself stay sharp? (y/n): ", buf, sizeof buf)) { }
}

/* Waits for a two-value reading to stop changing. */
static void wait_settle(int pan) {
    int32_t a[2] = { 0, 0 }, b[2] = { -1, -1 };
    pause_ms(600);
    for (int i = 0; i < 16; i++) {
        int z = 0;
        if (pan) pt_get(GET_CUR, a);
        else if (ct_get16(CT_ZOOM, GET_CUR, &z)) a[0] = z;
        if (a[0] == b[0] && (!pan || a[1] == b[1])) return;
        b[0] = a[0];
        b[1] = a[1];
        pause_ms(400);
    }
}

static void move_test(void) {
    char buf[64];
    int haspt = U.ctbm >> 11 & 1, hasz = U.ctbm >> 9 & 1;

    say("\n--- MOVE TEST ---\n");
    if (!haspt) say("Pan/tilt position is not offered over standard USB%s.\n",
                    U.ctbm >> 12 & 1 ? " (relative moves are)" : "");
    if (!hasz) say("Zoom position is not offered over standard USB.\n");
    if (!haspt && !hasz) return;
    if (!ask("The camera will move slightly and return. Press Enter (or s + Enter to skip): ", buf, sizeof buf) ||
        buf[0] == 's') return;

    if (hasz) {
        int z, lo, hi, want, got = -1, back = -1;
        if (ct_get16(CT_ZOOM, GET_CUR, &z) && ct_get16(CT_ZOOM, GET_MIN, &lo) && ct_get16(CT_ZOOM, GET_MAX, &hi)) {
            want = z + (hi - lo) / 5 <= hi ? z + (hi - lo) / 5 : z - (hi - lo) / 5;
            int ok = ct_set16(CT_ZOOM, want);
            unsigned e = g_err;
            wait_settle(0);
            ct_get16(CT_ZOOM, GET_CUR, &got);
            int ok2 = ct_set16(CT_ZOOM, z);
            wait_settle(0);
            ct_get16(CT_ZOOM, GET_CUR, &back);
            say("Zoom: start %d, asked %d, reached %d, returned to %d%s\n", z, want, got, back,
                ok && ok2 ? "" : "  (a command was refused)");
            if (!ok) say("  error 0x%08x\n", e);
        } else say("Zoom: could not read (0x%08x)\n", g_err);
    }
    if (haspt) {
        int32_t s[2], lo[2], hi[2], res[2], w[2], got[2] = { 0, 0 }, back[2] = { 0, 0 };
        if (pt_get(GET_CUR, s) && pt_get(GET_MIN, lo) && pt_get(GET_MAX, hi)) {
            if (!pt_get(GET_RES, res)) res[0] = res[1] = 3600;
            for (int i = 0; i < 2; i++) {
                int32_t d = 5 * 3600; /* 5 degrees, in arc-seconds */
                if (res[i] > 1) d = (d / res[i] > 0 ? d / res[i] : 1) * res[i];
                w[i] = (int64_t)s[i] + d <= hi[i] ? s[i] + d : s[i] - d;
                w[i] = clampi(w[i], lo[i], hi[i]);
            }
            int ok = pt_set(w);
            unsigned e = g_err;
            wait_settle(1);
            pt_get(GET_CUR, got);
            int ok2 = pt_set(s);
            wait_settle(1);
            pt_get(GET_CUR, back);
            say("Pan/tilt: start %d,%d  asked %d,%d  reached %d,%d  returned to %d,%d%s\n", (int)s[0], (int)s[1],
                (int)w[0], (int)w[1], (int)got[0], (int)got[1], (int)back[0], (int)back[1],
                ok && ok2 ? "" : "  (a command was refused)");
            if (!ok) say("  error 0x%08x\n", e);
        } else say("Pan/tilt: could not read (0x%08x)\n", g_err);
    }
    if (!g_stop) ask("Did you see it move and come back? (y/n, plus anything odd): ", buf, sizeof buf);
}

int main(int argc, char **argv) {
    Cam cams[MAX_CAMS];
    char buf[64];
    struct sigaction sa;
    int n, pick = -1, len = 0, startaf = -1, nowaf = -1;

    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_sigint; /* no SA_RESTART, so Ctrl-C interrupts prompts */
    sigaction(SIGINT, &sa, NULL);

    g_report = fopen("rally_report.txt", "w");
    say("rally_test 1\n\n");
    n = usb_find(cams);
    if (!n) {
        say("No Logitech camera found on USB.\n"
            "Check that the Rally is plugged in, powered, and not attached to a\n"
            "Parallels virtual machine.\n");
        return 1;
    }
    int rally = -1, nrally = 0;
    for (int i = 0; i < n; i++) {
        say("%d: %s  (usb %04x:%04x, interface %d)\n", i + 1, cams[i].name, cams[i].vid, cams[i].pid, cams[i].ifnum);
        if (strcasestr(cams[i].name, "rally")) { rally = i; nrally++; }
    }
    if (argc > 1) pick = atoi(argv[1]) - 1;
    else if (nrally == 1) pick = rally;
    else if (n == 1) pick = 0;
    if (pick < 0 || pick >= n) {
        say("\nMore than one candidate. Run again with its number, for example: ./rally_test 1\n");
        return 1;
    }
    say("Using: %s\n", cams[pick].name);
    if (!usb_open(pick)) return 1;

    const uint8_t *d = usb_config(&len);
    if (!d) { say("Could not read the camera's description.\n"); return 1; }
    uvc_parse(d, len, cams[pick].ifnum, &U);
    if (!U.ct) { say("The camera did not describe any lens controls.\n"); return 1; }

    /* Find a way of sending requests that macOS allows. */
    int found = 0;
    for (g_path = 0; g_path < 3 && !found; g_path++) {
        for (size_t i = 0; i < sizeof CT / sizeof *CT && !found; i++) {
            uint8_t info;
            if (U.ctbm >> CT[i].bit & 1) found = uget(U.ct, CT[i].sel, GET_INFO, &info, 1);
        }
        say("Access method %d: %s", g_path, found ? "works\n" : "refused");
        if (!found) say(" (0x%08x)\n", g_err);
    }
    if (!found) {
        say("\nmacOS would not let the test talk to the camera.\n");
        return 1;
    }
    g_path--; /* undo the loop's last step */

    show_controls("Lens controls", U.ct, U.ctbm, CT, sizeof CT / sizeof *CT);
    if (U.pu) show_controls("Image controls", U.pu, U.pubm, PU, sizeof PU / sizeof *PU);
    show_ext();

    if (U.ctbm >> 17 & 1) af_get(&startaf);
    focus_test();
    if (!g_stop) move_test();

    if (startaf == 1 && af_get(&nowaf) && nowaf != 1) {
        int keep = !g_stop && ask("\nKeep focus locked for now? (y/n): ", buf, sizeof buf) &&
                   (buf[0] == 'y' || buf[0] == 'Y');
        if (!keep) say(af_set(1) ? "Autofocus is back on.\n" : "Could not turn autofocus back on.\n");
    }
    say("\nDone. Please send back everything above, or the file rally_report.txt.\n");
    if (g_report) fclose(g_report);
    return 0;
}
