/*
 * rally_test3 - READ-ONLY. Records every Logitech-specific value the Rally
 * reports, before and after you move it with the remote and recall a preset,
 * to find which values hold the pan/tilt position. It never changes anything.
 *
 * Build and run (Terminal):
 *   clang -o rally_test3 rally_test3.c -framework IOKit -framework CoreFoundation
 *   ./rally_test3
 *
 * Output also goes to rally_report3.txt in the current folder.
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

/* ---------------------------------------------------------- UVC parse */

typedef struct { int unit; uint8_t guid[16]; uint8_t bm[8]; int bmlen; } ExtUnit;
static int g_ifnum, g_ct, g_nxu;
static ExtUnit g_xu[12];
static unsigned g_err;

static void uvc_parse(const uint8_t *d, int len, int ifnum) {
    int in = 0;
    g_ifnum = ifnum;
    for (int i = 0; i + 2 <= len && d[i] >= 2 && i + d[i] <= len; i += d[i]) {
        const uint8_t *p = d + i;
        int n = p[0];
        if (p[1] == 4 && n >= 9) in = p[2] == ifnum && p[5] == 14 && p[6] == 1;
        if (!in || p[1] != 0x24 || n < 3) continue;
        if (p[2] == 2 && n >= 8 && (p[4] | p[5] << 8) == 0x0201) g_ct = p[3];
        else if (p[2] == 6 && n >= 22 && g_nxu < 12) {
            int pins = p[21];
            if (23 + pins > n || 23 + pins + p[22 + pins] > n) continue;
            ExtUnit *x = &g_xu[g_nxu++];
            x->unit = p[3];
            memcpy(x->guid, p + 4, 16);
            x->bmlen = p[22 + pins] > 8 ? 8 : p[22 + pins];
            memcpy(x->bm, p + 23 + pins, (size_t)x->bmlen);
        }
    }
}

/* GET requests only. 0xA1 = class request, device-to-host. */
static int uget(int unit, int sel, uint8_t req, uint8_t *buf, int len) {
    memset(buf, 0, (size_t)len);
    g_err = usb_ctrl(0xA1, req, (uint16_t)(sel << 8), (uint16_t)(unit << 8 | g_ifnum), buf, (uint16_t)len);
    return g_err == 0;
}

/* ------------------------------------------------------- the readings */

#define MAXV 128
#define MAXLEN 64
#define NSNAP 6

typedef struct { int unit, sel, len; } Val;
static Val V[MAXV];
static int NV;
static uint8_t snap[NSNAP][MAXV][MAXLEN];
static int ok[NSNAP][MAXV];

static const char *SNAME[NSNAP] = {
    "start", "start again 5 s later", "after moving with the remote", "after pressing your preset",
    "after moving away again", "after pressing your preset again",
};

static void list_values(void) {
    /* standard lens values first, for reference */
    static const int ct[][2] = { { 0x06, 2 }, { 0x0B, 2 }, { 0x08, 1 }, { 0x0E, 4 } };
    for (int i = 0; i < 4; i++) { V[NV].unit = g_ct; V[NV].sel = ct[i][0]; V[NV].len = ct[i][1]; NV++; }
    for (int u = 0; u < g_nxu; u++) {
        ExtUnit *x = &g_xu[u];
        for (int sel = 1; sel <= x->bmlen * 8 && NV < MAXV; sel++) {
            uint8_t l[2], info = 0;
            if (!(x->bm[(sel - 1) / 8] >> ((sel - 1) % 8) & 1)) continue;
            if (!uget(x->unit, sel, GET_LEN, l, 2) || !uget(x->unit, sel, GET_INFO, &info, 1)) continue;
            int len = l[0] | l[1] << 8;
            if (!(info & 1) || len < 1 || len > MAXLEN) continue; /* not readable */
            V[NV].unit = x->unit; V[NV].sel = sel; V[NV].len = len; NV++;
        }
    }
}

static void take(int s) {
    for (int i = 0; i < NV; i++) ok[s][i] = uget(V[i].unit, V[i].sel, GET_CUR, snap[s][i], V[i].len);
}

static void hex(int s, int i) {
    if (!ok[s][i]) { say(" (read failed)"); return; }
    say(" ");
    for (int k = 0; k < V[i].len; k++) say("%02x", snap[s][i][k]);
}

static int differs(int a, int b, int i) {
    if (ok[a][i] != ok[b][i]) return 1;
    return ok[a][i] && memcmp(snap[a][i], snap[b][i], (size_t)V[i].len);
}

static const char *name(int i) {
    static char b[32];
    if (V[i].unit == g_ct) {
        switch (V[i].sel) {
        case 0x06: return "focus";
        case 0x0B: return "zoom";
        case 0x08: return "autofocus";
        case 0x0E: return "pan/tilt move";
        }
    }
    snprintf(b, sizeof b, "unit %d sel %d", V[i].unit, V[i].sel);
    return b;
}

static int step(int s, const char *what) {
    char buf[64];
    say("\n%s\n", what);
    if (!ask("Press Enter when done (q + Enter to stop): ", buf, sizeof buf) || buf[0] == 'q') return 0;
    pause_ms(1500); /* let the camera settle */
    take(s);
    say("  Recorded.\n");
    return 1;
}

int main(int argc, char **argv) {
    Cam cams[MAX_CAMS];
    struct sigaction sa;
    int n, pick = -1, len = 0, done = 0;

    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_sigint;
    sigaction(SIGINT, &sa, NULL);
    g_report = fopen("rally_report3.txt", "w");
    say("rally_test3 (read-only)\n\n");

    n = usb_find(cams);
    for (int i = 0; i < n; i++) {
        say("%d: %s  (usb %04x:%04x)\n", i + 1, cams[i].name, cams[i].vid, cams[i].pid);
        if (strcasestr(cams[i].name, "rally")) pick = i;
    }
    if (argc > 1) pick = atoi(argv[1]) - 1;
    if (pick < 0 || pick >= n) { say("No Rally camera found.\n"); return 1; }
    if (!usb_open(pick)) return 1;
    const uint8_t *d = usb_config(&len);
    if (!d) { say("Could not read the camera's description.\n"); return 1; }
    uvc_parse(d, len, cams[pick].ifnum);
    if (!g_ct) { say("No lens controls found.\n"); return 1; }

    for (g_path = 0; g_path < 3; g_path++) {
        uint8_t b[2];
        if (uget(g_ct, 0x0B, GET_CUR, b, 2)) break;
    }
    if (g_path == 3) { say("macOS would not let the test talk to the camera (0x%08x).\n", g_err); return 1; }

    list_values();
    say("Readable values: %d\n", NV);
    say("\nLeave the camera where it is for now. Keep the remote handy.\n");

    take(0);
    say("Reading again in 5 seconds, to see which values change on their own...\n");
    pause_ms(5000);
    take(1);
    done = 2;
    if (step(2, "STEP 1: Use the remote's ARROWS to move the camera clearly left and up\n"
                "(a few seconds on each). Do not touch the zoom.")) done = 3;
    if (done == 3 && step(3, "STEP 2: Press your PRESET button on the remote and wait until it stops.")) done = 4;
    if (done == 4 && step(4, "STEP 3: Use the ARROWS again to move clearly right and down.")) done = 5;
    if (done == 5 && step(5, "STEP 4: Press the same PRESET button again and wait until it stops.")) done = 6;

    say("\n================ RESULTS ================\n");
    say("Snapshots:");
    for (int s = 0; s < done; s++) say("  %c=%s", 'A' + s, SNAME[s]);
    say("\n\nValues that changed by themselves (ignore these):\n");
    for (int i = 0; i < NV; i++)
        if (differs(0, 1, i)) { say("  %-16s", name(i)); hex(0, i); say(" ->"); hex(1, i); say("\n"); }

    say("\nValues that changed with movement or presets:\n");
    int any = 0;
    for (int i = 0; i < NV; i++) {
        if (differs(0, 1, i)) continue;
        int ch = 0;
        for (int s = 2; s < done; s++) ch |= differs(1, s, i) || differs(s - 1, s, i);
        if (!ch) continue;
        any = 1;
        say("  %s (%d bytes)\n", name(i), V[i].len);
        for (int s = 1; s < done; s++) { say("    %c", 'A' + s); hex(s, i); say("\n"); }
    }
    if (!any) say("  none\n");

    say("\nFull reading at start:\n");
    for (int i = 0; i < NV; i++) { say("  %-16s", name(i)); hex(0, i); say("\n"); }
    say("\nDone. Please send rally_report3.txt.\n");
    if (g_report) fclose(g_report);
    return 0;
}
