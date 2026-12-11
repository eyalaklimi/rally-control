/*
 * RallyControl - menu bar app for a Logi Rally camera on macOS.
 *
 * Focus lock, zoom, and pan/tilt. Positions use the camera's own presets
 * (the same ones as the remote's preset buttons), through Logitech's
 * "peripheral" control unit, as Chromium and PTZControl do: selector 2,
 * value 3 = home, 3+N = save preset N, 11+N = go to preset N.
 * After a USB plug-in the camera homes; the app waits, then recalls the preset.
 *
 * "Focus on me": reads the camera's video, scores sharpness inside a circle in
 * the middle of the frame (where the user's face is), sweeps focus and locks
 * the sharpest value. Video is read only while the panel is open, during a
 * search, or (optional auto-refocus) while another app already uses the camera.
 *
 * Build with build.sh.
 */
#import <AVFoundation/AVFoundation.h>
#import <Cocoa/Cocoa.h>
#include <os/lock.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>
#include <stdatomic.h>
#include <sys/sysctl.h>

#define LOGI_VID 0x046d
#define RALLY_PID 0x0881

#define GET_CUR 0x81
#define GET_MIN 0x82
#define GET_MAX 0x83
#define SET_CUR 0x01

#define CT_FOCUS 0x06
#define CT_AUTOFOCUS 0x08
#define CT_ZOOM 0x0B
#define CT_PANTILT_REL 0x0E
#define XU_PANTILT_MODE 0x02

/* Logitech peripheral unit GUID {ffe52d21-8030-4e2c-82d9-f587d00540bd}, as stored on USB */
static const uint8_t PERIPH_GUID[16] = { 0x21, 0x2d, 0xe5, 0xff, 0x30, 0x80, 0x2c, 0x4e,
                                         0x82, 0xd9, 0xf5, 0x87, 0xd0, 0x05, 0x40, 0xbd };

/* ================================================================ state */

typedef struct {
    BOOL connected, busy;
    int fmin, fmax, fcur, af;
    int zmin, zmax, zcur;
    char status[96];
} CamState;

static dispatch_queue_t gq; /* every USB call runs here, in order */
static CamState S;          /* owned by gq; copied to the main thread */

static IOUSBInterfaceInterface190 **gIntf;
static IOUSBDeviceInterface187 **gDev;
static uint64_t gIntfID; /* registry id of the open interface */
static int gPath, gIfnum, gCT, gPeriph, gPanSpeed = 1, gTiltSpeed = 1;
static int gMoveAxis, gMoveDir; /* axis 0 pan, 1 tilt; dir 0 when idle */

static _Atomic int gPendingFocus = -1, gPendingZoom = -1;

static NSUserDefaults *D(void) { return [NSUserDefaults standardUserDefaults]; }

static void publish(void);

static void set_status(const char *s) {
    snprintf(S.status, sizeof S.status, "%s", s);
    publish();
}


/* ============================================================ USB layer */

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

static void *plugin_query(io_service_t s, CFUUIDRef client, CFUUIDRef iface) {
    IOCFPlugInInterface **plug = NULL;
    SInt32 score = 0;
    void *out = NULL;
    if (IOCreatePlugInInterfaceForService(s, client, kIOCFPlugInInterfaceID, &plug, &score) != KERN_SUCCESS || !plug)
        return NULL;
    (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(iface), (LPVOID *)&out);
    IODestroyPlugInInterface(plug);
    return out;
}

static IOReturn usb_ctrl(uint8_t type, uint8_t req, uint16_t val, uint16_t idx, void *data, uint16_t len) {
    IOUSBDevRequest r;
    IOReturn rc;
    if (!gIntf || !gDev) return kIOReturnNoDevice;
    memset(&r, 0, sizeof r);
    r.bmRequestType = type;
    r.bRequest = req;
    r.wValue = val;
    r.wIndex = idx;
    r.wLength = len;
    r.pData = data;
    if (gPath == 1) {
        rc = (*gDev)->DeviceRequest(gDev, &r);
    } else if (gPath == 2) {
        rc = (*gIntf)->USBInterfaceOpen(gIntf);
        if (rc != kIOReturnSuccess) return rc;
        rc = (*gIntf)->ControlRequest(gIntf, 0, &r);
        (*gIntf)->USBInterfaceClose(gIntf);
    } else {
        rc = (*gIntf)->ControlRequest(gIntf, 0, &r);
    }
    if (rc == kIOReturnSuccess && r.wLenDone != len) return kIOReturnUnderrun;
    return rc;
}

static BOOL uget(int sel, uint8_t req, uint8_t *b, int len) {
    memset(b, 0, (size_t)len);
    return usb_ctrl(0xA1, req, (uint16_t)(sel << 8), (uint16_t)(gCT << 8 | gIfnum), b, (uint16_t)len) == kIOReturnSuccess;
}

static BOOL uset(int sel, uint8_t *b, int len) {
    return usb_ctrl(0x21, SET_CUR, (uint16_t)(sel << 8), (uint16_t)(gCT << 8 | gIfnum), b, (uint16_t)len) == kIOReturnSuccess;
}

static BOOL get16(int sel, uint8_t req, int *v) {
    uint8_t b[2];
    if (!uget(sel, req, b, 2)) return NO;
    *v = b[0] | b[1] << 8;
    return YES;
}

static BOOL set16(int sel, int v) {
    uint8_t b[2] = { (uint8_t)v, (uint8_t)(v >> 8) };
    return uset(sel, b, 2);
}

static BOOL get_af(int *v) {
    uint8_t b[1];
    if (!uget(CT_AUTOFOCUS, GET_CUR, b, 1)) return NO;
    *v = b[0];
    return YES;
}

static BOOL set_af(int v) {
    uint8_t b[1] = { (uint8_t)v };
    return uset(CT_AUTOFOCUS, b, 1);
}

/* dir: +1, -1 or 0 (stop). Values are UVC's: pan +1 clockwise, tilt +1 up. */
static BOOL send_move(int axis, int dir) {
    uint8_t d = dir > 0 ? 0x01 : dir < 0 ? 0xFF : 0x00;
    uint8_t b[4] = { 0, (uint8_t)gPanSpeed, 0, (uint8_t)gTiltSpeed };
    b[axis ? 2 : 0] = d;
    return uset(CT_PANTILT_REL, b, 4);
}

/* value: 3 home, 3+N save preset N, 11+N go to preset N (N = 1..8) */
static BOOL pantilt_mode(int value) {
    uint8_t b[1] = { (uint8_t)value };
    if (!gPeriph) return NO;
    return usb_ctrl(0x21, SET_CUR, XU_PANTILT_MODE << 8, (uint16_t)(gPeriph << 8 | gIfnum), b, 1) == kIOReturnSuccess;
}

static void cam_close(void) {
    if (gIntf) (*gIntf)->Release(gIntf);
    if (gDev) (*gDev)->Release(gDev);
    gIntf = NULL;
    gDev = NULL;
    gIntfID = 0;
    gMoveDir = 0;
    S.connected = NO;
}

/* Finds the camera terminal in the configuration descriptor. */
static int find_ct(int ifnum) {
    UInt8 cur = 0, count = 0;
    IOUSBConfigurationDescriptorPtr cd = NULL;
    int ct = 0;
    gPeriph = 0;
    (*gDev)->GetConfiguration(gDev, &cur);
    (*gDev)->GetNumberOfConfigurations(gDev, &count);
    for (UInt8 i = 0; i < count; i++) {
        if ((*gDev)->GetConfigurationDescriptorPtr(gDev, i, &cd) != kIOReturnSuccess || !cd) continue;
        if (cd->bConfigurationValue != cur && count != 1) continue;
        const uint8_t *d = (const uint8_t *)cd;
        int len = d[2] | d[3] << 8, in = 0;
        for (int k = 0; k + 2 <= len && d[k] >= 2 && k + d[k] <= len; k += d[k]) {
            const uint8_t *p = d + k;
            if (p[1] == 4 && p[0] >= 9) in = p[2] == ifnum && p[5] == 14 && p[6] == 1;
            if (!in || p[1] != 0x24) continue;
            if (p[0] >= 8 && p[2] == 2 && (p[4] | p[5] << 8) == 0x0201) ct = p[3];
            if (p[0] >= 20 && p[2] == 6 && !memcmp(p + 4, PERIPH_GUID, 16)) gPeriph = p[3];
        }
    }
    return ct;
}

static BOOL cam_open(io_service_t intf) {
    io_service_t parent = 0;
    cam_close();
    gIntf = plugin_query(intf, kIOUSBInterfaceUserClientTypeID, kIOUSBInterfaceInterfaceID190);
    if (IORegistryEntryGetParentEntry(intf, kIOServicePlane, &parent) == KERN_SUCCESS) {
        gDev = plugin_query(parent, kIOUSBDeviceUserClientTypeID, kIOUSBDeviceInterfaceID187);
        IOObjectRelease(parent);
    }
    if (!gIntf || !gDev) { cam_close(); return NO; }
    gIfnum = prop_int(intf, CFSTR("bInterfaceNumber"));
    gCT = find_ct(gIfnum);
    if (!gCT) { cam_close(); return NO; }
    for (gPath = 0; gPath < 3; gPath++) {
        int v;
        if (get16(CT_ZOOM, GET_CUR, &v)) break;
    }
    if (gPath == 3) { cam_close(); return NO; }

    uint8_t b[4];
    if (uget(CT_PANTILT_REL, GET_MAX, b, 4)) {
        gPanSpeed = b[1] ? b[1] : 1;
        gTiltSpeed = b[3] ? b[3] : 1;
    }
    IORegistryEntryGetRegistryEntryID(intf, &gIntfID);
    if (!get16(CT_FOCUS, GET_MIN, &S.fmin)) S.fmin = 0;
    if (!get16(CT_FOCUS, GET_MAX, &S.fmax)) S.fmax = 255;
    if (!get16(CT_ZOOM, GET_MIN, &S.zmin)) S.zmin = 100;
    if (!get16(CT_ZOOM, GET_MAX, &S.zmax)) S.zmax = 1000;
    S.connected = YES;
    return YES;
}

static void read_now(void) {
    if (!S.connected) return;
    get16(CT_FOCUS, GET_CUR, &S.fcur);
    get16(CT_ZOOM, GET_CUR, &S.zcur);
    get_af(&S.af);
}

/* ======================================================= camera actions */
/* All of these run on gq. */

static void apply_focus(void) {
    if (!S.connected) return;
    if ([D() boolForKey:@"focusLocked"]) {
        int af = 1, cur = -1, want = (int)[D() integerForKey:@"focusValue"];
        if (!get_af(&af) || af) set_af(0);
        if (!get16(CT_FOCUS, GET_CUR, &cur) || abs(cur - want) > 2) set16(CT_FOCUS, want);
    } else {
        set_af(1);
    }
    read_now();
}

static void start_move(int axis, int dir) {
    if (!S.connected || S.busy) return;
    if (gMoveDir) return;
    if (!send_move(axis, dir)) return;
    gMoveAxis = axis;
    gMoveDir = dir;
}

static void stop_move(void) {
    if (!gMoveDir) return;
    send_move(gMoveAxis, 0);
    gMoveDir = 0;
}

static int preset_num(void) { return (int)[D() integerForKey:@"preset"]; }

static void go_preset(void) {
    char msg[96];
    if (!S.connected) return;
    S.busy = YES;
    snprintf(msg, sizeof msg, "Going to preset %d...", preset_num());
    set_status(msg);
    BOOL ok = pantilt_mode(11 + preset_num());
    sleep(4); /* let it arrive, then make sure focus is still ours */
    apply_focus();
    S.busy = NO;
    set_status(ok ? "Connected" : "The camera refused the preset command");
}

static void save_preset(void) {
    char msg[96];
    if (!S.connected) return;
    BOOL ok = pantilt_mode(3 + preset_num());
    snprintf(msg, sizeof msg, ok ? "Saved as preset %d in the camera" : "The camera refused to save preset %d",
             preset_num());
    set_status(msg);
}

static uint64_t boot_time(void) {
    struct timeval tv = { 0, 0 };
    size_t n = sizeof tv;
    int mib[2] = { CTL_KERN, KERN_BOOTTIME };
    sysctl(mib, 2, &tv, &n, NULL, 0);
    return (uint64_t)tv.tv_sec;
}

/* Called on gq for each newly seen video interface. */
static void camera_appeared(io_service_t intf) {
    if (prop_int(intf, CFSTR("idVendor")) != LOGI_VID || prop_int(intf, CFSTR("idProduct")) != RALLY_PID) return;
    BOOL ok = NO;
    set_status("Camera found, connecting...");
    for (int i = 0; i < 20 && !ok; i++) {
        ok = cam_open(intf);
        if (!ok) usleep(1000 * 1000);
    }
    if (!ok) { set_status("Camera found, but it would not respond"); return; }

    /* A new registry id or a new boot means the camera was just plugged in,
       so it is homing. Otherwise only this app restarted. */
    uint64_t boot = boot_time();
    BOOL fresh = [D() integerForKey:@"lastIntfID"] != (NSInteger)gIntfID ||
                 [D() integerForKey:@"lastBoot"] != (NSInteger)boot;
    [D() setInteger:(NSInteger)gIntfID forKey:@"lastIntfID"];
    [D() setInteger:(NSInteger)boot forKey:@"lastBoot"];

    if (!fresh) {
        apply_focus();
        set_status("Connected");
        return;
    }
    S.busy = YES;
    int wait = (int)[D() integerForKey:@"homingWait"];
    char msg[96];
    snprintf(msg, sizeof msg, "Waiting %d s for the camera to finish homing...", wait);
    set_status(msg);
    apply_focus(); /* focus early, it does not depend on homing */
    sleep((unsigned)wait);
    S.busy = NO;
    if ([D() boolForKey:@"autoRestore"]) go_preset();
    else { apply_focus(); set_status("Connected"); }
}

static void camera_gone(io_service_t intf) {
    uint64_t id = 0;
    IORegistryEntryGetRegistryEntryID(intf, &id);
    if (id && id == gIntfID) {
        cam_close();
        set_status("Camera not connected");
    }
}

static void on_added(void *ref, io_iterator_t it) {
    io_service_t s;
    (void)ref;
    while ((s = IOIteratorNext(it))) {
        if (!S.connected) camera_appeared(s);
        IOObjectRelease(s);
    }
}

static void on_removed(void *ref, io_iterator_t it) {
    io_service_t s;
    (void)ref;
    while ((s = IOIteratorNext(it))) {
        camera_gone(s);
        IOObjectRelease(s);
    }
}

static CFMutableDictionaryRef video_match(void) {
    CFMutableDictionaryRef m = IOServiceMatching("IOUSBHostInterface");
    int cls = 14, sub = 1;
    CFNumberRef a = CFNumberCreate(NULL, kCFNumberIntType, &cls), b = CFNumberCreate(NULL, kCFNumberIntType, &sub);
    CFDictionarySetValue(m, CFSTR("bInterfaceClass"), a);
    CFDictionarySetValue(m, CFSTR("bInterfaceSubClass"), b);
    CFRelease(a);
    CFRelease(b);
    return m;
}

static void start_watching(void) {
    static IONotificationPortRef port;
    __block io_iterator_t added = 0, removed = 0;
    port = IONotificationPortCreate(MACH_PORT_NULL);
    IONotificationPortSetDispatchQueue(port, gq);
    dispatch_async(gq, ^{
        set_status("Camera not connected");
        IOServiceAddMatchingNotification(port, kIOTerminatedNotification, video_match(), on_removed, NULL, &removed);
        on_removed(NULL, removed);
        IOServiceAddMatchingNotification(port, kIOFirstMatchNotification, video_match(), on_added, NULL, &added);
        on_added(NULL, added);
    });
}

/* Slider writes: only the latest value is sent. */
static void queue_value(_Atomic int *slot, int v, int sel) {
    if (atomic_exchange(slot, v) != -1) return;
    dispatch_async(gq, ^{
        int x = atomic_exchange(slot, -1);
        if (x >= 0 && S.connected) set16(sel, x);
    });
}


/* ============================================================ sharpness */
/* Filled from the video thread, read from gq and the main thread. */

static os_unfair_lock gSL = OS_UNFAIR_LOCK_INIT;
static double gEma, gWinSum, gRef;
static int gWinN;
static uint64_t gFrames;
static _Atomic int gCancel; /* set by the Cancel button during Focus on me */

/* Mean squared gradient inside a centered circle (diameter 30% of the frame
   height), divided by mean brightness squared so exposure changes matter less. */
static double frame_sharpness(CVPixelBufferRef pb) {
    double g = 0, m = 0;
    long n = 0;
    if (!pb || !CVPixelBufferIsPlanar(pb)) return -1;
    CVPixelBufferLockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
    const uint8_t *y = CVPixelBufferGetBaseAddressOfPlane(pb, 0);
    long w = (long)CVPixelBufferGetWidthOfPlane(pb, 0), h = (long)CVPixelBufferGetHeightOfPlane(pb, 0);
    long st = (long)CVPixelBufferGetBytesPerRowOfPlane(pb, 0);
    long r = h * 15 / 100, cx = w / 2, cy = h / 2;
    if (y) {
        for (long j = cy - r; j <= cy + r; j++) {
            if (j < 1 || j >= h - 1) continue;
            const uint8_t *row = y + j * st;
            long dy = j - cy;
            for (long i = cx - r; i <= cx + r; i++) {
                long dx = i - cx;
                if (i < 1 || i >= w - 1 || dx * dx + dy * dy > r * r) continue;
                int gx = row[i + 1] - row[i - 1], gy = row[i + st] - row[i - st];
                g += gx * gx + gy * gy;
                m += row[i];
                n++;
            }
        }
    }
    CVPixelBufferUnlockBaseAddress(pb, kCVPixelBufferLock_ReadOnly);
    if (!n) return -1;
    m /= n;
    return 100.0 * (g / n) / (m * m + 1.0);
}

static void sharp_add(double v) {
    os_unfair_lock_lock(&gSL);
    gEma = gFrames ? gEma * 0.85 + v * 0.15 : v;
    gWinSum += v;
    gWinN++;
    gFrames++;
    os_unfair_lock_unlock(&gSL);
}

static void sharp_clear(void) {
    os_unfair_lock_lock(&gSL);
    gEma = gWinSum = 0;
    gWinN = 0;
    gFrames = 0;
    os_unfair_lock_unlock(&gSL);
}

static void sharp_window_start(void) {
    os_unfair_lock_lock(&gSL);
    gWinSum = 0;
    gWinN = 0;
    os_unfair_lock_unlock(&gSL);
}

static double sharp_window(void) {
    os_unfair_lock_lock(&gSL);
    double v = gWinN ? gWinSum / gWinN : -1;
    os_unfair_lock_unlock(&gSL);
    return v;
}

static double sharp_now(uint64_t *frames) {
    os_unfair_lock_lock(&gSL);
    double v = gEma;
    if (frames) *frames = gFrames;
    os_unfair_lock_unlock(&gSL);
    return v;
}

static double sharp_ref(void) {
    os_unfair_lock_lock(&gSL);
    double v = gRef;
    os_unfair_lock_unlock(&gSL);
    return v;
}

static void sharp_set_ref(double v) {
    os_unfair_lock_lock(&gSL);
    gRef = v;
    os_unfair_lock_unlock(&gSL);
}

/* Sets focus, lets the lens and the video catch up, then averages a few frames. */
static double measure_at(int f) {
    char msg[96];
    set16(CT_FOCUS, f);
    S.fcur = f; /* the panel follows the search */
    snprintf(msg, sizeof msg, "Focusing on you... trying %d", f);
    set_status(msg);
    usleep(300 * 1000);
    sharp_window_start();
    usleep(250 * 1000);
    return sharp_window();
}

#define CANCELLED() (atomic_load(&gCancel))

/* Puts the saved focus back after a cancelled search. */
static BOOL focus_cancelled(int saved) {
    char msg[96];
    set16(CT_FOCUS, saved);
    read_now();
    S.busy = NO;
    snprintf(msg, sizeof msg, "Cancelled - focus back to %d", saved);
    set_status(msg);
    return NO;
}

/* Runs on gq. The video must already be running. Returns NO if no video came
   or the search was cancelled (then the saved focus is put back). */
static BOOL focus_on_me(void) {
    uint64_t frames = 0;
    int lo = S.fmin, hi = S.fmax > S.fmin ? S.fmax : 255, f0 = (int)[D() integerForKey:@"focusValue"];
    int saved = f0;
    if (!S.connected) return NO;
    atomic_store(&gCancel, 0);
    S.busy = YES;
    set_status("Waiting for video (allow camera access if asked)...");
    for (int i = 0; i < 150 && !CANCELLED(); i++) {
        sharp_now(&frames);
        if (frames >= 5) break;
        usleep(100 * 1000);
    }
    if (CANCELLED()) return focus_cancelled(saved);
    if (frames < 5) {
        S.busy = NO;
        set_status("No video from the camera - check camera access");
        return NO;
    }
    set_status("Focusing on you...");
    set_af(0);
    get16(CT_FOCUS, GET_CUR, &f0);

    /* coarse sweep around the current value, extended while it keeps improving */
    int bf = f0;
    double best = -1;
    int a = f0 - 40 < lo ? lo : f0 - 40, b = f0 + 40 > hi ? hi : f0 + 40;
    for (int f = a; f <= b; f += 10) {
        if (CANCELLED()) return focus_cancelled(saved);
        double v = measure_at(f);
        if (v > best) { best = v; bf = f; }
    }
    for (int dir = -1; dir <= 1; dir += 2) {
        int edge = dir < 0 ? a : b;
        if (bf != edge) continue;
        for (int k = 0, f = edge + dir * 10; k < 10 && f >= lo && f <= hi; k++, f += dir * 10) {
            if (CANCELLED()) return focus_cancelled(saved);
            double v = measure_at(f);
            if (v <= best) break;
            best = v;
            bf = f;
        }
    }
    /* fine sweep */
    int c = bf;
    for (int f = c - 8; f <= c + 8; f += 2) {
        if (f < lo || f > hi || f == c) continue;
        if (CANCELLED()) return focus_cancelled(saved);
        double v = measure_at(f);
        if (v > best) { best = v; bf = f; }
    }
    set16(CT_FOCUS, bf);
    [D() setInteger:bf forKey:@"focusValue"];
    [D() setBool:YES forKey:@"focusLocked"];
    usleep(300 * 1000);
    sharp_window_start();
    usleep(400 * 1000);
    double ref = sharp_window();
    sharp_set_ref(ref > 0 ? ref : best);
    [D() setDouble:sharp_ref() forKey:@"sharpRef"];
    read_now();
    S.busy = NO;
    char msg[96];
    S.fcur = bf;
    snprintf(msg, sizeof msg, "Focused on you: %d (saved)", bf);
    set_status(msg);
    return YES;
}

/* ================================================================== UI */

@interface HoldButton : NSButton
@property (copy) void (^onDown)(void);
@property (copy) void (^onUp)(void);
@end

@implementation HoldButton
- (void)mouseDown:(NSEvent *)e {
    if (!self.enabled) return;
    self.highlighted = YES;
    if (self.onDown) self.onDown();
    for (;;) {
        NSEvent *ev = [self.window nextEventMatchingMask:NSEventMaskLeftMouseUp | NSEventMaskLeftMouseDragged];
        if (ev.type == NSEventTypeLeftMouseUp) break;
    }
    self.highlighted = NO;
    if (self.onUp) self.onUp();
}
@end


/* Reads the Rally's video without changing its format. use/unuse count users. */
@interface Eye : NSObject <AVCaptureVideoDataOutputSampleBufferDelegate>
@property (strong) AVCaptureSession *session;
@property (strong) dispatch_queue_t q;
@property int users;
@property BOOL denied;
- (void)use;
- (void)unuse;
- (void)tick;
@end

static AVCaptureDevice *find_rally(void) {
    NSArray<AVCaptureDeviceType> *types;
    if (@available(macOS 14.0, *)) types = @[ AVCaptureDeviceTypeExternal ];
    else {
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
        types = @[ AVCaptureDeviceTypeExternalUnknown ];
#pragma clang diagnostic pop
    }
    AVCaptureDeviceDiscoverySession *ds = [AVCaptureDeviceDiscoverySession
        discoverySessionWithDeviceTypes:types mediaType:AVMediaTypeVideo position:AVCaptureDevicePositionUnspecified];
    for (AVCaptureDevice *d in ds.devices) {
        if ([d.modelID containsString:@"VendorID_1133 ProductID_2177"] ||
            [d.localizedName rangeOfString:@"Rally" options:NSCaseInsensitiveSearch].location != NSNotFound)
            return d;
    }
    return nil;
}

@implementation Eye

- (instancetype)init {
    if ((self = [super init])) self.q = dispatch_queue_create("rally.video", DISPATCH_QUEUE_SERIAL);
    return self;
}

- (void)use {
    if (self.users++ == 0) [self start];
}

- (void)unuse {
    if (self.users > 0 && --self.users == 0) [self stop];
}

- (void)start {
    AVAuthorizationStatus st = [AVCaptureDevice authorizationStatusForMediaType:AVMediaTypeVideo];
    if (st == AVAuthorizationStatusNotDetermined) {
        [AVCaptureDevice requestAccessForMediaType:AVMediaTypeVideo completionHandler:^(BOOL ok) {
            dispatch_async(dispatch_get_main_queue(), ^{
                if (self.users > 0 && !self.session) [self start];
            });
        }];
        return;
    }
    self.denied = st != AVAuthorizationStatusAuthorized;
    if (self.denied || self.session) return;
    AVCaptureDevice *d = find_rally();
    if (!d) return;
    AVCaptureDeviceInput *in = [AVCaptureDeviceInput deviceInputWithDevice:d error:nil];
    if (!in) return;
    /* Leave the camera's current format alone (Zoom may be using it): remember
       it, and put it back if joining the session changed it. */
    AVCaptureDeviceFormat *fmt = d.activeFormat;
    CMTime minDur = d.activeVideoMinFrameDuration;
    AVCaptureSession *s = [[AVCaptureSession alloc] init];
    [s beginConfiguration];
    if (![s canAddInput:in]) { [s commitConfiguration]; return; }
    [s addInput:in];
    if (d.activeFormat != fmt && [d lockForConfiguration:nil]) {
        d.activeFormat = fmt;
        d.activeVideoMinFrameDuration = minDur;
        [d unlockForConfiguration];
    }
    AVCaptureVideoDataOutput *o = [[AVCaptureVideoDataOutput alloc] init];
    o.alwaysDiscardsLateVideoFrames = YES;
    o.videoSettings = @{ (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange) };
    [o setSampleBufferDelegate:self queue:self.q];
    if ([s canAddOutput:o]) [s addOutput:o];
    [s commitConfiguration];
    self.session = s;
    sharp_clear();
    dispatch_async(dispatch_get_global_queue(QOS_CLASS_USER_INITIATED, 0), ^{ [s startRunning]; });
}

- (void)stop {
    AVCaptureSession *s = self.session;
    self.session = nil;
    if (s) dispatch_async(dispatch_get_global_queue(QOS_CLASS_UTILITY, 0), ^{ [s stopRunning]; });
}

/* Called every few seconds: restarts video after an unplug or an error. */
- (void)tick {
    if (self.users > 0 && (!self.session || !self.session.running)) {
        [self stop];
        [self start];
    }
}

- (void)captureOutput:(AVCaptureOutput *)o didOutputSampleBuffer:(CMSampleBufferRef)sb
       fromConnection:(AVCaptureConnection *)c {
    double v = frame_sharpness(CMSampleBufferGetImageBuffer(sb));
    if (v >= 0) sharp_add(v);
}

@end

@interface App : NSObject <NSApplicationDelegate, NSMenuDelegate, NSPopoverDelegate>
@property (strong) NSStatusItem *item;
@property (strong) NSPopover *pop;
@property (strong) NSTextField *status, *focusLabel, *zoomLabel, *savedLabel;
@property (strong) NSSlider *focusSlider, *zoomSlider;
@property (strong) NSButton *saveFocus, *disclose, *gearButton;
@property (strong) NSStackView *root, *more;
@property (strong) NSMutableArray<NSControl *> *needCamera;
@property (strong) NSMenu *gear;
@property (strong) Eye *eye;
@property (strong) NSTextField *sharpLabel;
@property (strong) NSLevelIndicator *sharpBar;
@property (strong) NSButton *focusMe;
@property (strong) NSTimer *uiTimer;
@property double lowSince, lastSearch;
@property BOOL watching, searching;
@property (copy) NSString *lastStatus;
@property double statusAt;
- (void)show:(CamState)s;
@end

static App *gApp;
static _Atomic int gEditing; /* focus moved but not saved; the guard leaves it alone */

static void publish(void) {
    CamState s = S;
    dispatch_async(dispatch_get_main_queue(), ^{ [gApp show:s]; });
}

static NSTextField *label(NSString *t, CGFloat size, BOOL bold) {
    NSTextField *l = [NSTextField labelWithString:t];
    l.font = bold ? [NSFont boldSystemFontOfSize:size] : [NSFont systemFontOfSize:size];
    return l;
}

static NSImage *sym(NSString *name) { return [NSImage imageWithSystemSymbolName:name accessibilityDescription:name]; }

#define W 240

@implementation App

- (void)applicationDidFinishLaunching:(NSNotification *)n {
    /* only one copy at a time */
    for (NSRunningApplication *r in [NSRunningApplication runningApplicationsWithBundleIdentifier:NSBundle.mainBundle.bundleIdentifier ?: @""])
        if (r.processIdentifier != NSProcessInfo.processInfo.processIdentifier) { [NSApp terminate:nil]; return; }
    [D() registerDefaults:@{
        @"focusLocked" : @YES, @"focusValue" : @111, @"homingWait" : @10, @"autoRestore" : @YES,
        @"revPan" : @NO, @"revTilt" : @NO, @"preset" : @1, @"showMore" : @NO, @"autoRefocus" : @NO,
        @"sharpRef" : @0
    }];
    sharp_set_ref([D() doubleForKey:@"sharpRef"]);
    self.eye = [[Eye alloc] init];
    /* first run: open at login, which the gear menu can turn off */
    if (![D() boolForKey:@"loginSetUp"]) {
        if (![self loginEnabled]) [self toggleLogin:nil];
        [D() setBool:YES forKey:@"loginSetUp"];
    }
    self.needCamera = [NSMutableArray array];
    self.item = [[NSStatusBar systemStatusBar] statusItemWithLength:NSSquareStatusItemLength];
    self.item.button.image = sym(@"web.camera");
    self.item.button.target = self;
    self.item.button.action = @selector(toggle:);

    /* The panel has a fixed width; the stack is pinned inside a container so the
       popover never sizes itself from an unlaid-out view. */
    NSView *box = [[NSView alloc] initWithFrame:NSMakeRect(0, 0, W + 28, 100)];
    NSView *stack = [self buildView];
    stack.translatesAutoresizingMaskIntoConstraints = NO;
    [box addSubview:stack];
    [NSLayoutConstraint activateConstraints:@[
        [stack.leadingAnchor constraintEqualToAnchor:box.leadingAnchor],
        [stack.trailingAnchor constraintEqualToAnchor:box.trailingAnchor],
        [stack.topAnchor constraintEqualToAnchor:box.topAnchor],
        [stack.bottomAnchor constraintEqualToAnchor:box.bottomAnchor],
        [box.widthAnchor constraintEqualToConstant:W + 28],
    ]];
    NSViewController *vc = [[NSViewController alloc] init];
    vc.view = box;
    self.pop = [[NSPopover alloc] init];
    self.pop.contentViewController = vc;
    self.pop.behavior = NSPopoverBehaviorTransient;
    self.pop.delegate = self;
    [self fitPopover];

    [NSTimer scheduledTimerWithTimeInterval:3 repeats:YES block:^(NSTimer *t) {
        dispatch_async(gq, ^{
            if (S.connected && !S.busy && !gMoveDir && !atomic_load(&gEditing) && [D() boolForKey:@"focusLocked"])
                apply_focus();
        });
        [self watch];
        [self.eye tick];
    }];
    [[[NSWorkspace sharedWorkspace] notificationCenter] addObserverForName:NSWorkspaceDidWakeNotification object:nil
        queue:nil usingBlock:^(NSNotification *x) { dispatch_async(gq, ^{ apply_focus(); publish(); }); }];
    start_watching();
}

- (NSView *)buildView {
    __weak App *me = self;
    NSStackView *v = [[NSStackView alloc] init];
    self.root = v;
    v.orientation = NSUserInterfaceLayoutOrientationVertical;
    v.alignment = NSLayoutAttributeLeading;
    v.spacing = 8;
    v.edgeInsets = NSEdgeInsetsMake(12, 14, 12, 14);

    /* focus */
    self.gear = [[NSMenu alloc] init];
    self.gear.delegate = self;
    self.gearButton = [NSButton buttonWithImage:sym(@"gearshape") target:self action:@selector(showGear:)];
    self.gearButton.bordered = NO;
    self.focusLabel = label(@"Focus", 13, YES);
    NSStackView *head = [NSStackView stackViewWithViews:@[ self.focusLabel, [NSView new], self.gearButton ]];
    [head.widthAnchor constraintEqualToConstant:W].active = YES;
    [v addArrangedSubview:head];

    self.focusSlider = [NSSlider sliderWithValue:111 minValue:0 maxValue:255 target:self action:@selector(focusMoved:)];
    self.focusSlider.continuous = YES;
    [self.focusSlider.widthAnchor constraintEqualToConstant:W].active = YES;
    [v addArrangedSubview:self.focusSlider];

    /* -- - + ++ : 10 or 1 step; they repeat while held */
    NSButton *(^fb)(NSString *, int) = ^NSButton *(NSString *t, int step) {
        NSButton *b = [NSButton buttonWithTitle:t target:me action:@selector(focusStep:)];
        b.tag = step;
        b.continuous = YES;
        [b setPeriodicDelay:0.35 interval:0.12];
        [b.widthAnchor constraintEqualToConstant:38].active = YES;
        [me.needCamera addObject:b];
        return b;
    };
    self.saveFocus = [NSButton buttonWithTitle:@"Save" target:self action:@selector(saveFocusValue:)];
    self.saveFocus.keyEquivalent = @"\r";
    self.saveFocus.enabled = NO;
    NSStackView *row = [NSStackView stackViewWithViews:@[
        fb(@"--", -10), fb(@"-", -1), fb(@"+", 1), fb(@"++", 10), [NSView new], self.saveFocus
    ]];
    row.spacing = 4;
    [row.widthAnchor constraintEqualToConstant:W].active = YES;
    [v addArrangedSubview:row];
    self.focusMe = [NSButton buttonWithTitle:@"Focus on me" target:self action:@selector(focusOnMe:)];
    self.sharpLabel = label(@"Sharpness  -", 11, NO);
    self.sharpLabel.alignment = NSTextAlignmentRight;
    NSStackView *fr = [NSStackView stackViewWithViews:@[ self.focusMe, [NSView new], self.sharpLabel ]];
    [fr.widthAnchor constraintEqualToConstant:W].active = YES;
    [v addArrangedSubview:fr];
    self.sharpBar = [[NSLevelIndicator alloc] init];
    self.sharpBar.levelIndicatorStyle = NSLevelIndicatorStyleContinuousCapacity;
    self.sharpBar.minValue = 0;
    self.sharpBar.maxValue = 120;
    self.sharpBar.warningValue = 85;
    self.sharpBar.criticalValue = 70;
    [self.sharpBar.widthAnchor constraintEqualToConstant:W].active = YES;
    [self.sharpBar.heightAnchor constraintEqualToConstant:8].active = YES;
    [v addArrangedSubview:self.sharpBar];
    self.status = label(@"", 11, NO);
    self.status.textColor = NSColor.secondaryLabelColor;
    [v addArrangedSubview:self.status];

    /* collapsible: position and zoom */
    self.disclose = [NSButton buttonWithTitle:@"" target:self action:@selector(toggleMore:)];
    self.disclose.bezelStyle = NSBezelStyleDisclosure;
    [self.disclose setButtonType:NSButtonTypePushOnPushOff];
    self.disclose.state = [D() boolForKey:@"showMore"] ? NSControlStateValueOn : NSControlStateValueOff;
    NSTextField *dl = label(@"Position and zoom", 11, NO);
    dl.textColor = NSColor.secondaryLabelColor;
    [dl addGestureRecognizer:[[NSClickGestureRecognizer alloc] initWithTarget:self action:@selector(toggleMoreLabel:)]];
    [v addArrangedSubview:[NSStackView stackViewWithViews:@[ self.disclose, dl ]]];

    NSStackView *m = [[NSStackView alloc] init];
    self.more = m;
    m.orientation = NSUserInterfaceLayoutOrientationVertical;
    m.alignment = NSLayoutAttributeLeading;
    m.spacing = 8;

    self.zoomLabel = label(@"Zoom", 12, NO);
    [m addArrangedSubview:self.zoomLabel];
    NSSlider *zs = [NSSlider sliderWithValue:100 minValue:100 maxValue:1000 target:self action:@selector(zoomMoved:)];
    zs.continuous = YES;
    self.zoomSlider = zs;
    [zs.widthAnchor constraintEqualToConstant:W].active = YES;
    [m addArrangedSubview:zs];
    [self.needCamera addObject:zs];

    HoldButton *(^arrow)(NSString *, int, int) = ^HoldButton *(NSString *img, int axis, int dir) {
        HoldButton *b = [HoldButton buttonWithImage:sym(img) target:nil action:nil];
        b.bezelStyle = NSBezelStyleRegularSquare;
        [b.widthAnchor constraintEqualToConstant:40].active = YES;
        [b.heightAnchor constraintEqualToConstant:28].active = YES;
        b.onDown = ^{
            int d = dir;
            if ([D() boolForKey:axis ? @"revTilt" : @"revPan"]) d = -d;
            dispatch_async(gq, ^{ start_move(axis, d); });
        };
        b.onUp = ^{ dispatch_async(gq, ^{ stop_move(); }); };
        [me.needCamera addObject:b];
        return b;
    };
    NSGridView *pad = [NSGridView gridViewWithViews:@[
        @[ [NSView new], arrow(@"chevron.up", 1, 1), [NSView new] ],
        @[ arrow(@"chevron.left", 0, -1), [NSView new], arrow(@"chevron.right", 0, 1) ],
        @[ [NSView new], arrow(@"chevron.down", 1, -1), [NSView new] ],
    ]];
    pad.rowSpacing = 4;
    pad.columnSpacing = 4;
    NSStackView *padRow = [NSStackView stackViewWithViews:@[ [NSView new], pad, [NSView new] ]];
    padRow.distribution = NSStackViewDistributionEqualCentering;
    [padRow.widthAnchor constraintEqualToConstant:W].active = YES;
    [m addArrangedSubview:padRow];

    NSButton *go = [NSButton buttonWithTitle:@"Go to preset" target:self action:@selector(goSaved:)];
    NSButton *save = [NSButton buttonWithTitle:@"Save as preset" target:self action:@selector(savePos:)];
    [self.needCamera addObjectsFromArray:@[ go, save ]];
    NSStackView *pr = [NSStackView stackViewWithViews:@[ go, [NSView new], save ]];
    [pr.widthAnchor constraintEqualToConstant:W].active = YES;
    [m addArrangedSubview:pr];
    self.savedLabel = label(@"", 10, NO);
    self.savedLabel.textColor = NSColor.secondaryLabelColor;
    [m addArrangedSubview:self.savedLabel];

    [v addArrangedSubview:m];
    m.hidden = ![D() boolForKey:@"showMore"];
    [self.needCamera addObject:self.focusSlider];
    return v;
}

- (void)fitPopover {
    NSView *box = self.pop.contentViewController.view;
    [box layoutSubtreeIfNeeded];
    NSSize sz = NSMakeSize(W + 28, box.fittingSize.height);
    box.frameSize = sz;
    self.pop.contentSize = sz;
}

- (void)toggleMore:(NSButton *)b {
    BOOL on = b.state == NSControlStateValueOn;
    [D() setBool:on forKey:@"showMore"];
    self.more.hidden = !on;
    [self fitPopover];
}

- (void)toggleMoreLabel:(id)g {
    self.disclose.state = self.disclose.state == NSControlStateValueOn ? NSControlStateValueOff : NSControlStateValueOn;
    [self toggleMore:self.disclose];
}

- (void)toggle:(id)sender {
    if (self.pop.shown) { [self.pop performClose:nil]; return; }
    [self fitPopover];
    [self.pop showRelativeToRect:self.item.button.bounds ofView:self.item.button preferredEdge:NSRectEdgeMinY];
    [self.pop.contentViewController.view.window makeKeyWindow];
    dispatch_async(dispatch_get_main_queue(), ^{ [self fitPopover]; });
    dispatch_async(gq, ^{ read_now(); publish(); });
    [self.eye use];
    [self.uiTimer invalidate];
    self.uiTimer = [NSTimer scheduledTimerWithTimeInterval:0.25 target:self selector:@selector(showSharpness)
                                                  userInfo:nil repeats:YES];
    [self showSharpness];
}

/* Sharpness relative to the value just after the last "Focus on me" or Save
   (100% = as sharp as then). Before any reference it shows the raw score. */
- (void)showSharpness {
    uint64_t frames = 0;
    if (NSDate.timeIntervalSinceReferenceDate - self.statusAt > 5 && self.statusAt > 0) {
        self.statusAt = 0;
        publish(); /* let the status line fall back to "Locked at N" */
    }
    double v = sharp_now(&frames), ref = sharp_ref();
    if (self.eye.denied) {
        self.sharpLabel.stringValue = @"Camera access off";
        self.sharpBar.doubleValue = 0;
    } else if (!frames) {
        self.sharpLabel.stringValue = @"Sharpness  -";
        self.sharpBar.doubleValue = 0;
    } else if (ref > 0) {
        double pct = 100.0 * v / ref;
        self.sharpLabel.stringValue = [NSString stringWithFormat:@"Sharpness  %.0f%%", pct];
        self.sharpBar.doubleValue = pct > 120 ? 120 : pct;
    } else {
        self.sharpLabel.stringValue = [NSString stringWithFormat:@"Sharpness  %.1f", v];
        self.sharpBar.doubleValue = 0;
    }
}

/* Auto-refocus: only while another app (a call) already uses the camera, so this
   app never turns the camera on by itself. Refocuses after 6 s below 70%. */
- (void)watch {
    AVCaptureDevice *d = [D() boolForKey:@"autoRefocus"] && S.connected ? find_rally() : nil;
    BOOL want = d && d.inUseByAnotherApplication && !self.eye.denied;
    if (want != self.watching) {
        self.watching = want;
        if (want) [self.eye use]; else [self.eye unuse];
        self.lowSince = 0;
    }
    if (!want || S.busy || atomic_load(&gEditing)) return;
    uint64_t frames = 0;
    double v = sharp_now(&frames), ref = sharp_ref(), now = NSDate.timeIntervalSinceReferenceDate;
    if (frames < 30 || ref <= 0 || v >= 0.7 * ref) { self.lowSince = 0; return; }
    if (!self.lowSince) { self.lowSince = now; return; }
    if (now - self.lowSince > 6 && now - self.lastSearch > 30) {
        self.lowSince = 0;
        [self focusOnMe:nil];
    }
}

- (void)focusOnMe:(id)sender {
    if (self.searching) { /* the button reads Cancel during a search */
        atomic_store(&gCancel, 1);
        self.focusMe.enabled = NO;
        return;
    }
    self.searching = YES;
    self.focusMe.title = @"Cancel";
    self.lastSearch = NSDate.timeIntervalSinceReferenceDate;
    atomic_store(&gEditing, 0);
    self.saveFocus.enabled = NO;
    [self.eye use];
    dispatch_async(gq, ^{
        focus_on_me();
        dispatch_async(dispatch_get_main_queue(), ^{
            self.searching = NO;
            [self.eye unuse];
            publish();
        });
    });
}

/* Closing without Save puts the saved focus back. */
- (void)popoverDidClose:(NSNotification *)n {
    [self.uiTimer invalidate];
    self.uiTimer = nil;
    [self.eye unuse];
    if (!atomic_exchange(&gEditing, 0)) return;
    self.saveFocus.enabled = NO;
    dispatch_async(gq, ^{ apply_focus(); publish(); });
}

- (void)show:(CamState)s {
    BOOL locked = [D() boolForKey:@"focusLocked"], editing = atomic_load(&gEditing);
    /* A new message (e.g. "Focused on you: 96") stays up for 5 s, then the
       line goes back to the current state. */
    NSString *msg = [NSString stringWithUTF8String:s.status];
    double now = NSDate.timeIntervalSinceReferenceDate;
    if (![msg isEqualToString:self.lastStatus ?: @""]) { self.lastStatus = msg; self.statusAt = now; }
    if (!s.connected || s.busy || now - self.statusAt < 5) self.status.stringValue = msg;
    else if (editing) self.status.stringValue = @"Not saved yet";
    else self.status.stringValue = locked
        ? [NSString stringWithFormat:@"Locked at %ld", (long)[D() integerForKey:@"focusValue"]] : @"Autofocus on";
    BOOL on = s.connected && !s.busy;
    for (NSControl *c in self.needCamera) c.enabled = on;
    self.focusMe.title = self.searching ? @"Cancel" : @"Focus on me";
    self.focusMe.enabled = s.connected && (!s.busy || self.searching);
    self.item.button.appearsDisabled = !s.connected;
    if (s.connected) {
        self.focusSlider.minValue = s.fmin;
        self.focusSlider.maxValue = s.fmax;
        BOOL idle = NSEvent.pressedMouseButtons == 0;
        self.zoomSlider.minValue = s.zmin;
        self.zoomSlider.maxValue = s.zmax;
        if (atomic_load(&gPendingZoom) == -1 && idle) self.zoomSlider.intValue = s.zcur;
        if (self.searching && s.busy)
            self.focusSlider.intValue = s.fcur; /* show each value Focus on me tries */
        else if (!editing && atomic_load(&gPendingFocus) == -1 && idle)
            self.focusSlider.intValue = locked ? (int)[D() integerForKey:@"focusValue"] : s.fcur;
    }
    self.focusLabel.stringValue = [NSString stringWithFormat:@"Focus  %d", self.focusSlider.intValue];
    self.zoomLabel.stringValue = [NSString stringWithFormat:@"Zoom  %d", self.zoomSlider.intValue];
    self.savedLabel.stringValue = [NSString stringWithFormat:@"Camera preset %ld (same as the remote's button)",
                                   (long)[D() integerForKey:@"preset"]];
}

- (void)focusStep:(NSButton *)b {
    int v = self.focusSlider.intValue + (int)b.tag;
    int lo = (int)self.focusSlider.minValue, hi = (int)self.focusSlider.maxValue;
    self.focusSlider.intValue = v < lo ? lo : v > hi ? hi : v;
    [self focusMoved:self.focusSlider];
}

- (void)focusMoved:(NSSlider *)s {
    if (!atomic_exchange(&gEditing, 1)) dispatch_async(gq, ^{ set_af(0); });
    self.saveFocus.enabled = YES;
    self.status.stringValue = @"Not saved yet";
    self.focusLabel.stringValue = [NSString stringWithFormat:@"Focus  %d", s.intValue];
    queue_value(&gPendingFocus, s.intValue, CT_FOCUS);
}

- (void)saveFocusValue:(id)sender {
    uint64_t frames = 0;
    double v = sharp_now(&frames);
    if (frames > 10 && v > 0) {
        sharp_set_ref(v); /* this focus is the new 100% */
        [D() setDouble:v forKey:@"sharpRef"];
    }
    [D() setInteger:self.focusSlider.intValue forKey:@"focusValue"];
    [D() setBool:YES forKey:@"focusLocked"];
    atomic_store(&gEditing, 0);
    self.saveFocus.enabled = NO;
    dispatch_async(gq, ^{ apply_focus(); publish(); });
}

- (void)toggleAutofocus:(id)sender {
    [D() setBool:![D() boolForKey:@"focusLocked"] forKey:@"focusLocked"];
    atomic_store(&gEditing, 0);
    self.saveFocus.enabled = NO;
    dispatch_async(gq, ^{ apply_focus(); publish(); });
}

- (void)zoomMoved:(NSSlider *)s {
    self.zoomLabel.stringValue = [NSString stringWithFormat:@"Zoom  %d", s.intValue];
    queue_value(&gPendingZoom, s.intValue, CT_ZOOM);
}

- (void)savePos:(id)sender {
    [self.pop performClose:nil];
    NSAlert *a = [[NSAlert alloc] init];
    a.messageText = [NSString stringWithFormat:@"Replace camera preset %ld?", (long)[D() integerForKey:@"preset"]];
    a.informativeText = @"The camera's current pan, tilt and zoom become this preset. "
                        @"The remote's button for it will go here too.";
    [a addButtonWithTitle:@"Replace"];
    [a addButtonWithTitle:@"Cancel"];
    [NSApp activateIgnoringOtherApps:YES];
    if ([a runModal] != NSAlertFirstButtonReturn) return;
    dispatch_async(gq, ^{ save_preset(); });
}

- (void)goSaved:(id)sender {
    dispatch_async(gq, ^{ go_preset(); });
}

/* ---------------------------------------------------------- gear menu */

- (void)showGear:(NSButton *)b {
    [self.gear popUpMenuPositioningItem:nil atLocation:NSMakePoint(0, b.bounds.size.height + 4) inView:b];
}

- (NSMenuItem *)add:(NSString *)t action:(SEL)a state:(BOOL)on to:(NSMenu *)m {
    NSMenuItem *i = [m addItemWithTitle:t action:a keyEquivalent:@""];
    i.target = self;
    i.state = on ? NSControlStateValueOn : NSControlStateValueOff;
    return i;
}

- (void)menuNeedsUpdate:(NSMenu *)m {
    [m removeAllItems];
    [self add:@"Open at login" action:@selector(toggleLogin:) state:[self loginEnabled] to:m];
    [self add:@"Use autofocus instead" action:@selector(toggleAutofocus:) state:![D() boolForKey:@"focusLocked"] to:m];
    [self add:@"Refocus on me when I move (during calls)" action:@selector(toggleAutoRefocus:)
        state:[D() boolForKey:@"autoRefocus"] to:m];
    [m addItem:[NSMenuItem separatorItem]];
    NSMenuItem *pm = [m addItemWithTitle:@"Camera preset" action:nil keyEquivalent:@""];
    NSMenu *ps = [[NSMenu alloc] init];
    for (int k = 1; k <= 8; k++) {
        NSMenuItem *i = [self add:[NSString stringWithFormat:@"Preset %d", k] action:@selector(setPreset:)
                            state:[D() integerForKey:@"preset"] == k to:ps];
        i.tag = k;
    }
    pm.submenu = ps;
    [self add:@"Go to preset after plug-in" action:@selector(toggleAuto:)
        state:[D() boolForKey:@"autoRestore"] to:m];
    NSMenuItem *w = [m addItemWithTitle:@"Wait for homing" action:nil keyEquivalent:@""];
    NSMenu *sub = [[NSMenu alloc] init];
    for (NSNumber *s in @[ @5, @10, @15, @20, @30 ]) {
        NSMenuItem *i = [self add:[NSString stringWithFormat:@"%@ seconds", s] action:@selector(setWait:)
                            state:[D() integerForKey:@"homingWait"] == s.integerValue to:sub];
        i.tag = s.integerValue;
    }
    w.submenu = sub;
    [m addItem:[NSMenuItem separatorItem]];
    [self add:@"Reverse left/right buttons" action:@selector(toggleRevPan:) state:[D() boolForKey:@"revPan"] to:m];
    [self add:@"Reverse up/down buttons" action:@selector(toggleRevTilt:) state:[D() boolForKey:@"revTilt"] to:m];
    [m addItem:[NSMenuItem separatorItem]];
    [self add:@"Quit RallyControl" action:@selector(quit:) state:NO to:m];
}

- (void)toggleAutoRefocus:(id)s { [D() setBool:![D() boolForKey:@"autoRefocus"] forKey:@"autoRefocus"]; }
- (void)toggleAuto:(id)s { [D() setBool:![D() boolForKey:@"autoRestore"] forKey:@"autoRestore"]; }
- (void)toggleRevPan:(id)s { [D() setBool:![D() boolForKey:@"revPan"] forKey:@"revPan"]; }
- (void)toggleRevTilt:(id)s { [D() setBool:![D() boolForKey:@"revTilt"] forKey:@"revTilt"]; }
- (void)setPreset:(NSMenuItem *)i { [D() setInteger:i.tag forKey:@"preset"]; publish(); }
- (void)setWait:(NSMenuItem *)i { [D() setInteger:i.tag forKey:@"homingWait"]; }
- (void)quit:(id)s { dispatch_sync(gq, ^{ stop_move(); }); [NSApp terminate:nil]; }

/* Login item: a LaunchAgent, which works for an app that is not notarized. */
- (NSString *)agentPath {
    return [NSHomeDirectory() stringByAppendingPathComponent:@"Library/LaunchAgents/com.improv.rallycontrol.plist"];
}

- (BOOL)loginEnabled { return [[NSFileManager defaultManager] fileExistsAtPath:[self agentPath]]; }

- (void)toggleLogin:(id)s {
    NSString *p = [self agentPath];
    if ([self loginEnabled]) {
        [[NSFileManager defaultManager] removeItemAtPath:p error:nil];
        return;
    }
    NSDictionary *plist = @{
        @"Label" : @"com.improv.rallycontrol",
        @"ProgramArguments" : @[ NSBundle.mainBundle.executablePath ],
        @"RunAtLoad" : @YES,
        @"LimitLoadToSessionType" : @"Aqua",
    };
    [[NSFileManager defaultManager] createDirectoryAtPath:[p stringByDeletingLastPathComponent]
                              withIntermediateDirectories:YES attributes:nil error:nil];
    [plist writeToURL:[NSURL fileURLWithPath:p] error:nil];
}

- (void)applicationWillTerminate:(NSNotification *)n {
    dispatch_sync(gq, ^{ stop_move(); });
}

@end

int main(int argc, const char **argv) {
    @autoreleasepool {
        gq = dispatch_queue_create("rally.usb", DISPATCH_QUEUE_SERIAL);
        NSApplication *app = [NSApplication sharedApplication];
        app.activationPolicy = NSApplicationActivationPolicyAccessory;
        gApp = [App new];
        app.delegate = gApp;
        [app run];
    }
    return 0;
}
