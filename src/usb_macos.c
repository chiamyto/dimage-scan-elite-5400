/*
 * IOKit user-space USB transport for the Minolta DiMAGE Scan Elite 5400
 * (Mark I, Model 2890, USB 0686:400e, firmware product id "FS-V4").
 *
 * Functional port of the PowerPC Mach-O bundle MFSIOUsb.bundle
 * (_MFSIOUsbInit / _FindUsbDevices / _MFSIOUsbExecCommand / _TakeFeedBack).
 * Coordinates cross-process exclusive access via advisory flock (usb.lock).
 */
#ifdef __APPLE__

#include "transport.h"
#include "usb_lock.h"

#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOCFPlugIn.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/usb/IOUSBLib.h>
#include <errno.h>
#include <mach/mach.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef IOUSBDeviceInterface320    **DevIf;
typedef IOUSBInterfaceInterface300 **IntfIf;

struct usb_priv {
    DevIf   dev;
    IntfIf  intf;
    UInt8   pipe_in, pipe_out, pipe_irq;
    UInt16  mps_in, mps_out;
};

/* Generous timeouts for 5400 dpi + Grain Dissolver + IR passes. */
#define CMD_TIMEOUT_MS     30000u
#define DATA_TIMEOUT_MS   180000u
#define STATUS_TIMEOUT_MS 240000u
#define CHUNK              (256u * 1024u)

static void set_err(char *err, size_t n, const char *fmt, kern_return_t kr)
{
    if (err && n) snprintf(err, n, fmt, kr);
}

static IOReturn recover_pipe(struct usb_priv *p, UInt8 pipe, IOReturn kr)
{
    if (kr == kIOUSBPipeStalled || kr == kIOUSBTransactionTimeout)
        (*p->intf)->ClearPipeStallBothEnds(p->intf, pipe);
    return kr;
}

static int usb_exec(dse5400_transport *t, const uint8_t cdb[10], enum dse5400_dir dir,
                    void *data, size_t len, uint8_t *status)
{
    struct usb_priv *p = t->priv;
    IOReturn kr;
    uint8_t cmd[10];
    memcpy(cmd, cdb, 10);

    /* 1. CDB (always 10 bytes on bulk-OUT) */
    kr = (*p->intf)->WritePipeTO(p->intf, p->pipe_out, cmd, 10, CMD_TIMEOUT_MS, CMD_TIMEOUT_MS);
    if (kr != kIOReturnSuccess) { recover_pipe(p, p->pipe_out, kr); return -1; }

    /* 2. data phase */
    if (dir == DSE5400_DIR_OUT && len) {
        uint8_t *b = data;
        size_t done = 0;
        while (done < len) {
            UInt32 n = (UInt32)((len - done) > CHUNK ? CHUNK : (len - done));
            kr = (*p->intf)->WritePipeTO(p->intf, p->pipe_out, b + done, n, DATA_TIMEOUT_MS, DATA_TIMEOUT_MS);
            if (kr != kIOReturnSuccess) { recover_pipe(p, p->pipe_out, kr); return -2; }
            done += n;
        }
    } else if (dir == DSE5400_DIR_IN && len) {
        uint8_t *b = data;
        size_t done = 0;
        while (done < len) {
            UInt32 n = (UInt32)((len - done) > CHUNK ? CHUNK : (len - done));
            kr = (*p->intf)->ReadPipeTO(p->intf, p->pipe_in, b + done, &n, DATA_TIMEOUT_MS, DATA_TIMEOUT_MS);
            if (kr != kIOReturnSuccess) { recover_pipe(p, p->pipe_in, kr); return -3; }
            if (n == 0) return -4;
            done += n;
            if (done < len && n % (p->mps_in ? p->mps_in : 512)) break;
        }
    }

    /* 3. status byte (_TakeFeedBack: 1 byte on bulk-IN) */
    uint8_t st = 0xff;
    UInt32 sn = 1;
    kr = (*p->intf)->ReadPipeTO(p->intf, p->pipe_in, &st, &sn, STATUS_TIMEOUT_MS, STATUS_TIMEOUT_MS);
    if (kr != kIOReturnSuccess || sn != 1) { recover_pipe(p, p->pipe_in, kr); return -5; }
    *status = st;
    return 0;
}

static void usb_close(dse5400_transport *t)
{
    if (!t) return;
    struct usb_priv *p = t->priv;
    if (p) {
        if (p->intf) {
            (*p->intf)->USBInterfaceClose(p->intf);
            (*p->intf)->Release(p->intf);
        }
        if (p->dev) {
            (*p->dev)->USBDeviceClose(p->dev);
            (*p->dev)->Release(p->dev);
        }
        free(p);
    }
    if (t->lock_fd >= 0) {
        dse5400_usb_unlock(t->lock_fd);
        t->lock_fd = -1;
    }
    free(t);
}

static IntfIf open_first_interface(DevIf dev, char *err, size_t errlen)
{
    IOUSBFindInterfaceRequest req = {
        .bInterfaceClass = kIOUSBFindInterfaceDontCare,
        .bInterfaceSubClass = kIOUSBFindInterfaceDontCare,
        .bInterfaceProtocol = kIOUSBFindInterfaceDontCare,
        .bAlternateSetting = kIOUSBFindInterfaceDontCare,
    };
    io_iterator_t it = 0;
    if ((*dev)->CreateInterfaceIterator(dev, &req, &it) != kIOReturnSuccess) {
        set_err(err, errlen, "CreateInterfaceIterator failed (0x%x)", 0);
        return NULL;
    }
    IntfIf intf = NULL;
    io_service_t svc;
    while (!intf && (svc = IOIteratorNext(it))) {
        IOCFPlugInInterface **plug = NULL;
        SInt32 score;
        kern_return_t kr = IOCreatePlugInInterfaceForService(svc, kIOUSBInterfaceUserClientTypeID,
                                                             kIOCFPlugInInterfaceID, &plug, &score);
        IOObjectRelease(svc);
        if (kr != kIOReturnSuccess || !plug) continue;
        (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(kIOUSBInterfaceInterfaceID300), (LPVOID *)&intf);
        (*plug)->Release(plug);
    }
    IOObjectRelease(it);
    if (!intf) set_err(err, errlen, "no USB interface found on scanner (0x%x)", 0);
    return intf;
}

int dse5400_usb_present(void)
{
    CFMutableDictionaryRef match = IOServiceMatching(kIOUSBDeviceClassName);
    if (!match) return 0;
    SInt32 vid = DSE5400_USB_VID, pid = DSE5400_USB_PID;
    CFNumberRef nv = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &vid);
    CFNumberRef np = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &pid);
    CFDictionarySetValue(match, CFSTR(kUSBVendorID), nv);
    CFDictionarySetValue(match, CFSTR(kUSBProductID), np);
    CFRelease(nv);
    CFRelease(np);
    io_iterator_t it = 0;
    if (IOServiceGetMatchingServices(MACH_PORT_NULL, match, &it) != KERN_SUCCESS) return 0;
    int n = 0;
    io_service_t svc;
    while ((svc = IOIteratorNext(it))) { n++; IOObjectRelease(svc); }
    IOObjectRelease(it);
    return n > 0;
}

static dse5400_transport *usb_open_impl(int nonblock, char *err, size_t errlen)
{
    int lock_fd = -1;
    int lr = dse5400_usb_lock(nonblock, &lock_fd);
    if (lr != 0) {
        if (err && errlen) {
            if (lr == EWOULDBLOCK)
                snprintf(err, errlen, "scanner USB lock is held by another process (busy)");
            else
                snprintf(err, errlen, "cannot acquire usb.lock (errno %d)", lr);
        }
        errno = lr > 0 ? lr : EIO;
        return NULL;
    }

    CFMutableDictionaryRef match = IOServiceMatching(kIOUSBDeviceClassName);
    if (!match) {
        dse5400_usb_unlock(lock_fd);
        set_err(err, errlen, "IOServiceMatching failed (0x%x)", 0);
        return NULL;
    }
    SInt32 vid = DSE5400_USB_VID, pid = DSE5400_USB_PID;
    CFNumberRef nv = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &vid);
    CFNumberRef np = CFNumberCreate(kCFAllocatorDefault, kCFNumberSInt32Type, &pid);
    CFDictionarySetValue(match, CFSTR(kUSBVendorID), nv);
    CFDictionarySetValue(match, CFSTR(kUSBProductID), np);
    CFRelease(nv);
    CFRelease(np);

    io_iterator_t it = 0;
    kern_return_t kr = IOServiceGetMatchingServices(MACH_PORT_NULL, match, &it);
    if (kr != KERN_SUCCESS) {
        dse5400_usb_unlock(lock_fd);
        set_err(err, errlen, "IOServiceGetMatchingServices failed (0x%x)", kr);
        return NULL;
    }

    DevIf dev = NULL;
    io_service_t svc;
    while (!dev && (svc = IOIteratorNext(it))) {
        IOCFPlugInInterface **plug = NULL;
        SInt32 score;
        kr = IOCreatePlugInInterfaceForService(svc, kIOUSBDeviceUserClientTypeID,
                                               kIOCFPlugInInterfaceID, &plug, &score);
        IOObjectRelease(svc);
        if (kr != kIOReturnSuccess || !plug) continue;
        (*plug)->QueryInterface(plug, CFUUIDGetUUIDBytes(kIOUSBDeviceInterfaceID320), (LPVOID *)&dev);
        (*plug)->Release(plug);
    }
    IOObjectRelease(it);
    if (!dev) {
        dse5400_usb_unlock(lock_fd);
        set_err(err, errlen, "DiMAGE Scan Elite 5400 (USB 0686:400e) not found%.0x", 0);
        errno = ENODEV;
        return NULL;
    }

    kr = (*dev)->USBDeviceOpen(dev);
    if (kr != kIOReturnSuccess) {
        (*dev)->Release(dev);
        dse5400_usb_unlock(lock_fd);
        set_err(err, errlen, "cannot open scanner (another app has it open?) IOReturn 0x%x", kr);
        errno = (kr == kIOReturnExclusiveAccess) ? EWOULDBLOCK : EIO;
        return NULL;
    }

    UInt8 cur = 0;
    (*dev)->GetConfiguration(dev, &cur);
    if (cur == 0) {
        IOUSBConfigurationDescriptorPtr cd = NULL;
        if ((*dev)->GetConfigurationDescriptorPtr(dev, 0, &cd) == kIOReturnSuccess && cd)
            (*dev)->SetConfiguration(dev, cd->bConfigurationValue);
    }

    IntfIf intf = open_first_interface(dev, err, errlen);
    if (!intf) {
        (*dev)->USBDeviceClose(dev);
        (*dev)->Release(dev);
        dse5400_usb_unlock(lock_fd);
        return NULL;
    }
    kr = (*intf)->USBInterfaceOpen(intf);
    if (kr != kIOReturnSuccess) {
        (*intf)->Release(intf);
        (*dev)->USBDeviceClose(dev);
        (*dev)->Release(dev);
        dse5400_usb_unlock(lock_fd);
        set_err(err, errlen, "cannot open scanner interface IOReturn 0x%x", kr);
        errno = (kr == kIOReturnExclusiveAccess) ? EWOULDBLOCK : EIO;
        return NULL;
    }

    struct usb_priv *p = calloc(1, sizeof *p);
    p->dev = dev;
    p->intf = intf;
    UInt8 nep = 0;
    (*intf)->GetNumEndpoints(intf, &nep);
    for (UInt8 i = 1; i <= nep; i++) {
        UInt8 direction, number, type, interval;
        UInt16 mps;
        if ((*intf)->GetPipeProperties(intf, i, &direction, &number, &type, &mps, &interval) != kIOReturnSuccess)
            continue;
        if (type == kUSBBulk && direction == kUSBIn && !p->pipe_in) { p->pipe_in = i; p->mps_in = mps; }
        else if (type == kUSBBulk && direction == kUSBOut && !p->pipe_out) { p->pipe_out = i; p->mps_out = mps; }
        else if (type == kUSBInterrupt && !p->pipe_irq) p->pipe_irq = i;
    }
    dse5400_transport *t = calloc(1, sizeof *t);
    t->priv = p;
    t->exec = usb_exec;
    t->close = usb_close;
    t->lock_fd = lock_fd;
    if (!p->pipe_in || !p->pipe_out) {
        set_err(err, errlen, "scanner has no bulk in/out pipe pair%.0x", 0);
        usb_close(t);
        return NULL;
    }
    snprintf(t->description, sizeof t->description,
             "USB %04x:%04x bulk-in %u (mps %u) bulk-out %u (mps %u)",
             DSE5400_USB_VID, DSE5400_USB_PID, p->pipe_in, p->mps_in, p->pipe_out, p->mps_out);
    return t;
}

dse5400_transport *dse5400_usb_open(char *err, size_t errlen)
{
    return usb_open_impl(0, err, errlen);
}

dse5400_transport *dse5400_usb_open_nb(char *err, size_t errlen)
{
    return usb_open_impl(1, err, errlen);
}

#endif /* __APPLE__ */
