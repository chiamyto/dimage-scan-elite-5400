/*
 * Transport abstraction for Minolta DiMAGE Scan Elite 5400 (USB 0686:400e).
 *
 * The original Mac OS X driver (MFSIOUsb.bundle, _MFSIOUsbExecCommand)
 * frames every SCSI-style command on the USB bulk pipes like this:
 *
 *   1. bulk-OUT : the CDB, always zero-padded to 10 bytes
 *   2. data     : bulk-OUT (host->scanner) or bulk-IN (scanner->host), optional
 *   3. bulk-IN  : one status byte (0 = GOOD, 2 = CHECK CONDITION, 8 = BUSY)
 *                 (for 0x400e, _TakeFeedBack reads bulk-IN, not interrupt-IN)
 */
#ifndef DSE5400_TRANSPORT_H
#define DSE5400_TRANSPORT_H

#include <stddef.h>
#include <stdint.h>

enum dse5400_dir { DSE5400_DIR_NONE = 0, DSE5400_DIR_IN = 1, DSE5400_DIR_OUT = 2 };

typedef struct dse5400_transport dse5400_transport;

struct dse5400_transport {
    /* Execute one command.  Returns 0 on transport success and stores the
     * scanner's status byte in *status; returns a negative value if the USB
     * exchange itself failed. */
    int  (*exec)(dse5400_transport *t, const uint8_t cdb[10], enum dse5400_dir dir,
                 void *data, size_t len, uint8_t *status);
    void (*close)(dse5400_transport *t);
    void *priv;
    int   lock_fd;          /* advisory flock fd released by close (-1 if unused) */
    char  description[128];
};

/* Minolta DiMAGE Scan Elite 5400 (Mark I, Model 2890, firmware "FS-V4"). */
#define DSE5400_USB_VID          0x0686
#define DSE5400_USB_PID          0x400e
#define DSE5400_FW_PRODUCT_ID    "FS-V4"
#define DSE5400_INQUIRY_PRODUCT  "MINOLTA FS-V4"
#define DSE5400_MODEL_NAME       "DiMAGE Scan Elite 5400"

dse5400_transport *dse5400_usb_open(char *err, size_t errlen);
/* Non-blocking USB open: sets errno = EWOULDBLOCK and returns NULL if usb.lock is held. */
dse5400_transport *dse5400_usb_open_nb(char *err, size_t errlen);
int dse5400_usb_present(void); /* scanner attached (does not open it) */
dse5400_transport *dse5400_sim_open(const char *firmware_path, char *err, size_t errlen);

#endif
