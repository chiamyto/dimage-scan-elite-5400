/* AirScan (eSCL) bridge for macOS Image Capture / Preview. */
#ifndef DSE5400_ESCL_H
#define DSE5400_ESCL_H

#include "dse5400.h"

typedef void (*dse5400_escl_log_fn)(const char *msg);

typedef struct {
    int port;               /* default 8090 */
    const char *name;       /* Bonjour service name */
    dse5400_film film;      /* initial film type */
    int localhost_only;     /* bind to loopback and advertise on this Mac only */
    int watch_button;       /* poll Quick Scan button (0xA1) under scanner_lock + usb.lock LOCK_NB */
    const char *button_cmd; /* optional shell command run when Quick Scan button is pressed */
    dse5400_escl_log_fn log;
    const void *icc;        /* scanner input profile for linear positives (MLTF5400p.icc) */
    size_t icc_len;
    const void *icc_n;      /* Nega Input profile for Minolta-processed colour negatives (MLTF5400n.icc) */
    size_t icc_n_len;
    /* shared mode: s == NULL; server opens USB scanner only while scanning/polling */
    void (*on_open)(dse5400 *s, void *ud);
    void *ud;
    int (*should_stop)(void *ud);
    void *stop_ud;
} dse5400_escl_options;

/* Runs until terminated. s: open scanner or NULL for shared mode. */
int dse5400_escl_serve(dse5400 *s, const dse5400_escl_options *o);

#endif
