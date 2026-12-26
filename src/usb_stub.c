/*
 * Non-Apple USB transport stub (Linux CI builds and simulator testing).
 */
#ifndef __APPLE__

#include "transport.h"
#include <errno.h>
#include <stdio.h>

int dse5400_usb_present(void)
{
    return 0;
}

dse5400_transport *dse5400_usb_open_nb(char *err, size_t errlen)
{
    if (err && errlen)
        snprintf(err, errlen, "USB hardware transport is macOS IOKit only (use --sim on Linux)");
    errno = ENODEV;
    return NULL;
}

dse5400_transport *dse5400_usb_open(char *err, size_t errlen)
{
    return dse5400_usb_open_nb(err, errlen);
}

#endif /* !__APPLE__ */
