/*
 * Advisory cross-process USB lock (flock on usb.lock inside support dir).
 * Coordinates CLI, eSCL server (--watch-button), watch-button, and future GUI
 * because macOS IOUSBLib access is exclusive.
 */
#ifndef DSE5400_USB_LOCK_H
#define DSE5400_USB_LOCK_H

/* Acquire LOCK_EX on dse5400_support_path("usb.lock").
 * If nonblock != 0, passes LOCK_NB and returns EWOULDBLOCK (positive) when
 * another process holds the lock.
 * Returns 0 on success (setting *fd_out >= 0), or a positive errno / negative
 * error code on failure (setting *fd_out = -1). */
int  dse5400_usb_lock(int nonblock, int *fd_out);

/* Release LOCK_UN and close fd (no-op if fd < 0). */
void dse5400_usb_unlock(int fd);

#endif
