/*
 * Advisory cross-process USB lock (flock on usb.lock inside support dir).
 * Coordinates CLI, eSCL server (--watch-button), watch-button, and future GUI
 * because macOS IOUSBLib access is exclusive.
 */
#include "dse5400.h"
#include "usb_lock.h"

#include <errno.h>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

int dse5400_usb_lock(int nonblock, int *fd_out)
{
    if (fd_out) *fd_out = -1;
    char path[1024];
    if (dse5400_support_path("usb.lock", path, sizeof path) != 0)
        return EIO;

    int fd = open(path, O_CREAT | O_RDWR, 0644);
    if (fd < 0) return errno ? errno : EIO;

    int op = LOCK_EX | (nonblock ? LOCK_NB : 0);
    while (flock(fd, op) != 0) {
        if (errno == EINTR && !nonblock) continue;
        int err = errno ? errno : EIO;
        close(fd);
        return err;
    }

    if (fd_out) *fd_out = fd;
    else { flock(fd, LOCK_UN); close(fd); }
    return 0;
}

void dse5400_usb_unlock(int fd)
{
    if (fd >= 0) {
        flock(fd, LOCK_UN);
        close(fd);
    }
}
