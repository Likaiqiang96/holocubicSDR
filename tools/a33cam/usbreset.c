/* Reset a USB device through USBDEVFS_RESET (no unbind, hub stays up).
 * usage: usbreset /dev/bus/usb/001/004 */
#include <fcntl.h>
#include <stdio.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <linux/usbdevice_fs.h>

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "usage: %s /dev/bus/usb/BBB/DDD\n", argv[0]);
        return 1;
    }
    int fd = open(argv[1], O_WRONLY);
    if (fd < 0) {
        perror("open");
        return 1;
    }
    int r = ioctl(fd, USBDEVFS_RESET, 0);
    if (r < 0) perror("USBDEVFS_RESET");
    else printf("reset ok: %s\n", argv[1]);
    close(fd);
    return r < 0;
}
