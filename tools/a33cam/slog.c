/* Simple raw serial logger for the A33 bridge.
 *
 * A33 exposes the ESP32 CP2102 as a cdc_acm device (/dev/ttyACM0). Opening a
 * tty asserts DTR/RTS by default, and on this board those lines are wired to
 * EN/IO0: while DTR/RTS stay asserted the ESP32 is held in reset, so a plain
 * `cat`/`dd` shows nothing. This tool opens the port, clears the modem lines
 * (normal run mode) and then dumps everything it reads for N seconds.
 *
 * usage: slog [/dev/ttyACM0] [seconds]
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

static long long now_ms(void) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (long long)tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

int main(int argc, char **argv) {
    const char *dev = argc > 1 ? argv[1] : "/dev/ttyACM0";
    int secs = argc > 2 ? atoi(argv[2]) : 10;

    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        perror("open");
        return 1;
    }

    struct termios t;
    memset(&t, 0, sizeof(t));
    if (tcgetattr(fd, &t) == 0) {
        cfmakeraw(&t);
        int baud = argc > 4 ? atoi(argv[4]) : 115200;
        speed_t sp = baud == 2000000 ? B2000000 : baud == 921600 ? B921600 : baud == 460800 ? B460800 : baud == 230400 ? B230400 : baud == 57600 ? B57600 : baud == 9600 ? B9600 : B115200;
        cfsetispeed(&t, sp);
        cfsetospeed(&t, sp);
        t.c_cflag |= CLOCAL | CREAD;
        t.c_cflag &= ~CRTSCTS;
        t.c_cc[VMIN] = 0;
        t.c_cc[VTIME] = 1;
        tcsetattr(fd, TCSANOW, &t);
    }

    /* Release the auto-reset lines so the ESP32 leaves reset. */
    int bits = 0;
    int mrc = ioctl(fd, TIOCMGET, &bits);
    fprintf(stderr, "TIOCMGET rc=%d bits=0x%x\n", mrc, bits);

    if (argc > 3 && !strcmp(argv[3], "boot")) {
        /* Same sequence as serialbridge's esp_boot_normal(): EN low, IO0 high,
         * then EN high -> the ROM boots the app instead of download mode. */
        int b;
        b = 0; ioctl(fd, TIOCMBIC, &(int){TIOCM_DTR});
        b = TIOCM_RTS; ioctl(fd, TIOCMBIS, &b);
        usleep(120000);
        b = TIOCM_RTS; ioctl(fd, TIOCMBIC, &b);
        usleep(60000);
        fprintf(stderr, "boot pulse done\n");
    } else {
        bits &= ~(TIOCM_DTR | TIOCM_RTS);
        fprintf(stderr, "TIOCMSET rc=%d\n", ioctl(fd, TIOCMSET, &bits));
    }

    long long end = now_ms() + (long long)secs * 1000;
    long long t0 = now_ms();
    /* Optional command list, ';' separated; sent one by one after boot. */
    char cmds[4][96];
    int ncmds = 0;
    if (argc > 5) {
        char tmp[512];
        snprintf(tmp, sizeof(tmp), "%s", argv[5]);
        char *save = NULL;
        for (char *p = strtok_r(tmp, ";", &save); p && ncmds < 4; p = strtok_r(NULL, ";", &save))
            snprintf(cmds[ncmds++], sizeof(cmds[0]), "%s", p);
    }
    int sent = 0;
    char buf[512];
    long long total = 0;
    while (now_ms() < end) {
        ssize_t n = read(fd, buf, sizeof(buf));
        if (n > 0) {
            fwrite(buf, 1, (size_t)n, stdout);
            fflush(stdout);
            total += n;
        } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
            perror("read");
            break;
        } else {
            usleep(20000);
        }
        /* Send the next command once the app has finished booting. */
        long long dt = now_ms() - t0;
        if (sent < ncmds && dt > 3000 + 1500 * (long long)sent) {
            char line[128];
            int len = snprintf(line, sizeof(line), "%s\r\n", cmds[sent]);
            if (write(fd, line, len) == len) {
                fprintf(stderr, "[slog] sent '%s'\n", cmds[sent]);
                sent++;
            }
        }
    }
    fprintf(stderr, "\n[slog] %lld bytes\n", total);
    close(fd);
    return 0;
}
