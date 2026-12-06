#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <stdint.h>
#include <linux/videodev2.h>

/* Kernel is 3.4: its struct v4l2_buffer is 68 bytes on 32-bit ARM, while the
 * modern distro headers produce 80 bytes. The ioctl number encodes the size,
 * so QUERYBUF/QBUF/DQBUF must use the old layout explicitly. */
struct old_v4l2_buffer {
    __u32 index;
    __u32 type;
    __u32 bytesused;
    __u32 flags;
    __u32 field;
    struct { int32_t tv_sec; int32_t tv_usec; } timestamp;
    struct v4l2_timecode timecode;
    __u32 sequence;
    __u32 memory;
    union { __u32 offset; unsigned long userptr; } m;
    __u32 length;
    __u32 input;
    __u32 reserved;
};
#define OLD_QUERYBUF _IOWR('V',  9, struct old_v4l2_buffer)
#define OLD_QBUF     _IOWR('V', 15, struct old_v4l2_buffer)
#define OLD_DQBUF    _IOWR('V', 17, struct old_v4l2_buffer)

static int xioctl(int fd, unsigned long req, void *arg) {
    int r;
    do { r = ioctl(fd, req, arg); } while (r == -1 && errno == EINTR);
    return r;
}

int main(int argc, char **argv) {
    const char *dev = argc > 1 ? argv[1] : "/dev/video0";
    const char *out = argc > 2 ? argv[2] : "/tmp/frame.mjpg";
    int want = argc > 3 ? atoi(argv[3]) : 30;

    fprintf(stderr, "old_buf=%zu new_buf=%zu\n", sizeof(struct old_v4l2_buffer), sizeof(struct v4l2_buffer));

    int fd = open(dev, O_RDWR);
    if (fd < 0) { perror("open"); return 1; }

    struct v4l2_capability cap;
    if (xioctl(fd, VIDIOC_QUERYCAP, &cap) < 0) { perror("QUERYCAP"); return 1; }
    fprintf(stderr, "driver=%s card=%s caps=0x%x\n", cap.driver, cap.card, cap.capabilities);

    struct v4l2_format fmt;
    memset(&fmt, 0, sizeof(fmt));
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_G_FMT, &fmt) < 0) { perror("G_FMT"); return 1; }
    fprintf(stderr, "current: %ux%u fmt=%.4s sizeimage=%u\n",
            fmt.fmt.pix.width, fmt.fmt.pix.height, (char*)&fmt.fmt.pix.pixelformat, fmt.fmt.pix.sizeimage);

    {
        struct v4l2_format hi; memset(&hi, 0, sizeof(hi));
        hi.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        hi.fmt.pix.width = 1920; hi.fmt.pix.height = 1080;
        hi.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
        hi.fmt.pix.field = V4L2_FIELD_NONE;
        if (xioctl(fd, VIDIOC_S_FMT, &hi) == 0) {
            fmt = hi;
            fprintf(stderr, "set: %ux%u fmt=%.4s sizeimage=%u\n",
                    fmt.fmt.pix.width, fmt.fmt.pix.height,
                    (char*)&fmt.fmt.pix.pixelformat, fmt.fmt.pix.sizeimage);
        } else perror("S_FMT 1080p");
    }

    struct v4l2_requestbuffers req;
    memset(&req, 0, sizeof(req));
    req.count = 4;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    req.memory = V4L2_MEMORY_MMAP;
    if (xioctl(fd, VIDIOC_REQBUFS, &req) < 0) { perror("REQBUFS"); return 1; }
    fprintf(stderr, "REQBUFS count=%u\n", req.count);

    unsigned char *ptrs[8]; size_t lens[8];
    for (unsigned i = 0; i < req.count && i < 8; i++) {
        struct old_v4l2_buffer b; memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP; b.index = i;
        if (xioctl(fd, OLD_QUERYBUF, &b) < 0) { perror("QUERYBUF"); return 1; }
        lens[i] = b.length;
        ptrs[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (ptrs[i] == MAP_FAILED) { perror("mmap"); return 1; }
        fprintf(stderr, "buf[%u] len=%u off=%u\n", i, b.length, b.m.offset);
        if (xioctl(fd, OLD_QBUF, &b) < 0) { perror("QBUF"); return 1; }
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(fd, VIDIOC_STREAMON, &type) < 0) { perror("STREAMON"); return 1; }

    unsigned char *last = NULL; size_t lastlen = 0;
    for (int n = 0; n < want; n++) {
        fd_set fds; FD_ZERO(&fds); FD_SET(fd, &fds);
        struct timeval tv = { .tv_sec = 3, .tv_usec = 0 };
        int sr = select(fd + 1, &fds, NULL, NULL, &tv);
        if (sr <= 0) { fprintf(stderr, "select timeout/CB at frame %d\n", n); break; }
        struct old_v4l2_buffer b; memset(&b, 0, sizeof(b));
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd, OLD_DQBUF, &b) < 0) { perror("DQBUF"); break; }
        if (b.bytesused > 0) {
            free(last);
            lastlen = b.bytesused;
            last = malloc(lastlen);
            memcpy(last, ptrs[b.index], lastlen);
        }
        if (n % 10 == 0) fprintf(stderr, "frame %d bytesused=%u flags=0x%x\n", n, b.bytesused, b.flags);
        if (xioctl(fd, OLD_QBUF, &b) < 0) { perror("QBUF2"); break; }
    }

    xioctl(fd, VIDIOC_STREAMOFF, &type);

    if (!last) { fprintf(stderr, "no frame\n"); return 1; }
    FILE *f = fopen(out, "wb");
    if (!f) { perror("fopen"); return 1; }
    fwrite(last, 1, lastlen, f);
    fclose(f);
    fprintf(stderr, "wrote %zu bytes to %s (fmt=%.4s)\n", lastlen, out, (char*)&fmt.fmt.pix.pixelformat);
    return 0;
}
