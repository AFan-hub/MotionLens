// SPDX-License-Identifier: GPL-2.0
// V4L2 single-plane MJPEG. Pipe: sequence monotonic_ns boottime_ns source bytes\n + JPEG.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

static int control(int fd, unsigned long op, void *arg)
{
    int ret;
    do ret = ioctl(fd, op, arg); while (ret < 0 && errno == EINTR);
    return ret;
}

static void fail(const char *what)
{
    perror(what);
    exit(EXIT_FAILURE);  // close releases the streaming queue
}

static int64_t now_ns(clockid_t clock)
{
    struct timespec t;
    if (clock_gettime(clock, &t)) fail("clock_gettime");
    return (int64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

// Read both clocks together; repeat if preempted. Recompute after suspend.
static int64_t boot_delta(void)
{
    for (int i = 0; i < 5; ++i) {
        int64_t start = now_ns(CLOCK_MONOTONIC);
        int64_t boot = now_ns(CLOCK_BOOTTIME);
        int64_t end = now_ns(CLOCK_MONOTONIC);
        if (end - start < 50000)
            return boot - (start + end) / 2;
    }
    errno = EAGAIN;
    fail("clock conversion");
    return 0;
}

int main(int argc, char **argv)
{
    if (argc != 4) return 2;
    unsigned width = atoi(argv[2]), height = atoi(argv[3]);
    int fd = open(argv[1], O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) fail("open USB camera");
    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    struct v4l2_format fmt = {.type = type};
    fmt.fmt.pix.width = width;
    fmt.fmt.pix.height = height;
    fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_MJPEG;
    fmt.fmt.pix.field = V4L2_FIELD_ANY;
    if (control(fd, VIDIOC_S_FMT, &fmt)) fail("VIDIOC_S_FMT");
    if (fmt.fmt.pix.pixelformat != V4L2_PIX_FMT_MJPEG ||
        fmt.fmt.pix.width != width || fmt.fmt.pix.height != height) {
        fprintf(stderr, "Unsupported MJPEG size %ux%u\n", width, height);
        return 1;
    }
    struct v4l2_streamparm parm = {.type = type};
    parm.parm.capture.timeperframe = (struct v4l2_fract){1, 30};
    if (control(fd, VIDIOC_S_PARM, &parm)) fail("VIDIOC_S_PARM");

    struct v4l2_requestbuffers req = {.count=4, .type=type, .memory=V4L2_MEMORY_MMAP};
    if (control(fd, VIDIOC_REQBUFS, &req)) fail("VIDIOC_REQBUFS");
    if (req.count < 2 || req.count > VIDEO_MAX_FRAME) return 1;
    unsigned char *data[VIDEO_MAX_FRAME];
    unsigned length[VIDEO_MAX_FRAME];
    for (unsigned i = 0; i < req.count; ++i) {
        struct v4l2_buffer b = {.type=type, .index=i, .memory=req.memory};
        if (control(fd, VIDIOC_QUERYBUF, &b)) fail("VIDIOC_QUERYBUF");
        length[i] = b.length;
        data[i] = mmap(NULL, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (data[i] == MAP_FAILED) fail("mmap");
        if (control(fd, VIDIOC_QBUF, &b)) fail("VIDIOC_QBUF");
    }
    if (control(fd, VIDIOC_STREAMON, &type)) fail("VIDIOC_STREAMON");
    struct pollfd wait = {.fd=fd, .events=POLLIN};
    for (;;) {
        int rc = poll(&wait, 1, 2500);
        if (rc < 0 && errno == EINTR) continue;
        if (rc <= 0 || !(wait.revents & POLLIN)) break;
        struct v4l2_buffer b = {.type=type, .memory=req.memory};
        if (control(fd, VIDIOC_DQBUF, &b)) {
            if (errno == EAGAIN) continue;
            fail("VIDIOC_DQBUF");
        }
        if (b.index >= req.count || b.bytesused > length[b.index]) return 1;
        if ((b.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) != V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC) {
            fprintf(stderr, "Expected monotonic V4L2 timestamps\n");
            return 1;
        }
        unsigned char *p = data[b.index];
        if (!(b.flags & V4L2_BUF_FLAG_ERROR) && b.bytesused > 4 &&
            p[0] == 0xff && p[1] == 0xd8) {
            long long ns = b.timestamp.tv_sec * 1000000000LL + b.timestamp.tv_usec * 1000LL;
            const char *src = (b.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK)
                              == V4L2_BUF_FLAG_TSTAMP_SRC_SOE ? "SOE" : "EOF";
            if (printf("%u %lld %lld %s %u\n", b.sequence, ns, ns + boot_delta(),
                       src, b.bytesused) < 0 ||
                fwrite(p, 1, b.bytesused, stdout) != b.bytesused || fflush(stdout))
                break;
        }
        if (control(fd, VIDIOC_QBUF, &b)) fail("VIDIOC_QBUF");
    }
    control(fd, VIDIOC_STREAMOFF, &type);
    for (unsigned i = 0; i < req.count; ++i) munmap(data[i], length[i]);
    close(fd);
    return 1;
}
