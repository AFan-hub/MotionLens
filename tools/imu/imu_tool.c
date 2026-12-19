#define _POSIX_C_SOURCE 200809L

#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <inttypes.h>
#include <string.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <signal.h>
#include <poll.h>
#include <sys/epoll.h>
#include <sys/ioctl.h>

#include "mpu_uapi.h"

#define DEVICE "/dev/lab_mpu6050"

static volatile sig_atomic_t running = 1;

static void stop_handler(int signo)
{
    (void)signo;
    running = 0;
}

/* ========== 打印原始值和物理量 ========== */

static void print_sample(const struct mpu_sample *s)
{
    printf(
        "seq=%u | "
        "A=(%+.3f,%+.3f,%+.3f)g | "
        "G=(%+.2f,%+.2f,%+.2f)dps | "
        "T=%.2f C\n",
        s->seq,
        s->ax / 16384.0,
        s->ay / 16384.0,
        s->az / 16384.0,
        s->gx / 131.0,
        s->gy / 131.0,
        s->gz / 131.0,
        s->temp / 333.87 + 21.0
    );

    fflush(stdout);
}

/* ========== 查询内核统计 ========== */

static int show_stats(int fd)
{
    struct mpu_stats st = {0};

    if (ioctl(fd, MPU_GET_STATS, &st) < 0) {
        perror("MPU_GET_STATS");
        return -1;
    }

    printf("\n=== MPU6050 Statistics ===\n");
    printf("Produced: %" PRIu64 "\n",
           (uint64_t)st.produced);
    printf("Dropped : %" PRIu64 "\n",
           (uint64_t)st.dropped);
    printf("I2C Err : %" PRIu64 "\n",
           (uint64_t)st.i2c_errors);
    printf("Pending : %u\n", st.pending);
    printf("Capacity: %u\n", st.capacity);
    printf("Target period: %u ms\n",
           st.target_period_ms);
    printf("Online  : %u\n", st.online);

    return 0;
}

/* ========== 阻塞read ========== */

static int run_monitor(int fd)
{
    struct mpu_sample s;

    printf("Blocking read started.\n");
    printf("Move MPU6050. Ctrl+C to stop.\n");

    while (running) {
        ssize_t ret = read(fd, &s, sizeof(s));

        if (ret == (ssize_t)sizeof(s)) {
            print_sample(&s);
            continue;
        }

        if (ret < 0 && errno == EINTR)
            continue;

        if (ret < 0 && errno == ENODEV) {
            printf("Device disconnected.\n");
            break;
        }

        if (ret < 0)
            perror("read");
        else
            fprintf(stderr, "Unexpected read size\n");

        return -1;
    }

    return 0;
}

/* ========== 非阻塞read ========== */

static int run_nonblock(int fd)
{
    struct mpu_sample s;
    ssize_t ret;

    ret = read(fd, &s, sizeof(s));

    if (ret == (ssize_t)sizeof(s)) {
        printf("[PASS] Sample available\n");
        print_sample(&s);
        return 0;
    }

    if (ret < 0 && errno == EAGAIN) {
        printf("[PASS] No data: EAGAIN\n");
        return 0;
    }

    perror("nonblocking read");
    return -1;
}

/* ========== CSV表头 ========== */

static void csv_header(FILE *fp)
{
    fprintf(fp,
        "timestamp_ns,seq,"
        "ax_raw,ay_raw,az_raw,"
        "gx_raw,gy_raw,gz_raw,temp_raw,"
        "ax_g,ay_g,az_g,"
        "gx_dps,gy_dps,gz_dps,temp_c\n");
}

/* ========== 保存一条样本 ========== */

static void csv_sample(
    FILE *fp,
    const struct mpu_sample *s)
{
    fprintf(fp,
        "%" PRIu64 ",%u,"
        "%d,%d,%d,%d,%d,%d,%d,"
        "%.6f,%.6f,%.6f,"
        "%.6f,%.6f,%.6f,%.6f\n",
        (uint64_t)s->timestamp_ns,
        s->seq,
        (int)s->ax, (int)s->ay, (int)s->az,
        (int)s->gx, (int)s->gy, (int)s->gz,
        (int)s->temp,
        s->ax / 16384.0,
        s->ay / 16384.0,
        s->az / 16384.0,
        s->gx / 131.0,
        s->gy / 131.0,
        s->gz / 131.0,
        s->temp / 333.87 + 21.0
    );
}

/*
 * poll或epoll等待样本。
 * limit > 0时，记录指定数量后退出。
 * limit = -1时持续监控。
 */
static int run_events(
    int fd,
    int use_epoll,
    long limit,
    FILE *csv)
{
    int epfd = -1;
    long received = 0;
    uint32_t last_seq = 0;
    uint64_t first_time = 0;
    uint64_t last_time = 0;
    unsigned long gaps = 0;

    if (use_epoll) {
        struct epoll_event e = {0};

        epfd = epoll_create1(EPOLL_CLOEXEC);

        if (epfd < 0) {
            perror("epoll_create1");
            return -1;
        }

        e.events = EPOLLIN | EPOLLERR | EPOLLHUP;
        e.data.fd = fd;

        if (epoll_ctl(
                epfd, EPOLL_CTL_ADD, fd, &e) < 0) {
            perror("epoll_ctl");
            close(epfd);
            return -1;
        }
    }

    printf("%s event loop started.\n",
           use_epoll ? "epoll" : "poll");

    while (running &&
           (limit < 0 || received < limit)) {

        int ret;
        int revents = 0;

        if (use_epoll) {
            struct epoll_event ready;

            ret = epoll_wait(
                epfd, &ready, 1, 3000
            );

            if (ret > 0)
                revents = ready.events;

        } else {
            struct pollfd pfd = {
                .fd = fd,
                .events = POLLIN
            };

            ret = poll(&pfd, 1, 3000);

            if (ret > 0)
                revents = pfd.revents;
        }

        if (ret < 0) {
            if (errno == EINTR)
                continue;

            perror("event wait");
            break;
        }

        if (ret == 0) {
            printf("[TIMEOUT] No samples for 3s\n");
            continue;
        }

        if (revents & (POLLERR | POLLHUP)) {
            printf("[INFO] Device unavailable\n");
            break;
        }

        if (!(revents & POLLIN))
            continue;

        /* 一次唤醒后读尽当前可用样本 */
        while (running) {
            struct mpu_sample s;
            ssize_t n;

            n = read(fd, &s, sizeof(s));

            if (n < 0 && errno == EAGAIN)
                break;

            if (n < 0 && errno == EINTR)
                continue;

            if (n != (ssize_t)sizeof(s)) {
                if (n < 0)
                    perror("read");
                else
                    fprintf(stderr,
                        "Unexpected sample size\n");
                running = 0;
                break;
            }

            if (!first_time)
                first_time = s.timestamp_ns;

            last_time = s.timestamp_ns;

            if (last_seq && s.seq > last_seq + 1)
                gaps += s.seq - last_seq - 1;

            last_seq = s.seq;

            if (csv)
                csv_sample(csv, &s);

            received++;

            if (!csv)
                print_sample(&s);

            if (limit > 0 && received >= limit)
                break;
        }
    }

    if (epfd >= 0)
        close(epfd);

    if (csv) {
        if (fflush(csv) != 0)
            perror("fflush");

        printf("Captured: %ld samples\n", received);
        printf("Sequence gaps: %lu\n", gaps);

        if (received > 1 &&
            last_time > first_time) {
            double seconds =
                (last_time - first_time) / 1e9;

            printf("Duration: %.3f s\n", seconds);

            printf("Effective interval rate: %.2f Hz\n",
                (received - 1) / seconds);
        }
    }

    return received > 0 ? 0 : -1;
}

/* ========== 帮助信息 ========== */

static void usage(const char *name)
{
    fprintf(stderr,
        "Usage:\n"
        "  %s stats\n"
        "  %s flush\n"
        "  %s monitor\n"
        "  %s nonblock\n"
        "  %s poll\n"
        "  %s epoll\n"
        "  %s capture <count> <file.csv>\n",
        name, name, name, name,
        name, name, name);
}

int main(int argc, char **argv)
{
    int fd;
    int flags = O_RDONLY | O_NONBLOCK;
    int ret = -1;
    const char *cmd;
    FILE *csv = NULL;
    long limit = -1;

    if (argc < 2) {
        usage(argv[0]);
        return EXIT_FAILURE;
    }

    cmd = argv[1];

    if (!strcmp(cmd, "monitor"))
        flags = O_RDONLY;

    if (!strcmp(cmd, "flush") ||
        !strcmp(cmd, "capture"))
        flags = O_RDWR | O_NONBLOCK;

    if (!strcmp(cmd, "capture")) {
        char *endptr;

        if (argc != 4) {
            usage(argv[0]);
            return EXIT_FAILURE;
        }

        errno = 0;
        limit = strtol(argv[2], &endptr, 10);

        if (errno || *endptr ||
            limit < 2 || limit > 1000000) {
            fprintf(stderr,
                "Invalid sample count\n");
            return EXIT_FAILURE;
        }

        csv = fopen(argv[3], "w");

        if (!csv) {
            perror("fopen");
            return EXIT_FAILURE;
        }

        csv_header(csv);
    }

    fd = open(DEVICE, flags);

    if (fd < 0) {
        perror("open");
        if (csv)
            fclose(csv);
        return EXIT_FAILURE;
    }

    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);

    if (!strcmp(cmd, "stats")) {

        ret = show_stats(fd);

    } else if (!strcmp(cmd, "flush")) {

        ret = ioctl(fd, MPU_FLUSH, 0);

        if (ret == 0)
            printf("Queue flushed.\n");
        else
            perror("MPU_FLUSH");

    } else if (!strcmp(cmd, "monitor")) {

        ret = run_monitor(fd);

    } else if (!strcmp(cmd, "nonblock")) {

        ret = run_nonblock(fd);

    } else if (!strcmp(cmd, "poll")) {

        ret = run_events(fd, 0, -1, NULL);

    } else if (!strcmp(cmd, "epoll")) {

        ret = run_events(fd, 1, -1, NULL);

    } else if (!strcmp(cmd, "capture")) {

        /* 采集前清除历史排队记录 */
        if (ioctl(fd, MPU_FLUSH, 0) < 0) {
            perror("MPU_FLUSH");
        } else {
            ret = run_events(fd, 1, limit, csv);
        }

    } else {

        usage(argv[0]);
    }

    close(fd);

    if (csv) {
        if (fclose(csv) != 0) {
            perror("fclose");
            ret = -1;
        }
    }

    return ret == 0 ?
        EXIT_SUCCESS : EXIT_FAILURE;
}