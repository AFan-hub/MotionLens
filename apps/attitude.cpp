// SPDX-License-Identifier: GPL-2.0
#include "imu/iio_source.hpp"
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <unistd.h>

using namespace motionlens;

static volatile std::sig_atomic_t stopping;
static void finish(int) { stopping = 1; }

static int run(int seconds)
{
    IioSource imu;
    const int hz = imu.hz();
    const bool tty = isatty(STDOUT_FILENO);
    std::printf("%s | %d Hz | keep still for 3 s at any angle | Ctrl+C to stop\n",
                imu.name(), hz);
    Stationary still(hz);
    std::optional<Attitude> filter;
    Vec3 bias = Vec3::Zero(), sum = Vec3::Zero();
    std::int64_t begin = 0, count = 0, gaps = 0, total = 0;
    while (!stopping) {
        const Sample s = imu.next();
        ++total;
        if (!filter) {
            if (!still.add(s)) {
                if (tty && total % (hz / 5) == 0) {
                    std::printf("\rCalibrating: %3d%%  Keep the IMU still.    ",
                                still.count() * 100 / still.target());
                    std::fflush(stdout);
                }
                if (total > 30 * hz) {
                    std::fprintf(stderr, "\nNo stable window. Hold still and retry.\n");
                    return 1;
                }
                continue;
            }
            const auto init = still.result();
            bias = init.bias;
            filter.emplace(init, hz, s);
            begin = s.ns;
            const Vec3 b = bias * deg;
            std::printf("\nGyro bias (deg/s): X %+.4f  Y %+.4f  Z %+.4f  [%d samples]\n",
                        b.x(), b.y(), b.z(), still.count());
            std::puts("   t(s)    Roll     Pitch    RelYaw  (deg)      Quaternion [w x y z]");
            continue;
        }
        if (!filter->update(s)) {
            ++gaps;
            continue;
        }
        const double t = (s.ns - begin) * 1e-9;
        sum += s.w - bias;
        ++count;
        if (count == 1 || count % (hz / 10) == 0) {
            const Vec3 r = filter->rpy_degrees();
            const auto& q = filter->orientation();
            std::printf("%s%7.2f  %+8.2f %+8.2f %+8.2f        %+.4f %+.4f %+.4f %+.4f%s",
                        tty ? "\r" : "", t, r.x(), r.y(), r.z(), q.w(), q.x(),
                        q.y(), q.z(), tty ? "" : "\n");
            std::fflush(stdout);
        }
        if (seconds && t >= seconds)
            break;
    }
    if (count) {
        const Vec3 w = sum * (deg / count);
        std::printf("\n%lld samples, %lld time gaps | mean corrected gyro (deg/s): "
                    "%+.4f %+.4f %+.4f\n", (long long)count, (long long)gaps,
                    w.x(), w.y(), w.z());
    }
    return 0;
}

int main(int argc, char** argv)
{
    int seconds = 0;
    if (argc > 1) {
        char* end;
        long n = std::strtol(argv[1], &end, 10);
        if (argc != 2 || *end || n < 1 || n > 86400) {
            std::fprintf(stderr, "Usage: %s [seconds_after_calibration]\n", argv[0]);
            return 2;
        }
        seconds = static_cast<int>(n);
    }
    std::signal(SIGINT, finish);
    std::signal(SIGTERM, finish);
    try {
        return run(seconds);
    } catch (const std::exception& e) {
        if (stopping)
            return 0;
        std::fprintf(stderr, "\n%s\n", e.what());
        return 1;
    }
}
