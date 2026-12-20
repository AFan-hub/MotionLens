// SPDX-License-Identifier: GPL-2.0
// Private pipe protocol. Read 'c' to recalibrate, emit one JSON line per update.
#include "imu/iio_source.hpp"
#include <csignal>
#include <cstdio>
#include <optional>
#include <poll.h>
#include <unistd.h>

using namespace motionlens;

static volatile std::sig_atomic_t stopping;
static void finish(int) { stopping = 1; }

int main()
{
    std::signal(SIGINT, finish);
    std::signal(SIGTERM, finish);
    std::signal(SIGPIPE, SIG_IGN);
    // Wait until camera setup has finished before enabling the IMU FIFO.
    char start;
    if (read(STDIN_FILENO, &start, 1) != 1 || start != 's')
        return 1;
    unsigned epoch = 0;
    while (!stopping) try {
        IioSource imu;
        const int hz = imu.hz();
        std::optional<Stationary> still(std::in_place, hz);
        std::optional<Attitude> filter;
        Vec3 bias = Vec3::Zero();
        // Export the full-rate history. Only the legacy SSE endpoint decimates.
        unsigned segment = 0;
        while (!stopping) {
            const Sample s = imu.next();
            if (!filter) {
                if (still->add(s)) {
                    const auto init = still->result();
                    bias = init.bias;
                    filter.emplace(init, hz, s);
                }
            } else if (!filter->update(s)) {
                ++segment;  // Never interpolate across a skipped integration step.
                continue;
            }
            pollfd command{STDIN_FILENO, POLLIN, 0};
            if (poll(&command, 1, 0) > 0) {
                char c;
                if (read(STDIN_FILENO, &c, 1) != 1)
                    return 0;
                if (c == 'c') {
                    ++epoch;
                    filter.reset();
                    still.emplace(hz);
                }
            }
            std::printf("{\"ns\":%lld,\"segment\":%u,", (long long)s.ns, segment);
            std::printf("\"t\":%.3f,\"hz\":%d,\"sensor\":\"%s\",\"epoch\":%u,",
                        s.ns * 1e-6, hz, imu.name() + sizeof("motionlens_") - 1, epoch);
            if (!filter) {
                std::printf("\"progress\":%d}\n", 100 * still->count() / still->target());
            } else {
                const Quat& q = filter->orientation();
                const Vec3 g = (s.w - bias) * deg;
                std::printf("\"q\":[%.9f,%.9f,%.9f,%.9f],"
                            "\"g\":[%.4f,%.4f,%.4f],\"a\":[%.4f,%.4f,%.4f]}\n",
                            q.w(), q.x(), q.y(), q.z(), g.x(), g.y(), g.z(),
                            s.a.x(), s.a.y(), s.a.z());
            }
            if (std::fflush(stdout) || std::ferror(stdout))
                return 0;
        }
    } catch (const std::exception& e) {
        if (!stopping) {
            std::fprintf(stderr, "IMU: %s\n", e.what());
            ++epoch;
            pollfd input{STDIN_FILENO, 0, 0};
            if (poll(&input, 1, 2000) > 0)
                return 1;
        }
    }
}
