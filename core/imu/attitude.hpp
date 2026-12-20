// SPDX-License-Identifier: GPL-2.0
#pragma once

#include <Eigen/Geometry>
#include <cstdint>

namespace motionlens {

using Vec3 = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;
constexpr double gravity = 9.80665;
constexpr double deg = 57.29577951308232;

struct Sample {
    std::int64_t ns;   // IIO CLOCK_BOOTTIME
    Vec3 a;            // specific force, m/s^2
    Vec3 w;            // angular rate, rad/s
};

struct Alignment {
    Vec3 bias;         // sensor axes, rad/s
    Quat q;            // sensor -> world (+Z up, initial yaw zero)
};

class Stationary {
public:
    explicit Stationary(int hz) : target_(3 * hz) {}
    bool add(const Sample& s);
    int count() const { return count_; }
    int target() const { return target_; }
    Alignment result() const;

private:
    void reset();
    const int target_;
    int count_ = 0;
    std::int64_t last_ = 0;
    Vec3 a_ = Vec3::Zero(), w_ = Vec3::Zero();
    double a2_ = 0, w2_ = 0;
};

class Attitude {
public:
    Attitude(const Alignment& initial, int hz, const Sample& last);
    bool update(const Sample& s);
    const Quat& orientation() const { return q_; }
    Vec3 rpy_degrees() const;

private:
    Quat q_;
    Vec3 bias_, prev_rate_;
    std::int64_t last_, gap_;
};

} // namespace motionlens
