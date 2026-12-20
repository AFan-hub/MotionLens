// SPDX-License-Identifier: GPL-2.0
#include "attitude.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace motionlens {
using Eigen::AngleAxisd;

void Stationary::reset()
{
    count_ = 0;
    a_.setZero();
    w_.setZero();
    a2_ = w2_ = 0;
}

bool Stationary::add(const Sample& s)
{
    // Require consecutive samples. A constant, slow turn about gravity is
    // indistinguishable from bias on a six-axis device; keep the board still.
    if (last_ && (s.ns <= last_ || s.ns - last_ > 4500000000LL / target_))
        reset();
    last_ = s.ns;
    if (std::abs(s.a.norm() / gravity - 1) > 0.08 || s.w.norm() * deg > 8 ||
        (count_ && ((s.a - a_).norm() > 0.060 * gravity ||
                    (s.w - w_).norm() * deg > 1.8))) {
        reset();
        return false;
    }

    // Welford vector variance, bounded memory even at 500 Hz.
    ++count_;
    const Vec3 da = s.a - a_, dw = s.w - w_;
    a_ += da / count_;
    w_ += dw / count_;
    a2_ += da.dot(s.a - a_);
    w2_ += dw.dot(s.w - w_);
    if (count_ < target_)
        return false;
    if (std::sqrt(a2_ / count_) > 0.020 * gravity ||
        std::sqrt(w2_ / count_) * deg > 0.5) {
        reset();
        return false;
    }
    return true;
}

Alignment Stationary::result() const
{
    if (count_ != target_)
        throw std::logic_error("alignment incomplete");
    const double roll = std::atan2(a_.y(), a_.z());
    const double pitch = std::atan2(-a_.x(), std::hypot(a_.y(), a_.z()));
    return {w_, AngleAxisd(pitch, Vec3::UnitY()) * AngleAxisd(roll, Vec3::UnitX())};
}

Attitude::Attitude(const Alignment& initial, int hz, const Sample& last)
    : q_(initial.q), bias_(initial.bias), prev_rate_(last.w - bias_),
      last_(last.ns), gap_(2500000000LL / hz)
{
}

// Rotate in the local frame. The angle is speed times the actual IIO interval.
static void integrate(Quat& q, const Vec3& rate, double dt)
{
    const double speed = rate.norm();
    if (speed > 1e-12)
        q = (q * AngleAxisd(speed * dt, rate / speed)).normalized();
}

bool Attitude::update(const Sample& s)
{
    const auto elapsed = s.ns - last_;
    if (elapsed <= 0)
        return false;
    last_ = s.ns;
    const Vec3 current = s.w - bias_;
    const Vec3 rate = 0.5 * (prev_rate_ + current);
    prev_rate_ = current;
    if (elapsed > gap_)
        return false; // Don't extrapolate the last speed across missing data.

    // Predict to the accelerometer's time before comparing gravity directions.
    // Comparing a(t) with q(t-dt) would feed part of the real rotation back twice.
    const double dt = elapsed * 1e-9;
    integrate(q_, rate, dt);
    const double mag = s.a.norm();
    if (mag > 0.1 * gravity) {
        const Vec3 up = q_.conjugate() * Vec3::UnitZ();
        const Vec3 measured = s.a / mag;
        // Tilt feedback only. Reduce trust under translation or shock.
        const double trust = std::clamp((0.18 - std::abs(mag / gravity - 1)) / 0.14,
                                        0.0, 1.0);
        const double agreement = std::clamp((0.40 - (measured - up).norm()) / 0.30,
                                            0.0, 1.0);
        integrate(q_, 2.0 * trust * agreement * measured.cross(up), dt);
    }
    return true;
}

Vec3 Attitude::rpy_degrees() const
{
    // Intrinsic Z-Y-X Euler angles for display only; keep the quaternion for EIS.
    const Eigen::Matrix3d m = q_.toRotationMatrix();
    return deg * Vec3(std::atan2(m(2,1), m(2,2)),
                      std::atan2(-m(2,0), std::hypot(m(2,1), m(2,2))),
                      std::atan2(m(1,0), m(0,0)));
}

} // namespace motionlens
