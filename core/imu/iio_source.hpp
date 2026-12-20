// SPDX-License-Identifier: GPL-2.0
#pragma once

#include "attitude.hpp"
#include <iio.h>
#include <array>
#include <cerrno>
#include <memory>
#include <stdexcept>
#include <system_error>

namespace motionlens {

// libiio 0.x local backend. Keep the kernel's current range and sample rate.
class IioSource {
    std::unique_ptr<iio_context, decltype(&iio_context_destroy)>
        ctx_{iio_create_local_context(), iio_context_destroy};
    std::unique_ptr<iio_buffer, decltype(&iio_buffer_destroy)>
        buf_{nullptr, iio_buffer_destroy};
    std::array<iio_channel*, 7> ch_{};
    std::array<const char*, 7> first_{};
    ptrdiff_t stride_ = 0, bytes_ = 0, pos_ = 0;
    double acc_, gyro_;
    int hz_;
    const char* name_;

    static void check(int status, const char* what)
    {
        if (status < 0)
            throw std::system_error(-status, std::generic_category(), what);
    }

public:
    IioSource()
    {
        if (!ctx_)
            throw std::runtime_error("cannot open local IIO context");
        auto* dev = iio_context_find_device(ctx_.get(), "motionlens_mpu6500");
        if (!dev)
            dev = iio_context_find_device(ctx_.get(), "motionlens_mpu6050");
        if (!dev)
            throw std::runtime_error("run sudo ./tools/imu/switch.sh iio first");
        name_ = iio_device_get_name(dev);
        const char* names[] = {"accel_x", "accel_y", "accel_z", "anglvel_x",
                               "anglvel_y", "anglvel_z", "timestamp"};
        for (size_t i = 0; i < ch_.size(); ++i) {
            ch_[i] = iio_device_find_channel(dev, names[i], false);
            if (!ch_[i])
                throw std::runtime_error(names[i]);
            auto* fmt = iio_channel_get_data_format(ch_[i]);
            if (!fmt || fmt->length != (i == 6 ? 64u : 16u) || fmt->repeat > 1)
                throw std::runtime_error("unexpected IIO scan format");
            iio_channel_enable(ch_[i]);
        }
        long long rate;
        check(iio_device_attr_read_longlong(dev, "sampling_frequency", &rate), "rate");
        if (rate < 50 || rate > 500)
            throw std::runtime_error("unsupported sample rate");
        hz_ = static_cast<int>(rate);
        check(iio_channel_attr_read_double(ch_[0], "scale", &acc_), "accel scale");
        check(iio_channel_attr_read_double(ch_[3], "scale", &gyro_), "gyro scale");
        buf_.reset(iio_device_create_buffer(dev, hz_ / 25, false));
        if (!buf_)
            throw std::system_error(errno, std::generic_category(), "open IIO buffer");
    }
    int hz() const { return hz_; }
    const char* name() const { return name_; }

    Sample next()
    {
        if (pos_ >= bytes_) {
            bytes_ = iio_buffer_refill(buf_.get());
            check(bytes_, "IIO refill");
            stride_ = iio_buffer_step(buf_.get());
            if (!bytes_ || stride_ <= 0 || bytes_ % stride_)
                throw std::runtime_error("invalid IIO buffer");
            for (size_t i = 0; i < ch_.size(); ++i)
                first_[i] = static_cast<const char*>(iio_buffer_first(buf_.get(), ch_[i]));
            pos_ = 0;
        }
        Sample s;
        int16_t v[6];
        for (int i = 0; i < 6; ++i)
            iio_channel_convert(ch_[i], &v[i], first_[i] + pos_);
        iio_channel_convert(ch_[6], &s.ns, first_[6] + pos_);
        s.a = acc_ * Vec3(v[0], v[1], v[2]);
        s.w = gyro_ * Vec3(v[3], v[4], v[5]);
        pos_ += stride_;
        return s;
    }
};

} // namespace motionlens
