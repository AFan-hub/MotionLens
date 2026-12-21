KDIR ?= /lib/modules/$(shell uname -r)/build
IMU_DIR := $(CURDIR)/kernel/imu/iio
CFLAGS ?= -O2 -Wall -Wextra

.PHONY: all imu clean
all: imu tools/imu/iio_live kernel/dts/motionlens-imu.dtbo apps/attitude apps/telemetry tools/camera/uvc_capture

imu:
	$(MAKE) -C $(KDIR) M=$(IMU_DIR) modules

tools/imu/iio_live: tools/imu/iio_live.c
	$(CC) $(CFLAGS) $< -o $@ $(shell pkg-config --cflags --libs libiio)

kernel/dts/motionlens-imu.dtbo: kernel/dts/motionlens-imu-overlay.dts
	dtc -@ -I dts -O dtb -o $@ $<

clean:
	$(MAKE) -C $(KDIR) M=$(IMU_DIR) clean
	$(RM) tools/imu/iio_live kernel/dts/motionlens-imu.dtbo apps/attitude apps/telemetry tools/camera/uvc_capture

apps/attitude apps/telemetry: apps/%: apps/%.cpp core/imu/attitude.cpp core/imu/attitude.hpp core/imu/iio_source.hpp
	$(CXX) -std=c++17 -O2 -Wall -Wextra $(CXXFLAGS) -Icore $(filter %.cpp,$^) -o $@ $(shell pkg-config --cflags --libs eigen3 libiio)
