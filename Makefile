KDIR ?= /lib/modules/$(shell uname -r)/build
IMU_DIR := $(CURDIR)/kernel/imu/iio
CFLAGS ?= -O2 -Wall -Wextra

.PHONY: all imu clean
all: imu tools/imu/iio_live kernel/dts/motionlens-imu.dtbo

imu:
	$(MAKE) -C $(KDIR) M=$(IMU_DIR) modules

tools/imu/iio_live: tools/imu/iio_live.c
	$(CC) $(CFLAGS) $< -o $@ $(shell pkg-config --cflags --libs libiio)

kernel/dts/motionlens-imu.dtbo: kernel/dts/motionlens-imu-overlay.dts
	dtc -@ -I dts -O dtb -o $@ $<

clean:
	$(MAKE) -C $(KDIR) M=$(IMU_DIR) clean
	$(RM) tools/imu/iio_live kernel/dts/motionlens-imu.dtbo
