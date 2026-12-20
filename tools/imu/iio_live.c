// SPDX-License-Identifier: GPL-2.0
/* Six axes plus reconstructed BOOTTIME, via libiio 0.x. */
#include <errno.h>
#include <iio.h>
#include <inttypes.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static volatile sig_atomic_t stop;

static void finish(int sig)
{
	(void)sig;
	stop = 1;
}

static int capture(struct iio_device *dev, int hz, int limit)
{
	const char *names[] = { "accel_x", "accel_y", "accel_z",
				"anglvel_x", "anglvel_y", "anglvel_z", "timestamp" };
	struct iio_channel *ch[7];
	struct iio_buffer *buf;
	double acc, gyro;
	int64_t first = 0, last = 0;
	int samples = 0, ret;
	long long rate;

	if (hz) {
		ret = iio_device_attr_write_longlong(dev, "sampling_frequency", hz);
		if (ret < 0)
			return ret;
	}
	ret = iio_device_attr_read_longlong(dev, "sampling_frequency", &rate);
	if (ret < 0)
		return ret;
	for (int i = 0; i < 7; i++) {
		ch[i] = iio_device_find_channel(dev, names[i], false);
		if (!ch[i])
			return -ENOENT;
		const struct iio_data_format *fmt = iio_channel_get_data_format(ch[i]);
		if (!fmt || fmt->length != (i == 6 ? 64u : 16u) || fmt->repeat > 1)
			return -EINVAL;
		iio_channel_enable(ch[i]);
	}
	ret = iio_channel_attr_read_double(ch[0], "scale", &acc);
	if (ret < 0)
		return ret;
	ret = iio_channel_attr_read_double(ch[3], "scale", &gyro);
	if (ret < 0)
		return ret;

	buf = iio_device_create_buffer(dev, 32, false);
	if (!buf)
		return -errno;

	printf("%s | %lld Hz | Ctrl+C to stop\n", iio_device_get_name(dev), rate);
	puts("  time(s)           ax      ay      az (g)      gx       gy       gz (deg/s)");
	ret = 0;
	while (!stop && (!limit || samples < limit)) {
		ssize_t bytes = iio_buffer_refill(buf);
		if (bytes < 0) {
			if (!stop)
				ret = (int)bytes;
			break;
		}
		ptrdiff_t step = iio_buffer_step(buf);
		if (step <= 0 || !bytes || bytes % step) {
			ret = -EIO;
			break;
		}
		unsigned char *base[7];
		for (int j = 0; j < 7; j++)
			base[j] = iio_buffer_first(buf, ch[j]);
		for (ssize_t off = 0; off < bytes; off += step) {
			int16_t v[6];
			int64_t ts;

			iio_channel_convert(ch[6], &ts, base[6] + off);
			if (samples && ts <= last) {
				fprintf(stderr, "Non-increasing timestamp\n");
				ret = -ERANGE;
				goto out;
			}
			if (!samples)
				first = ts;
			last = ts;
			/* Consume every sample but limit terminal output to 10 Hz. */
			if (!(samples % (rate / 10))) {
				for (int j = 0; j < 6; j++)
					iio_channel_convert(ch[j], &v[j], base[j] + off);
				printf("%10.6f       %7.3f %7.3f %7.3f     %8.2f %8.2f %8.2f\n",
				       ts * 1e-9, v[0] * acc / 9.80665, v[1] * acc / 9.80665,
				       v[2] * acc / 9.80665, v[3] * gyro * 180 / M_PI,
				       v[4] * gyro * 180 / M_PI, v[5] * gyro * 180 / M_PI);
			}
			samples++;
			if (limit && samples >= limit)
				break;
		}
	}
out:
	iio_buffer_destroy(buf);
	if (samples > 1)
		printf("%d samples, %.2f Hz (timestamp spacing)\n",
		       samples, (samples - 1) * 1e9 / (last - first));
	return ret;
}

int main(int argc, char **argv)
{
	char *end;
	long hz = 0, limit = 0;
	if (argc >= 2) {
		hz = strtol(argv[1], &end, 10);
		if (*end || (hz != 50 && hz != 100 && hz != 200 && hz != 500))
			goto usage;
	}
	if (argc >= 3) {
		limit = strtol(argv[2], &end, 10);
		if (*end || limit < 1 || limit > 10000000 || argc > 3)
			goto usage;
	}
	signal(SIGINT, finish);
	signal(SIGTERM, finish);
	struct iio_context *ctx = iio_create_local_context();
	if (!ctx) {
		perror("libiio");
		return 1;
	}
	struct iio_device *dev = iio_context_find_device(ctx, "motionlens_mpu6500");
	if (!dev)
		dev = iio_context_find_device(ctx, "motionlens_mpu6050");
	int ret = dev ? capture(dev, hz, limit) : -ENODEV;
	if (ret < 0)
		fprintf(stderr, "MotionLens IIO: %s\n", strerror(-ret));
	iio_context_destroy(ctx);
	return ret < 0;
usage:
	fprintf(stderr, "Usage: %s [50|100|200|500 [sample_count]]\n", argv[0]);
	return 2;
}
