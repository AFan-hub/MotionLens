// SPDX-License-Identifier: GPL-2.0
/* MotionLens: MPU6500/6050 over I2C, DRDY -> hardware FIFO -> IIO. */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/iio/buffer.h>
#include <linux/iio/common/inv_sensors_timestamp.h>
#include <linux/iio/iio.h>
#include <linux/iio/trigger.h>
#include <linux/iio/trigger_consumer.h>
#include <linux/iio/triggered_buffer.h>

#define ML_DIV             0x19
#define ML_CONFIG          0x1a
#define ML_GYRO_CFG        0x1b
#define ML_ACCEL_CFG       0x1c
#define ML_ACCEL_CFG2      0x1d
#define ML_FIFO_EN         0x23
#define ML_INT_PIN         0x37
#define ML_INT_EN          0x38
#define ML_INT_STATUS      0x3a
#define ML_ACCEL_X         0x3b
#define ML_GYRO_X          0x43
#define ML_USER_CTRL       0x6a
#define ML_PWR1            0x6b
#define ML_PWR2            0x6c
#define ML_FIFO_COUNT      0x72
#define ML_FIFO_PORT       0x74
#define ML_WHOAMI          0x75

#define ML_DRDY            BIT(0)
#define ML_OVERFLOW        BIT(4)
#define ML_FIFO_RESET      BIT(2)
#define ML_FIFO_RUN        BIT(6)
#define ML_FIFO_AXES       GENMASK(6, 3) /* gyro XYZ and accel XYZ, no temp */
#define ML_FRAME_SIZE      12
#define ML_CLOCK_HZ        1000

struct ml_state {
	struct regmap *map;
	struct mutex lock; /* serialize sensor configuration and FIFO drains */
	struct inv_sensors_timestamp ts;
	unsigned int fifo_size;
	unsigned int rate;
	int accel_fs;
	int gyro_fs;
	bool running;
	u8 fifo[1024] __aligned(IIO_DMA_MINALIGN);
};

struct ml_scan {
	__be16 axis[6];
	s64 timestamp __aligned(8);
};

static const int ml_rates[] = { 50, 100, 200, 500 };
/* Integer/nano pairs in m/s^2 per LSB and rad/s per LSB. */
static const int ml_acc_scales[] = {
	0, 598550, 0, 1197101, 0, 2394202, 0, 4788403
};
static const int ml_gyr_scales[] = {
	0, 133090, 0, 266181, 0, 532362, 0, 1064724
};

#define ML_AXIS(kind, axis, idx, reg) {                                \
	.type = kind, .modified = 1, .channel2 = IIO_MOD_##axis,       \
	.address = reg, .scan_index = idx,                             \
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),                  \
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),          \
	.info_mask_shared_by_type_available = BIT(IIO_CHAN_INFO_SCALE),\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),       \
	.info_mask_shared_by_all_available = BIT(IIO_CHAN_INFO_SAMP_FREQ), \
	.scan_type = { .sign = 's', .realbits = 16, .storagebits = 16, \
		       .endianness = IIO_BE },                         \
}

static const struct iio_chan_spec ml_channels[] = {
	ML_AXIS(IIO_ACCEL, X, 0, ML_ACCEL_X),
	ML_AXIS(IIO_ACCEL, Y, 1, ML_ACCEL_X + 2),
	ML_AXIS(IIO_ACCEL, Z, 2, ML_ACCEL_X + 4),
	ML_AXIS(IIO_ANGL_VEL, X, 3, ML_GYRO_X),
	ML_AXIS(IIO_ANGL_VEL, Y, 4, ML_GYRO_X + 2),
	ML_AXIS(IIO_ANGL_VEL, Z, 5, ML_GYRO_X + 4),
	IIO_CHAN_SOFT_TIMESTAMP(6),
};

/* Acquire coherent six-axis frames; IIO demultiplexes subsets for readers. */
static const unsigned long ml_masks[] = { GENMASK(5, 0), 0 };

static int ml_available(struct iio_dev *indio, const struct iio_chan_spec *ch,
			const int **values, int *type, int *length, long mask)
{
	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		*type = IIO_VAL_INT;
		*values = ml_rates;
		*length = ARRAY_SIZE(ml_rates);
		break;
	case IIO_CHAN_INFO_SCALE:
		*type = IIO_VAL_INT_PLUS_NANO;
		*values = ch->type == IIO_ACCEL ? ml_acc_scales : ml_gyr_scales;
		*length = ARRAY_SIZE(ml_acc_scales);
		break;
	default:
		return -EINVAL;
	}
	return IIO_AVAIL_LIST;
}

static int ml_read(struct iio_dev *indio, const struct iio_chan_spec *ch,
		   int *val, int *val2, long mask)
{
	struct ml_state *st = iio_priv(indio);
	int ret;
	__be16 raw;

	if (mask == IIO_CHAN_INFO_RAW) {
		ret = iio_device_claim_direct_mode(indio);
		if (ret)
			return ret;
		ret = regmap_bulk_read(st->map, ch->address, &raw, sizeof(raw));
		iio_device_release_direct_mode(indio);
		if (ret)
			return ret;
		*val = (s16)be16_to_cpu(raw);
		return IIO_VAL_INT;
	}

	mutex_lock(&st->lock);
	if (mask == IIO_CHAN_INFO_SCALE) {
		*val = 0;
		*val2 = ch->type == IIO_ACCEL ?
			ml_acc_scales[2 * st->accel_fs + 1] :
			ml_gyr_scales[2 * st->gyro_fs + 1];
		ret = IIO_VAL_INT_PLUS_NANO;
	} else if (mask == IIO_CHAN_INFO_SAMP_FREQ) {
		*val = st->rate;
		ret = IIO_VAL_INT;
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&st->lock);
	return ret;
}

static int ml_write_format(struct iio_dev *indio,
			   const struct iio_chan_spec *ch, long mask)
{
	return mask == IIO_CHAN_INFO_SCALE ? IIO_VAL_INT_PLUS_NANO :
					    IIO_VAL_INT_PLUS_MICRO;
}

static int ml_write(struct iio_dev *indio, const struct iio_chan_spec *ch,
		    int val, int val2, long mask)
{
	struct ml_state *st = iio_priv(indio);
	bool accel = ch->type == IIO_ACCEL;
	const int *scales = accel ? ml_acc_scales : ml_gyr_scales;
	int ret, i;

	ret = iio_device_claim_direct_mode(indio);
	if (ret)
		return ret;
	mutex_lock(&st->lock);
	ret = -EINVAL;
	if (mask == IIO_CHAN_INFO_SAMP_FREQ && !val2) {
		for (i = 0; i < ARRAY_SIZE(ml_rates); i++) {
			if (val != ml_rates[i])
				continue;
			ret = regmap_write(st->map, ML_DIV, ML_CLOCK_HZ / val - 1);
			if (!ret)
				st->rate = val;
			break;
		}
	} else if (mask == IIO_CHAN_INFO_SCALE && !val) {
		for (i = 0; i < 4; i++) {
			if (scales[2 * i + 1] != val2)
				continue;
			ret = regmap_update_bits(st->map,
						 accel ? ML_ACCEL_CFG : ML_GYRO_CFG,
						 GENMASK(4, 3), i << 3);
			if (!ret) {
				if (accel)
					st->accel_fs = i;
				else
					st->gyro_fs = i;
			}
			break;
		}
	}
	mutex_unlock(&st->lock);
	iio_device_release_direct_mode(indio);
	return ret;
}

static const struct iio_info ml_info = {
	.read_raw = ml_read,
	.read_avail = ml_available,
	.write_raw = ml_write,
	.write_raw_get_fmt = ml_write_format,
	.validate_trigger = iio_validate_own_trigger,
};

static int ml_fifo_stop(struct ml_state *st)
{
	int a, b, c;

	st->running = false;
	a = regmap_write(st->map, ML_INT_EN, 0);
	b = regmap_write(st->map, ML_FIFO_EN, 0);
	c = regmap_write(st->map, ML_USER_CTRL, 0);
	return a ?: b ?: c;
}

static int ml_fifo_start(struct ml_state *st)
{
	const struct inv_sensors_timestamp_chip clock = {
		.clock_period = NSEC_PER_MSEC,
		.jitter = 20, /* per mille */
		.init_period = NSEC_PER_SEC / st->rate,
	};
	const struct reg_sequence start[] = {
		{ ML_USER_CTRL, ML_FIFO_RESET, 1000 },
		{ ML_USER_CTRL, ML_FIFO_RUN },
		{ ML_FIFO_EN, ML_FIFO_AXES },
		{ ML_INT_EN, ML_DRDY },
	};
	int ret;

	ret = ml_fifo_stop(st);
	if (ret)
		return ret;
	inv_sensors_timestamp_init(&st->ts, &clock);
	ret = regmap_multi_reg_write(st->map, start, ARRAY_SIZE(start));
	if (ret) {
		ml_fifo_stop(st);
		return ret;
	}
	st->running = true;
	return 0;
}

static int ml_trigger_state(struct iio_trigger *trig, bool enable)
{
	struct ml_state *st = iio_trigger_get_drvdata(trig);
	int ret;

	mutex_lock(&st->lock);
	ret = enable ? ml_fifo_start(st) : ml_fifo_stop(st);
	mutex_unlock(&st->lock);

	/* A failed stop must not strand the virtual IRQ on detach. */
	if (!enable && ret) {
		dev_warn(trig->dev.parent, "could not stop FIFO: %d\n", ret);
		return 0;
	}
	return ret;
}

static const struct iio_trigger_ops ml_trigger_ops = {
	.set_trigger_state = ml_trigger_state,
	.validate_device = iio_trigger_validate_own_device,
};

static irqreturn_t ml_drain(int irq, void *data)
{
	struct iio_poll_func *pf = data;
	struct iio_dev *indio = pf->indio_dev;
	struct ml_state *st = iio_priv(indio);
	struct ml_scan scan = {};
	unsigned int status, count, frames, i;
	__be16 raw_count;
	int ret;

	mutex_lock(&st->lock);
	if (!st->running)
		goto done;

	ret = regmap_read(st->map, ML_INT_STATUS, &status);
	if (ret || (status & ML_OVERFLOW))
		goto recover;

	ret = regmap_bulk_read(st->map, ML_FIFO_COUNT, &raw_count, sizeof(raw_count));
	if (ret)
		goto recover;
	count = be16_to_cpu(raw_count);
	if (count >= st->fifo_size - 2 * ML_FRAME_SIZE)
		goto recover;

	/* Leave an in-progress packet in the sensor until the next IRQ. */
	frames = count / ML_FRAME_SIZE;
	if (!frames)
		goto done;
	ret = regmap_noinc_read(st->map, ML_FIFO_PORT, st->fifo,
				frames * ML_FRAME_SIZE);
	if (ret)
		goto recover;

	/* Match the timestamp helper API in the Ubuntu raspi kernel headers. */
#ifdef ML_TIMESTAMP_HAS_FIFO_PERIOD
	inv_sensors_timestamp_interrupt(&st->ts, NSEC_PER_SEC / st->rate,
					frames, frames, pf->timestamp);
#else
	inv_sensors_timestamp_interrupt(&st->ts, frames, pf->timestamp);
#endif
	for (i = 0; i < frames; i++) {
		s64 ts = inv_sensors_timestamp_pop(&st->ts);

		memcpy(scan.axis, st->fifo + i * ML_FRAME_SIZE, ML_FRAME_SIZE);
		if (iio_push_to_buffers_with_timestamp(indio, &scan, ts))
			dev_warn_ratelimited(indio->dev.parent, "IIO buffer full\n");
	}
	goto done;

recover:
	/* After a partial bus transfer packet boundaries can no longer be trusted. */
	dev_warn_ratelimited(indio->dev.parent, "resetting IMU FIFO (err=%d)\n", ret);
	ret = ml_fifo_start(st);
	if (ret)
		dev_err_ratelimited(indio->dev.parent, "FIFO restart failed: %d\n", ret);
done:
	mutex_unlock(&st->lock);
	iio_trigger_notify_done(indio->trig);
	return IRQ_HANDLED;
}

static void ml_power_down(void *data)
{
	struct ml_state *st = data;

	ml_fifo_stop(st);
	regmap_write(st->map, ML_PWR1, BIT(6));
}

static int ml_setup(struct ml_state *st)
{
	/* Same PLL, 1 kHz DLPF path, +/-2 g and +/-250 dps as lab 2. */
	const struct reg_sequence setup[] = {
		{ ML_PWR1, BIT(7), 100000 },
		{ ML_PWR1, 1, 50000 },
		{ ML_PWR2, 0 },
		{ ML_INT_EN, 0 },
		{ ML_USER_CTRL, 0 },
		{ ML_FIFO_EN, 0 },
		{ ML_CONFIG, 3 },
		{ ML_DIV, ML_CLOCK_HZ / st->rate - 1 },
		{ ML_GYRO_CFG, 0 },
		{ ML_ACCEL_CFG, 0 },
		{ ML_INT_PIN, 0 }, /* active-high pulse */
	};
	int ret;

	ret = regmap_multi_reg_write(st->map, setup, ARRAY_SIZE(setup));
	if (ret || st->fifo_size != 512)
		return ret;
	return regmap_write(st->map, ML_ACCEL_CFG2, 3);
}

static bool ml_noinc(struct device *dev, unsigned int reg)
{
	return reg == ML_FIFO_PORT;
}

static const struct regmap_config ml_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = ML_WHOAMI,
	.readable_noinc_reg = ml_noinc,
};

static int ml_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_trigger *trig;
	struct iio_dev *indio;
	struct ml_state *st;
	unsigned int id;
	int irq = client->irq;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	indio = devm_iio_device_alloc(dev, sizeof(*st));
	if (!indio)
		return -ENOMEM;

	st = iio_priv(indio);
	mutex_init(&st->lock);
	st->map = devm_regmap_init_i2c(client, &ml_regmap);
	if (IS_ERR(st->map))
		return dev_err_probe(dev, PTR_ERR(st->map), "regmap\n");
	ret = regmap_read(st->map, ML_WHOAMI, &id);
	if (ret)
		return dev_err_probe(dev, ret, "WHO_AM_I read\n");
	switch (id) {
	case 0x70:
		indio->name = "motionlens_mpu6500";
		st->fifo_size = 512;
		break;
	case 0x68:
		indio->name = "motionlens_mpu6050";
		st->fifo_size = 1024;
		break;
	default:
		return dev_err_probe(dev, -ENODEV, "unknown IMU: %#x\n", id);
	}
	if (!irq) {
		/* Lab 2's overlay describes INT as a GPIO, not an IRQ. */
		struct gpio_desc *pin = devm_gpiod_get(dev, "interrupt", GPIOD_IN);

		if (IS_ERR(pin))
			return dev_err_probe(dev, PTR_ERR(pin), "INT GPIO\n");
		irq = gpiod_to_irq(pin);
	}
	if (irq <= 0)
		return dev_err_probe(dev, irq ?: -EINVAL, "INT IRQ\n");

	st->rate = 100;
	ret = devm_add_action_or_reset(dev, ml_power_down, st);
	if (ret)
		return ret;
	ret = ml_setup(st);
	if (ret)
		return dev_err_probe(dev, ret, "sensor setup\n");

	indio->info = &ml_info;
	indio->modes = INDIO_DIRECT_MODE;
	indio->channels = ml_channels;
	indio->num_channels = ARRAY_SIZE(ml_channels);
	indio->available_scan_masks = ml_masks;
	ret = iio_device_set_clock(indio, CLOCK_BOOTTIME);
	if (ret)
		return ret;

	trig = devm_iio_trigger_alloc(dev, "%s-dev%d", indio->name, iio_device_id(indio));
	if (!trig)
		return -ENOMEM;
	trig->ops = &ml_trigger_ops;
	iio_trigger_set_drvdata(trig, st);
	ret = devm_iio_triggered_buffer_setup(dev, indio, iio_pollfunc_store_time,
					      ml_drain, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "IIO buffer\n");
	ret = devm_iio_trigger_register(dev, trig);
	if (ret)
		return dev_err_probe(dev, ret, "IIO trigger\n");
	ret = devm_request_irq(dev, irq, iio_trigger_generic_data_rdy_poll,
			       IRQF_TRIGGER_RISING, "motionlens_imu", trig);
	if (ret)
		return dev_err_probe(dev, ret, "data ready IRQ\n");
	ret = iio_trigger_set_immutable(indio, trig);
	if (ret)
		return ret;
	ret = devm_iio_device_register(dev, indio);
	if (ret)
		return dev_err_probe(dev, ret, "IIO register\n");
	dev_info(dev, "%s id=%#x irq=%d fifo=%u\n", indio->name, id, irq, st->fifo_size);
	return 0;
}

static const struct of_device_id ml_match[] = {
	{ .compatible = "motionlens,mpu6xxx" },
	{}
};
MODULE_DEVICE_TABLE(of, ml_match);

/* Also allow a manual switch using the existing lab 2 I2C client name.
 * No legacy module alias: never auto-load over the old driver.
 */
static const struct i2c_device_id ml_ids[] = {
	{ "mpu6050-study", 0 },
	{}
};

static struct i2c_driver ml_driver = {
	.driver = {
		.name = "motionlens_imu",
		.of_match_table = ml_match,
	},
	.probe = ml_probe,
	.id_table = ml_ids,
};
module_i2c_driver(ml_driver);

MODULE_IMPORT_NS(IIO_INV_SENSORS_TIMESTAMP);
MODULE_DESCRIPTION("MotionLens MPU6500/6050 six-axis IIO capture");
MODULE_LICENSE("GPL");
