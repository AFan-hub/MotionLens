#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/i2c.h>
#include <linux/miscdevice.h>
#include <linux/fs.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/kref.h>
#include <linux/wait.h>
#include <linux/poll.h>
#include <linux/ktime.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/gpio/consumer.h>
#include <linux/err.h>

#include "mpu_uapi.h"

/* MPU6500寄存器 */
#define REG_SMPLRT_DIV     0x19
#define REG_CONFIG         0x1A
#define REG_GYRO_CONFIG    0x1B
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_CONFIG2  0x1D

#define REG_INT_PIN_CFG    0x37
#define REG_INT_ENABLE     0x38
#define REG_INT_STATUS     0x3A

#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_PWR_MGMT_2     0x6C
#define REG_WHO_AM_I       0x75

#define MPU_WHOAMI_VALUE   0x70
#define DEVICE_NAME "lab_mpu6050"

/*
 * MPU6500内部配置为100Hz。
 * 这不是Linux定时器周期。
 */
#define TARGET_PERIOD_MS 10

struct mpu_dev {
    struct i2c_client *client;
    struct gpio_desc *int_gpio;
    int irq;

    struct miscdevice misc;

    spinlock_t qlock;
    struct mutex read_lock;
    wait_queue_head_t waitq;

    struct kref refcount;
    bool online;

    struct mpu_sample queue[MPU_QUEUE_CAPACITY];

    unsigned int head;
    unsigned int tail;
    unsigned int count;

    u64 produced;
    u64 dropped;
    u64 i2c_errors;
};

/* ========== 对象生命周期 ========== */

static void mpu_free(struct kref *ref)
{
    struct mpu_dev *dev;

    dev = container_of(
        ref, struct mpu_dev, refcount
    );

    kfree(dev);
}

/* ========== I2C组合读取 ========== */

static int mpu_read_regs(
    struct i2c_client *client,
    u8 reg,
    u8 *buf,
    u16 len)
{
    struct i2c_msg msg[2];
    int ret;

    msg[0].addr = client->addr;
    msg[0].flags = 0;
    msg[0].len = 1;
    msg[0].buf = &reg;

    msg[1].addr = client->addr;
    msg[1].flags = I2C_M_RD;
    msg[1].len = len;
    msg[1].buf = buf;

    ret = i2c_transfer(
        client->adapter, msg, 2
    );

    if (ret == 2)
        return 0;

    return ret < 0 ? ret : -EIO;
}

/* ========== I2C单寄存器写入 ========== */

static int mpu_write_reg(
    struct i2c_client *client,
    u8 reg,
    u8 value)
{
    u8 tx[2] = { reg, value };
    int ret;

    ret = i2c_master_send(
        client, tx, sizeof(tx)
    );

    if (ret == sizeof(tx))
        return 0;

    return ret < 0 ? ret : -EIO;
}

/* ========== 有符号16位转换 ========== */

static s16 mpu_be16(const u8 *p)
{
    u16 value;

    value = ((u16)p[0] << 8) | p[1];

    return (s16)value;
}

/* ========== 初始化MPU6500 ========== */

static int mpu_hw_init(struct i2c_client *client)
{
    u8 status;
    int ret;

    /* 先关闭旧的中断输出 */
    ret = mpu_write_reg(
        client, REG_INT_ENABLE, 0x00
    );
    if (ret)
        return ret;

    /* 唤醒，选择PLL时钟 */
    ret = mpu_write_reg(
        client, REG_PWR_MGMT_1, 0x01
    );
    if (ret)
        return ret;

    msleep(50);

    /* 使能所有加速度和陀螺仪轴 */
    ret = mpu_write_reg(
        client, REG_PWR_MGMT_2, 0x00
    );
    if (ret)
        return ret;

    /* 陀螺仪DLPF_CFG=3 */
    ret = mpu_write_reg(
        client, REG_CONFIG, 0x03
    );
    if (ret)
        return ret;

    /* 内部输出率：1000/(1+9)=100Hz */
    ret = mpu_write_reg(
        client, REG_SMPLRT_DIV, 9
    );
    if (ret)
        return ret;

    /* 陀螺仪 ±250dps，启用DLPF路径 */
    ret = mpu_write_reg(
        client, REG_GYRO_CONFIG, 0x00
    );
    if (ret)
        return ret;

    /* 加速度计 ±2g */
    ret = mpu_write_reg(
        client, REG_ACCEL_CONFIG, 0x00
    );
    if (ret)
        return ret;

    /* MPU6500加速度计DLPF配置 */
    ret = mpu_write_reg(
        client, REG_ACCEL_CONFIG2, 0x03
    );
    if (ret)
        return ret;

    /*
     * INT_PIN_CFG=0x20:
     * 高电平有效、推挽、锁存
     * 仅通过读取INT_STATUS清除
     */
    ret = mpu_write_reg(
        client, REG_INT_PIN_CFG, 0x20
    );
    if (ret)
        return ret;

    /* 清除可能存在的旧中断状态 */
    ret = mpu_read_regs(
        client, REG_INT_STATUS, &status, 1
    );

    return ret;
}

/* ========== 线程化硬件中断 ========== */

static irqreturn_t mpu_irq_thread(
    int irq, void *cookie)
{
    struct mpu_dev *dev = cookie;
    struct mpu_sample sample = {0};

    unsigned long flags;
    u8 status;
    u8 raw[14];
    int ret;
    bool queued = false;

    (void)irq;

    if (!READ_ONCE(dev->online))
        return IRQ_HANDLED;

    /*
     * 读取INT_STATUS：
     * 1. 判断数据就绪中断来源
     * 2. 清除锁存的INT电平
     *
     * I2C可能睡眠，因此必须在线程化
     * IRQ上下文执行。
     */
    ret = mpu_read_regs(
        dev->client,
        REG_INT_STATUS,
        &status, 1
    );

    if (ret)
        goto i2c_error;

    if (!(status & 0x01))
        return IRQ_HANDLED;

    /* 连续读取14字节传感器数据 */
    ret = mpu_read_regs(
        dev->client,
        REG_ACCEL_XOUT_H,
        raw, sizeof(raw)
    );

    if (ret)
        goto i2c_error;

    sample.timestamp_ns = ktime_get_ns();

    sample.ax = mpu_be16(&raw[0]);
    sample.ay = mpu_be16(&raw[2]);
    sample.az = mpu_be16(&raw[4]);
    sample.temp = mpu_be16(&raw[6]);

    sample.gx = mpu_be16(&raw[8]);
    sample.gy = mpu_be16(&raw[10]);
    sample.gz = mpu_be16(&raw[12]);

    spin_lock_irqsave(&dev->qlock, flags);

    if (dev->online) {
        sample.seq = (u32)(++dev->produced);

        if (dev->count == MPU_QUEUE_CAPACITY) {
            dev->dropped++;
        } else {
            dev->queue[dev->head] = sample;

            dev->head =
                (dev->head + 1) %
                MPU_QUEUE_CAPACITY;

            dev->count++;
            queued = true;
        }
    }

    spin_unlock_irqrestore(&dev->qlock, flags);

    if (queued) {
        wake_up_interruptible_poll(
            &dev->waitq,
            EPOLLIN | EPOLLRDNORM
        );
    }

    return IRQ_HANDLED;

i2c_error:
    spin_lock_irqsave(&dev->qlock, flags);

    if (dev->online)
        dev->i2c_errors++;

    spin_unlock_irqrestore(&dev->qlock, flags);

    return IRQ_HANDLED;
}

/* ========== open ========== */

static int mpu_open(
    struct inode *inode,
    struct file *file)
{
    struct miscdevice *misc = file->private_data;
    struct mpu_dev *dev;
    unsigned long flags;
    int ret;

    dev = container_of(
        misc, struct mpu_dev, misc
    );

    spin_lock_irqsave(&dev->qlock, flags);

    if (!dev->online) {
        spin_unlock_irqrestore(
            &dev->qlock, flags
        );
        return -ENODEV;
    }

    kref_get(&dev->refcount);

    spin_unlock_irqrestore(&dev->qlock, flags);

    file->private_data = dev;

    ret = nonseekable_open(inode, file);

    if (ret)
        kref_put(&dev->refcount, mpu_free);

    return ret;
}

/* ========== release ========== */

static int mpu_release(
    struct inode *inode,
    struct file *file)
{
    struct mpu_dev *dev = file->private_data;

    (void)inode;

    kref_put(&dev->refcount, mpu_free);

    return 0;
}

/* ========== read ========== */

static ssize_t mpu_read(
    struct file *file,
    char __user *buf,
    size_t len,
    loff_t *offset)
{
    struct mpu_dev *dev = file->private_data;
    struct mpu_sample sample;

    unsigned long flags;
    int ret;

    (void)offset;

    if (len < sizeof(sample))
        return -EINVAL;

    for (;;) {
        ret = mutex_lock_interruptible(
            &dev->read_lock
        );

        if (ret)
            return ret;

        spin_lock_irqsave(&dev->qlock, flags);

        if (!dev->online) {
            spin_unlock_irqrestore(
                &dev->qlock, flags
            );
            mutex_unlock(&dev->read_lock);
            return -ENODEV;
        }

        if (dev->count > 0) {
            sample = dev->queue[dev->tail];

            spin_unlock_irqrestore(
                &dev->qlock, flags
            );

            if (copy_to_user(
                    buf, &sample,
                    sizeof(sample))) {
                mutex_unlock(&dev->read_lock);
                return -EFAULT;
            }

            spin_lock_irqsave(
                &dev->qlock, flags
            );

            dev->tail =
                (dev->tail + 1) %
                MPU_QUEUE_CAPACITY;

            dev->count--;

            spin_unlock_irqrestore(
                &dev->qlock, flags
            );

            mutex_unlock(&dev->read_lock);

            return sizeof(sample);
        }

        spin_unlock_irqrestore(
            &dev->qlock, flags
        );

        mutex_unlock(&dev->read_lock);

        if (file->f_flags & O_NONBLOCK)
            return -EAGAIN;

        ret = wait_event_interruptible(
            dev->waitq,
            READ_ONCE(dev->count) > 0 ||
            !READ_ONCE(dev->online)
        );

        if (ret)
            return ret;
    }
}

/* ========== poll/epoll ========== */

static __poll_t mpu_poll(
    struct file *file,
    poll_table *wait)
{
    struct mpu_dev *dev = file->private_data;
    unsigned long flags;
    __poll_t mask = 0;

    poll_wait(file, &dev->waitq, wait);

    spin_lock_irqsave(&dev->qlock, flags);

    if (!dev->online) {
        mask = EPOLLERR | EPOLLHUP;

    } else if (dev->count > 0) {
        mask = EPOLLIN | EPOLLRDNORM;
    }

    spin_unlock_irqrestore(
        &dev->qlock, flags
    );

    return mask;
}

/* ========== ioctl ========== */

static long mpu_ioctl(
    struct file *file,
    unsigned int cmd,
    unsigned long arg)
{
    struct mpu_dev *dev = file->private_data;
    struct mpu_stats stats = {0};

    unsigned long flags;
    int ret = 0;

    if (cmd != MPU_GET_STATS &&
        cmd != MPU_FLUSH)
        return -ENOTTY;

    if (cmd == MPU_FLUSH) {
        if (!(file->f_mode & FMODE_WRITE))
            return -EBADF;

        ret = mutex_lock_interruptible(
            &dev->read_lock
        );

        if (ret)
            return ret;
    }

    spin_lock_irqsave(&dev->qlock, flags);

    if (!dev->online) {
        ret = -ENODEV;
        goto out;
    }

    if (cmd == MPU_GET_STATS) {

        stats.produced = dev->produced;
        stats.dropped = dev->dropped;
        stats.i2c_errors = dev->i2c_errors;

        stats.pending = dev->count;
        stats.capacity = MPU_QUEUE_CAPACITY;
        stats.target_period_ms = TARGET_PERIOD_MS;
        stats.online = 1;

    } else {
        dev->head = 0;
        dev->tail = 0;
        dev->count = 0;
    }

out:
    spin_unlock_irqrestore(&dev->qlock, flags);

    if (cmd == MPU_FLUSH)
        mutex_unlock(&dev->read_lock);

    if (ret)
        return ret;

    if (cmd == MPU_GET_STATS) {
        if (copy_to_user(
                (void __user *)arg,
                &stats, sizeof(stats)))
            return -EFAULT;
    }

    return 0;
}

/* ========== 字符设备操作表 ========== */

static const struct file_operations mpu_fops = {
    .owner = THIS_MODULE,

    .open = mpu_open,
    .release = mpu_release,

    .read = mpu_read,
    .poll = mpu_poll,

    .unlocked_ioctl = mpu_ioctl,
    .llseek = no_llseek,
};

/* ========== I2C probe ========== */

static int mpu_probe(struct i2c_client *client)
{
    struct mpu_dev *dev;
    u8 whoami;
    int ret;

    BUILD_BUG_ON(sizeof(struct mpu_sample) != 32);

    if (!i2c_check_functionality(
            client->adapter, I2C_FUNC_I2C))
        return -EOPNOTSUPP;

    ret = mpu_read_regs(
        client, REG_WHO_AM_I,
        &whoami, 1
    );

    if (ret)
        return ret;

    if (whoami != MPU_WHOAMI_VALUE) {
        dev_err(&client->dev,
            "Unexpected WHO_AM_I=0x%02x\n",
            whoami);
        return -ENODEV;
    }

    ret = mpu_hw_init(client);

    if (ret)
        return ret;

    dev = kzalloc(sizeof(*dev), GFP_KERNEL);

    if (!dev)
        return -ENOMEM;

    dev->client = client;

    spin_lock_init(&dev->qlock);
    mutex_init(&dev->read_lock);
    init_waitqueue_head(&dev->waitq);
    kref_init(&dev->refcount);

    dev->online = true;

    /*
     * 从设备树的interrupt-gpios属性
     * 获取GPIO25，并配置为输入。
     */
    dev->int_gpio = devm_gpiod_get(
        &client->dev,
        "interrupt",
        GPIOD_IN
    );

    if (IS_ERR(dev->int_gpio)) {
        ret = PTR_ERR(dev->int_gpio);

        dev_err(&client->dev,
            "Failed to get INT GPIO: %d\n",
            ret);

        goto err_free;
    }

    /* GPIO描述符转换为Linux IRQ编号 */
    dev->irq = gpiod_to_irq(dev->int_gpio);

    if (dev->irq < 0) {
        ret = dev->irq;
        goto err_free;
    }

    dev->misc.minor = MISC_DYNAMIC_MINOR;
    dev->misc.name = DEVICE_NAME;
    dev->misc.fops = &mpu_fops;
    dev->misc.parent = &client->dev;
    dev->misc.mode = 0600;

    i2c_set_clientdata(client, dev);

    /*
     * 申请线程化IRQ。
     * 此时传感器INT_ENABLE仍为0。
     */
    ret = request_threaded_irq(
        dev->irq,
        NULL,
        mpu_irq_thread,
        IRQF_TRIGGER_RISING | IRQF_ONESHOT,
        "lab_mpu6500_irq",
        dev
    );

    if (ret) {
        dev_err(&client->dev,
            "request_threaded_irq failed: %d\n",
            ret);

        goto err_free;
    }

    ret = misc_register(&dev->misc);

    if (ret)
        goto err_irq;

    /*
     * 最后才使能传感器INT，
     * 防止IRQ资源尚未就绪就触发采样。
     */
    ret = mpu_write_reg(
        client, REG_INT_ENABLE, 0x01
    );

    if (ret)
        goto err_misc;

    dev_info(&client->dev,
        "MPU6500 IRQ driver ready\n");

    dev_info(&client->dev,
        "addr=0x%02x irq=%d target=100Hz\n",
        client->addr, dev->irq);

    dev_info(&client->dev,
        "device=/dev/%s sample_size=%zu\n",
        DEVICE_NAME,
        sizeof(struct mpu_sample));

    return 0;

err_misc:
    misc_deregister(&dev->misc);

err_irq:
    free_irq(dev->irq, dev);

err_free:
    i2c_set_clientdata(client, NULL);
    kref_put(&dev->refcount, mpu_free);

    return ret;
}

/* ========== remove ========== */

static void mpu_remove(struct i2c_client *client)
{
    struct mpu_dev *dev;
    unsigned long flags;
    int ret;

    dev = i2c_get_clientdata(client);

    spin_lock_irqsave(&dev->qlock, flags);
    dev->online = false;
    spin_unlock_irqrestore(&dev->qlock, flags);

    /* 停止传感器产生新的数据就绪中断 */
    ret = mpu_write_reg(
        client, REG_INT_ENABLE, 0x00
    );

    if (ret)
        dev_warn(&client->dev,
            "Failed to disable MPU IRQ: %d\n",
            ret);

    /* 等待正在执行的IRQ线程结束 */
    free_irq(dev->irq, dev);

    /* 唤醒阻塞read和epoll */
    wake_up_interruptible_poll(
        &dev->waitq,
        EPOLLERR | EPOLLHUP
    );

    misc_deregister(&dev->misc);

    i2c_set_clientdata(client, NULL);

    dev_info(&client->dev,
        "MPU6500 IRQ driver removed\n");

    kref_put(&dev->refcount, mpu_free);
}

/* ========== 设备匹配 ========== */

static const struct i2c_device_id mpu_id[] = {
    { "lab_mpu6050", 0 },
    {}
};

MODULE_DEVICE_TABLE(i2c, mpu_id);

static const struct of_device_id mpu_of_match[] = {
    { .compatible = "lab,mpu6050-study" },
    {}
};

MODULE_DEVICE_TABLE(of, mpu_of_match);

/* ========== 驱动注册 ========== */

static struct i2c_driver mpu_driver = {
    .probe = mpu_probe,
    .remove = mpu_remove,
    .id_table = mpu_id,

    .driver = {
        .name = "lab_mpu6500_irq",
        .of_match_table = mpu_of_match,
    },
};

module_i2c_driver(mpu_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Embedded Developer");
MODULE_DESCRIPTION(
    "MPU6500 threaded IRQ data acquisition driver"
);
MODULE_VERSION("2.0");