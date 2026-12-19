#ifndef MPU_UAPI_H
#define MPU_UAPI_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define MPU_IOC_MAGIC 'M'
#define MPU_QUEUE_CAPACITY 256

/* 每个采样记录固定32字节 */
struct mpu_sample {
    __u64 timestamp_ns;
    __u32 seq;

    __s16 ax;
    __s16 ay;
    __s16 az;

    __s16 temp;

    __s16 gx;
    __s16 gy;
    __s16 gz;

    __u16 reserved0;
    __u32 reserved1;
};

/* 驱动统计信息 */
struct mpu_stats {
    __u64 produced;
    __u64 dropped;
    __u64 i2c_errors;

    __u32 pending;
    __u32 capacity;
    __u32 target_period_ms;
    __u32 online;
};

#define MPU_GET_STATS \
    _IOR(MPU_IOC_MAGIC, 1, struct mpu_stats)

#define MPU_FLUSH \
    _IO(MPU_IOC_MAGIC, 2)

#endif