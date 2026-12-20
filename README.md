# MotionLens

树莓派 5 运动相机个人项目。OV5647 已能拍照、推流和获取帧时间戳，MPU6500 已通过自研 Linux IIO 驱动采集六轴数据。视频与 IMU 对时、电子防抖和回溯尚未实现。

## 在当前树莓派上使用

Ubuntu 24.04，内核 6.8.0-1068-raspi，I²C1 地址 0x68，INT 接 BCM GPIO25。保留实验 2 的 `lab-mpu6500-irq` 设备树和已安装的旧驱动。编译需要匹配的内核头文件、dtc、pkg-config 和 libiio-dev 0.x。

```bash
cd ~/linux_driver
make -j4
sudo ./tools/imu/switch.sh iio
sudo ./tools/imu/iio_live 100
```

按 Ctrl+C 结束。采样率可选 50、100、200、500 Hz，终端每秒显示 10 行。第一个参数为采样率，第二个可选参数为样本总数，例如 `sudo ./tools/imu/iio_live 500 2000`。libiio 提示 High-speed mode not enabled 时，在本机仍可通过普通缓冲读取。

切换脚本会暂停占用 IMU 的 edge-middleware.service，保留原来的开机配置。关闭采集程序后执行 `sudo ./tools/imu/switch.sh legacy` 可切回实验 2 并恢复此前运行的服务。重启后也会回到原来的启动配置。新设备树 `kernel/dts/motionlens-imu-overlay.dts` 是独立部署时的替代方案，勿同时启用两个 0x68 节点。

## 数据路径

- `kernel/imu/iio/motionlens_imu.c` 通过 Regmap 配置传感器。数据就绪中断触发 IIO，线程按 12 字节一组读取 FIFO，交给 IIO 缓冲区。
- 通过内核 InvenSense 时间戳助手重建每组样本的 BOOTTIME 时间。它是估算值，仍需校准与相机曝光之间的偏移。
- `tools/imu/iio_live.c` 使用 libiio 解析六轴和时间戳，输出 g 和 °/s，未扣除零偏。实机验证了 MPU6500，MPU6050 分支待实测。

## 相机

```bash
rpicam-hello --list-cameras
rpicam-still -n -t 2000 -o /tmp/motionlens.jpg
```
