# MotionLens

树莓派 5 运动相机个人项目。OV5647 已能拍照、推流和获取帧时间戳，MPU6500 已通过自研 IIO 驱动采集六轴数据，支持陀螺仪零偏标定、三维姿态解算和网页实时监测。视频与 IMU 对时、电子防抖和回溯尚未实现。

## 在当前树莓派上使用

Ubuntu 24.04，内核 6.8.0-1068-raspi，I²C1 地址 0x68，INT 接 BCM GPIO25。保留实验 2 的 `lab-mpu6500-irq` 设备树和已安装的旧驱动。编译需要匹配的内核头文件、dtc、pkg-config、libiio-dev 0.x 和 libeigen3-dev。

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

## 实验 4 · 零偏标定与姿态解算

切到 IIO 后退出其他 IMU 读取程序，在项目根目录运行：

```bash
make apps/attitude
sudo ./apps/attitude
```

保持静止约 3 秒，允许倾斜放置。看到 Gyro bias 后再转动。程序使用当前 IIO 采样率，每秒显示约 10 次。Ctrl+C 退出，也可以用 `sudo ./apps/attitude 20` 在标定后运行 20 秒。每次启动重新标定，只在内存保存偏置。

- `core/imu/iio_source.hpp` 读取六轴及时间戳，转换为 m/s²、rad/s、ns。
- `core/imu/attitude.cpp` 在连续静止窗口估算角速度零偏，依加速度方向初始化倾角。先按时间差积分，再用重力方向校正倾角。时间倒退或间隔超过标称周期 2.5 倍时跳过该步。time gaps 统计的是这些跳步，不能替代内核的 I²C 错误记录。
- `apps/attitude.cpp` 输出传感器坐标到世界坐标（Z 朝上）的单位四元数 [w,x,y,z] 和 ZYX 欧拉角（度）。RelYaw 从启动姿态计，缺少绝对航向参考，长时间会漂移。接近俯仰 ±90° 时欧拉角可能跳变，防抖应使用四元数。
- 标定期间请勿匀速转动，六轴 IMU 难以区分缓慢匀速偏航和零偏。动作超过陀螺仪量程时会失真。

## 实验 5 · 运动相机控制台

先退出单独的推流程序、attitude 和 iio_live。需要实验 3 已编译的内核模块，以及能用 /usr/bin/python3 导入的 Picamera2 和 Flask。

```bash
cd ~/linux_driver
./dashboard/start.sh
# 用电脑浏览器打开脚本打印的地址
# 停止并释放相机与 IIO 缓冲区
sudo systemctl stop motionlens-web
```

用普通账户启动，脚本会按需请求 sudo。默认监听 SSH 连接使用的树莓派 IPv4 地址，端口 8000，也可指定 `./dashboard/start.sh 192.168.137.115`。只在可信局域网内运行，无登录验证。临时服务断开 SSH 后继续运行，重启树莓派后需重新启动。不录制视频，不保存 IMU 历史。

- 相机以 1280 × 720、目标 30 FPS 预览。FPS 来自树莓派编码端。相机图标可将当前帧下载到电脑。
- 启动和重新标定时保持静止约 3 秒。重新标定会重新估计陀螺仪零偏，影响所有客户端。姿态归零只改当前网页参考系，默认以页面收到的首个有效姿态为零点。拖动模型可改变观察视角。
- 暂停只冻结当前网页。切换 5、10、30 秒可调整波形窗口。角速度扣除了零偏，加速度包含重力分量，均按传感器坐标轴显示。
- `apps/telemetry.cpp` 通过 libiio 逐样本解算，沿用驱动当前采样率。实机联调使用 100 Hz。约 25 Hz 的显示数据通过管道送到 `dashboard/server.py`，再由 SSE 发给浏览器。网页按样本时间绘图，超过 65 ms 的显示间隔断线。
- `/stream` 和 `/imu` 是两条独立实时流，未做逐帧对时。采集超时会尝试重新打开 IIO 并重新标定。若持续掉线且内核反复报告 I²C 超时，请关机断电后检查接线。

## 相机

```bash
rpicam-hello --list-cameras
rpicam-still -n -t 2000 -o /tmp/motionlens.jpg
```
