# MotionLens

树莓派 5 运动相机个人项目。默认使用 USB UVC 摄像头，保留 OV5647 选项，MPU6500 已通过自研 IIO 驱动采集六轴数据，支持陀螺仪零偏标定、三维姿态解算、视频与 IMU 逐帧软件对时和网页实时监测。电子防抖和回溯尚未实现。

## 启动 USB 运动相机

在树莓派上连接一只带有 `/dev/v4l/by-id/usb-*-video-index0` 的 MJPEG 摄像头和 IMU。第一次使用先在仓库根目录执行 `make -j4`。登录 SSH 后运行：

```bash
cd ~/linux_driver
./dashboard/start.sh
```

静置约三秒，打开 http://192.168.137.115:8000/ 。联合标定入口为 `/calibration.html`。切换配置前运行 `sudo systemctl stop motionlens-web`。可用 `MOTIONLENS_SIZE=720p ./dashboard/start.sh` 降低处理负载，或用 `MOTIONLENS_CAMERA=ov5647 ./dashboard/start.sh` 切回已接好的 CSI 相机。

USB 默认使用 1920 × 1080 MJPEG，申请 30 FPS，以页面实测为准。启动前脚本会关闭同一用户的独立 USB 预览服务，避免争用设备。`tools/camera/usb_preview.py` 仅用于单独预览（端口 8001，依赖 PyAV）。主控制台使用自编的 V4L2 采集程序。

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

先退出单独的推流程序、attitude 和 iio_live。需要实验 3 已编译的内核模块，以及能用 /usr/bin/python3 导入的 Flask、NumPy、SciPy 和支持 aruco.CharucoDetector 的 OpenCV。CSI 模式另需 Picamera2。

```bash
cd ~/linux_driver
./dashboard/start.sh
# 用电脑浏览器打开脚本打印的地址
# 停止并释放相机与 IIO 缓冲区
sudo systemctl stop motionlens-web
```

用普通账户启动，脚本会按需请求 sudo。默认监听 SSH 连接使用的树莓派 IPv4 地址，端口 8000，也可指定 `./dashboard/start.sh 192.168.137.115`。只在可信局域网内运行，无登录验证。临时服务断开 SSH 后继续运行，重启树莓派后需重新启动。不录制视频，IMU 历史只存在内存中。

- 相机目标为 30 FPS，FPS 来自树莓派采集端。相机图标可将当前帧下载到电脑。
- 启动和重新标定时保持静止约 3 秒。重新标定会重新估计陀螺仪零偏，影响所有客户端。姿态归零只改当前网页参考系，默认以页面收到的首个有效姿态为零点。拖动模型可改变观察视角。
- 暂停只冻结当前网页。切换 5、10、30 秒可调整波形窗口。角速度扣除了零偏，加速度包含重力分量，均按传感器坐标轴显示。
- `apps/telemetry.cpp` 通过 libiio 逐样本解算，沿用驱动当前采样率。实机联调使用 100 Hz。全速数据通过管道送到 `dashboard/server.py`。网页按帧参考时间绘图，超过 65 ms 的显示间隔断线。
- `/stream` 和 `/imu` 保留为独立 MJPEG 和约 25 Hz 的 SSE 接口。主页面改用下方的配对流。采集超时会尝试重新打开 IIO 并重新标定。若持续掉线且内核反复报告 I²C 超时，请关机断电后检查接线。

## 实验 6 · 摄像头与 IMU 逐帧对时

沿用上面的启动方式。帧同步栏显示当前画面的帧号、曝光时长和相邻两个 IMU 样本相对目标时刻的时间差。暂停可定格查看。两侧差值的绝对值之和是样本间隔，不能用来估算物理同步误差。

- USB 走 Linux uvcvideo 和 `tools/camera/uvc_capture.c`。VIDIOC_DQBUF 提供 MJPEG、序号、MONOTONIC 时间戳和驱动报告的 SOE/EOF 标记。逐帧估算 BOOTTIME 与 MONOTONIC 的差值，折算到 IIO 时钟。没有逐帧曝光时长时 `exposure_us` 为 null。目标时间为换算后的参考时刻加偏移。驱动标记不能证明物理曝光精度。
- CSI 在同一 Picamera2 请求里读取图像、序号、SensorTimestamp 和 ExposureTime。IIO 使用 CLOCK_BOOTTIME。按[树莓派 Picamera2 手册第 6.4.1 节](https://pip-assets.raspberrypi.com/categories/659-raspberry-pi-high-quality-camera/documents/RP-008156-DS-7-picamera2-manual.pdf#page=39)，采用首行曝光中点估计值。目标时间（ns）为 SensorTimestamp − ExposureTime（μs）× 500 + 偏移（μs）× 1000。
- `dashboard/timeline.py` 最多缓存 1024 个有效姿态。按时间查找前后样本，四元数用最短弧 SLERP，六轴读数用线性插值。最多等待后样本 55 ms。超过 1.5 个标称周期的间隙、积分中断和重新标定不能跨越。匹配失败时继续传图并报告原因，不外推。
- `/frames` 每包依次为两个大端 uint32 长度、UTF-8 JSON 和 JPEG。浏览器解码完成后同时显示图像和姿态。慢客户端可以跳过整包。`/sync` 提供服务端最新一帧的元数据，暂停网页不会暂停该接口。
- 首次使用时，`MOTIONLENS_OFFSET_US` 默认 0。实测后可在启动时设置，正数表示取更晚的 IMU 姿态。每帧只匹配一个时刻，未做滚动快门逐行校正或相机与 IMU 的空间外参标定。

## 实验 7 · 相机与 IMU 联合标定

通过 `./dashboard/start.sh` 启动，在首页选择「联合标定」，或者访问 `/calibration.html`。建议用固定的平面显示器全屏显示 ChArUco 图案，关闭自动旋转。只移动绑在一起的相机和 IMU，避免排线拉扯。保持图案比例不变。

1. 静止约 3 秒完成陀螺仪零偏标定。点①采集 14 个视角，分别改变距离和倾角，覆盖画面中心和四角。每次停稳约一秒，观察页面计数。OpenCV 求解当前采集分辨率下的内参矩阵 K 和畸变系数，检查重投影误差及覆盖度。
2. 内参通过后点②。在 22 秒内绕多个轴交替转动、减速、反向，前后各一轮，图案保持在取景框内。避免匀速单轴旋转。若只有运动环节失败，可以单独重试②。
3. `dashboard/calibration.py` 用 PnP 估计相机相对固定标定板的旋转，积分已扣零偏的角速度。根据约 180 ms 窗口内的相对旋转，拟合 IMU 到相机的旋转矩阵与 ±80 ms 范围内的有效偏移。拒绝跨采样间断的窗口。前后两段估计不一致时拒绝保存，可能涉及安装松动、画面模糊、样本缺失或运动不充分。

通过后原子写入 `dashboard/calibration.usb-1080p.json` 或 `dashboard/calibration.usb-720p.json`（CSI 使用 `dashboard/calibration.local.json`），不提交 Git。K 和畸变用于当前成像模式，`R_cam_from_imu` 把 IMU 轴转到 OpenCV 相机轴（右、下、前）。不估计平移。时延相对实验 6 的帧参考时刻，包含当前成像模式和传感器处理的影响，不能直接当作硬件触发时延。通过后立即应用时延，重启时按相机标识、IMU 型号、采样率和配置尺寸匹配，显式环境变量优先。修改安装、相机、镜头或成像模式后必须重新标定，程序无法识别同型号器件的更换。

## 可选 CSI 相机

```bash
rpicam-hello --list-cameras
rpicam-still -n -t 2000 -o /tmp/motionlens.jpg
```
