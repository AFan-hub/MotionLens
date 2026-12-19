# MotionLens

基于树莓派 5 的运动相机个人项目，计划用陀螺仪数据实现视频防抖，用旋钮回看最近的画面。

## 当前进度

已在 Ubuntu 24.04 上用 OV5647 完成拍照、录像和逐帧时间戳采集。下一步接入 MPU6500，读取六轴数据。

## 在树莓派上试拍

```bash
rpicam-hello --list-cameras
rpicam-still -n -t 2000 -o /tmp/motionlens.jpg
```
