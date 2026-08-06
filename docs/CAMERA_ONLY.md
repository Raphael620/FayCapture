# Camera-only：V4L2 采集与标定使用指南

本文面向只需要 FaySense 双目图像、不运行 FayCapture VIO/Hand 的用户。目标是使用 Ubuntu 自带
V4L2 接口直接取流，并使用本项目随包提供的工厂标定，不要求安装完整 FaySense SDK。

## 1. 能做什么，不能做什么

相机通过 FTDI Superspeed Video Bridge 枚举为标准 UVC/V4L2 节点。直接 V4L2 图像采集不需要
`libfays_vikit.so` 或 `libft602.so`；需要 Linux `uvcvideo`、USB 3、设备权限和 V4L2 API。

但 V4L2 读到的是桥接器原始双目打包帧：

- 需要自行去掉额外保留行、拆左右目、处理方向和原始像素/颜色；
- 图像节点的时间戳不能未经验证直接当成 VIKit callback 的传感器时间戳；
- IMU 节点是厂商 raw payload，不是带 SI 单位的 CSV；
- ROM 标定读取仍需要厂商 SDK。

因此，只采双目原始图像可直接 V4L2；需要“彩色双目 + 已解析 IMU + 标定 + 高同步时间线”时，建议
使用 FayCapture 的 VIKit callback 后端。

## 2. 安装基础依赖和权限

```bash
sudo apt update
sudo apt install v4l-utils ffmpeg
sudo usermod -aG video,plugdev "$USER"
```

Deb 安装已自动放置 udev 规则。源码/tar 用户执行：

```bash
sudo install -m 0644 third_party/fayssdk/udev/51-ftd3xx.rules \
  /etc/udev/rules.d/51-faycapture-ftd3xx.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
```

重新登录后组权限生效。确认内核驱动：

```bash
lsmod | grep uvcvideo
lsusb | grep -i 'FTDI Superspeed Video Bridge'
```

## 3. 枚举节点

设备号不是固定的；本机曾因其他 CSI/ISP 节点变化从 `/dev/video1` 变为 `/dev/video40`。始终运行：

```bash
v4l2-ctl --list-devices
```

典型四节点顺序：

| FTDI 节点序号 | V4L2 类型 | 用途 |
| --- | --- | --- |
| 第 1 个 | Video Capture | 双目图像 |
| 第 2 个 | Metadata Capture (`UVCH`) | 图像 UVC metadata |
| 第 3 个 | Video Capture | IMU raw payload |
| 第 4 个 | Metadata Capture (`UVCH`) | IMU UVC metadata |

项目脚本可把当前节点写入一个新的配置副本，不修改参考文件：

```bash
scripts/prepare_camera_config.sh \
  config/fays_vikit_rk3588.yaml /tmp/fays_camera.yaml
grep -E 'stereo_dev_port|imu_dev_port' /tmp/fays_camera.yaml
```

## 4. 查看并选择格式

假设双目节点是 `/dev/video40`、IMU 是 `/dev/video42`：

```bash
v4l2-ctl -d /dev/video40 --all
v4l2-ctl -d /dev/video40 --list-formats-ext
v4l2-ctl -d /dev/video42 --list-formats-ext
```

当前 FS-VI80-S80C/RK3588 的格式能力表列出：

```text
2560×801 GREY @ 25/50 FPS   双目满分辨率打包（能力表声明）
1280×401 GREY @ 25/50 FPS   双目半分辨率打包（能力表声明）
10×120 YUYV @ 1000 FPS      IMU raw payload
```

`2560×801` 通常是两路 1280×800 加一行桥接保留数据，不是单路 2560×801 图像；低分辨率同理。
`GREY` 是传输格式声明，彩色型号的直接帧可能仍需按传感器 Bayer/厂商排列处理，不能仅凭格式名把它
当成已经完成颜色还原的灰度成品。VIKit 的 `stereo_color_mode: 1` 会输出应用层 BGR8。

能力表不代表当前固件真的能输出对应组合。2026-08-06 实测：满分辨率请求 50 FPS 得到 0-byte
error buffer，半分辨率请求 50 FPS 的有效帧时间间隔仍约 40 ms（25 FPS）；VIKit 的满分辨率 50
配置同样在 2 秒后报 `Stereo timeout`。当前序列号设备应使用 25 FPS。

## 5. 无损抓取双目原始流

先做有限帧测试：

```bash
v4l2-ctl -d /dev/video40 \
  --set-fmt-video=width=2560,height=801,pixelformat=GREY \
  --set-parm=25 \
  --stream-mmap=8 --stream-count=100 --stream-to=stereo_v4l2.raw
```

每帧理论 payload 是 `2560 × 801 = 2,050,560` bytes；用文件大小除以该数可初步检查帧数。

用 FFV1 封装保存原始字节平面：

```bash
ffmpeg -f v4l2 -input_format gray -video_size 2560x801 -framerate 25 \
  -i /dev/video40 -an -c:v ffv1 -level 3 -g 1 stereo_v4l2_ffv1.mkv
```

FFV1 数学无损但 CPU 和文件开销较高。直接 V4L2 到 H.265 会改变像素值，不适合需要原始 Bayer/
标定重放的数据用途。

从已抓取的单帧按常见横向打包拆分，可先做视觉验证：

```bash
ffmpeg -f rawvideo -pixel_format gray -video_size 2560x801 -i stereo_v4l2.raw \
  -frames:v 1 -vf 'crop=1280:800:0:0' left.pgm
ffmpeg -f rawvideo -pixel_format gray -video_size 2560x801 -i stereo_v4l2.raw \
  -frames:v 1 -vf 'crop=1280:800:1280:0' right.pgm
```

右目是否需要旋转 180°、左右是否交换，以设备配置中的 `right_cam_rotate_180` 和 `stereo_swap_lr`
为准。若要生产级解码，应验证额外行和像素排列，而不是盲目固定 crop。

## 6. 使用随包标定

本项目提供当前序列号 `3500000262160090` 的工厂标定：

- `config/fays_factory_calib_3500000262160090.yaml`：OpenCV YAML，KB4 内参、左右外参、
  camera–IMU 外参、时间偏移和 IMU 噪声参数；
- `config/fays_basalt_calib.json`：由同一份标定转换的 Basalt 配置；
- 每次 FayCapture 录制的 `sensor_metadata.json` 和 `fays_vikit_calibration.yaml`：启动时从当前设备
  实读并保存，优先级最高。

内参 YAML 的标定分辨率是 640×400。用于 1280×800 时，`fx, fy, cx, cy` 乘 2；KB4 的
`k1..k4` 不随分辨率缩放。外参单位为米，定义已写在 YAML 注释中：

```text
p_cam1 = R * p_cam0 + T
p_camera = T_camera_imu * p_imu
timeshift = t_imu - t_camera
```

不要把这份文件用于另一台相机。更换序列号后应先用官方 SDK 执行一次标定导出，并把新文件作为
部署配置。只复制 `fays_vikit_rk3588.yaml` 不会得到内外参；它只是设备节点、分辨率、帧率、曝光和
颜色模式配置。

## 7. IMU 建议

可以用 V4L2 保存 `/dev/video42` 的 raw payload，但公开文档没有定义足够稳定的 10×120 YUYV 到
六轴 SI 量、硬件时间戳和校准字段映射。面向用户的数据请直接使用 FayCapture 生成的 `imu.csv`，
不要自行猜测 payload。若必须开发纯 V4L2 IMU 后端，应先取得厂商协议并用 VIKit callback 结果做
逐样本对照测试。
