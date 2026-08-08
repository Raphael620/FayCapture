# FayCapture

FayCapture 是面向 FaySense FS-VI80-S80C 双目 IMU 相机的高性能采集与空间计算后端。
它在同一条传感器时间线上记录双目视频、原始 IMU、Basalt VIO 和双手 21 点三维关键点，并用独立
HTTP 进程提供工业化实时界面。当前生产目标是 RK3588/aarch64；同一工程也支持 Ubuntu x86_64。

![FayCapture 实时采集与空间计算界面](docs/assets/FayCaptureMain.png)

## 主要能力

- 双目 1280×800/目彩色采集，当前相机/固件稳定上限为 25 FPS；
- IMU 原始采样、纳秒传感器时间戳和图像到 IMU 最近邻/区间同步索引；
- RK3588 MPP H.265、x86_64 FFmpeg/libx265、FFV1 数学无损及原始流四种落盘方式；
- Basalt 小场景 stereo-inertial VIO，使用半分辨率图像和完整传感器时间线；
- RKNN NPU Hand 后端及 OpenCV DNN ONNX CPU 自动回退；
- 左右目同帧独立检测/跟踪、KB4 鱼眼射线三角化、异常手型约束；
- VIO/Hand 可在网页中整体启停，算法进程重启不会中断原始采集；
- `imu.csv`、`vio.csv`、`hands.jsonl` 和 HumanEgo 文档序列转换；
- 可配置存储目录、桌面一键启动、GPIO 状态/按钮扩展接口预留。

## 进程与数据边界

```text
FaySense SDK callbacks
        │
        ├─ image ─► fixed frame pool ─► recorder ─► H.265 / FFV1 / RAW
        │                         ├────► preview shared memory
        │                         └────► half-resolution VIO shared memory
        └─ IMU ───► lock-free queue ───► imu.csv/bin + VIO shared memory

algorithm supervisor ─┬─ Basalt process ─► vio.csv
                      └─ Hand process ───► hands.jsonl

preview HTTP process ◄── latest image / IMU / VIO / Hand files and shared memory
```

SDK callback 中只校验元数据并复制到预分配内存；编码、推理、VIO、HTTP/JPEG 都不在 callback 中
执行。队列有界且各消费者互不反压，因此网页或算法变慢不会卡住相机线程。图像、IMU、VIO 和 Hand
都保留设备传感器时间戳，空间结果可以回查到原始帧。

## 平台差异

| 项目 | RK3588 / aarch64 | Ubuntu x86_64 |
| --- | --- | --- |
| 相机/IMU | 最小 VIKit runtime | 最小 VIKit runtime |
| 默认视频编码 | GStreamer `mpph265enc` | FFmpeg `libx265` |
| Hand | RKNN 2.3.0 / NPU | ONNX / OpenCV DNN CPU |
| VIO | 裁剪 Basalt，float-only | 同一 Basalt 源码，本机重新编译 |
| 当前验证状态 | 已编译并在 NanoPi-M6 实机运行 | 构建/打包脚本已提供，需在目标 x64 Ubuntu 验证 |

`h265` 是统一的用户模式；历史参数 `mpp` 和 `--mpp-qp` 仍作为兼容别名保留。

## 依赖选择

### 相机 SDK

完整采集后端仍依赖 VIKit：它负责设备初始化、彩色双目拆分、IMU 物理量、统一传感器时间戳和工厂
标定读取。工程没有携带完整 SDK，只保留以下运行必需项：

```text
third_party/fayssdk/
├── include/fays_atrak/
├── lib/aarch64/{libfays_vikit.so,libft602.so}
├── lib/x86_64/{libfays_vikit.so,libft602.so}
└── udev/51-ftd3xx.rules
```

不包含深度库、示例、ROS、GUI 或 SDK 自带 OpenCV。`.so` 是动态依赖，不会被“硬编码进”可执行
文件；安装后的二进制使用 `$ORIGIN/../lib/faycapture` 相对 RUNPATH，因此无需把库复制到 `/usr/lib`。

OpenCV 并未锁定 SDK 中某个固定版本。源码要求 OpenCV 4.x 的 core/imgproc/calib3d/features2d/
video/imgcodecs/dnn 模块。二进制包仍受目标系统 OpenCV SONAME/ABI 约束；跨 Ubuntu 大版本时推荐在
目标机重建，而不是复制任意系统上的最终可执行文件。

仅需标准 V4L2 图像的用户可以完全绕过 VIKit，见
[`docs/CAMERA_ONLY.md`](docs/CAMERA_ONLY.md)。V4L2 原始 IMU payload 不等价于 SDK 已解析的
物理量和同步语义。

### Basalt

`third_party/basalt/` 是当前运行版本的完整源码快照，不是 submodule。它裁掉了 GUI、Pangolin、
OpenGV、数据集工具和回环/建图路径，保留光流、IMU 预积分和滑窗 VIO；仅实例化 float，最终
`fay_vio_basalt` 静态链接 `libbasalt_internal.a`。源码目录可单独复制和构建。

仓库内 `third_party/basalt/artifacts/` 保存 RK3588 预编译头文件和库。该静态库仍依赖目标系统的
OpenCV、oneTBB、fmt、Eigen/cereal 头文件 ABI；脚本会在 x64 或 ABI 不匹配时重新构建。Sophus
源码已内置，避免依赖发行版是否提供 `libsophus-dev`。

### Hand

Hand 流程由 palm detector、ROI 跟踪和 21-landmark 模型组成。Detector 未命中时不会运行第二阶段；
跟踪稳定时按 `detector_interval` 跳过 Detector。实时 UI 只显示 21 点和骨架，不显示 Detector 框。

- RK3588：`third_party/rknn/` 提供 RKNN header/runtime，模型在 `models/rknn/`；
- x86_64：`models/onnx/` 由 OpenCV DNN 在 CPU 推理，不需要 ONNX Runtime；
- 构建时关闭 RKNN 或运行时没有可用 RKNN 模型时，启动器自动选择 ONNX。

Rockchip NPU 环境参考 [FriendlyElec NPU 文档](https://wiki.friendlyelec.com/wiki/index.php/NPU/zh)。

## 仓库结构

```text
FayCapture/
├── src/ include/              C++17 后端、算法适配器和 HTTP UI
├── config/                    相机、标定、Basalt 和启动配置
├── models/{rknn,onnx}/        双 Hand 后端模型
├── third_party/
│   ├── fayssdk/               最小双架构相机 runtime
│   ├── rknn/                  aarch64 RKNN runtime/header
│   └── basalt/                可独立构建的裁剪源码和 RK3588 artifacts
├── scripts/                   构建、打包、部署和一键启动
├── tools/                     检查、导出和 HumanEgo 转换
├── packaging/                 Debian maintainer scripts
├── desktop/                   桌面入口
└── docs/                      架构、运维、开发记录和 camera-only 指南
```

## Ubuntu 构建

安装依赖：

```bash
scripts/install_build_deps_ubuntu.sh
```

若网络访问 Ubuntu 官方源不稳定，可先将 apt 源切换到清华、USTC 或所在网络可达的国内镜像，再
执行脚本。脚本不会自动改写用户的软件源。

构建当前架构：

```bash
scripts/build_release.sh
```

RK3588 默认使用仓库内预编译 Basalt 和 RKNN；x64 会先调用：

```bash
scripts/build_basalt.sh
```

手工配置也可以：

```bash
cmake -S . -B build -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DFAY_ENABLE_BASALT=ON \
  -DFAY_ENABLE_RKNN=ON \
  -DFAY_USE_PREBUILT_BASALT=ON
cmake --build build --parallel 4
```

x64 将后两个选项设为 `FAY_ENABLE_RKNN=OFF`、`FAY_USE_PREBUILT_BASALT=OFF`。

## 打包与安装

当前机器同时生成 tar.gz 和 deb：

```bash
scripts/package_release.sh
```

产物写入 `release/`：

```text
faycapture-0.3.0-rk3588-aarch64.tar.gz   # 在 RK3588 构建
faycapture_0.3.0_arm64.deb
faycapture-0.3.0-x86_64.tar.gz           # 在 x64 Ubuntu 构建
faycapture_0.3.0_amd64.deb
SHA256SUMS.txt
```

Debian 包：

```bash
sudo apt install ./faycapture_0.3.0_arm64.deb
faycapture
```

tar.gz 使用系统布局，解压后执行安装助手：

```bash
sudo tar -xzf faycapture-0.3.0-rk3588-aarch64.tar.gz -C /
/opt/faycapture/scripts/install_tarball.sh
```

包内包括最终可执行文件、相机 runtime、两套标定、默认启动配置、对应 Hand 模型、网页、桌面入口和
`convert_to_humanego.py`。Deb 安装会注册 udev 规则和 `/usr/local/bin/faycapture`。

> FaysSense、FTDI 和 RKNN 文件保留其厂商许可。公开分发 Deb/tar 前应确认相应再分发权；这不影响
> 在已授权设备内部部署。

## 启动与使用

源码工作树：

```bash
scripts/run_pipeline.sh
```

安装包：

```bash
faycapture
```

浏览器打开 `http://<设备IP>:8001`。默认只预览；点击 `Start recording` 后以 H.265 落盘，停止时
同步快照 VIO/Hand 文件。UI 中关闭 Spatial 会停止 VIO 和 Hand 进程但不影响图像/IMU采集；重新
开启时两者重新初始化。

桌面快捷方式：

```bash
scripts/install_desktop_launcher.sh
```

RK3588 小屏 Chromium 触摸/手机式布局（包含 Android Mobile User-Agent）：

```bash
scripts/install_chrome_mobile_mode.sh
```

启动包装器会按当前 Chromium 主版本生成移动端 UA；可用 `FAY_CHROME_SCALE` 调整缩放，或用
`FAY_CHROME_USER_AGENT` 覆盖默认 UA。包装器还使用 `--password-store=basic`，避免 Linux
Chromium 每次启动请求桌面 keyring 密码。

### 配置优先级

命令行参数 > `FAY_*` 环境变量 > `config/pipeline_*.conf` > 内置默认值。

常用项：

```ini
# RK3588 留空时自动选择已挂载且可写的 /dev/mmcblk0p*；也可显式填写路径
OUTPUT_ROOT=
FALLBACK_OUTPUT_ROOT=/home/pi/captures
RECORD_MODE=h265
VIDEO_FPS=25
H265_BACKEND=mpp
H265_QUALITY=18
SPATIAL_ENABLED=1
VIO_ENABLED=1
HAND_ENABLED=1
UI_MODE=portrait
GPIO_ENABLED=1
GPIO_BUTTON_ENABLED=0
BOARD_LED_ENABLED=1
```

示例：

```bash
scripts/run_pipeline.sh --output /media/pi/SDCARD/captures --record-mode h265
FAY_ENABLE_HAND=0 scripts/run_pipeline.sh
FAY_H265_QUALITY=14 scripts/run_pipeline.sh
```

`H265_QUALITY` 在 MPP 下是固定 QP，在 libx265 下是 CRF；数值越低质量越高、文件越大。默认 18 是
高质量与体积/性能的折中，并非数学无损。严格无损选择 `ffv1`，完全未编码选择 `raw`。

编码帧率可由 `VIDEO_FPS`/`--video-fps` 配置，但必须等于相机真实输出帧率。当前设备的 50 FPS
已分别走两条链路验证：V4L2 满分辨率返回 0-byte error buffer，半分辨率仍以 25 FPS 输出；VIKit
SDK 满分辨率没有图像 callback，并在约 2 秒后报 `Stereo timeout`（IMU callback 仍正常）。因此
限制来自当前相机/固件，而不是 MPP 编码器，正式配置保持 25 FPS。更换硬件/固件后，应先用 V4L2
buffer 时间戳和 SDK callback 计数验证真实帧率，再提高该值。

RK3588 的默认存储顺序是：命令行 `--output`、`FAY_OUTPUT_ROOT`、配置中的非空
`OUTPUT_ROOT`、已挂载且可写的 `/dev/mmcblk0p*` 下的 `FayCapture/captures`、
`FALLBACK_OUTPUT_ROOT`。程序不会自动格式化或强制挂载 SD 卡；桌面环境应先完成分区挂载。

ARM 版本会独立启动 `fay_hardware_controller`。板载 LED 使用原理图信号
`GPIO1_A6_LED1`（默认低电平点亮）。NanoPi-M6 实机中的 LED class 名称为
`/sys/class/leds/user_led`，同时保留 `/sys/class/leds/led1` 兼容回退。程序运行但未录制时常亮，
录制时慢闪，控制 socket 不可用或采集异常时快闪。外接按键默认关闭，接线确认后将
`GPIO_BUTTON_ENABLED=1`，按键默认使用物理 Pin 7（line `PIN_07`、`gpiochip4` offset 8）、低电平
有效，一次按下切换录制启停。GPIO 设备权限由
ARM deb 包的 udev 规则配置；源码运行时需确保当前用户有 GPIO 设备访问权限。

`UI_MODE=portrait` 只改变预览页面布局，不改变采集和算法链路；ARM 默认竖排，x86_64 默认横排，
也可以使用 `--ui-mode portrait|landscape` 覆盖。

## 每次录制的数据

```text
SESSION/
├── stereo_h265.mkv | stereo_ffv1.mkv | stereo.bin
├── video_frames.csv | frames.csv       # 视频帧到传感器时间戳
├── imu.csv                              # 六轴物理量，用户首选
├── imu.bin                              # 内部二进制恢复/高吞吐副本
├── sync.csv                             # 每帧对应 IMU 区间和最近样本
├── vio.csv                              # 独立 VIO 轨迹
├── hands.jsonl                          # 独立 2D/3D Hand 结果
├── capture_config.yaml
├── sensor_metadata.json                 # 本次 SDK 实读内外参与设备信息
├── fays_vikit_calibration.yaml          # SDK 原始标定导出
├── *_status.json / algorithm_runtime.json
└── session.json                         # 模式、统计、丢帧和完成状态
```

`imu.csv` 字段为 `stream_sequence,sensor_timestamp_ns,host_monotonic_ns,gx,gy,gz,ax,ay,az`。
`video_frames.csv` 与 `vio.csv`/`hands.jsonl` 都保留 sensor timestamp；不要用文件写入时间做对齐。

## HumanEgo 转换

转换器只依赖 Python 标准库以及系统 `ffmpeg/ffprobe`，无需 pip：

```bash
python3 tools/convert_to_humanego.py /path/to/SESSION \
  --output /path/to/humanego
```

省略 SESSION 时，它会选择当前目录最新且文件完整的录制。输出包含逐帧 RGB、`aria_slam.json`、
`aria_hands.json`、`training_data.json`、最近 IMU 样本和源 `imu.csv`；不会继续执行 HumanEgo 模型
预处理。

## 文档

- [Camera-only / V4L2 指南](docs/CAMERA_ONLY.md)
- [架构与实时性边界](docs/ARCHITECTURE.md)
- [运行、数据格式与故障处理](docs/OPERATIONS.md)
- [开发与实测记录](docs/DEVELOPMENT_LOG.md)
- [FaySense 官方 Quick Start](https://fayssense-vi-kit-release.readthedocs.io/zh-cn/latest/html/quick_start.html)
