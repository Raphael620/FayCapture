# FayCapture

面向 **FaysSense 双目鱼眼 + IMU** 模组的 C++17 无界面采集、记录与实时定位后端。项目以
FaysSense VIKit SDK 3.9.0 为基础，运行目标为 RK3588（aarch64）。它将相机 SDK 回调、磁盘记录、
浏览器预览和 VIO 明确隔离，使较慢的下游消费者不会拖慢传感器采集。

> 当前阶段已完成稳定采集、无损录像、独立 Web 预览和多条 VIO 实验链路；项目暂停在“可验证的
> 采集与定位基线”状态。Basalt 是推荐的定位基线，其他 VIO 后端仅用于评估。

## 特性

- 25 FPS 双目 RGB 图像与约 1 kHz IMU 的硬件纳秒时间戳采集。
- 回调热路径只做校验、复制和有界入队；无 UI、编码、网络或磁盘 I/O。
- 三种互斥采集模式：无落盘预览、原始可复现记录、FFV1 无损压缩录像。
- 独立 `fay_preview` 进程提供 MJPEG 和轻量轨迹页面，不影响采集回调。
- 预览和 Hand Tracker 默认使用原始鱼眼图像；Hand 三角化仅在几何阶段用 SDK 鱼眼标定反投影射线。
- Hand 推理优先使用 RKNN/NPU；没有 RKNN 构建或模型时自动回退到 OpenCV DNN ONNX CPU 后端。
- VIO 输入以独立共享内存环发布完整图像/IMU 时间序列，而非使用 Web 的 latest-frame 预览流。
- 支持 Basalt（推荐）、ORB-SLAM3 和轻量 LK-PnP 三条实验 VIO 链路。

## 系统概览

```text
FaysSense SDK callbacks
        │
        ▼
  fixed frame pool + bounded IMU ring
        │
        ▼
       recorder thread ──────► raw / FFV1 session files
        │
        ├────────────────────► latest-frame shared memory ─► fay_preview ─► MJPEG / web
        │
        └────────────────────► VIO shared-memory rings ───► one VIO process ─► trajectory CSV
```

所有箭头都是有界、单向的。预览、录像编码或定位变慢时，只会影响对应消费者；不能反压 SDK。
详细的线程、同步与内存边界见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)。

## 快速开始（RK3588）

### 1. 构建

板端默认 SDK 路径为 `/home/pi/FaysSense_VI_Kit_Release-v3.9.0`。RK3588 内存有限，构建请使用
单线程（最多两线程），不要使用 `-j$(nproc)`：

```bash
cd /home/pi/FayCapture
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DFAYS_SDK_ROOT=/home/pi/FaysSense_VI_Kit_Release-v3.9.0
cmake --build build --parallel 1
```

### 2. 启动不落盘采集与网页预览

终端一：

```bash
./build/fay_capture \
  --config config/fays_vikit_rk3588.yaml \
  --mode preview --duration 0 \
  --preview-shm /fay_capture_preview --preview-fps 25 \
  --vio-shm /fay_capture_vio
```

终端二：

```bash
./build/fay_preview \
  --shm /fay_capture_preview --port 8001 \
  --fps 10 --quality 80 --max-width 1600
```

在同一局域网中打开 `http://<RK3588-IP>:8001/`。页面显示 `Live` 表示最近 1.5 秒有新帧；
`No current capture` 表示它展示的是最后一帧，而不是正在采集的画面。两个进程均可独立停止、重启。

## 采集模式与存储

`fay_capture` 默认使用 `preview`，**不会创建会话目录或写入图像、IMU 和索引文件**。
RK3588 上推荐使用 `scripts/run_rk3588_pipeline.sh` 启动多进程采集；它会把 VIO 和 Hand
结果复制到同一个会话目录，并应用已实测的 CPU 亲和性。

| 模式 | 用途 | 输出 |
| --- | --- | --- |
| `preview` | 实时预览 / VIO | 不落盘 |
| `raw` | 算法复现、离线调试 | 原始双目帧、IMU、时间索引 |
| `ffv1` | 节省空间的无损记录 | FFV1 Matroska 视频、IMU、时间索引 |
| `mpp` | RK3588 高性能近无损记录 | MPP H.265 Matroska 视频、IMU、时间索引 |

原始记录约为 48.8 MB/s（约 171 GiB/h），因此应优先选择 `preview`、`ffv1` 或 `mpp`。`raw`、
`ffv1` 和 `mpp` 在剩余空间低于 2 GiB 时会正常停止；阈值可由 `--min-free-gib` 修改。

```bash
# 录制 60 秒 RK3588 MPP H.265 近无损视频
./build/fay_capture --config config/fays_vikit_rk3588.yaml \
  --mode mpp --output /home/pi/captures --duration 60 --min-free-gib 4 --mpp-qp 10
```

推荐的联合启动方式：

```bash
# 默认读取 config/pipeline_rk3588.conf：preview + Web + VIO + Hand
scripts/run_rk3588_pipeline.sh

# 命令行优先，可单独关闭 VIO 或 Hand
scripts/run_rk3588_pipeline.sh --disable-vio --enable-hand
```

联合脚本默认网页录制模式为 `mpp`、MPP H.265 固定 QP 18，这是质量与体积的平衡档。严格无损
归档可用 `--record-mode ffv1`；需要最大压缩性能时可调节 `--mpp-qp`（QP 越低质量越高、文件越大）。
每个录制会话都会直接生成用户可读的 `imu.csv`，同时保留固定长度 `imu.bin` 供高性能解析和旧工具兼容。
浏览器停止录制时会立即把该时刻的 `vio.csv`、`hands.jsonl` 和算法状态快照写入当前 session。

无需 pip 依赖即可转换成 HumanEgo 每帧文档序列：

```bash
python3 tools/convert_to_humanego.py /home/pi/captures/<session>
# 不给 session 参数时，自动选择当前目录最新且文件齐全的会话
```

RK3588 桌面可双击 `FaySense Capture` 一键启动；安装或更新快捷方式使用
`scripts/install_desktop_launcher.sh`。Web 页的 `Disable spatial` 会停止 Basalt 和 RKNN Hand，
再次启用时二者重新初始化，但双目/IMU 采集和预览始终不中断。

会话目录、二进制格式、完整性检查和导出工具见 [docs/OPERATIONS.md](docs/OPERATIONS.md)。

## VIO

VIO 是独立进程，采集程序启动时传入 `--vio-shm /fay_capture_vio` 即可发布输入。**任一时刻只运行
一个 VIO 消费者**，以免不必要地竞争 CPU 和内存。VIO 的轨迹坐标单位均为米，但在完成已知距离测试前
不应将其当作测量结果。

| 后端 | 状态 | 适用性 | RK3588 实测摘要 |
| --- | --- | --- | --- |
| Basalt | 推荐基线 | 原生 KB4 鱼眼、双目 + IMU 滑窗 | 640×400/目；亲和性固定后 25 FPS 输入无跳帧，状态端到端等待约 65 ms |
| ORB-SLAM3 | 实验性 | 有成熟地图/重定位能力，但当前任务不需要 | 高负载、内存约 600–950 MiB，初始化与跟踪不稳定 |
| LK-PnP | 实验性对照 | 低资源双目惯导里程计 | 约 25 FPS、约 20–25 ms/帧；无 BA、闭环或重定位，存在漂移 |

### Basalt（推荐）

构建 Basalt 适配器需要板端已有 Basalt 源码，并将 `basalt-headers` 的 Sophus 依赖固定为
Sophus 1.24.6、打开 `BASALT_BUILTIN_SOPHUS=ON`。本项目只构建 `basalt_internal` 和无 GUI
共享库，不启用 Pangolin、回环或地图模块：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DFAYS_SDK_ROOT=/home/pi/FaysSense_VI_Kit_Release-v3.9.0 \
  -DFAY_ENABLE_BASALT=ON -DBASALT_ROOT=/home/pi/basalt-rk
cmake --build build --target fay_vio_basalt --parallel 1
```

工厂标定已导出为 `config/fays_basalt_calib.json`。若标定更新，重新生成：

```bash
python3 tools/export_basalt_calib.py calibration/stereo_calib.yaml config/fays_basalt_calib.json
```

运行时将轨迹和状态传给预览服务：

```bash
taskset -c 6,7 ./build/fay_vio_basalt --shm /fay_capture_vio \
  --calib config/fays_basalt_calib.json --config config/basalt_realtime.json \
  --trajectory /tmp/fay_basalt_trajectory.csv --status /tmp/fay_basalt_status.json

./build/fay_preview --shm /fay_capture_preview --port 8001 \
  --trajectory /tmp/fay_basalt_trajectory.csv --vio-status /tmp/fay_basalt_status.json
```

`fay_preview` 会显示 XYZ、45° corner 轨迹和处理时间。Basalt 的时间是“图像提交至异步
状态输出”的端到端等待，不能与同步 LK-PnP 的单帧耗时直接比较。

ORB-SLAM3、LK-PnP 的限制和运行方式见 [docs/OPERATIONS.md](docs/OPERATIONS.md)。ORB-SLAM3 及其
组合发布受 GPL-3.0-or-later 约束，发布前必须单独审查许可证兼容性。

## 项目结构

```text
config/       目标板、Basalt、ORB-SLAM3 标定和运行配置
docs/         架构、运行手册、按日期记录的开发日志
include/      公共 C++ 头文件
scripts/      非持久化的 RK3588 临时调优脚本
src/          采集、记录、预览和 VIO 进程实现
tools/        会话检查、数据导出、标定转换和上游补丁工具
```

## 已验证的目标板配置

- RK3588 / aarch64，FaysSense VIKit SDK 3.9.0；RKNN Runtime 2.3.0，RKNPU 驱动 0.9.8。
- 双目单目分辨率 1280×800，25 FPS；VIO 输入为每目 640×400。
- IMU 约 1000 Hz。图像和 IMU 采用 SDK 硬件纳秒时间戳；当前 S80C 工厂标定的 Basalt 相机时间偏移为
  +1.003484 ms。运行联合算法时必须使用 `taskset` 或本目录启动脚本固定 CPU 亲和性；实测未固定时
  会出现上游图像时间戳 120 ms 间隔，固定后 60 秒联合测试为 0 次。

真实硬件上仍偶发约 80 ms 的上游相机时间戳间隔；SDK 帧序号连续、采集管线未见丢弃。长时运行前应
检查磁盘容量、温度、时间戳间隙与 `fay_capture` 的统计输出。

## 文档

- [架构与实时性边界](docs/ARCHITECTURE.md)
- [运行、记录与 VIO 手册](docs/OPERATIONS.md)
- [直接 V4L2 读取说明](docs/V4L2_DIRECT.md)
- [开发日志与实机验证记录](docs/DEVELOPMENT_LOG.md)

## 许可证与第三方组件

本仓库当前未附项目级许可证文件，向外发布前应先明确许可条款。FaysSense SDK、Basalt、ORB-SLAM3、
FFmpeg 等组件各自适用其上游许可证；特别是 ORB-SLAM3 为 GPL-3.0-or-later，不应默认与其余
代码以任意方式组合分发。
