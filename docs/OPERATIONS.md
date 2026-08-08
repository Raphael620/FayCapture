# 运行、记录与 VIO 手册

本手册面向已在 RK3588 部署 FayCapture 和 FaysSense VIKit SDK 3.9.0 的使用者。常用入口和项目
概览见仓库根目录的 [README](../README.md)。

## 采集与预览

采集与预览必须使用同一共享内存名称；先启动采集，再启动预览。`preview` 是默认模式，完全不写盘。

```bash
taskset -c 4,5 ./build/fay_capture --config config/fays_vikit_rk3588.yaml \
  --mode preview --duration 0 \
  --preview-shm /fay_capture_preview --preview-fps 25 \
  --vio-shm /fay_capture_vio

./build/fay_preview --shm /fay_capture_preview --port 8001 \
  --fps 10 --quality 80 --max-width 1600 \
  --calib config/fays_factory_calib_3500000262160090.yaml
```

预览接口：

| 地址 | 用途 |
| --- | --- |
| `/` | 双目 MJPEG 与可选轨迹页面 |
| `/health` | 最新帧状态、帧序号与年龄 |
| `/api/status` | 采集健康状态、录制状态和会话计数 |
| `/api/imu` | 最新 IMU、姿态和速率 |
| `/api/hands` | 最新 Hand Tracker JSON |
| `/api/calibration` | 当前矫正预览使用的 SDK 双目/IMU 外参 |
| `/api/spatial/status` | 空间计算总开关、代次和 VIO/Hand 子进程状态 |
| `/events` | IMU 30 Hz、Hand 20 Hz、VIO 20 Hz 的持久 SSE 事件流 |
| `/api/recording/start` / `/api/recording/stop` | 通过 POST 启停 MPP 录制 |
| `/api/spatial/start` / `/api/spatial/stop` | 初始化或停止 Basalt + RKNN Hand |
| `/api/spatial/restart` | 算法异常时停止并重新初始化已配置的算法 |
| `/api/capture/stop` | 通过 POST 关闭采集服务 |
| `/vio/trajectory` | 最近最多 750 个轨迹点 |
| `/vio/status` | VIO 算法名、帧数、跳帧和处理时间 |

若页面显示 `No current capture`，先检查采集进程是否存在、`/health` 的 `age_ms` 是否持续增长，以及
共享内存名称是否一致。预览会保留最后一帧；这不是实时图像。

## RK3588 联合启动与网页控制

推荐使用统一启动脚本。它让采集、算法监管、Basalt、Hand Tracker 和预览保持独立进程，并固定已经
实测的 CPU 亲和性。默认配置 `config/pipeline_rk3588.conf` 使用 `preview` 启动，不写盘；在网页按
`Start recording` 后才按 `RECORD_MODE` 启动录制，默认是 RK3588 MPP H.265。

```bash
cd /home/pi/FayCapture
scripts/run_pipeline.sh
```

空间计算启动配置如下，全部默认启用：

```text
SPATIAL_ENABLED=1
VIO_ENABLED=1
HAND_ENABLED=1
RECORD_MODE=h265
H265_BACKEND=mpp
H265_QUALITY=18
UI_MODE=portrait
GPIO_ENABLED=1
GPIO_BUTTON_ENABLED=0
BOARD_LED_ENABLED=1
```

配置优先级为“命令行参数 > `FAY_*` 环境变量 > `config/pipeline_rk3588.conf` > 内置默认值”。例如：

```bash
# 启动采集和网页，但等待用户在网页开启全部空间计算
scripts/run_pipeline.sh --disable-spatial

# 只允许 Basalt；网页总开关不会启动 Hand Tracker
scripts/run_pipeline.sh --enable-spatial --enable-vio --disable-hand

# 环境变量形式仍然支持
FAY_ENABLE_SPATIAL=1 FAY_ENABLE_VIO=0 FAY_ENABLE_HAND=1 \
  scripts/run_pipeline.sh

# 例如改为严格无损 FFV1；命令行优先于配置文件
scripts/run_pipeline.sh --record-mode ffv1
```

### 存储与硬件状态灯

RK3588 配置默认不填写 `OUTPUT_ROOT`。启动器会在显式命令行/环境变量和配置路径都为空时，扫描
`findmnt` 中已挂载且可写的 `/dev/mmcblk0p*`，将数据写入该挂载点下的
`FayCapture/captures`。没有可用 SD 挂载时使用 `FALLBACK_OUTPUT_ROOT`，不会自动分区、格式化或
挂载 `/dev/mmcblk0`。

ARM 的硬件旁路进程为 `fay_hardware_controller`。板载 `led1` 对应原理图信号 `GPIO1_A6_LED1`，
默认低电平点亮。NanoPi-M6 Ubuntu 24.04 实机暴露为 `/sys/class/leds/user_led`，并保留
`/sys/class/leds/led1` 兼容回退；sysfs 不可写时再使用 libgpiod 线名和 `gpiochip1` 偏移 6。
外接按键模块按此前接线建议使用物理 Pin 7；NanoPi-M6 实机映射为 `PIN_07`、`gpiochip4` offset 8，
低电平有效，默认关闭以避免
浮空输入误触发。接好线后设置 `GPIO_BUTTON_ENABLED=1`，可同时按需启用模块 LED。

安装包会创建 `gpio` 组并通过 udev 授予 GPIO character device 和 `user_led` 属性权限；首次安装后需
重新登录桌面会话或重启，当前用户才会获得新组权限。

按键只切换录制，不停止采集服务。停止时会向算法监管 socket 发送 `snapshot <session>`，因此与网页
停止录制一样保存当前 VIO、Hand 和运行状态文件。控制器本身即使 GPIO 线不可用也不会使采集退出。

### 页面布局与 Chromium

ARM 启动器默认向 `fay_preview` 传入 `--ui-mode portrait`，x86_64 传入 `landscape`。该设置只影响
CSS 布局，运行期可用 `FAY_UI_MODE` 或 `--ui-mode` 覆盖。运行
`scripts/install_chrome_mobile_mode.sh` 后，桌面 Chromium 包装器使用移动 UA、触控参数和
`--password-store=basic`，不再调用桌面 keyring。

`SPATIAL_ENABLED` 是初始总开关；网页可在运行期改变它。`VIO_ENABLED` 和 `HAND_ENABLED` 是本次
启动的独立许可：配置为 `0` 的算法不会被网页总开关启动，需要修改配置或启动参数后重启流水线。
关闭空间计算只终止两个算法子进程，不停止 SDK、双目、IMU、MPP 录制或 MJPEG。再次开启会创建
新的 Basalt/RKNN 进程和初始化原点；`vio.csv` 使用 `# spatial-generation N` 标记每个 VIO 分段，
历史数据不会因重新初始化而被覆盖。

打开 `http://192.168.1.3:8001/` 后，`Start recording` / `Stop recording` 控制当前会话；Start recording
使用配置中的 `RECORD_MODE`，不会再把编码格式硬编码在网页中。
`Stop capture` 关闭采集服务。对应的本机控制 socket 默认是
`/tmp/fay_capture_control.sock`，命令为 `status`、`start_recording h265`、`stop_recording`
和 `shutdown`。算法监管 socket 是 `/tmp/fay_algorithm_control.sock`，命令为 `status`、`start`、
`stop`、`restart`、`snapshot <session>` 和 `shutdown`。浏览器停止录制时 Preview 会调用 snapshot，
把当时的 VIO、Hand 和状态文件独立复制到该会话。重启 `fay_preview` 不会停止采集、VIO 或 Hand Tracker。

页面的双目 MJPEG 是质量 80、宽度上限 1600 的监控预览，默认显示 SDK 原始鱼眼图像；仅显式传入
`--rectify-preview` 才矫正浏览器画面。Hand Tracker 同样默认在半分辨率原始鱼眼图像上检测，只在
三角化时通过 `cv::fisheye::undistortPoints` 把像素变成标定射线，三维输出始终是 `camera0` 原始
光学坐标。`/api/calibration` 返回 SDK 工厂外参；Spatial View 使用
`p_cam1 = R_cam1_cam0 p_cam0 + t_cam1_cam0` 和 `p_cam0 = R_cam0_imu p_imu + t_cam0_imu`。

### 录制编码选择

| 模式 | 文件 | 特性 |
| --- | --- | --- |
| `h265` | `stereo_h265.mkv` | RK3588 MPP / x64 libx265，默认质量 18，推荐日常采集 |
| `ffv1` | `stereo_ffv1.mkv` | FFV1 数学无损，CPU/空间开销显著更大，用于基准和归档 |
| `raw` | `stereo.bin` | 原始拼接图像，体积最大，适合逐字节复现 |

MPP 的 QP 越低质量越高、文件越大；`QP 18` 不是数学无损，但通常比 QP 10 明显节省空间，仍保留
较高视觉质量。可通过配置 `H265_QUALITY`、环境变量 `FAY_H265_QUALITY` 或启动参数
`--h265-quality` 调整。视频模式
可通过 `RECORD_MODE`、`FAY_RECORD_MODE` 或 `--record-mode` 配置。网页启动录制默认采用该值。

网页实时遥测使用一条持久 SSE 连接，而不是让 IMU 等待 VIO 或为每次刷新新建 HTTP 连接。服务端
分别以约 30/20/20 Hz 发布 IMU/Hand/VIO 最新状态，浏览器通过 `requestAnimationFrame` 绘图；
完整 VIO 轨迹只按 4 Hz 更新。Hand 的 2D 框和 21 点会叠加到双目预览，左/右手使用不同颜色；
空间视图只显示已进入相机 0 坐标系的 3D Hand 结果。

### 开发板桌面一键启动

首次安装或更新桌面快捷方式：

```bash
cd /home/pi/FayCapture
scripts/install_desktop_launcher.sh
```

它在 `/home/pi/Desktop/FayCapture.desktop` 安装 `FaySense Capture` 图标。建议操作流程：

1. 在 RK3588 屏幕双击 `FaySense Capture`。
2. 浏览器打开或刷新 `http://192.168.1.3:8001/`。
3. 按需控制空间计算和录制。
4. 工作结束后点击 `Stop capture`；统一启动脚本会依次回收 Preview、算法监管、VIO 和 Hand。
5. 下一次采集再次双击桌面图标，然后刷新浏览器。

启动脚本使用 `/tmp/fay-runtime/pipeline.lock` 防止重复实例，连续双击只保留一套采集流水线。桌面启动
诊断写入 `/tmp/fay-runtime/desktop-launch.log`；各进程日志位于同一目录。

## 记录会话

### RAW

```bash
./build/fay_capture --config config/fays_vikit_rk3588.yaml \
  --mode raw --output /home/pi/captures --duration 30
```

### MPP H.265 近无损视频

```bash
taskset -c 4,5 ./build/fay_capture --config config/fays_vikit_rk3588.yaml \
  --mode h265 --output /home/pi/captures --duration 60 --min-free-gib 4 --h265-quality 10
```

MPP 编码依赖板端 GStreamer `mpph265enc` 插件。视频编码在线程/子进程中执行；编码性能不足时
只会丢弃视频消费者帧，不会反压 SDK 回调。固定 QP 越低画质越高、文件越大；压缩率受场景影响，
不能将其当作固定容量规划依据。

### 会话文件

| 文件 | RAW | FFV1 | 内容 |
| --- | --- | --- | --- |
| `session.json` | 是 | 是 | SDK 信息、完成状态、计数和异常统计 |
| `capture_config.yaml` | 是 | 是 | 本次配置快照 |
| `stereo.bin` | 是 | 否 | 每帧含 `ImageRecordHeader` 的原始拼接双目图像 |
| `stereo_ffv1.mkv` | 否 | 是 | 无损灰度双目拼接视频 |
| `stereo_h265.mkv` | 否 | 是 | RK3588 MPP H.265 近无损彩色双目拼接视频 |
| `imu.csv` | 是 | 是 | 用户可直接读取的 IMU CSV，列为序号、SDK 纳秒时间戳、主机单调时间戳、三轴陀螺仪和三轴加速度 |
| `imu.bin` | 是 | 是 | 固定长度 `ImuRecord` 序列，保留用于高性能/兼容旧解析器 |
| `frames.csv` / `video_frames.csv` | 是 | 是 | 帧时间戳、图像属性和索引 |
| `sync.csv` | 是 | 是 | 每帧对应的 IMU 序号区间 |
| `vio.csv` | 是 | 是 | 停止录制时快照的 Basalt 位姿（纳秒时间戳、位置、四元数） |
| `hands.jsonl` | 是 | 是 | 停止录制时快照的双目 2D/3D Hand 结果 |

当前配置下 SDK 返回一张上下拼接图像：总尺寸约 `1280 × 1600`，上、下各为一个 1280×800 单目图。
以 `frames.csv` 的实际值为准。

完成后进行完整性检查：

```bash
python3 tools/inspect_session.py /home/pi/captures/<session>
python3 tools/export_imu_csv.py /home/pi/captures/<session>
python3 tools/extract_stereo_frame.py /home/pi/captures/<session> --index 100
```

转换为 HumanEgo 文档序列（Python 标准库 + 系统 `ffmpeg`/`ffprobe`，不需要 pip）：

```bash
python3 tools/convert_to_humanego.py /home/pi/captures/<session>
python3 tools/convert_to_humanego.py /home/pi/captures/<session> --camera right --output /data/out
```

输出位于 `<session>/humanego/preprocess/all_data/<frame>/`，包含 `rgb.png`、
`aria_cam_rgb.json`、`aria_hands.json`、`aria_slam.json`、`aria_phases.json` 和
`training_data.json`。视频帧、VIO 和 Hand 均按 SDK 传感器纳秒时间戳对齐；不执行 HumanEgo 后续模型预处理。

## Hand 推理后端

统一启动脚本在 RKNN 构建和两份 `.rknn` 模型都存在时优先使用 NPU；否则选择
`models/onnx/mediapipe_hand-onnx-float/*_op11.onnx`，通过已有 OpenCV DNN 在 CPU 上推理。
ONNX 不引入 ONNX Runtime。也可用 `FAY_HAND_DETECTOR`、`FAY_HAND_LANDMARK` 和
`FAY_HAND_ANCHORS` 显式指定模型。RK3588 上 ONNX 只用于兼容验证，正常部署仍应使用 RKNN；
非瑞芯微 x86/ARM 主机可用 `-DFAY_ENABLE_RKNN=OFF` 直接构建 Hand Tracker。

## Basalt VIO（推荐）

Basalt 使用原生 KB4 鱼眼模型和双目 + IMU 滑窗优化，是本项目当前可靠的实时定位基线。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DFAYS_SDK_ROOT=/home/pi/FaysSense_VI_Kit_Release-v3.9.0 \
  -DFAY_ENABLE_BASALT=ON -DBASALT_ROOT=/home/pi/basalt-rk
cmake --build build --target fay_vio_basalt --parallel 1

taskset -c 6,7 ./build/fay_vio_basalt --shm /fay_capture_vio \
  --calib config/fays_basalt_calib.json --config config/basalt_realtime.json \
  --trajectory /tmp/fay_basalt_trajectory.csv --status /tmp/fay_basalt_status.json
```

运行 Basalt 前，采集端必须包含 `--vio-shm /fay_capture_vio`。更新工厂标定时，可使用：

```bash
python3 tools/export_basalt_calib.py calibration/stereo_calib.yaml config/fays_basalt_calib.json
```

导出器会将 SDK 的 IMU→相机外参转换为 Basalt 所需的相机→IMU 外参，并写入相机/IMU 时间偏移。
Basalt 报告的 `latest_ms` / `average_ms` 是异步图像提交到状态输出的端到端等待时间。

## 实验 VIO 后端

### ORB-SLAM3

ORB-SLAM3 使用 `IMU_STEREO` 和 KB4 双目设置。它具有 GPL-3.0-or-later 许可证，且在当前 RK3588
上有较高 CPU/内存负担，静止或低纹理场景中的初始化也不稳定。只用于研究对照。

上游源码的 KB4 右目畸变读取存在问题；构建前必须应用本项目的受校验补丁并重编译上游库：

```bash
python3 tools/patch_orbslam3_kb4.py /home/pi/ORB_SLAM3
```

然后以单线程构建适配器：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DFAYS_SDK_ROOT=/home/pi/FaysSense_VI_Kit_Release-v3.9.0 \
  -DFAY_ENABLE_ORB_SLAM3=ON -DORB_SLAM3_ROOT=/home/pi/ORB_SLAM3
cmake --build build --target fay_vio_orbslam3 --parallel 1
```

### LK-PnP

`fay_vio_lk_pnp` 将 KB4 双目图像重映射到 320×200 虚拟针孔校正图，再运行 Shi–Tomasi、LK 光流、
SAD 双目匹配和 PnP-RANSAC。它资源占用低，但没有滑窗 BA、闭环或重定位；只能作为算法对照，不可
未经已知距离验证就用于量测。

```bash
./build/fay_vio_lk_pnp --shm /fay_capture_vio \
  --settings config/fays_orbslam3_stereo_inertial.yaml \
  --trajectory /tmp/fay_lk_pnp_trajectory.csv --status /tmp/fay_lk_pnp_status.json
```

## 运行约束与排障

- RK3588 构建时使用 `--parallel 1`，最多 2；ORB-SLAM3 的无约束并发构建可能耗尽内存。
- 同一时刻仅启动一个 `fay_vio_*` 进程。停止算法用 `Ctrl+C` 或 `SIGTERM`，不需要停止采集和预览。
- NanoPi-M6 联合运行时：采集/MPP 使用 CPU 4–5，Basalt 使用 6–7，Hand 的 CPU 侧使用 0–3；
  Preview 也固定在 0–3 并默认 `nice 10`，避免全幅 JPEG 编码抢占采集/VIO 大核。可直接使用
  `scripts/run_pipeline.sh`，或手工用 `taskset` 保持该分配。
- `raw` / `ffv1` / `h265` 消耗较快；开始长录制前先检查 `df -h` 和 `--min-free-gib`。
- `scripts/tune_rk3588_runtime.sh` 仅用于临时 USB 缓冲 / DDR governor 调优，不写开机配置；应用前先了解
  当前系统策略。
- 若出现 VIO 轨迹异常，先记录同一路径的 FFV1/RAW，并比对图像时间戳间隙、IMU 回退计数与已知距离。
