# 运行、记录与 VIO 手册

本手册面向已在 RK3588 部署 FayCapture 和 FaysSense VIKit SDK 3.9.0 的使用者。常用入口和项目
概览见仓库根目录的 [README](../README.md)。

## 采集与预览

采集与预览必须使用同一共享内存名称；先启动采集，再启动预览。`preview` 是默认模式，完全不写盘。

```bash
taskset -c 4,5 ./build/fay_capture --config config/fays_vikit_rk3588.yaml \
  --mode preview --duration 0 \
  --preview-shm /fay_capture_preview --preview-fps 10 \
  --vio-shm /fay_capture_vio

./build/fay_preview --shm /fay_capture_preview --port 8001 \
  --fps 10 --quality 80 --max-width 1600
```

预览接口：

| 地址 | 用途 |
| --- | --- |
| `/` | 双目 MJPEG 与可选轨迹页面 |
| `/health` | 最新帧状态、帧序号与年龄 |
| `/vio/trajectory` | 最近最多 750 个轨迹点 |
| `/vio/status` | VIO 算法名、帧数、跳帧和处理时间 |

若页面显示 `No current capture`，先检查采集进程是否存在、`/health` 的 `age_ms` 是否持续增长，以及
共享内存名称是否一致。预览会保留最后一帧；这不是实时图像。

## 记录会话

### RAW

```bash
./build/fay_capture --config config/fays_vikit_rk3588.yaml \
  --mode raw --output /home/admin/captures --duration 30
```

### FFV1 无损视频

```bash
taskset -c 4,5 ./build/fay_capture --config config/fays_vikit_rk3588.yaml \
  --mode mpp --output /home/pi/captures --duration 60 --min-free-gib 4 --mpp-qp 10
```

FFV1 依赖系统 `ffmpeg`。视频编码在线程/子进程中执行；编码性能不足时只会丢弃视频消费者帧，
不会反压 SDK 回调。压缩率受场景影响，不能将其当作固定容量规划依据。

### 会话文件

| 文件 | RAW | FFV1 | 内容 |
| --- | --- | --- | --- |
| `session.json` | 是 | 是 | SDK 信息、完成状态、计数和异常统计 |
| `capture_config.yaml` | 是 | 是 | 本次配置快照 |
| `stereo.bin` | 是 | 否 | 每帧含 `ImageRecordHeader` 的原始拼接双目图像 |
| `stereo_ffv1.mkv` | 否 | 是 | 无损灰度双目拼接视频 |
| `stereo_h265.mkv` | 否 | 是 | RK3588 MPP H.265 近无损彩色双目拼接视频 |
| `imu.bin` | 是 | 是 | 固定长度 `ImuRecord` 序列 |
| `frames.csv` / `video_frames.csv` | 是 | 是 | 帧时间戳、图像属性和索引 |
| `sync.csv` | 是 | 是 | 每帧对应的 IMU 序号区间 |

当前配置下 SDK 返回一张上下拼接图像：总尺寸约 `1280 × 1600`，上、下各为一个 1280×800 单目图。
以 `frames.csv` 的实际值为准。

完成后进行完整性检查：

```bash
python3 tools/inspect_session.py /home/admin/captures/<session>
python3 tools/export_imu_csv.py /home/admin/captures/<session>
python3 tools/extract_stereo_frame.py /home/admin/captures/<session> --index 100
```

## Basalt VIO（推荐）

Basalt 使用原生 KB4 鱼眼模型和双目 + IMU 滑窗优化，是本项目当前可靠的实时定位基线。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DFAYS_SDK_ROOT=/home/admin/FaysSense_VI_Kit_Release-v3.9.0 \
  -DFAY_ENABLE_BASALT=ON -DBASALT_ROOT=/home/admin/basalt-monado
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
python3 tools/patch_orbslam3_kb4.py /home/admin/ORB_SLAM3
```

然后以单线程构建适配器：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
  -DFAYS_SDK_ROOT=/home/admin/FaysSense_VI_Kit_Release-v3.9.0 \
  -DFAY_ENABLE_ORB_SLAM3=ON -DORB_SLAM3_ROOT=/home/admin/ORB_SLAM3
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
  可直接使用 `scripts/run_rk3588_pipeline.sh`，或手工用 `taskset` 保持该分配。
- `raw` / `ffv1` 消耗较快；开始长录制前先检查 `df -h` 和 `--min-free-gib`。
- `scripts/tune_rk3588_runtime.sh` 仅用于临时 USB 缓冲 / DDR governor 调优，不写开机配置；应用前先了解
  当前系统策略。
- 若出现 VIO 轨迹异常，先记录同一路径的 FFV1/RAW，并比对图像时间戳间隙、IMU 回退计数与已知距离。
