# 开发记录

## 2026-08-08：ARM GPIO、SD 存储和平台 UI 默认值

- 工程版本升级为 0.3.0，避免新增硬件和平台行为后覆盖已有 0.2.0 产物。
- 新增独立 `fay_hardware_controller`，使用 libgpiod v1 API；外接按键默认关闭，板载
  `GPIO1_A6_LED1` 默认低电平点亮。实机 LED class 为 `/sys/class/leds/user_led`，并保留
  `/sys/class/leds/led1` 兼容回退。
- 按键停止录制后自动请求算法监管器快照，保持与网页停止录制相同的会话文件完整性。
- ARM 在显式存储路径为空时优先使用已挂载可写的 `/dev/mmcblk0p*`，不自动格式化或挂载。
- ARM 预览默认 portrait，x86_64 默认 landscape；Chromium 包装器增加 `--password-store=basic`。

## 2026-08-06：正式工程化与双架构发布准备

- UI 不再显示 Palm detector ROI 框，只保留 21 点、骨架、左右手和置信度。
- 相机依赖裁成 `libfays_vikit.so`、`libft602.so`、公开头文件和 udev 规则；移除未使用的
  stereo-depth 强制依赖，安装二进制改为 `$ORIGIN` 相对 RUNPATH。
- 将裁剪 Basalt 源码和 RK3588 artifacts 直接纳入 `third_party/basalt`，补齐上游 Sophus
  子模块，并提供独立单线程构建脚本。
- 内置 RKNN 2.3.0 aarch64 runtime/header 与 RKNN 模型；x64 明确使用 OpenCV DNN ONNX。
- H.265 统一为 `h265` 模式：aarch64 默认 GStreamer MPP，x64 默认 FFmpeg/libx265；编码帧率
  改为配置值，不再在 Recorder 中硬编码 25 FPS。
- 新增 CMake install、CPack TGZ/DEB、Deb postinst/prerm、双架构 build/package 脚本、动态
  V4L2 节点配置、50 FPS 独立测试档和 Chromium 移动端 UA/小屏模式安装器。
- 重写 README，并新增 camera-only 指南，明确 V4L2 raw、SDK callback 和标定边界。
- 50 FPS 对照测试：满分辨率 V4L2 返回 0-byte error buffer，半分辨率实际仍为 25 FPS，VIKit
  满分辨率配置没有图像 callback 并报 `Stereo timeout`；因此正式配置继续使用 25 FPS。

## 2026-07-30：第一阶段盘点与采集核心

环境与设备：

- 本地 SDK：FaysSense VIKit 3.5.2-r1；线上最新文档显示 3.9.0，因此当前实现严格以本地
  3.5.2 头文件和 aarch64 动态库为准。
- RK3588：Ubuntu 22.04.5、Linux 6.1.141、8 核、7.7 GiB 内存、OpenCV 4.5.4。
- 相机枚举为 FTDI 602e USB 3.0 设备；SDK 脚本识别
  `stereo_dev_port=/dev/video1`、`imu_dev_port=/dev/video3`。
- 当前配置：单目 1280x800、双目 25 FPS、RAW、IMU 开启。
- `/home/admin` 位于 RK3588 eMMC/ext4；可用空间约 20 GiB。

旧 Qt 项目 `/home/admin/FayDataCollector` 的主要问题：

- 图像、IMU 和 VIO 在同一轮询线程串行执行；每帧 VIO 会额外 clone 图像。
- 每取得一帧后固定轮询 10 次 IMU，并穿插 `usleep(1000)`，造成数据源互相阻塞。
- Qt signal、显示转换和算法处理进入采集热路径。
- SDK 官方 `record.cpp` 逐帧 BMP 编码/小文件写入，IMU CSV 高频格式化并 flush。
- 官方轮询队列只复制 `AtrakImage` 结构体而不复制底层图像，队列中的指针指向同一复用
  缓冲区，存在帧内容被覆盖的风险。

第一版实现决策：

- 使用 SDK 图像/IMU 回调，两个数据源互不阻塞。
- 图像回调复制到预分配内存池；IMU 回调复制到固定环形队列。
- 单独记录线程批量写 IMU、顺序写原始图像，核心不使用 Qt/OpenCV。
- SDK 3.5.2 的 `libfays_vikit.so` 未声明 OpenCV ELF `NEEDED` 项，但含未解析 OpenCV
  符号；应用链接时需显式加入 `opencv_core`、`opencv_imgproc`，采集代码本身不调用它们。
- 原始传感器时间戳是同步基准；主机 `CLOCK_MONOTONIC` 时间仅用于测量到达延迟。
- `sync.csv` 为每帧记录 `(上一图像时间戳, 当前图像时间戳]` 的 IMU 样本区间。
- Web 展示、VIO、Hand Tracker 后续作为独立消费者或进程接入，不允许反压采集回调。

待实机验证：

- SDK 回调实际帧尺寸、字节数、左右目上下顺序。
- 25 FPS 持续采集时的图像/IMU 实际速率和任何 SDK 序号跳变。
- 图像与最近 IMU 的时间差分布、每帧 IMU 数量分布、时间戳是否同一硬件时钟域。
- eMMC 连续写入吞吐和长时间温度/CPU 频率稳定性。

### 10 秒实机短测

- 稳定图像速率 24.9 FPS，IMU 约 1035 Hz；管线图像/IMU 丢弃均为 0。
- 图像格式为 1280x1600x1、2,048,000 bytes，双目按上下方向拼接。
- 稳定帧间 IMU 数量 41–42；最近 IMU 与图像时间差平均约 484 us、最大 960 us。
- 图像与 IMU 时间戳均无回退，确认处于同一硬件时间域。
- 出现 1 次 80 ms 图像时间戳间隔（正常 40 ms），但 SDK 序号连续且管线无丢弃，归类为
  相机/SDK 上游的传感器周期缺口，后续单独统计。
- RAW 图像负载约 48.83 MiB/s，即约 171.7 GiB/小时。

### 20/30 秒复测与系统诊断

- 20 秒：482 图像、20,705 IMU，管线零丢弃；峰值 RSS 约 129 MiB，整进程 CPU 约 33%
  （约三分之一个 CPU 核心）。
- 30 秒：733 图像、31,077 IMU，管线零丢弃，完整性检查 PASS。
- 系统初始 `usbfs_memory_mb=16`、DDR governor=`dmc_ondemand`。按官方 FAQ 临时改为
  2048 / `performance` 后，管线性能稳定，但 30 秒内仍有 1 次 80 ms 上游周期缺口。
- UVC `-71` 日志集中出现在 SDK 启动阶段，与运行中 80 ms 时间戳缺口时刻不重合，暂不能
  认定为直接原因。设置不做持久化，重启会恢复。
- AddressSanitizer + UndefinedBehaviorSanitizer 版本完成 5 秒实机采集，无报错；106 图像、
  5,189 IMU，完整性检查 PASS，该轮所有图像间隔均为 40 ms。
- A/B 测试后已把 `usbfs_memory_mb` 和 DDR governor 恢复为原值 16 / `dmc_ondemand`；
  调优脚本保留但未安装为开机服务。

## 2026-07-31：SDK 3.9.0 升级与独立 Web 预览

- 新 SDK 位于 `/home/admin/FaysSense_VI_Kit_Release-v3.9.0`，未覆盖旧 SDK；采集项目默认
  链接 3.9.0 的 `libfays_vikit.so`，实机确认稳定约 25 FPS 和约 1035 Hz，管线零丢弃。
- 新版默认示例配置的设备节点和分辨率不适配当前硬件，因此新增
  `config/fays_vikit_rk3588.yaml`（`/dev/video1`、`/dev/video3`、单目 1280x800、25 FPS）。
- `fay_capture --preview-shm ... --preview-fps 10` 在写盘线程成功写入图像后限频发布最新帧；
  `fay_preview` 独立进程读取 POSIX shared memory、拼成左右并排画面、JPEG 编码并提供 MJPEG。
- 35 秒实机复测中共享内存 generation 连续递增，MJPEG 端点 1 秒输出约 405 KiB，确认实时数据
  路径正常。采集结束后预览服务仍保留最后一帧，因此视觉上会像静止图像。
- 修复预览流在 3 秒无新帧时自动断开的行为，并增加 `/health` 与页面状态：超过 1.5 秒未更新时
  明确显示 `No current capture`，下一次采集启动后同一浏览器页面会恢复更新。

## 2026-07-31：安全采集模式与 FFV1 无损视频

- 原先 CLI 默认记录 RAW，单目 1280x800、25 FPS 的上下拼接双目约为 48.8 MB/s；这会在短时间
  填满 eMMC，且 YAML 相机配置不应承担应用层记录策略。
- 采集模式改为显式 `--mode preview|raw|ffv1`，默认 `preview`，不创建会话目录、不落盘；raw
  保持已有二进制格式；ffv1 输出无损 Matroska 视频、IMU 二进制和逐帧硬件时间戳 CSV。
- FFV1 使用独立预分配、有限容量的消费者队列及 ffmpeg 子进程，不能反压 SDK 回调。10 秒实机验证
  212 帧、零采集丢帧、FFV1 视频 164 MB、ffprobe 确认 codec=ffv1、gray、1280x1600、212 帧。
- raw/ffv1 默认在可用空间低于 2 GiB 时正常停止；阈值可由 `--min-free-gib` 调整。
# 2026-07-31 — Basalt realtime VIO baseline

- 新增独立 VIO 共享内存环：`VioInputPublisher` 从记录线程扇出每帧的下采样双目灰度图
  （每目 `640x400`，与工厂 KB4 标定一致）与原始 IMU；不使用 latest-only Web preview，且不反压
  SDK 回调。
- 新增 `fay_vio_basalt`，接入 `/home/admin/basalt-monado/build/libbasalt_internal.a`。注意该目录的
  `libbasalt.so` 仅导出 Monado VIT C API，不能用于 C++ VIO 工厂；构建目标显式链接内部静态库、
  TBB、fmt 和 OpenCV features2d。
- 新增 `tools/export_basalt_calib.py`、`config/fays_basalt_calib.json` 与
  `config/basalt_realtime.json`。转换器将 SDK 的 IMU→相机外参取逆，写入 Basalt 的相机→IMU 外参；
  使用当前工厂标定的平均相机–IMU time shift `-3.809 ms`。
- 实机确认图像与 IMU 使用同一硬件时间基准（raw `sync.csv` 的最近 IMU 偏差小于 1 ms）。Basalt
  内部打印相对时间，不能误判为时钟域不同。SDK IMU 仍偶发时间回退，适配器会丢弃不严格递增的样本。
- 2026-07-31 长时 preview-only 测试：约 56 秒，采集 1338 图像/57200 IMU；Basalt 提交
  868 图像/36584 IMU，输出 867 位姿，VIO 输入环无覆盖丢帧，剔除 4 个回退 IMU。

## 2026-07-31：ORB-SLAM3 接入准备

- 使用 `https://ghfast.top/github.com/UZ-SLAMLab/ORB_SLAM3.git` 在 RK3588 获取官方源码；该项目及
  本适配器链接方式受 GPL-3.0-or-later 约束，和 BSD-3-Clause 的 Basalt 需在发布时分别处理。
- 新增 `fay_vio_orbslam3`：独立进程读取既有 VIO 共享内存，按下一图像硬件时间点截断 IMU 批次，
  使用 `System::IMU_STEREO` 和关闭的 Viewer 调用 `TrackStereo`。输出时将 ORB 返回的 `T_c_w`
  取逆为网页统一使用的 `T_w_c`。
- 新增 `config/fays_orbslam3_stereo_inertial.yaml`，从当前 KB4 工厂参数生成双相机内参、右→左外参与
  左相机→IMU 外参；此条记录仅说明接入准备，是否稳定初始化、轨迹质量和 RK3588 性能必须以完成
  上游库构建后的实机运行结果更新。
- 实机启动日志发现上游 `Settings::readCamera2()` 在 Kannala-Brandt 分支错误读取 `Camera1.k1..k4`，
  使右目畸变参数退化为左目参数。新增 `tools/patch_orbslam3_kb4.py`：它只在精确匹配该四行上游文本时
  改为 `Camera2.k1..k4`，否则报错退出；运行 VIO 前必须重新编译 ORB-SLAM3。
- 2026-07-31 实机：Pangolin 0.6 以 `-j2` 在用户目录构建（关闭 Python 与不兼容新版 FFmpeg 的
  可选驱动）；ORB-SLAM3 核心库最终以 `-j1` 构建，以免 GCC 编译大模板单元耗尽内存。适配器与
  `fay_capture --mode preview` 运行正常，轨迹 CSV 持续产生；静止设备会触发 ORB 的“运动不足”IMU
  初始化重置，故该轮不能据此评价定位精度。
- 预览服务新增只读 `/vio/trajectory`：仅读取 CSV 最后的 256 KiB、最多返回 750 个位置点；8001
  页面以独立的 500 ms 轮询绘制 X-Z 俯视轨迹，JPEG/MJPEG、HTTP 和轨迹读取均不进入采集回调。

## 2026-07-31：运行时间可观测性与 LK-PnP 对照后端

- 新增 `vio_runtime_status.hpp`。VIO 每秒以临时文件 + rename 写入状态 JSON；preview 提供
  `/vio/status` 并在页面 XYZ/距离旁显示最新与 EWMA 平均处理时间。Basalt 的时间定义为图像提交
  至异步状态输出的链路等待时间；首次实机约 81 ms（均值约 79 ms）。
- 从 `FastUvcRecorder/src/vio_worker.cpp` 移植为独立 `fay_vio_lk_pnp`：保留 100 个特征、LK 21×21/
  3 层、5×5 SAD 与 PnP-RANSAC(80)；SDK IMU 已是 rad/s、m/s²，因此适配器直接使用这些单位，并以
  工厂 camera→IMU 旋转将 PnP 相机位移转到互补姿态世界系。
- 本机不是原项目的针孔水平对极相机，故新增 KB4→320×200 虚拟针孔双目重映射；右图使用 factory
  `T_c1_c2` 旋转校正。首次实机运行约 25 FPS、仅 1 帧输入跳过、84–89 PnP 内点、处理均值约 24 ms。
  该算法没有 BA/闭环/重定位，累计位置不能未验证即视为真实距离。

## 2026-08-01：Basalt 备份与直接 V4L2 验证

- 从 RK3588 `/home/admin/basalt-monado` 导出精简源码和实际产物，保存为本机
  `Basalt_RK3588_Backup_20260801_v2`。精简源码保留 `BASALT_BUILD_SHARED_LIBRARY_ONLY=ON` 所需
  的核心源文件、VIT/Monado 适配、CMake 和必要 third-party headers；板端 CMake 配置验证通过。
- 备份的 RK3588 产物为 `libbasalt_internal.a`（约 6.97 MiB）和 `libbasalt.so`（约 3.38 MiB）。
  构建参数为 Release、GCC 11.4、float 实例化开启、double 关闭、shared-only 开启。
- 不启动 FaySense SDK，直接使用 `v4l2-ctl` 取流成功：`/dev/video1` 支持 `2560×801 GREY @25`
  和 `1280×401 GREY @50`，`/dev/video3` 支持 `10×120 YUYV @1000`。这证明原始视频/IMU 的
  V4L2 通道可独立读取。
- V4L2 节点由内核 `uvcvideo` 创建；直接 V4L2 取流不依赖 `libft602.so`。但 `libfays_vikit.so` 的
  ELF 依赖明确包含 `libft602.so`，因此运行 SDK、设备控制、ROM/标定读取仍需安装 FT602 运行库。
- V4L2 帧不自动提供 SDK `AtrakImage`/`AtrakIMU` 的应用层拆分、工厂标定和统一硬件纳秒时间语义；
  直接 V4L2 适合低层实验，当前高同步 VIO 仍以 SDK 链路为可靠基线。
## 2026-08-05：S80C 标定、Basalt 精简构建与 RK3588 联合压测

- 依据 FriendlyElec NPU 文档核对板端环境：RKNN Runtime 2.3.0、RKNPU 驱动 0.9.8；NPU 默认频率
  1 GHz。RKNN C++ Hand Tracker 继续使用 detector/core 0 与 landmark/core 1，未与 Basalt 共享进程。
- 当前设备确认是 FS-VI80-S80C，序列号 `3500000262160090`；旧 S80M 标定不再使用。Basalt 使用当前
  S80C 的 KB4 标定和 `cam_time_offset_ns=1003484`。SDK 3.9.0 返回的 IMU 噪声 ABI 字段仍标记为无效，
  算法配置暂用同系列 IMU 的保守参数。
- 板端补入 Sophus 1.24.6，启用 Basalt 内置 Sophus，并修复旧 `basalt-headers` 对 CMake ALIAS 目标的
  处理。仅生成 `basalt_internal` 和无 GUI `libbasalt.so`，未启用 Pangolin、SLAM 地图或回环模块；
  `fay_vio_basalt` 只请求 double 实例。
- S80C 静止实测约 25 秒：588 个连续位姿、0 输入跳帧，Basalt 延迟 EWMA 63.7 ms，位置最大漂移约
  3.0 mm；采集端 589 帧、25258 IMU，零软件丢弃和时间戳回退。
- 未固定 CPU 亲和性时，MPP+Basalt+RKNN 联合约 2 分钟仍无软件队列丢帧，但出现 54 个上游图像
  120 ms 时间间隔和 1 条 IMU 回退。固定亲和性为采集/MPP=`4,5`、Basalt=`6,7`、Hand CPU=`0-3`
  后，60 秒联合测试得到 1470 帧、59137 IMU、0 时间缺口、0 丢帧、Basalt 0 跳帧，MPP 编码帧数
  1470，session 状态为 complete。该分配已固化到 `scripts/run_rk3588_pipeline.sh`。
- SDK 停止阶段仍可能输出 `stereo rgb output buffer is nullptr`，但当前 Release、gdb、UBSAN 启停
  测试均正常退出；后续长稳测试继续保留该日志和进程退出码监控。

## 2026-08-05：控制通道、工业 Web 面板与实机回归

- `fay_capture` 增加 Unix socket 控制服务，`fay_preview` 通过本机控制通道代理状态查询、MPP
  录制启停和采集关闭；采集回调、Basalt、Hand Tracker 与预览仍保持独立进程边界。
- Web 面板部署到 RK3588 的 `http://192.168.1.3:8001/`，包含双目实时画面、相机参数、IMU
  六轴条形图、轻量姿态坐标轴、Basalt XYZ/轨迹、空间视图以及录制/停止控制。页面使用低负载
  2D Canvas，不引入高 GPU 占用的 3D 引擎。
- 采集控制回归会话 `/tmp/fay-control-record/20260805_102812_335`：304 帧、约 988 Hz IMU、
  25 FPS，采集和 MPP 编码均为零丢帧，`inspect_session.py` PASS。
- Web 预览 JPEG 仍为 quality 80、拼接宽度上限 1600；这只影响浏览器 MJPEG，不影响 MPP
  录像和原始标定/IMU数据。按当前要求暂不修改预览压缩参数。
- 桌面页面已实机验收；窄屏继续由 720 px 断点切换为单列布局。

## 2026-08-05：Web 遥测刷新与 RKNN Hand 关键修正

- IMU Telemetry/Attitude 已嵌入 Stereo Stream 下方；Telemetry 删除重复时间戳，Attitude 删除
  RPY 图例。System Status 只保留 Recorded frames、VIO latency、Hand 3D；VIO 改为 45° corner
  视图及单行 XYZ，Spatial View 改为从相机后上方沿相机 `+Z` 看向前方，两只手使用青/红区分。
- 旧页面把全部数据放在一个 700 ms 轮询内，实际仅约 1.4 Hz。最终实现使用单条 SSE 持久连接，
  IMU/Hand/VIO 独立以约 30/20/20 Hz 发布，完整轨迹 4 Hz，Canvas 使用
  `requestAnimationFrame`。1.2 秒抓包得到 37/25/25 个对应事件；IMU 不再受 VIO 更新频率限制，
  也避免了原先每秒约 90 次短连接和服务线程创建。
- Hand Tracker 的左右目 Palm detector 使用独立 RKNN context 在 NPU core 0/1 并行，左右目
  Landmark 使用 core 1/2 并行；没有 Palm 候选时不启动对应 Landmark。空场景总耗时由约
  85–120 ms 降至约 31–35 ms，二阶段为 0 ms；有手时约 48–65 ms，实时输出约 14–16 Hz。
- Hand live JSON 升级为 schema 2，记录 detector/landmark/geometry/总耗时、候选/检测数、左右目
  2D 框和 21 点。网页把这些结果叠加在对应双目画面，并显示 Hand Hz、处理耗时和帧序号滞后。
- 排查发现左右目同时检测到手时，大量完整有效的直接双目 21 点被后续手模型拟合阈值误删。抽样
  112 帧中 111 帧具有完整直接三角化；修正后优先保留通过形状校验的 stereo-anchored model，
  模型拟合失败但 21 点射线误差合格时回退到 direct stereo，并在 JSON 的 `geometry_source` 标明。
  修正后实测窗口内左右目同时检测的 25 帧有 18 帧输出 3D，结果来源包含 13 次 direct stereo
  和 10 次 stereo-anchored model（同帧可有多手）。
- Preview 全幅 JPEG 编码约占一个 CPU 核。统一启动脚本现将其固定到 0–3 小核并默认 `nice 10`；
  Capture/MPP 继续使用 4–5，Basalt 使用 6–7。最终运行中相机 24–25 FPS、IMU 约 980–1010 Hz、
  采集队列零丢弃，板端热区约 55–61°C。

## 2026-08-06：空间计算运行期开关与桌面一键启动

- 新增无第三方依赖的 `fay_algorithm_supervisor`。它通过独立 Unix socket 管理 Basalt 与 RKNN
  Hand 子进程；关闭空间计算不会触碰 `fay_capture`、共享内存、MPP 或 Preview，再次开启会重新
  fork/exec 两个已配置算法并更新 `generation`、PID、启动次数和退出码。
- Web 顶栏新增 `Disable/Enable spatial` 开关；VIO/Hand 关闭时面板与图像叠加明确显示 `OFF`，算法
  异常时按钮变为 `Restart spatial`。接口新增 `/api/spatial/status|start|stop|restart`。
- 新增 `config/pipeline_rk3588.conf`，默认 `SPATIAL_ENABLED=VIO_ENABLED=HAND_ENABLED=1`；统一启动
  脚本支持 `--enable/disable-spatial`、`--enable/disable-vio`、`--enable/disable-hand` 以及对应
  `FAY_ENABLE_*` 环境变量。优先级固定为命令行、环境变量、配置文件、内置默认。
- Basalt 新增 `--append`，监管进程在每次初始化前向 `vio.csv` 写入
  `# spatial-generation N`。Preview 只绘制最新分段，记录文件保留所有分段；Hand JSONL 原本即为
  append，因此算法切换不会覆盖此前的带时间戳结果。
- 实机以 `--disable-spatial` 启动时，采集稳定为 25 FPS、算法 PID 均不存在。网页开启后 generation 1
  的 Basalt/Hand PID 为 488177/488178；关闭期间相机序号由 1477 增至 1512 且 `live=true`；再次
  开启后 generation 2 PID 变为 489179/489180。浏览器按钮实测完成关闭/开启，VIO 和 Hand 均恢复。
- 新增 `/home/pi/Desktop/FayCapture.desktop` 和 `start_faycapture_desktop.sh`。启动脚本使用 `flock`
  防重入；连续执行桌面入口只产生一套 Capture/Supervisor/Preview/VIO/Hand。浏览器 `Stop capture`
  后所有进程正常返回 0、PID 文件清理，最终板端温度 35.2°C。

## 2026-08-06：恢复鱼眼链路、ONNX 回退和 HumanEgo 导出

- Preview 与 Hand Tracker 默认恢复 SDK 原始鱼眼图像。Hand 保留半分辨率、左右目并行、ROI tracking、
  handedness 滞回和尺寸约束；2D 点只在三角化阶段用 SDK 工厂 KB4 标定反投影，JSON 改为
  `image_space=source_fisheye`。实机 RKNN 结果 `rectification_ms=0`，约 16–18 Hz。
- 再次核对 SDK 外参定义：右目原点在左目为 `-R_cam1_cam0^T t_cam1_cam0`，右目坐标轴为
  `R_cam1_cam0^T`；IMU 原点和坐标轴分别为 `t_cam0_imu`、`R_cam0_imu`。当前设备数值约为
  CAM R `(80.5, 0.94, 0.45) mm`、IMU `(-4.50, 14.44, -14.18) mm`，Spatial View 使用该关系。
- 新增统一 `HandModel`：RKNN 仍为优先后端；无 RKNN 构建/模型时使用 OpenCV DNN ONNX CPU。
  两份 opset 11 模型和 2944×4 anchors 随项目保存，不引入 ONNX Runtime。板端强制 ONNX 已成功
  加载并输出状态；RK3588 CPU 约 1 Hz，仅作为兼容验证，正常板端继续使用 NPU。
- 算法监管新增 `snapshot <session>`。浏览器 Stop recording 会在 MPP 文件完成后立刻保存
  `hands.jsonl`/`vio.csv`/状态文件。实测 26 秒 MPP 会话生成 657 帧、25879 条 IMU，图像/IMU 软件
  丢弃为 0，session 同时存在 `imu.csv` 和独立 Hand 快照。
- 新增纯标准库 `tools/convert_to_humanego.py`，仅调用系统 ffmpeg/ffprobe。支持显式 session 或自动选
  当前目录最新完整会话、左右目选择和最大帧数；按传感器时间戳生成 HumanEgo 的每帧 RGB、Camera、
  Hands、SLAM、Phase 与 training JSON。实测从 H.265 会话导出 20 帧成功，其中 6 帧匹配 Hand。
