# 架构与实时性边界

FayCapture 的首要目标是让传感器采集保持独立、可预测。相机 SDK 回调绝不等待编码、文件系统、网络、
浏览器或算法处理；每个下游分支都有自己的有界缓冲与退化策略。

## 数据流

```text
image callback ─► fixed frame pool ─► recorder thread ─┬─► raw / FFV1 / MPP writer
                                                        ├─► preview shared memory ─► fay_preview ─► source-fisheye MJPEG
                                                        │                         └─► Hand Tracker ─► RKNN/ONNX + fisheye-ray stereo 3D
IMU callback   ─► fixed SPSC IMU ring ────────────────┴─► VIO shared-memory rings ─► Basalt
                                                                                     ▲
fay_preview UI ─► local control socket ─► fay_algorithm_supervisor ───────────────────┘
hardware controller ─► capture control socket / algorithm snapshot
```

`recorder thread` 是数据扇出点。虽然名称保留为 recorder，它在 `preview` 模式中不写盘，仍负责按
时间顺序整合帧和 IMU，并向已启用的消费者发布数据。

## 进程与职责

| 进程 / 模块 | 职责 | 缓冲策略 | 不应做的事 |
| --- | --- | --- | --- |
| `fay_capture` | SDK 生命周期、采集、排序、记录、发布共享内存 | 固定图像池 + SPSC IMU 环 | SDK 回调中编码、I/O、网络、VIO |
| `fay_preview` | JPEG、MJPEG HTTP、标定状态和轨迹页面 | latest-frame，仅保留最新图像 | 回压采集端或读取 VIO 输入环 |
| `fay_algorithm_supervisor` | VIO/Hand 生命周期、重初始化、状态和异常退出码 | 不处理传感器数据 | 承担采集、图像算法或网页渲染 |
| `fay_hardware_controller` | ARM 按键去抖、录制切换、板载/模块 LED 状态 | 独立进程、状态轮询 | 不接触采集帧和算法输入 |
| `fay_vio_*` | 读取时间同步的双目/IMU 并写轨迹 | 独立图像 / IMU 共享内存环 | 阻塞或控制采集端 |
| `fay_hand_tracker` | latest-frame 鱼眼双目、RKNN/ONNX 手部检测、形状约束与三角化 | 只读 Preview 共享内存 | 反压采集或与 VIO 交叉调度左右目 |
| FFV1 子进程 | 无损压缩 | 独立预分配、有界队列 | 占用 SDK 回调或主记录队列 |

## 时间与同步

- 所有传感器同步使用 SDK 的硬件纳秒时间戳；主机单调时钟仅用于诊断延迟。
- 每帧 VIO 输入包含其前一图像时间点之后、当前图像时间点之前（含当前点）的 IMU 样本。
- 适配器剔除非严格递增的 IMU 时间戳，避免负 `dt` 进入积分器。
- 工厂标定包含相机/IMU 外参与时间偏移。不同算法的坐标原点可能不同，前端显示的距离是相对于该算法
  本次初始化原点的估计值。
- Hand Tracker 和浏览器预览共享同一份 SDK 导出的 `fays_factory_calib_*.yaml`。检测在原始鱼眼像素
  坐标中进行，三角化时独立对左右目 21 点反畸变得到射线；Hand JSON 的 `coordinate_frame` 是
  `camera0`，`image_space` 为 `source_fisheye`。预览矫正是可选显示项，不进入默认算法链路。
- 录制路径同时生成 `imu.csv` 和兼容用的 `imu.bin`。CSV 在 recorder 的批量写线程中生成，不在 SDK
  回调中格式化；视频编码器仍是独立有界消费者。MPP 默认 H.265 QP 18，FFV1 仍可用于严格无损。

## 背压与故障处理

| 情况 | 行为 |
| --- | --- |
| 图像池耗尽 | 丢弃该图像并计数，SDK 回调立即返回 |
| IMU 队列满 | 丢弃该 IMU 样本并计数 |
| FFV1 队列满或编码器失败 | 仅丢弃视频编码消费者帧；原始采集与预览继续 |
| VIO 落后 | VIO 自身检测共享内存覆盖并跳帧；采集端不等待 |
| UI 关闭空间计算 | 监管进程停止 Basalt 和 Hand；采集、录制和预览保持运行 |
| UI 再次开启空间计算 | 创建新的算法进程和 VIO 分段；传感器时间线不重启 |
| 浏览器慢或断开 | 仅影响对应 HTTP 客户端；预览进程可独立重启 |
| 可用磁盘低于阈值 | `raw` / `ffv1` 正常停止，`preview` 不受影响 |

## 性能原则

1. 所有跨线程队列必须有固定上限。
2. 图像缓冲启动时预分配，禁止按帧堆分配。
3. 预览与 VIO 不共享同一消费语义：前者可以只要最新帧，后者必须消费完整的时间序列。
4. 只有一个 VIO 进程应消费实时输入，以控制 RK3588 的 CPU、内存和热量预算。
5. 任何新算法（例如 Hand Tracker）都应接入独立 latest-only 或有界队列，先定义资源预算再接入。

运行命令、录制格式和各 VIO 后端的限制见 [OPERATIONS.md](OPERATIONS.md)。
