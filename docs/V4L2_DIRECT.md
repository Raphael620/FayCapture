# 直接 V4L2 读取说明

## 实机节点

本机 FT602 Superspeed Video Bridge 由 Linux `uvcvideo` 驱动枚举，不是一个需要专用内核视频驱动的
私有设备。当前双目 + IMU 模组的节点为：

| 节点 | V4L2 能力 | 用途 |
| --- | --- | --- |
| `/dev/video1` | Video Capture，GREY | 双目图像 |
| `/dev/video2` | Metadata Capture，`UVCH` | UVC payload header metadata |
| `/dev/video3` | Video Capture，YUYV 10×120 | IMU 原始数据流 |
| `/dev/video4` | Metadata Capture，`UVCH` | UVC payload header metadata |

2026-08-01 在 RK3588 上直接执行 `v4l2-ctl` 验证通过：

```text
/dev/video1  2560×801 GREY @ 25 FPS   3 帧 = 6,151,680 bytes
/dev/video1  1280×401 GREY @ 50 FPS   3 帧 = 1,539,840 bytes
/dev/video3  10×120 YUYV @ 1000 FPS   3 帧 = 7,200 bytes
```

图像节点的 `2560×801` 是桥接器定义的双目打包格式，通常对应两路 1280×800 图像和一行额外的
设备/传输保留数据；`1280×401` 同理对应两路 640×400。额外一行不能未经验证直接当作有效图像。
SDK 会负责选择模式、拆分双目、旋转/排列输出并转换为应用层的 `AtrakImage`。

查看能力：

```bash
v4l2-ctl -d /dev/video1 --list-formats-ext
v4l2-ctl -d /dev/video3 --list-formats-ext
```

## FT602 运行库是否必需

需要区分两个概念：

1. **直接读 V4L2 图像/IMU**：不需要 `libft602.so`。`uvcvideo` 已经创建 `/dev/video1` 和
   `/dev/video3`，标准 V4L2 程序可以直接打开和取流；上面的实机测试没有经过 FaySense SDK。
2. **运行 FaySense SDK**：需要。SDK 的 `libfays_vikit.so` 的 ELF `NEEDED` 项包含 `libft602.so`，
   SDK 安装脚本会把 SDK 包内对应架构的动态库复制到 `/usr/lib`。它用于 FT602 的厂商接口、设备
   控制/标定等，并不是让 `uvcvideo` 创建视频节点的内核驱动。

因此，直接 V4L2 程序至少需要：`uvcvideo`、`v4l-utils`/V4L2 API、USB3 连接、`/dev/video*` 权限。
如果程序还要读厂商控制接口、ROM/工厂标定或调用 SDK，就仍需 FT602 运行库和相应 udev 权限规则。

## 为什么看起来没有“全分辨率”

`v4l2-ctl --all` 显示的是**当前已选格式**，不是全部能力；应看 `--list-formats-ext`。本机完整列表
实际包含：

- `GREY 2560×801`，25/50 FPS；
- `GREY 1280×401`，25/50 FPS。

所以 1280×401 并不表示相机没有 1280×800 单目能力，而是当前选择了低分辨率双目打包模式。请求
高分辨率时，V4L2 宽度变成两个单目宽度之和，因而是 2560×801，而不是 1280×800。

## 与 SDK/VIO 的差异

V4L2 直接读到的是原始桥接帧和原始 IMU payload，需要自行完成：

- 拆分两目、去掉保留行、方向修正和像素格式处理；
- 解析 `/dev/video3` 的 IMU payload，转换成陀螺仪/加速度计数值和单位；
- 处理 V4L2 buffer 时间戳、UVC metadata 与图像/IMU时间关联；
- 读取工厂标定、相机–IMU 外参和时间偏移。

SDK 的 `AtrakImage` / `AtrakIMU` 已经提供应用层结构和纳秒时间戳。若目标是高同步 VIO，直接 V4L2
可以作为低层采集实验或绕过 SDK 的性能方案，但不能仅凭 `v4l2-ctl` 取流就认为获得了与 SDK 等价
的时间戳与标定语义。
