# 依赖边界

## FayCapture 静态链接路径

FayCapture 使用 `libbasalt_internal.a`。该文件只包含 Basalt 自身编译出的目标
代码，链接时仍需要目标系统提供：

| 组件 | 形式 | 是否包含在库中 |
| --- | --- | --- |
| Eigen | 头文件模板库 | 否，编译期需要 |
| Sophus | 头文件模板库 | 否，编译期需要 |
| cereal | 头文件序列化库 | 否，编译期需要 |
| CLI11 / magic_enum / nlohmann/json | 头文件 | 否，源码树提供头文件 |
| OpenCV | 动态库 | 否，运行时/链接时需要 |
| oneTBB | 动态库 | 否，运行时/链接时需要 |
| fmt | 动态库 | 否，运行时/链接时需要 |
| pthread / rt / libstdc++ | 系统库 | 否 |
| OpenGV / Pangolin | 可选源码组件 | 本配置未使用 |

因此，复制预编译库的前提是 CPU 架构、编译器 ABI 和 OpenCV/TBB/fmt 等版本兼容；
否则应在目标板重新配置并编译。静态库并不会绕过这些动态库的版本要求。

## Monado/VIT 路径

`thirdparty/vit/`、`src/vit_tracker.cpp` 和 `src/monado/slam_tracker_ui.hpp`
用于构建 `libbasalt.so` 的 VIT C API。只有把 Basalt 作为 Monado 的 SLAM/VIT
后端加载时，才需要 Monado 侧的运行时接口。FayCapture 直接调用核心静态库，
不依赖 Monado 服务或 GUI。
