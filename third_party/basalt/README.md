# basalt-rk

面向 Rockchip RK3588 / aarch64 的 Basalt VIO 构建快照。该仓库保留了在
FaySense 双目 IMU 相机项目中实际编译并运行过的精简 Basalt 源码，以及一份
RK3588 预编译产物。

> 这是可复现的板端工作树快照，不是对上游 Basalt 的完整 fork。上游版本和
> 板端构建信息见 [`docs/BUILD_RK3588.md`](docs/BUILD_RK3588.md)。

## 目录

```text
basalt-rk/
├── CMakeLists.txt       # 精简构建入口
├── include/ src/        # Basalt 核心源码
├── thirdparty/          # basalt-headers、VIT、CLI11、json、magic_enum
├── data/                # 示例配置
├── artifacts/           # 板端头文件、库和构建信息
└── docs/                # 构建、依赖和移植说明
```

## RK3588 上重新编译

板端建议限制并行度，避免 Basalt 模板实例化耗尽内存：

```bash
cmake -S . -B build-rk3588 -G Ninja \
  -DCMAKE_BUILD_TYPE=Release \
  -DBASALT_BUILD_SHARED_LIBRARY_ONLY=ON \
  -DBASALT_INSTANTIATIONS_FLOAT=ON \
  -DBASALT_INSTANTIATIONS_DOUBLE=OFF \
  -DBASALT_BUILTIN_EIGEN=OFF \
  -DBASALT_BUILTIN_SOPHUS=ON \
  -DBASALT_BUILTIN_CEREAL=OFF
cmake --build build-rk3588 --target basalt_internal basalt --parallel 1
```

本工程快照已补齐原上游子模块中的 Sophus 头文件；Eigen 3.4+ 和 cereal 仍使用
系统开发包。`EIGEN_ROOT` 可显式指定系统 Eigen 头文件目录。`build-rk3588/` 等
构建目录已列入 `.gitignore`。

## 预编译库能否直接复制

`artifacts/lib/libbasalt_internal.a` 和 `libbasalt.so` 是 RK3588/aarch64、Release、
float-only、`-march=native` 构建的结果。准确编译器/依赖版本见 build-info；同一 CPU 特性、相近
GCC/libstdc++ ABI 和相同依赖版本时可以直接复制；跨平台或系统库版本变化时
应重新编译。

静态库不是“所有依赖都打包在一个文件里”：Eigen、Sophus、cereal、CLI11、
magic_enum、nlohmann/json 以头文件形式参与编译；运行时/最终链接仍需要
OpenCV、oneTBB、fmt、pthread、rt 和 C++ 标准库。当前 `SHARED_LIBRARY_ONLY`
构建没有编译或链接 OpenGV、Pangolin，因此这两个组件不是 FayCapture 适配器
的运行依赖。完整依赖矩阵见 [`docs/DEPENDENCIES.md`](docs/DEPENDENCIES.md)。

## Monado 关系

源码中的 `thirdparty/vit/`、`src/vit_tracker.cpp` 和
`src/monado/slam_tracker_ui.hpp` 属于 VIT/Monado C API 适配路径；它们用于
生成 `libbasalt.so`，供 Monado 加载。FayCapture 当前链接的是
`libbasalt_internal.a`，只使用 Basalt 核心接口，不需要 Monado 运行时。

## 许可证与上游

Basalt 及随附 third-party 组件按各自原始许可证发布，请在再分发前保留版权和
许可证文件。上游提交：`2968fe0`（Monado calibration injection 修复）。
