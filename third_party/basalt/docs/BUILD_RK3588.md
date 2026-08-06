# RK3588 构建记录

## 来源

- 工作目录：`/home/pi/FayCapture/third_party/basalt`
- 上游：`https://github.com/lordbagel42/basalt-monado.git`
- HEAD：`2968fe0 Fix: init supported_exts in config constructor, support Monado calibration injection`
- 平台：Ubuntu 24.04 Linux aarch64 / Rockchip RK3588（NanoPi-M6）
- 编译器：GCC 13.3.0
- 构建：CMake 3.28.3、Ninja、Release、`-O3 -DNDEBUG -march=native`
- 动态依赖：OpenCV 4.6、oneTBB 2021.11、fmt 9.1、cereal 1.3.2

## 本次配置

```text
BASALT_BUILD_SHARED_LIBRARY_ONLY=ON
BASALT_INSTANTIATIONS_FLOAT=ON
BASALT_INSTANTIATIONS_DOUBLE=OFF
BASALT_BUILTIN_EIGEN=OFF
BASALT_BUILTIN_SOPHUS=OFF
BASALT_BUILTIN_CEREAL=OFF
```

为避免 RK3588 内存峰值过高，实机构建使用了单并行任务。Basalt 的模板实例化
在高并行度下会明显增加内存占用。

## 产物

`artifacts/lib/` 中的库已在 2026-08-06 重新构建，均为 RK3588/aarch64 产物，并按板端 CPU 使用了
`-march=native`。它们适合相同或 CPU 特性向后兼容的设备；若目标板不同，建议
重新编译并设置合适的 `CXX_MARCH`。

库文件包括：

- `libbasalt_internal.a`：FayCapture 当前使用的静态核心库。
- `libbasalt.so`：VIT/Monado C API 动态库。

对应头文件位于 `artifacts/include/`，构建缓存和编译命令位于
`artifacts/build-info/`，校验值见 `artifacts/SHA256SUMS.txt`。
