# RKNN runtime subset

The aarch64 runtime and header were copied from the validated FriendlyElec
RK3588 image. Runtime API version: `2.3.0
(c949ad889d@2024-11-07T11:35:33)`; tested NPU driver: `0.9.8`.

RKNN is enabled only for aarch64 builds. x86_64 builds do not load this library
and use OpenCV DNN with the bundled ONNX models. Rockchip files retain their
original copyright and licensing terms; verify redistribution permission before
public package distribution.
