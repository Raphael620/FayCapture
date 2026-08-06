# Hand model selection

- `rknn/`: RK3588 NPU models, selected when an RKNN-enabled aarch64 binary and
  runtime are available.
- `onnx/mediapipe_hand-onnx-float/`: CPU fallback for x86_64 and for aarch64
  builds configured with `FAY_ENABLE_RKNN=OFF`.

Both backends use a palm detector followed by the 21-landmark model. The live
UI intentionally draws landmarks/skeleton only; detector ROI boxes are retained
in machine-readable results for tracking diagnostics but are not displayed.
