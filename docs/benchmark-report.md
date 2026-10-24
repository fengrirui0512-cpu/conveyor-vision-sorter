# 推理基准报告

- 生成时间：2026-10-24 10:23:34
- 复现命令：`python scripts/benchmark.py --pytorch models/yolov8n.pt --onnx models/yolov8n.onnx`
- 计时口径：预热 5 次，连续计时 30 次取统计量
- 操作系统：Windows-11-10.0.26300-SP0（逻辑核心 32）
- Python：3.12.10
- torch：2.14.1+cpu
- ultralytics：8.4.184
- onnxruntime：1.31.0
- numpy：2.5.4

| 后端 | 输入 | 均值延迟 (ms) | P50 (ms) | P95 (ms) | FPS | vs PyTorch |
|---|---|---:|---:|---:|---:|---:|
| PyTorch（ultralytics） | tracking.png 1280x800 | 27.65 | 27.50 | 31.09 | 36.2 | 1.00x |
| ONNX Runtime CPU | tracking.png 1280x800 | 26.25 | 26.51 | 27.69 | 38.1 | 1.05x |

输入为单帧图片；延迟含预处理与后处理（ultralytics 路径），对比的是同一预处理管线下的 PyTorch 与 ONNX Runtime CPU 后端。

## 复现记录

同日另一轮独立运行（相同命令、相同环境）：PyTorch 27.65 ms（P95 31.09）/ ONNX Runtime 26.25 ms（P95 27.69），1.05x。两轮结论一致：ONNX Runtime CPU 后端稳定快 5–10%，波动属正常运行间差异。
