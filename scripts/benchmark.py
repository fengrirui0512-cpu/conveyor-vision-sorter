"""对比检测模型在 PyTorch 与 ONNX Runtime（CPU）下的推理延迟。

面向 ultralytics YOLO 权重（仓库 ``vision`` 可选依赖的既定技术栈）与导出的
ONNX 产物，也可用 ``--model-factory`` 对通用 PyTorch 模型做纯张量前向对比。
计时口径：预热 ``--warmup`` 次（默认 5）后，连续计时 ``--runs`` 次（默认 30），
统计均值 / P50 / P95 延迟与单帧吞吐（FPS）。结果同时打印终端表格并写入
``reports/benchmark.md``。

默认输入为仓库自带的场景截图 ``outputs/tracking.png``（不存在时生成固定
随机种子 7 的合成图）。仓库未随附模型权重，拿到权重后一条命令即可复现：

    python scripts/export_onnx.py --weights models/fruit.pt
    python scripts/benchmark.py --pytorch models/fruit.pt --onnx models/fruit.onnx
"""

from __future__ import annotations

import argparse
import platform
import sys
import time
import unicodedata
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_IMAGE = REPO_ROOT / "outputs" / "tracking.png"
DEFAULT_REPORT = REPO_ROOT / "reports" / "benchmark.md"


@dataclass
class LatencyStats:
    """单个后端的延迟统计（单位：毫秒；吞吐按均值折算）。"""

    label: str
    runs: int
    warmup: int
    mean_ms: float
    p50_ms: float
    p95_ms: float

    @property
    def fps(self) -> float:
        return 1000.0 / self.mean_ms if self.mean_ms > 0 else 0.0


def require(module_name: str, hint: str):
    """按需导入第三方依赖，缺失时给出面向使用者的中文提示。"""
    try:
        return __import__(module_name)
    except ImportError:
        sys.exit(f"错误：缺少依赖 {module_name}。{hint}")


def measure(label: str, call, *, warmup: int, runs: int) -> LatencyStats:
    """预热 warmup 次后逐次计时 runs 次，返回延迟统计。"""
    for _ in range(warmup):
        call()
    samples: list[float] = []
    for _ in range(runs):
        start = time.perf_counter()
        call()
        samples.append((time.perf_counter() - start) * 1000.0)
    samples.sort()

    def percentile(fraction: float) -> float:
        index = min(int(fraction * (len(samples) - 1) + 0.5), len(samples) - 1)
        return samples[index]

    return LatencyStats(
        label=label,
        runs=runs,
        warmup=warmup,
        mean_ms=sum(samples) / len(samples),
        p50_ms=percentile(0.50),
        p95_ms=percentile(0.95),
    )


def load_image(path: Path | None, size: int):
    """读取测试图（BGR，与 cv2.imread 一致）；无图时用固定种子合成。"""
    numpy = require("numpy", "请安装 numpy（requirements-vision.txt）。")
    if path is not None and path.is_file():
        from PIL import Image

        with Image.open(path) as handle:
            rgb = numpy.asarray(handle.convert("RGB"), dtype=numpy.uint8)
        return rgb[:, :, ::-1], f"{path.name} {rgb.shape[1]}x{rgb.shape[0]}"
    generator = numpy.random.default_rng(7)  # 与演示场景一致的默认种子
    synthetic = generator.integers(0, 255, size=(size, size, 3), dtype=numpy.uint8)
    return synthetic, f"合成随机图 {size}x{size}（seed=7）"


def make_yolo_call(weights: Path, image_bgr, *, imgsz: int):
    """构造 ultralytics YOLO 推理调用（.pt 走 PyTorch，.onnx 走 onnxruntime）。"""
    from ultralytics import YOLO

    model = YOLO(str(weights))

    def call():
        model.predict(image_bgr, imgsz=imgsz, verbose=False, device="cpu")

    return call, model


def detect_summary(model, image_bgr, *, imgsz: int) -> str:
    """跑一次推理并返回“框数 + 首框置信度”，用于两后端行为一致性检查。"""
    result = model.predict(image_bgr, imgsz=imgsz, verbose=False, device="cpu")[0]
    count = len(result.boxes)
    if not count:
        return "0 个检测框（测试图不含该权重训练类别时属预期，两后端一致即可）"
    confidence = float(result.boxes.conf[0].item())
    return f"{count} 个检测框，首框置信度 {confidence:.3f}"


def make_torch_call(weights: Path, factory: str, shape: tuple[int, ...]):
    """通用 PyTorch 路径：加载模型并构造纯张量前向调用。"""
    import torch

    sys.path.insert(0, str(REPO_ROOT))
    module_name, _, attr = factory.partition(":")
    if not module_name or not attr:
        sys.exit("错误：--model-factory 格式应为 pkg.module:attr")
    import importlib

    builder = getattr(importlib.import_module(module_name), attr)
    model = builder() if callable(builder) else builder
    state = torch.load(weights, map_location="cpu", weights_only=False)
    if hasattr(model, "load_state_dict") and isinstance(state, dict):
        if "state_dict" in state:
            state = state["state_dict"]
        model.load_state_dict(state)
    model.eval()
    tensor = torch.zeros(shape, dtype=torch.float32)

    def call():
        with torch.no_grad():
            model(tensor)

    return call, tensor.numpy()


def make_onnx_call(onnx_path: Path, feed):
    """ONNX Runtime CPU 会话调用（输入张量由调用方提供）。"""
    onnxruntime = require("onnxruntime", "请安装 onnxruntime（requirements-vision.txt）。")
    session = onnxruntime.InferenceSession(str(onnx_path),
                                           providers=["CPUExecutionProvider"])
    input_name = session.get_inputs()[0].name

    def call():
        session.run(None, {input_name: feed})

    return call


# ---------------------------------------------------------------- 终端表格 --

def display_width(text: str) -> int:
    """按东亚字符宽度估算终端占位，保证中文列对齐。"""
    return sum(2 if unicodedata.east_asian_width(char) in "WF" else 1
               for char in text)


def pad(text: str, width: int, *, align: str = "left") -> str:
    gap = max(width - display_width(text), 0)
    return f"{' ' * gap}{text}" if align == "right" else f"{text}{' ' * gap}"


def render_table(rows: list[tuple[str, str, str, str, str, str, str]]) -> str:
    headers = ("后端", "输入", "均值(ms)", "P50(ms)", "P95(ms)", "FPS", "vs PyTorch")
    columns = [headers] + rows
    widths = [max(display_width(row[i]) for row in columns) for i in range(len(headers))]
    numeric = {2, 3, 4, 5, 6}

    def format_row(row: tuple[str, ...]) -> str:
        cells = [pad(cell, widths[i], align="right" if i in numeric else "left")
                 for i, cell in enumerate(row)]
        return "  ".join(cells).rstrip()

    lines = [format_row(headers), "  ".join("-" * width for width in widths)]
    lines.extend(format_row(row) for row in rows)
    return "\n".join(lines)


def render_markdown_table(rows: list[tuple[str, str, str, str, str, str, str]]) -> str:
    header = "| 后端 | 输入 | 均值延迟 (ms) | P50 (ms) | P95 (ms) | FPS | vs PyTorch |"
    separator = "|---|---|---:|---:|---:|---:|---:|"
    body = "\n".join("| " + " | ".join(row) + " |" for row in rows)
    return f"{header}\n{separator}\n{body}"


def collect_versions() -> str:
    lines = [f"- 操作系统：{platform.platform()}（逻辑核心 {__import__('os').cpu_count()}）"]
    lines.append(f"- Python：{platform.python_version()}")
    for name in ("torch", "ultralytics", "onnxruntime", "numpy"):
        try:
            module = __import__(name)
            lines.append(f"- {name}：{getattr(module, '__version__', '未知')}")
        except ImportError:
            lines.append(f"- {name}：未安装")
    return "\n".join(lines)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="对比 PyTorch 与 ONNX Runtime（CPU）的检测推理延迟"
    )
    parser.add_argument("--pytorch", default="models/fruit.pt",
                        help="PyTorch 侧权重（ultralytics .pt；或配合 --model-factory 的通用权重）")
    parser.add_argument("--onnx", default=None,
                        help="ONNX 侧路径；默认取 --pytorch 同目录同名 .onnx")
    parser.add_argument("--model-factory", default=None,
                        help="通用 PyTorch 模型构造器 pkg.module:attr；省略时按 ultralytics YOLO 计时")
    parser.add_argument("--image", default=str(DEFAULT_IMAGE),
                        help=f"测试图路径；默认优先用 {DEFAULT_IMAGE}，缺失时合成随机图")
    parser.add_argument("--imgsz", type=int, default=640,
                        help="ultralytics 推理图像边长，默认 640")
    parser.add_argument("--sample-input-shape", default="1,3,640,640",
                        help="通用 PyTorch 路径的输入张量尺寸")
    parser.add_argument("--warmup", type=int, default=5, help="预热次数，默认 5")
    parser.add_argument("--runs", type=int, default=30, help="计时次数，默认 30")
    parser.add_argument("--report", default=str(DEFAULT_REPORT),
                        help=f"Markdown 报告输出路径，默认 {DEFAULT_REPORT}")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    pytorch_weights = Path(args.pytorch)
    if not pytorch_weights.is_file():
        sys.exit(
            f"错误：找不到权重文件 {pytorch_weights}。仓库未随附模型权重，"
            "请先放置训练产物或用 --pytorch 指定路径。"
        )
    onnx_path = Path(args.onnx) if args.onnx else pytorch_weights.with_suffix(".onnx")
    if not onnx_path.is_file():
        sys.exit(
            f"错误：找不到 ONNX 文件 {onnx_path}。"
            f"请先运行 python scripts/export_onnx.py --weights {pytorch_weights}"
        )

    if args.model_factory:
        shape = tuple(int(item) for item in args.sample_input_shape.split(","))
        torch_call, feed = make_torch_call(pytorch_weights, args.model_factory, shape)
        onnx_call = make_onnx_call(onnx_path, feed)
        pytorch_stats = measure("PyTorch（张量前向）", torch_call,
                                warmup=args.warmup, runs=args.runs)
        onnx_stats = measure("ONNX Runtime CPU", onnx_call,
                             warmup=args.warmup, runs=args.runs)
        input_desc = f"张量 {shape}"
    else:
        image_bgr, input_desc = load_image(Path(args.image), args.imgsz)
        print(f"[输入] {input_desc}")
        pytorch_call, pytorch_model = make_yolo_call(pytorch_weights, image_bgr,
                                                     imgsz=args.imgsz)
        onnx_call, onnx_model = make_yolo_call(onnx_path, image_bgr,
                                               imgsz=args.imgsz)
        print(f"[一致性] PyTorch：{detect_summary(pytorch_model, image_bgr, imgsz=args.imgsz)}")
        print(f"[一致性] ONNX：{detect_summary(onnx_model, image_bgr, imgsz=args.imgsz)}")
        pytorch_stats = measure("PyTorch（ultralytics）", pytorch_call,
                                warmup=args.warmup, runs=args.runs)
        onnx_stats = measure("ONNX Runtime CPU", onnx_call,
                             warmup=args.warmup, runs=args.runs)

    speedup = pytorch_stats.mean_ms / onnx_stats.mean_ms if onnx_stats.mean_ms else 0.0
    rows = [
        (pytorch_stats.label, input_desc, f"{pytorch_stats.mean_ms:.2f}",
         f"{pytorch_stats.p50_ms:.2f}", f"{pytorch_stats.p95_ms:.2f}",
         f"{pytorch_stats.fps:.1f}", "1.00x"),
        (onnx_stats.label, input_desc, f"{onnx_stats.mean_ms:.2f}",
         f"{onnx_stats.p50_ms:.2f}", f"{onnx_stats.p95_ms:.2f}",
         f"{onnx_stats.fps:.1f}", f"{speedup:.2f}x"),
    ]
    print()
    print(render_table(rows))

    report = Path(args.report)
    report.parent.mkdir(parents=True, exist_ok=True)
    command = "python scripts/benchmark.py " + " ".join(
        sys.argv[1:]
    )
    report.write_text(
        "\n".join([
            "# 推理基准报告",
            "",
            f"- 生成时间：{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
            f"- 复现命令：`{command}`",
            f"- 计时口径：预热 {args.warmup} 次，连续计时 {args.runs} 次取统计量",
            collect_versions(),
            "",
            render_markdown_table(rows),
            "",
            (
                "输入为单帧图片；延迟含预处理与后处理（ultralytics 路径），"
                "对比的是同一预处理管线下的 PyTorch 与 ONNX Runtime CPU 后端。"
            ),
            "",
        ]),
        encoding="utf-8",
    )
    print(f"\n[报告] 已写入 {report}")


if __name__ == "__main__":
    main()
