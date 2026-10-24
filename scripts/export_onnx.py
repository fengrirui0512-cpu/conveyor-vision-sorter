"""将水果检测权重导出为 ONNX 部署格式。

支持两条导出路径，按参数自动选择：

1. ultralytics YOLO 权重（例如 ``config.json`` 中 ``vision.weights`` 指向的
   ``models/fruit.pt``）：调用官方 ``YOLO.export`` API，默认启用动态 batch
   与算子精简（需要 ``onnxslim``）。
2. 通用 PyTorch 权重（``torch.load`` 可直接得到 ``nn.Module``，或
   ``state_dict`` 配合 ``--model-factory`` 指定模型构造器）：使用
   ``torch.onnx.export``，固定 batch 维为动态轴。

仓库当前未随附模型权重（``/models/`` 由 ``.gitignore`` 排除）。拿到权重后
一条命令即可导出，例如：

    python scripts/export_onnx.py --weights models/fruit.pt

导出完成后会调用 onnxruntime（若已安装）做一次加载自检，打印输入/输出
张量信息，确认产物可在 CPU 推理环境直接使用。
"""

from __future__ import annotations

import argparse
import importlib
import shutil
import sys
from pathlib import Path


def export_ultralytics(
    weights: Path,
    output: Path,
    *,
    imgsz: int,
    opset: int | None,
    dynamic: bool,
    simplify: bool,
) -> Path:
    """通过 ultralytics 官方 export API 导出 ONNX。"""
    from ultralytics import YOLO

    model = YOLO(str(weights))
    kwargs: dict = {
        "format": "onnx",
        "imgsz": imgsz,
        "dynamic": dynamic,
        "simplify": simplify,
        # 仅导出 CPU fp32；INT8 量化属于后续部署阶段，不在本脚本范围。
        "device": "cpu",
    }
    if opset is not None:
        kwargs["opset"] = opset
    exported = Path(model.export(**kwargs))
    if exported.resolve() != output.resolve():
        output.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(exported), str(output))
    return output


def _load_torch_model(weights: Path, factory: str | None):
    """加载通用 PyTorch 权重：完整模型 pickle 或 state_dict + 模型工厂。"""
    import torch
    from torch import nn

    # 权重文件由使用者本人提供，属于可信来源，故允许完整反序列化。
    obj = torch.load(weights, map_location="cpu", weights_only=False)
    if isinstance(obj, nn.Module):
        return obj
    if not factory:
        sys.exit(
            "错误：权重内容是 state_dict/字典而不是完整模型，"
            "需要用 --model-factory 指定模型构造器（格式 pkg.module:attr）"
        )
    module_name, _, attr = factory.partition(":")
    if not module_name or not attr:
        sys.exit("错误：--model-factory 格式应为 pkg.module:attr，"
                 f"当前为 {factory!r}")
    builder = getattr(importlib.import_module(module_name), attr)
    model = builder() if callable(builder) else builder
    if not isinstance(model, nn.Module):
        sys.exit("错误：模型工厂未返回 torch.nn.Module 实例")
    state = obj.get("state_dict", obj) if isinstance(obj, dict) else obj
    model.load_state_dict(state)
    return model


def export_torch(
    weights: Path,
    output: Path,
    *,
    factory: str | None,
    shape: tuple[int, ...],
    opset: int | None,
) -> Path:
    """通用 PyTorch 路径：torch.onnx.export，batch 维导出为动态轴。"""
    import torch

    model = _load_torch_model(weights, factory)
    model.eval()
    dummy = torch.zeros(shape, dtype=torch.float32)
    output.parent.mkdir(parents=True, exist_ok=True)
    with torch.no_grad():
        torch.onnx.export(
            model,
            dummy,
            str(output),
            input_names=["input"],
            output_names=["output"],
            dynamic_axes={"input": {0: "batch"}, "output": {0: "batch"}},
            opset_version=opset if opset is not None else 17,
        )
    return output


def verify_with_onnxruntime(path: Path) -> bool:
    """用 onnxruntime CPU 后端加载一次导出产物，打印输入/输出张量信息。"""
    try:
        import onnxruntime as ort
    except ImportError:
        print("跳过加载自检：未安装 onnxruntime（可选，pip install onnxruntime）")
        return False
    session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
    for tensor in session.get_inputs():
        print(f"  输入 {tensor.name}: shape={tensor.shape}, dtype={tensor.type}")
    for tensor in session.get_outputs():
        print(f"  输出 {tensor.name}: shape={tensor.shape}, dtype={tensor.type}")
    return True


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="导出检测模型为 ONNX 部署格式（ultralytics YOLO 或通用 PyTorch）"
    )
    parser.add_argument(
        "--weights",
        default="models/fruit.pt",
        help="权重文件路径；默认对应 config.example.json 中 vision.weights 的位置",
    )
    parser.add_argument(
        "--output",
        default=None,
        help="输出 ONNX 路径；默认与权重同目录同名，扩展名 .onnx",
    )
    parser.add_argument(
        "--model-factory",
        default=None,
        help="通用 PyTorch 路径的模型构造器 pkg.module:attr（返回 nn.Module）；"
        "省略时按 ultralytics YOLO 权重导出",
    )
    parser.add_argument(
        "--sample-input-shape",
        default="1,3,640,640",
        help="通用 PyTorch 路径的示例输入尺寸（含 batch 维，导出时 batch 改为动态轴）",
    )
    parser.add_argument("--imgsz", type=int, default=640,
                        help="ultralytics 路径的导出图像边长，默认 640")
    parser.add_argument("--opset", type=int, default=None,
                        help="ONNX opset 版本；默认使用各导出路径的自带默认值")
    parser.add_argument(
        "--static-batch",
        action="store_true",
        help="固定 batch 维（默认导出动态 batch，便于部署侧批处理）",
    )
    parser.add_argument(
        "--no-simplify",
        action="store_true",
        help="ultralytics 路径关闭算子精简（默认开启，需要 onnxslim）",
    )
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    weights = Path(args.weights)
    if not weights.is_file():
        sys.exit(
            f"错误：找不到权重文件 {weights}。仓库未随附模型权重，"
            "请将训练产物（例如 models/fruit.pt）放到该路径或用 --weights 指定。"
        )
    output = Path(args.output) if args.output else weights.with_suffix(".onnx")
    shape = tuple(int(item) for item in args.sample_input_shape.split(","))
    dynamic = not args.static_batch

    if args.model_factory:
        print(f"[导出] torch.onnx.export：{weights} -> {output}")
        export_torch(weights, output, factory=args.model_factory,
                     shape=shape, opset=args.opset)
    else:
        print(f"[导出] ultralytics YOLO.export：{weights} -> {output}")
        export_ultralytics(weights, output, imgsz=args.imgsz, opset=args.opset,
                           dynamic=dynamic, simplify=not args.no_simplify)

    print(f"[完成] ONNX 已写入 {output}（{output.stat().st_size / 1e6:.1f} MB）")
    print("[自检] 使用 onnxruntime CPU 后端加载：")
    verify_with_onnxruntime(output)
    print(
        "[提示] 可继续运行基准测试："
        f"python scripts/benchmark.py --pytorch {weights} --onnx {output}"
    )


if __name__ == "__main__":
    main()
