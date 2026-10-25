"""Train the belt-fruit detector on the synthetic dataset and report metrics.

    python scripts/gen_dataset.py
    python scripts/train_fruit.py --dataset datasets/conveyor_fruits \
        --base models/yolov8n.pt --epochs 60
    python scripts/export_onnx.py --weights models/fruit.pt

Writes ``models/fruit.pt`` (best checkpoint) and ``reports/train_report.md``
with the validation metrics used as the training evidence chain.
"""

from __future__ import annotations

import argparse
import platform
import shutil
import sys
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dataset", default="datasets/conveyor_fruits/fruit.yaml")
    parser.add_argument("--base", default="models/yolov8n.pt",
                        help="base weights; never re-downloaded from the network")
    parser.add_argument("--epochs", type=int, default=60)
    parser.add_argument("--imgsz", type=int, default=640)
    parser.add_argument("--batch", type=int, default=16)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--patience", type=int, default=25)
    parser.add_argument("--out", default="models/fruit.pt")
    parser.add_argument("--report", default="reports/train_report.md")
    parser.add_argument("--project", default="runs/train")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    try:
        from ultralytics import YOLO
    except ImportError:
        sys.exit("错误：缺少依赖 ultralytics。pip install -e \".[vision]\"")

    base = Path(args.base)
    if not base.is_file():
        sys.exit(f"错误：找不到基础权重 {base}（应本地提供，不联网下载）")
    dataset = (REPO_ROOT / args.dataset).resolve()
    if not dataset.is_file():
        sys.exit(f"错误：找不到数据集配置 {dataset}，先运行 scripts/gen_dataset.py")

    model = YOLO(str(base))
    model.train(data=str(dataset), epochs=args.epochs, imgsz=args.imgsz,
                batch=args.batch, device=args.device, patience=args.patience,
                project=str(REPO_ROOT / args.project), name="fruit", exist_ok=True,
                fliplr=0.0, workers=0, val=True, verbose=True, plots=True)

    best = Path(model.trainer.best)
    out = REPO_ROOT / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(best, out)

    metrics = model.val(data=str(dataset), imgsz=args.imgsz, device=args.device)

    def mp(key: str) -> str:
        value = getattr(metrics.box, key, None)
        return f"{float(value):.4f}" if value is not None else "n/a"

    report = REPO_ROOT / args.report
    report.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "# 自有权重训练报告（合成传送带水果数据集）",
        "",
        f"- 时间：{datetime.now():%Y-%m-%d %H:%M}　主机：{platform.node()}",
        f"- 基础权重：{args.base}　数据集：{args.dataset}（seed 42，train 240 / val 60）",
        f"- 训练：epochs={args.epochs} imgsz={args.imgsz} batch={args.batch} "
        f"device={args.device}　最佳权重：`{args.out}`（best.pt）",
        "",
        "## 验证集指标（ultralytics val，IoU 0.5..0.95）",
        "",
        "| 指标 | 数值 |",
        "|---|---|",
        f"| Precision | {mp('mp')} |",
        f"| Recall | {mp('mr')} |",
        f"| mAP@0.5 | {mp('map50')} |",
        f"| mAP@0.5:0.95 | {mp('map')} |",
        "",
        "复现：`python scripts/gen_dataset.py && python scripts/train_fruit.py`",
    ]
    report.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"weights: {out}")
    print(f"report: {report}")
    print(f"mAP@0.5={mp('map50')} mAP@0.5:0.95={mp('map')} P={mp('mp')} R={mp('mr')}")


if __name__ == "__main__":
    main()
