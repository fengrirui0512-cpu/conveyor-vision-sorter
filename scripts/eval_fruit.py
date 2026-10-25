"""Closed-loop detection evidence on fresh scenes, PyTorch vs ONNX parity.

    python scripts/export_onnx.py --weights models/fruit.pt
    python scripts/eval_fruit.py --weights models/fruit.pt --onnx models/fruit.onnx

Generates brand-new simulation scenes (seeds disjoint from training), runs both
backends, matches predictions to simulation ground truth (IoU >= 0.5, same
class), and reports precision / recall / F1 plus backend parity. Saves an
annotated overlay as the visual evidence (default ``outputs/detected_scene.png``).
"""

from __future__ import annotations

import argparse
import random
import sys
from datetime import datetime
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sorting.synthdata import CLASSES, make_renderer, render_sample  # noqa: E402


def iou(a, b) -> float:
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    area_a = (a[2] - a[0]) * (a[3] - a[1])
    area_b = (b[2] - b[0]) * (b[3] - b[1])
    return inter / (area_a + area_b - inter) if area_a + area_b - inter > 0 else 0.0


def predict(model, image, conf: float):
    result = model.predict(image, conf=conf, verbose=False, imgsz=640)[0]
    out = []
    for box in result.boxes:
        cls = result.names[int(box.cls.item())]
        out.append((cls, *[float(v) for v in box.xyxy[0].tolist()],
                    float(box.conf.item())))
    return out


def match(preds, truths, iou_thr: float = 0.5):
    used = [False] * len(preds)
    tp = 0
    for label, *xyxy in truths:
        best, best_iou = -1, 0.0
        for index, (p_label, px1, py1, px2, py2, _) in enumerate(preds):
            if used[index] or p_label != label:
                continue
            score = iou((px1, py1, px2, py2), xyxy)
            if score > best_iou:
                best, best_iou = index, score
        if best >= 0 and best_iou >= iou_thr:
            used[best] = True
            tp += 1
    fp = len(preds) - tp
    fn = len(truths) - tp
    return tp, fp, fn


def prf(tp: int, fp: int, fn: int):
    precision = tp / (tp + fp) if tp + fp else 0.0
    recall = tp / (tp + fn) if tp + fn else 0.0
    f1 = 2 * precision * recall / (precision + recall) if precision + recall else 0.0
    return precision, recall, f1


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--weights", default="models/fruit.pt")
    parser.add_argument("--onnx", default="models/fruit.onnx")
    parser.add_argument("--scenes", type=int, default=10)
    parser.add_argument("--seed", type=int, default=2024)
    parser.add_argument("--conf", type=float, default=0.5)
    parser.add_argument("--overlay", default="outputs/detected_scene.png")
    parser.add_argument("--report", default="reports/eval_report.md")
    args = parser.parse_args()

    try:
        from ultralytics import YOLO
    except ImportError:
        sys.exit("错误：缺少依赖 ultralytics。pip install -e \".[vision]\"")
    for path in (args.weights, args.onnx):
        if not (REPO_ROOT / path).is_file():
            sys.exit(f"错误：找不到 {path}")

    torch_model = YOLO(str(REPO_ROOT / args.weights))
    onnx_model = YOLO(str(REPO_ROOT / args.onnx))
    rng = random.Random(args.seed)
    renderer = make_renderer()
    totals = {"pytorch": [0, 0, 0], "onnx": [0, 0, 0]}
    pred_counts = {"pytorch": 0, "onnx": 0}
    truth_count = 0
    for _ in range(args.scenes):
        image, truths = render_sample(rng, renderer)
        truth_count += len(truths)
        for name, model in (("pytorch", torch_model), ("onnx", onnx_model)):
            preds = predict(model, image, args.conf)
            pred_counts[name] += len(preds)
            tp, fp, fn = match(preds, truths)
            for i, delta in enumerate((tp, fp, fn)):
                totals[name][i] += delta

    # Overlay scene: replay the same seed so it is identical to the first
    # evaluated scene; thin cyan = ground truth, thick color = predictions.
    from PIL import ImageDraw
    rng2 = random.Random(args.seed)
    image0, truths0 = render_sample(rng2, renderer)
    draw0 = ImageDraw.Draw(image0)
    for label, x1, y1, x2, y2 in truths0:
        draw0.rectangle((x1, y1, x2, y2), outline="#66d9e8", width=1)
    for label, x1, y1, x2, y2, conf in predict(torch_model, image0, args.conf):
        color = {"apple": "#61d7b0", "orange": "#ffb85c"}.get(label, "#8ea4bc")
        draw0.rectangle((x1, y1, x2, y2), outline=color, width=3)
        draw0.text((x1 + 2, max(0, y1 - 12)), f"{label} {conf:.2f}", fill=color)
    overlay_path = REPO_ROOT / args.overlay
    overlay_path.parent.mkdir(parents=True, exist_ok=True)
    image0.save(overlay_path)

    p1, r1, f1_ = prf(*totals["pytorch"])
    p2, r2, f2_ = prf(*totals["onnx"])
    parity = abs(pred_counts["pytorch"] - pred_counts["onnx"])
    lines = [
        "# 检测闭环评测报告（训练未见过的全新仿真场景）",
        "",
        f"- 时间：{datetime.now():%Y-%m-%d %H:%M}　场景数：{args.scenes}　"
        f"真值框总数：{truth_count}　种子：{args.seed}（与训练 seed 42 不同）　conf ≥ {args.conf}",
        f"- 匹配规则：同类且 IoU ≥ 0.5 记为 TP",
        "",
        "| 后端 | TP | FP | FN | Precision | Recall | F1 |",
        "|---|---|---|---|---|---|---|",
        f"| PyTorch (`{args.weights}`) | {totals['pytorch'][0]} | {totals['pytorch'][1]} | "
        f"{totals['pytorch'][2]} | {p1:.3f} | {r1:.3f} | {f1_:.3f} |",
        f"| ONNX (`{args.onnx}`) | {totals['onnx'][0]} | {totals['onnx'][1]} | "
        f"{totals['onnx'][2]} | {p2:.3f} | {r2:.3f} | {f2_:.3f} |",
        "",
        f"两后端预测框总数（一致性检查）：PyTorch {pred_counts['pytorch']} / "
        f"ONNX {pred_counts['onnx']}，差异 {parity}",
        f"可视化证据：`{args.overlay}`（青色细框=仿真真值，彩色粗框=模型预测）",
        "",
        "复现：`python scripts/eval_fruit.py`（需先完成训练与 ONNX 导出）",
    ]
    report = REPO_ROOT / args.report
    report.parent.mkdir(parents=True, exist_ok=True)
    report.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines[3:11]))
    print(f"overlay: {overlay_path}")
    print(f"report: {report}")


if __name__ == "__main__":
    main()
