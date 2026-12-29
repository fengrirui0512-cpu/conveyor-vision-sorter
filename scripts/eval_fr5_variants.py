"""Cross-evaluate both local YOLO checkpoints on the two held-out test sets."""

import argparse
import json
from pathlib import Path

from ultralytics import YOLO


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--device", default="cpu")
    parser.add_argument("--output", type=Path, default=Path(".runtime/fr5/comparison.json"))
    args = parser.parse_args()
    results = {}
    for name in ("fr5-yolo11n", "fr5-varied"):
        weights = Path("models")/(name+".pt")
        if not weights.is_file():
            parser.error(f"Missing {weights}")
        model = YOLO(str(weights))
        results[name] = {}
        for dataset in ("fr5", "fr5-varied"):
            data = Path("datasets")/dataset/"dataset.yaml"
            if not data.is_file():
                parser.error(f"Missing {data}")
            score = model.val(data=str(data.resolve()), imgsz=416, device=args.device,
                              split="test", batch=16, workers=2, plots=False,
                              project=str(Path("runs/fr5").resolve()), name="compare").box
            results[name][dataset] = dict(precision=score.mp, recall=score.mr,
                                          map50=score.map50, map50_95=score.map)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, default=float, indent=2)+"\n", encoding="utf-8")


if __name__ == "__main__":
    main()
