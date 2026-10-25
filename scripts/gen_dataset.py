"""Generate the synthetic belt-fruit YOLO dataset (deterministic per seed).

    python scripts/gen_dataset.py --out datasets/conveyor_fruits --train 240 --val 60
    python scripts/gen_dataset.py --preview outputs/dataset_preview.png
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent.parent
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from sorting.synthdata import generate_dataset, preview_grid  # noqa: E402


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="datasets/conveyor_fruits")
    parser.add_argument("--train", type=int, default=240)
    parser.add_argument("--val", type=int, default=60)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--preview", default=None,
                        help="optional annotated contact sheet path (PNG)")
    args = parser.parse_args()

    manifest = generate_dataset(args.out, train=args.train, val=args.val, seed=args.seed)
    print(f"dataset: {args.out} (seed {args.seed})")
    print(f"  train={manifest['train']} val={manifest['val']} classes={manifest['classes']}")
    total_boxes = sum(len(item["boxes"]) for item in manifest["images"].values())
    print(f"  labeled boxes: {total_boxes}")

    if args.preview:
        preview_grid(args.preview, args.out)
        print(f"preview: {args.preview}")


if __name__ == "__main__":
    main()
