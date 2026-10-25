"""Synthetic YOLO dataset generation in the exact demo rendering domain.

Frames are rendered by ``SceneRenderer`` from real ``Simulation`` states (random
seeds / item counts / belt speeds / sample times), then cropped to the belt
region. Ground-truth boxes come from simulation state, not annotation. The
resulting detector therefore works on the same dashboard screenshots the demo
exports, closing the loop: 仿真数据 -> 训练 -> ONNX 导出 -> 检索证据.
"""

from __future__ import annotations

import json
import random
from pathlib import Path

from PIL import Image

from .animation import SceneRenderer
from .simulation import Simulation

CLASSES = ("apple", "orange", "other")
CLASS_IDS = {name: index for index, name in enumerate(CLASSES)}
# Belt region of the 1280x800 dashboard (x1, y1, x2, y2) incl. sensors/track
# hints as background clutter, matching how demo screenshots are consumed.
BELT_CROP = (60, 170, 930, 480)
HELD_RADIUS = 13


class _RobustFontRenderer(SceneRenderer):
    """SceneRenderer whose font loading cannot fail on stripped-down systems."""

    def __init__(self):
        from PIL import ImageFont
        try:
            super().__init__()
        except OSError:
            default = ImageFont.load_default()
            self.fonts = {size: default for size in (11, 12, 13, 14, 15, 16, 18, 20, 24)}
            self.bold = {size: default for size in (14, 16, 18, 20, 24, 28, 32, 40)}


def make_renderer() -> SceneRenderer:
    return _RobustFontRenderer()


def _jitter(image: Image.Image, rng: random.Random) -> Image.Image:
    """Mild photometric augmentation; boxes stay valid (geometry untouched)."""
    import numpy as np
    array = np.asarray(image).astype(np.float32)
    brightness = rng.uniform(0.85, 1.15)
    contrast = rng.uniform(0.90, 1.10)
    mean = array.mean(axis=(0, 1), keepdims=True)
    array = (array - mean) * contrast + mean * brightness
    array += rng.gauss(0.0, 3.0)
    array += np.random.default_rng(rng.randrange(1 << 30)).normal(
        0.0, rng.uniform(0.0, 4.0), array.shape).astype(np.float32)
    return Image.fromarray(array.clip(0, 255).astype("uint8"), "RGB")


def scene_boxes(sim: Simulation, renderer: SceneRenderer) -> list[tuple[str, float, float, float, float]]:
    """Ground-truth boxes (label, x1, y1, x2, y2) for the current sim state.

    Uses only public simulation state: on-belt fruits plus the held fruit near
    the gripper. The small sorted-item icons in the HUD card stay unlabeled on
    purpose: they are fixed-position background the detector must ignore.
    """
    boxes = []
    for fruit in sim.fruits:
        x, y = renderer.point(fruit.x, fruit.y)
        radius = 15
        pad = radius + 4
        boxes.append((fruit.label, x - pad, y - pad, x + pad, y + pad))
    if sim.held is not None:
        tx, ty = renderer.point(*sim.arm_xy)
        pad = HELD_RADIUS + 4
        boxes.append((sim.held.label, tx - pad, ty + 14 - pad,
                      tx + pad, ty + 14 + pad))
    return boxes


def render_sample(rng: random.Random, renderer: SceneRenderer,
                  ) -> tuple[Image.Image, list[tuple[str, float, float, float, float]]]:
    """Render one cropped belt frame with its ground-truth boxes."""
    sim = Simulation(seed=rng.randrange(1, 10_000_000),
                     count=rng.randint(6, 16),
                     speed=rng.uniform(35, 120))
    horizon = rng.uniform(0.5, 6.0)
    while sim.time < horizon and not sim.complete:
        sim.step()
    frame = renderer.render(sim)
    boxes = []
    x1c, y1c, _, _ = BELT_CROP
    crop_w, crop_h = BELT_CROP[2] - x1c, BELT_CROP[3] - y1c
    for label, bx1, by1, bx2, by2 in scene_boxes(sim, renderer):
        bx1, bx2 = bx1 - x1c, bx2 - x1c
        by1, by2 = by1 - y1c, by2 - y1c
        if bx2 <= 0 or by2 <= 0 or bx1 >= crop_w or by1 >= crop_h:
            continue
        boxes.append((label, max(0.0, bx1), max(0.0, by1),
                      min(float(crop_w), bx2), min(float(crop_h), by2)))
    image = frame.crop(BELT_CROP)
    return _jitter(image, rng), boxes


def _label_line(label: str, x1: float, y1: float, x2: float, y2: float,
                width: int, height: int) -> str:
    cx, cy = (x1 + x2) / 2 / width, (y1 + y2) / 2 / height
    w, h = (x2 - x1) / width, (y2 - y1) / height
    return f"{CLASS_IDS[label]} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}"


def generate_dataset(out_dir: str | Path, *, train: int = 240, val: int = 60,
                     seed: int = 42, skip_empty: bool = True) -> dict:
    """Write a YOLO-format dataset; deterministic for a given seed.

    Returns the manifest dict (also stored as ``manifest.json``).
    """
    if train < 1 or val < 1:
        raise ValueError("train and val must be >= 1")
    out = Path(out_dir)
    rng = random.Random(seed)
    renderer = make_renderer()
    manifest = {"seed": seed, "train": train, "val": val,
                "classes": list(CLASSES), "belt_crop": list(BELT_CROP),
                "images": {}}
    for split, count in (("train", train), ("val", val)):
        (out / "images" / split).mkdir(parents=True, exist_ok=True)
        (out / "labels" / split).mkdir(parents=True, exist_ok=True)
        written = 0
        attempts = 0
        while written < count:
            attempts += 1
            if attempts > count * 40:
                raise RuntimeError("too many empty scenes; raise sample horizon")
            image, boxes = render_sample(rng, renderer)
            if skip_empty and len(boxes) < 2:
                continue
            stem = f"{split}_{written:04d}"
            image.save(out / "images" / split / f"{stem}.png")
            lines = [_label_line(*box, *image.size) for box in boxes]
            (out / "labels" / split / f"{stem}.txt").write_text(
                "\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
            manifest["images"][stem] = {
                "split": split,
                "boxes": [[b[0], *[round(v) for v in b[1:]]] for b in boxes]}
            written += 1
    # Absolute path: ultralytics resolves relative paths against its global
    # datasets_dir setting, which may point anywhere on the machine.
    yaml_text = (f"path: {out.resolve().as_posix()}\ntrain: images/train\n"
                 f"val: images/val\n"
                 f"names:\n" + "".join(f"  {i}: {name}\n" for i, name in enumerate(CLASSES)))
    (out / "fruit.yaml").write_text(yaml_text, encoding="utf-8")
    (out / "manifest.json").write_text(
        json.dumps(manifest, ensure_ascii=False, indent=1), encoding="utf-8")
    return manifest


def preview_grid(out_path: str | Path, dataset_dir: str | Path,
                 count: int = 6, seed: int = 7) -> None:
    """Annotated contact sheet of freshly generated samples (README evidence)."""
    from PIL import ImageDraw
    rng = random.Random(seed)
    renderer = make_renderer()
    tiles = []
    for _ in range(count):
        image, boxes = render_sample(rng, renderer)
        canvas = image.copy()
        draw = ImageDraw.Draw(canvas)
        for label, x1, y1, x2, y2 in boxes:
            color = {"apple": "#61d7b0", "orange": "#ffb85c"}.get(label, "#8ea4bc")
            draw.rectangle((x1, y1, x2, y2), outline=color, width=2)
        tiles.append(canvas)
    tile_w = max(t.width for t in tiles)
    tile_h = max(t.height for t in tiles)
    grid = Image.new("RGB", (tile_w * 3 + 16, tile_h * 2 + 12), "#0c1321")
    for index, tile in enumerate(tiles):
        grid.paste(tile, (4 + (index % 3) * (tile_w + 4), 4 + (index // 3) * (tile_h + 4)))
    Path(out_path).parent.mkdir(parents=True, exist_ok=True)
    grid.save(out_path)
