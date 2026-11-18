"""Tests for the synthetic dataset generator (no vision dependencies).

numpy is needed only for the photometric augmentation. When the animation
extra is not installed, these checks are skipped instead of erroring out.
"""

import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sorting.synthdata import (BELT_CROP, CLASS_IDS, CLASSES, generate_dataset,
                               make_renderer, preview_grid, render_sample)

HAS_NUMPY = importlib.util.find_spec("numpy") is not None


@unittest.skipUnless(HAS_NUMPY, "install the animation extra for dataset checks")
class RenderSampleTests(unittest.TestCase):
    def test_render_returns_crop_with_valid_boxes(self):
        import random
        rng = random.Random(3)
        image, boxes = render_sample(rng, make_renderer())
        crop_w = BELT_CROP[2] - BELT_CROP[0]
        crop_h = BELT_CROP[3] - BELT_CROP[1]
        self.assertEqual(image.size, (crop_w, crop_h))
        self.assertGreaterEqual(len(boxes), 2)
        for label, x1, y1, x2, y2 in boxes:
            self.assertIn(label, CLASS_IDS)
            self.assertGreaterEqual(x1, 0.0)
            self.assertGreaterEqual(y1, 0.0)
            self.assertLessEqual(x2, crop_w)
            self.assertLessEqual(y2, crop_h)
            self.assertLess(x1, x2)
            self.assertLess(y1, y2)

    def test_render_is_deterministic_per_seed(self):
        import random
        first = render_sample(random.Random(11), make_renderer())
        second = render_sample(random.Random(11), make_renderer())
        self.assertEqual(first[1], second[1])
        self.assertEqual(first[0].size, second[0].size)


@unittest.skipUnless(HAS_NUMPY, "install the animation extra for dataset checks")
class DatasetTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.tmp.name)
        cls.manifest = generate_dataset(cls.root / "ds", train=3, val=2, seed=5)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_layout_and_counts(self):
        for split, expected in (("train", 3), ("val", 2)):
            images = list((self.root / "ds" / "images" / split).glob("*.png"))
            labels = list((self.root / "ds" / "labels" / split).glob("*.txt"))
            self.assertEqual(len(images), expected)
            self.assertEqual(len(labels), expected)
        self.assertTrue((self.root / "ds" / "fruit.yaml").is_file())
        self.assertTrue((self.root / "ds" / "manifest.json").is_file())

    def test_label_lines_are_valid_yolo_format(self):
        for split in ("train", "val"):
            for label_file in (self.root / "ds" / "labels" / split).glob("*.txt"):
                for line in label_file.read_text(encoding="utf-8").splitlines():
                    parts = line.split()
                    self.assertEqual(len(parts), 5)
                    cls_id, cx, cy, w, h = (int(parts[0]), *map(float, parts[1:]))
                    self.assertIn(cls_id, range(len(CLASSES)))
                    for value, low, high in ((cx, 0, 1), (cy, 0, 1),
                                             (w, 0, 1), (h, 0, 1)):
                        self.assertGreaterEqual(value, low)
                        self.assertLessEqual(value, high)
                    self.assertGreater(w, 0)
                    self.assertGreater(h, 0)

    def test_manifest_matches_label_files(self):
        manifest = json.loads((self.root / "ds" / "manifest.json").read_text("utf-8"))
        self.assertEqual(len(manifest["images"]), 5)
        self.assertEqual(manifest["classes"], list(CLASSES))
        train_stems = {p.stem for p in
                       (self.root / "ds" / "labels" / "train").glob("*.txt")}
        self.assertEqual({s for s, meta in manifest["images"].items()
                          if meta["split"] == "train"}, train_stems)

    def test_deterministic_regenerated_labels(self):
        generate_dataset(self.root / "ds2", train=2, val=1, seed=5)
        first = (self.root / "ds" / "labels" / "train" / "train_0000.txt").read_text("utf-8")
        second = (self.root / "ds2" / "labels" / "train" / "train_0000.txt").read_text("utf-8")
        self.assertEqual(first, second)

    def test_yaml_lists_all_classes(self):
        yaml_text = (self.root / "ds" / "fruit.yaml").read_text("utf-8")
        for index, name in enumerate(CLASSES):
            self.assertIn(f"{index}: {name}", yaml_text)

    def test_preview_grid_writes_image(self):
        target = self.root / "preview.png"
        preview_grid(target, self.root / "ds", count=2)
        self.assertTrue(target.stat().st_size > 1000)


if __name__ == "__main__":
    unittest.main()
