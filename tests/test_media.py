"""Real small-file encoder checks; no frame accumulation or device access."""

import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from PIL import Image

from sorting.animation import encode_gif, export


HAS_ENCODER = (importlib.util.find_spec("imageio_ffmpeg") is not None
               and importlib.util.find_spec("numpy") is not None)


@unittest.skipUnless(HAS_ENCODER, "install the animation extra for media checks")
class MediaTests(unittest.TestCase):
    def make_video(self, path: Path, fps: int, frames: int) -> None:
        import imageio_ffmpeg
        import numpy as np
        writer = imageio_ffmpeg.write_frames(str(path), (64, 48), fps=fps,
                                             codec="libx264", pix_fmt_in="rgb24")
        try:
            writer.send(None)
            for index in range(frames):
                frame = np.full((48, 64, 3), 30, dtype=np.uint8)
                frame[:, index % 48:index % 48+8, 0] = 220
                writer.send(frame)
        finally:
            writer.close()

    def test_gif_timestamps_match_video_at_different_framerates(self):
        for fps, frames in ((24, 53), (30, 67)):
            with self.subTest(fps=fps), tempfile.TemporaryDirectory() as directory:
                video, gif = Path(directory)/"video.mp4", Path(directory)/"preview.gif"
                self.make_video(video, fps, frames)
                metadata = encode_gif(video, gif)
                self.assertLessEqual(abs(metadata["gif_duration_seconds"]-frames/fps), 0.15)
                with Image.open(gif) as image:
                    self.assertEqual(image.info["loop"], 0)
                    self.assertEqual(image.size, (640, 400))
                self.assertEqual(sorted(p.name for p in Path(directory).iterdir()),
                                 ["preview.gif", "video.mp4"])

    def test_failed_render_retains_previous_media_and_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            previous = {"dynamic_sorting_demo.mp4": b"previous video",
                        "dynamic_sorting_demo.gif": b"previous gif",
                        "animation_report.json": b'{"previous":true}'}
            for name, data in previous.items():
                (output/name).write_bytes(data)
            writer = Mock()
            writer.send.side_effect = RuntimeError("injected render failure")
            with patch("imageio_ffmpeg.write_frames", return_value=writer), \
                 patch("sorting.animation.SceneRenderer", return_value=Mock()):
                with self.assertRaisesRegex(RuntimeError, "injected render failure"):
                    export(output, 7, 12, 70)
            writer.close.assert_called_once()
            for name, data in previous.items():
                self.assertEqual((output/name).read_bytes(), data)
            self.assertEqual(sorted(p.name for p in output.iterdir()), sorted(previous))

    def test_invalid_video_fps_is_rejected_before_touching_output(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)/"not-created"
            for fps in (0, -1, 61, 24.5, True):
                with self.subTest(fps=fps), self.assertRaises(ValueError):
                    export(output, 7, 12, 70, fps=fps)
            self.assertFalse(output.exists())

    def test_failed_gif_encoding_also_retains_previous_output(self):
        from sorting.simulation import Simulation
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            previous = {"dynamic_sorting_demo.mp4": b"old video",
                        "dynamic_sorting_demo.gif": b"old gif",
                        "animation_report.json": b'{"previous":true}'}
            for name, data in previous.items():
                (output/name).write_bytes(data)
            sim = Simulation()
            sim.fruits = [fruit for fruit in sim.fruits if fruit.label == "other"]
            renderer = Mock()
            renderer.render.return_value = Image.new("RGB", (16, 16))
            with patch("sorting.animation.Simulation", return_value=sim), \
                 patch("sorting.animation.SceneRenderer", return_value=renderer), \
                 patch("imageio_ffmpeg.write_frames", return_value=Mock()), \
                 patch("sorting.animation.encode_gif", side_effect=RuntimeError("GIF failure")):
                with self.assertRaisesRegex(RuntimeError, "GIF failure"):
                    export(output, 7, 12, 70, fps=1)
            for name, data in previous.items():
                self.assertEqual((output/name).read_bytes(), data)
            self.assertEqual(sorted(p.name for p in output.iterdir()), sorted(previous))


if __name__ == "__main__":
    unittest.main()
