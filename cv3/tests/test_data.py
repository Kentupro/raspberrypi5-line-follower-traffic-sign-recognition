"""Offline protocol checks; the real-data check is python -m cv3.check_data --full."""

import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch
from PIL import Image

from cv3.data import (TrafficSignDataset, build_dataloaders, make_transforms,
                      split_by_track, validate_splits, write_manifest)


class DataProtocolTests(unittest.TestCase):
    def test_tracks_are_stratified_reproducible_and_disjoint(self):
        rows = [{"path": f"{label}/{track}/{frame}.ppm", "label": label,
                 "group": f"{label}/{track}"}
                for label in range(43) for track in range(5) for frame in range(3)]
        train, val = split_by_track(rows)
        self.assertEqual((train, val), split_by_track(rows))
        self.assertEqual(len(train) + len(val), len(rows))
        self.assertFalse({r["group"] for r in train} & {r["group"] for r in val})
        self.assertEqual({r["label"] for r in val}, set(range(43)))
        self.assertEqual({r["label"] for r in train}, set(range(43)))

    def test_invalid_fraction_or_single_track_is_rejected(self):
        row = [{"path": "x.ppm", "label": 0, "group": "track"}]
        for fraction in (-0.1, 0, 1, 1.1):
            with self.assertRaises(ValueError):
                split_by_track(row, val_fraction=fraction)
        with self.assertRaises(ValueError):
            split_by_track(row)

    def test_leakage_is_rejected(self):
        rows = [{"path": f"{i}.ppm", "label": i, "group": str(i)} for i in range(43)]
        with self.assertRaisesRegex(ValueError, "leakage"):
            validate_splits({"train": rows, "val": rows})

    def test_loaders_shapes_last_batch_and_evaluation(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            Image.fromarray(np.random.default_rng(1).integers(
                0, 256, size=(30, 40, 3), dtype=np.uint8)).save(root / "image.ppm")
            # Separate paths/groups emulate three disjoint sources.
            for split in ("train", "val", "test"):
                rows = []
                for label in range(43):
                    filename = f"{split}_{label}.ppm"
                    (root / filename).write_bytes((root / "image.ppm").read_bytes())
                    rows.append({"path": filename, "label": label, "group": f"{split}/{label}"})
                write_manifest(root / f"{split}.csv", rows)
            loaders = build_dataloaders(root, root, batch_size=16)
            for split, loader in loaders.items():
                batches = list(loader)
                self.assertEqual([len(x) for x, _ in batches], [16, 16, 11])
                images, labels = batches[0]
                self.assertEqual(images.shape[1:], (3, 64, 64))
                self.assertEqual(labels.dtype, torch.int64)
                if split != "train":
                    self.assertTrue(torch.equal(loader.dataset[0][0], loader.dataset[0][0]))
                    self.assertEqual(labels.tolist(), list(range(16)))
            first = next(iter(build_dataloaders(root, root)["train"]))
            second = next(iter(build_dataloaders(root, root)["train"]))
            self.assertTrue(torch.equal(first[0], second[0]))
            self.assertTrue(torch.equal(first[1], second[1]))

    def test_rgb_conversion_and_missing_image(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            Image.new("L", (20, 20), 100).save(root / "gray.ppm")
            manifest = root / "train.csv"
            write_manifest(manifest, [{"path": "gray.ppm", "label": 14, "group": "one"}])
            dataset = TrafficSignDataset(root, manifest, make_transforms())
            self.assertEqual(dataset[0][0].shape, (3, 64, 64))
            (root / "gray.ppm").unlink()
            with self.assertRaises(FileNotFoundError):
                dataset[0]


if __name__ == "__main__":
    torch.set_num_threads(2)
    unittest.main()
