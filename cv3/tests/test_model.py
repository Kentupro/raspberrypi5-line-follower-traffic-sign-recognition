"""Model, metric and exact epoch-boundary restart tests on small offline data."""

import copy
import random
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import DataLoader, Dataset

from cv3.checkpoint import (read_checkpoint, restore_training, save_checkpoint,
                            seed_everything)
from cv3.engine import classification_metrics, run_epoch
from cv3.model import build_model


class RandomImages(Dataset):
    def __len__(self):
        return 9

    def __getitem__(self, index):
        # All three RNGs are exercised, as well as shuffle and model dropout.
        image = torch.rand(3, 32, 32) + random.random() + float(np.random.random())
        return image, index % 3


def components():
    loaders = {name: DataLoader(RandomImages(), batch_size=4, shuffle=name == "train",
                                generator=torch.Generator().manual_seed(42))
               for name in ("train", "val", "test")}
    model = build_model()
    optimizer = torch.optim.AdamW(model.parameters(), lr=0.001)
    scheduler = torch.optim.lr_scheduler.StepLR(optimizer, step_size=1, gamma=0.5)
    return model, optimizer, scheduler, loaders


def epoch(model, optimizer, scheduler, loaders):
    train, _ = run_epoch(model, loaders["train"], optimizer=optimizer)
    val, _ = run_epoch(model, loaders["val"])
    scheduler.step()
    return train, val


class ModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(2)

    def test_logits_shape_and_parameter_count(self):
        model = build_model().eval()
        for size in (32, 64):
            logits = model(torch.zeros(2, 3, size, size))
            self.assertEqual(logits.shape, (2, 43))
            self.assertTrue(torch.isfinite(logits).all())
        self.assertEqual(sum(p.numel() for p in model.parameters()), 92091)

    def test_known_confusion_metrics(self):
        metrics = classification_metrics(torch.tensor([[3, 1], [0, 2]]))
        self.assertAlmostEqual(metrics["accuracy"], 5 / 6)
        self.assertAlmostEqual(metrics["macro_f1"], (6 / 7 + 4 / 5) / 2)

    def test_resume_matches_uninterrupted_training(self):
        seed_everything(42)
        model, optimizer, scheduler, loaders = components()
        epoch(model, optimizer, scheduler, loaders)
        config = {"seed": 42}
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "last.pt"
            save_checkpoint(path, model, optimizer, scheduler, 1, 1.0, [], config, loaders)
            expected_metrics = epoch(model, optimizer, scheduler, loaders)
            expected_weights = copy.deepcopy(model.state_dict())
            expected_optimizer = copy.deepcopy(optimizer.state_dict())
            expected_scheduler = copy.deepcopy(scheduler.state_dict())
            seed_everything(999)
            restored, opt, sched, fresh_loaders = components()
            state = read_checkpoint(path)
            start, best, history = restore_training(state, restored, opt, sched, fresh_loaders, config)
            self.assertEqual((start, best, history), (2, 1.0, []))
            actual_metrics = epoch(restored, opt, sched, fresh_loaders)
            self.assertEqual(actual_metrics, expected_metrics)
            for name, value in restored.state_dict().items():
                self.assertTrue(torch.equal(value, expected_weights[name]), name)
            actual_optimizer = opt.state_dict()
            self.assertEqual(actual_optimizer["param_groups"], expected_optimizer["param_groups"])
            for index, values in actual_optimizer["state"].items():
                for name, value in values.items():
                    self.assertTrue(torch.equal(value, expected_optimizer["state"][index][name]))
            self.assertEqual(sched.state_dict(), expected_scheduler)
            with self.assertRaisesRegex(ValueError, "configuration"):
                restore_training(state, restored, opt, sched, fresh_loaders, {"seed": 1})


if __name__ == "__main__":
    unittest.main()
