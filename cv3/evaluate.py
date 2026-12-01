"""Evaluate a frozen checkpoint on validation or the official test partition."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

import torch

from .checkpoint import read_checkpoint
from .data import DEFAULT_SPLITS, build_dataloaders
from .engine import run_epoch
from .model import build_model


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--root", type=Path, default=Path("data"))
    parser.add_argument("--splits-dir", type=Path, default=DEFAULT_SPLITS)
    parser.add_argument("--split", choices=("val", "test"), default="test")
    parser.add_argument("--output", type=Path, default=Path("runs/cv3"))
    args = parser.parse_args()
    torch.set_num_threads(2)
    state = read_checkpoint(args.checkpoint)
    manifest_hash = hashlib.sha256((args.splits_dir / f"{args.split}.csv").read_bytes()).hexdigest()
    if manifest_hash != state["config"]["manifest_sha256"][args.split]:
        parser.error("Evaluation manifest differs from the training protocol")
    loaders = build_dataloaders(args.root, args.splits_dir,
                                image_size=state["config"]["image_size"], batch_size=128)
    model = build_model()
    model.load_state_dict(state["model"])
    metrics, confusion = run_epoch(model, loaders[args.split])
    metrics.update(split=args.split, checkpoint_epoch=state["epoch"],
                   checkpoint_sha256=hashlib.sha256(args.checkpoint.read_bytes()).hexdigest(),
                   manifest_sha256=manifest_hash)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / f"{args.split}_metrics.json").write_text(json.dumps(metrics, indent=2) + "\n")
    with (args.output / f"{args.split}_confusion.csv").open("w", newline="") as handle:
        csv.writer(handle, lineterminator="\n").writerows(confusion.tolist())
    print(f"{args.split}: n={metrics['samples']} loss={metrics['loss']:.4f} "
          f"accuracy={metrics['accuracy']:.4f} macro_f1={metrics['macro_f1']:.4f}")


if __name__ == "__main__":
    main()
