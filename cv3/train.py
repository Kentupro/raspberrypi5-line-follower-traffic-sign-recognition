"""Train the GTSRB classifier or resume it at a saved epoch boundary."""

import argparse
import csv
import hashlib
import json
import platform
import time
from pathlib import Path

import torch

from .checkpoint import read_checkpoint, restore_training, save_checkpoint, seed_everything
from .data import DEFAULT_SPLITS, build_dataloaders
from .engine import run_epoch
from .model import build_model


def write_history(directory, history):
    with (directory / "history.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(history[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(history)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("data"))
    parser.add_argument("--splits-dir", type=Path, default=DEFAULT_SPLITS)
    parser.add_argument("--output", type=Path, default=Path("runs/cv3"))
    parser.add_argument("--epochs", type=int, default=15, help="Total epochs, including those before --resume")
    parser.add_argument("--batch-size", type=int, default=128)
    parser.add_argument("--image-size", type=int, default=64)
    parser.add_argument("--num-workers", type=int, default=0)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--lr", type=float, default=0.001)
    parser.add_argument("--weight-decay", type=float, default=0.0001)
    parser.add_argument("--threads", type=int, default=2)
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    parser.add_argument("--resume", type=Path)
    args = parser.parse_args()
    if args.epochs < 1 or args.lr <= 0 or args.weight_decay < 0 or args.threads < 1:
        parser.error("Invalid epoch, optimizer or thread settings")
    if args.device == "cuda" and not torch.cuda.is_available():
        parser.error("CUDA is unavailable; use --device cpu")
    if not args.resume and (args.output / "last.pt").exists():
        parser.error("Output already contains a checkpoint. Use --resume or a new output directory.")
    if args.resume and args.resume.resolve() != (args.output / "last.pt").resolve():
        parser.error("Resume from last.pt in the same --output directory to retain best.pt and history")
    torch.set_num_threads(args.threads)
    seed_everything(args.seed)
    loaders = build_dataloaders(args.root, args.splits_dir, args.batch_size,
                                args.image_size, args.num_workers, args.seed)
    model = build_model().to(args.device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=args.weight_decay)
    scheduler = torch.optim.lr_scheduler.StepLR(optimizer, step_size=5, gamma=0.5)
    config = {name: getattr(args, name) for name in (
        "batch_size", "image_size", "num_workers", "seed", "lr", "weight_decay", "threads", "device")}
    config["manifest_sha256"] = {name: hashlib.sha256((args.splits_dir / f"{name}.csv").read_bytes()).hexdigest()
                                  for name in ("train", "val", "test")}
    start, best, history = 1, float("inf"), []
    if args.resume:
        start, best, history = restore_training(read_checkpoint(args.resume), model,
                                                optimizer, scheduler, loaders, config)
        if start > args.epochs:
            parser.error("--epochs must exceed the completed epoch count")
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / "environment.json").write_text(json.dumps({
        "python": platform.python_version(), "torch": str(torch.__version__),
        "parameters": sum(p.numel() for p in model.parameters()), "config": config}, indent=2) + "\n")
    for epoch in range(start, args.epochs + 1):
        tic = time.perf_counter()
        lr = optimizer.param_groups[0]["lr"]
        train, _ = run_epoch(model, loaders["train"], args.device, optimizer)
        validation, _ = run_epoch(model, loaders["val"], args.device)
        history.append({"epoch": epoch, "train_loss": train["loss"], "val_loss": validation["loss"],
                        "train_accuracy": train["accuracy"], "val_accuracy": validation["accuracy"],
                        "train_macro_f1": train["macro_f1"], "val_macro_f1": validation["macro_f1"],
                        "lr": lr, "seconds": time.perf_counter() - tic})
        improved = validation["loss"] < best
        best = min(best, validation["loss"])
        # Checkpoints represent the start of the NEXT epoch, including scheduler state.
        scheduler.step()
        save_checkpoint(args.output / "last.pt", model, optimizer, scheduler, epoch, best, history, config, loaders)
        if improved:
            save_checkpoint(args.output / "best.pt", model, optimizer, scheduler, epoch, best, history, config, loaders)
        write_history(args.output, history)
        print(f"epoch {epoch}/{args.epochs} train_loss={train['loss']:.4f} "
              f"val_loss={validation['loss']:.4f} val_acc={validation['accuracy']:.4f} "
              f"seconds={history[-1]['seconds']:.1f}", flush=True)
    print(f"Checkpoints and history: {args.output}")


if __name__ == "__main__":
    main()
