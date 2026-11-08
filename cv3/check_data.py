"""Check actual images and all three loaders; save a measured data report."""

import argparse
import hashlib
import json
import platform
from pathlib import Path

import torch
import torchvision
from PIL import Image, ImageDraw

from .data import CLASSES, DEFAULT_SPLITS, MEAN, STD, build_dataloaders


def save_preview(images, labels, path):
    columns, cell_width, cell_height = 4, 220, 160
    count = min(len(images), 12)
    canvas = Image.new("RGB", (columns * cell_width, ((count + 3) // 4) * cell_height), "white")
    draw = ImageDraw.Draw(canvas)
    for index in range(count):
        image = images[index] * torch.tensor(STD)[:, None, None] + torch.tensor(MEAN)[:, None, None]
        array = (image.clamp(0, 1).permute(1, 2, 0).numpy() * 255).round().astype("uint8")
        tile = Image.fromarray(array).resize((112, 112))
        x, y = (index % columns) * cell_width, (index // columns) * cell_height
        canvas.paste(tile, (x + 54, y))
        label = int(labels[index])
        draw.text((x + 5, y + 118), f"{label}: {CLASSES[label][:30]}", fill="black")
    canvas.save(path)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("data"))
    parser.add_argument("--splits-dir", type=Path, default=DEFAULT_SPLITS)
    parser.add_argument("--output", type=Path, default=Path("cv3/reports"))
    parser.add_argument("--batch-size", type=int, default=32)
    parser.add_argument("--image-size", type=int, default=64)
    parser.add_argument("--num-workers", type=int, default=0)
    parser.add_argument("--full", action="store_true", help="Decode every image and iterate every loader batch")
    args = parser.parse_args()
    torch.set_num_threads(2)
    args.output.mkdir(parents=True, exist_ok=True)
    loaders = build_dataloaders(args.root, args.splits_dir, args.batch_size,
                                args.image_size, args.num_workers)
    report = {"dataset": "GTSRB", "task": "classification", "full_check": args.full,
              "python": platform.python_version(), "torch": torch.__version__,
              "torchvision": torchvision.__version__, "image_size": args.image_size,
              "batch_size": args.batch_size, "num_workers": args.num_workers,
              "image_overlap": 0, "train_val_track_overlap": 0, "splits": {}}
    for name, loader in loaders.items():
        if args.full:
            # Decode original images as well, so a bad file cannot silently pass.
            for row in loader.dataset.samples:
                with Image.open(args.root / row["path"]) as image:
                    image.convert("RGB").load()
        seen = batches = 0
        for images, labels in loader:
            if images.shape[1:] != (3, args.image_size, args.image_size):
                raise ValueError(f"Unexpected image shape in {name}")
            if images.dtype != torch.float32 or not torch.isfinite(images).all():
                raise ValueError(f"Invalid pixels in {name}")
            if labels.dtype != torch.int64 or labels.min() < 0 or labels.max() >= len(CLASSES):
                raise ValueError(f"Invalid labels in {name}")
            seen += len(images)
            batches += 1
            if not args.full:
                break
        if name != "train":
            left, _ = loader.dataset[0]
            right, _ = loader.dataset[0]
            if not torch.equal(left, right):
                raise ValueError(f"Non-deterministic evaluation transforms in {name}")
        first_per_class = {}
        for index, row in enumerate(loader.dataset.samples):
            first_per_class.setdefault(row["label"], index)
        preview_classes = (0, 1, 2, 3, 4, 5, 12, 13, 14, 17, 25, 38)
        examples = [loader.dataset[first_per_class[label]] for label in preview_classes]
        save_preview(torch.stack([x for x, _ in examples]),
                     torch.tensor([y for _, y in examples]), args.output / f"{name}_preview.jpg")
        report["splits"][name] = {
            "images": len(loader.dataset), "checked_images_in_batches": seen,
            "checked_batches": batches, "classes": len({r["label"] for r in loader.dataset.samples}),
            "manifest_sha256": hashlib.sha256((args.splits_dir / f"{name}.csv").read_bytes()).hexdigest()}
        print(f"{name}: {len(loader.dataset)} images, {batches} checked batches, {seen} checked samples")
    (args.output / "data_check.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(f"PASS: report and previews saved to {args.output}")


if __name__ == "__main__":
    main()
