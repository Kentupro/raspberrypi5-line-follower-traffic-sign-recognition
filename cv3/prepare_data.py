"""Download official GTSRB and generate reproducible classification manifests."""

import argparse
import hashlib
import json
from collections import Counter
from pathlib import Path

from torchvision.datasets.utils import download_url, extract_archive

from .data import (CLASSES, DEFAULT_SPLITS, scan_official_data, split_by_track,
                   validate_splits, write_manifest)


BASE_URL = "https://sid.erda.dk/public/archives/daaeac0d7ce1152aea9b61d9f1e19370"
ARCHIVES = {
    "GTSRB_Final_Training_Images.zip": "d32ac4b5fa9a1cbd1994768413902e8193599d9434cf0a8eb9cfd00a6d3a290c",
    "GTSRB_Final_Test_Images.zip": "48ba6fab7e877eb64eaf8de99035b0aaecfbc279bee23e35deca4ac1d0a837fa",
    "GTSRB_Final_Test_GT.zip": "f94e5a7614d75845c74c04ddb26b8796b9e483f43541dd95dd5b726504e16d6d",
}


def download_official_data(root):
    # Use the FINAL training release (39,209 images). Torchvision's GTSRB
    # convenience dataset instead downloads Training_fixed (26,640 images).
    destination = Path(root) / "gtsrb"
    destination.mkdir(parents=True, exist_ok=True)
    for filename, expected in ARCHIVES.items():
        path = destination / filename
        if not path.is_file():
            download_url(f"{BASE_URL}/{filename}", str(destination), filename=filename)
        with path.open("rb") as handle:
            digest = hashlib.file_digest(handle, "sha256").hexdigest()
        if digest != expected:
            raise ValueError(f"SHA256 mismatch: {path}. Remove this archive and download again.")
        extract_archive(str(path), str(destination))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=Path("data"))
    parser.add_argument("--splits-dir", type=Path, default=DEFAULT_SPLITS)
    parser.add_argument("--download", action="store_true")
    parser.add_argument("--val-fraction", type=float, default=0.2)
    parser.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    if args.download:
        download_official_data(args.root)
    records, test = scan_official_data(args.root)
    train, val = split_by_track(records, args.val_fraction, args.seed)
    splits = {"train": train, "val": val, "test": test}
    validate_splits(splits)
    for rows in splits.values():
        for row in rows:
            if not (args.root / row["path"]).is_file():
                raise FileNotFoundError(args.root / row["path"])
    metadata = {"dataset": "GTSRB", "task": "traffic sign classification",
                "seed": args.seed, "validation_fraction_of_training_tracks": args.val_fraction,
                "test_policy": "Unchanged official test partition",
                "source": "https://benchmark.ini.rub.de/gtsrb_dataset.html",
                "archives": {name: {"url": f"{BASE_URL}/{name}", "sha256": digest}
                             for name, digest in ARCHIVES.items()},
                "classes": dict(enumerate(CLASSES)), "splits": {}}
    for name, rows in splits.items():
        path = args.splits_dir / f"{name}.csv"
        write_manifest(path, rows)
        metadata["splits"][name] = {
            "images": len(rows), "groups": len({row["group"] for row in rows}),
            "class_counts": dict(sorted(Counter(row["label"] for row in rows).items())),
            "manifest_sha256": hashlib.sha256(path.read_bytes()).hexdigest()}
        print(f"{name}: {len(rows)} images")
    (args.splits_dir / "metadata.json").write_text(
        json.dumps(metadata, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
