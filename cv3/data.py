"""GTSRB classification data, track-aware splits and PyTorch DataLoaders.

Run from the repository root: python -m cv3.prepare_data --download
This module has no dependency on Raspberry Pi hardware or YOLO inference.
"""

import csv
import random
from collections import defaultdict
from pathlib import Path

import numpy as np
import torch
from PIL import Image
from torch.utils.data import DataLoader, Dataset
from torchvision import transforms
from torchvision.transforms import InterpolationMode


CLASSES = (
    "Speed limit 20", "Speed limit 30", "Speed limit 50", "Speed limit 60",
    "Speed limit 70", "Speed limit 80", "End speed limit 80", "Speed limit 100",
    "Speed limit 120", "No passing", "No passing for vehicles over 3.5 t",
    "Right of way at next intersection", "Priority road", "Yield", "Stop",
    "No vehicles", "Vehicles over 3.5 t prohibited", "No entry", "General caution",
    "Dangerous curve left", "Dangerous curve right", "Double curve", "Bumpy road",
    "Slippery road", "Road narrows on right", "Road work", "Traffic signals",
    "Pedestrians", "Children crossing", "Bicycles crossing", "Beware of ice or snow",
    "Wild animals crossing", "End all speed and passing limits", "Turn right ahead",
    "Turn left ahead", "Ahead only", "Go straight or right", "Go straight or left",
    "Keep right", "Keep left", "Roundabout mandatory", "End no passing",
    "End no passing for vehicles over 3.5 t",
)
MEAN = (0.485, 0.456, 0.406)
STD = (0.229, 0.224, 0.225)
DEFAULT_SPLITS = Path(__file__).parent / "splits" / "gtsrb"
FIELDS = ("path", "label", "group")


def scan_official_data(root):
    """Paths are relative to root; class/track identifies one physical sign."""
    root = Path(root)
    training = root / "gtsrb" / "GTSRB" / "Final_Training" / "Images"
    annotations = root / "gtsrb" / "GT-final_test.csv"
    if not training.is_dir() or not annotations.is_file():
        raise FileNotFoundError("GTSRB missing. Run python -m cv3.prepare_data --download")
    train = []
    for path in sorted(training.glob("*/*.ppm")):
        label = int(path.parent.name)
        track = path.stem.split("_")[0]
        train.append({"path": path.relative_to(root).as_posix(), "label": label,
                      "group": f"train/{label:05d}/{track}"})
    test = []
    with annotations.open(newline="", encoding="utf-8-sig") as handle:
        for row in csv.DictReader(handle, delimiter=";"):
            path = root / "gtsrb" / "GTSRB" / "Final_Test" / "Images" / row["Filename"]
            test.append({"path": path.relative_to(root).as_posix(),
                         "label": int(row["ClassId"]), "group": f"test/{path.stem}"})
    if len(train) != 39209 or len(test) != 12630:
        raise ValueError(f"Expected official GTSRB sizes 39209/12630, got {len(train)}/{len(test)}")
    return train, test


def split_by_track(records, val_fraction=0.2, seed=42):
    """Stratify by class and keep all frames of a track in the same partition."""
    if not 0 < val_fraction < 1:
        raise ValueError("val_fraction must be between 0 and 1")
    by_class = defaultdict(set)
    for row in records:
        by_class[int(row["label"])].add(row["group"])
    validation_groups = set()
    rng = random.Random(seed)
    for label, groups in sorted(by_class.items()):
        groups = sorted(groups)
        if len(groups) < 2:
            raise ValueError(f"Class {label} needs at least two tracks")
        rng.shuffle(groups)
        count = max(1, min(len(groups) - 1, round(len(groups) * val_fraction)))
        validation_groups.update(groups[:count])
    train = [row for row in records if row["group"] not in validation_groups]
    val = [row for row in records if row["group"] in validation_groups]
    return train, val


def write_manifest(path, records):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(records)


def read_manifest(path):
    with Path(path).open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        if reader.fieldnames != list(FIELDS):
            raise ValueError(f"Invalid manifest columns: {path}")
        rows = list(reader)
    if not rows:
        raise ValueError(f"Empty manifest: {path}")
    for row in rows:
        row["label"] = int(row["label"])
        if not 0 <= row["label"] < len(CLASSES):
            raise ValueError(f"Invalid label: {row}")
        if Path(row["path"]).is_absolute() or ".." in Path(row["path"]).parts:
            raise ValueError(f"Manifest paths must stay within the data root: {row}")
    return rows


def validate_splits(splits):
    for name, rows in splits.items():
        if not rows:
            raise ValueError(f"Empty split: {name}")
        if len({row["path"] for row in rows}) != len(rows):
            raise ValueError(f"Duplicate images in {name}")
        if {row["label"] for row in rows} != set(range(len(CLASSES))):
            raise ValueError(f"Not all 43 classes are present in {name}")
    names = list(splits)
    for index, left in enumerate(names):
        for right in names[index + 1:]:
            for key in ("path", "group"):
                overlap = {row[key] for row in splits[left]} & {row[key] for row in splits[right]}
                if overlap:
                    raise ValueError(f"{key} leakage between {left} and {right}")


def make_transforms(training=False, image_size=64):
    if image_size < 16:
        raise ValueError("image_size must be at least 16")
    operations = [transforms.Resize((image_size, image_size),
                                   interpolation=InterpolationMode.BILINEAR, antialias=True)]
    if training:
        # Flips would change the meaning of directional traffic signs.
        operations += [transforms.RandomAffine(degrees=8, translate=(0.05, 0.05),
                                               scale=(0.9, 1.1),
                                               interpolation=InterpolationMode.BILINEAR),
                       transforms.ColorJitter(brightness=0.2, contrast=0.2, saturation=0.1)]
    return transforms.Compose(operations + [transforms.ToTensor(), transforms.Normalize(MEAN, STD)])


class TrafficSignDataset(Dataset):
    """Return (RGB float tensor [3,H,W], integer GTSRB class ID)."""

    classes = CLASSES

    def __init__(self, root, manifest, transform=None):
        self.root = Path(root)
        self.samples = read_manifest(manifest)
        self.transform = transform if transform is not None else make_transforms()

    def __len__(self):
        return len(self.samples)

    def __getitem__(self, index):
        row = self.samples[index]
        with Image.open(self.root / row["path"]) as image:
            tensor = self.transform(image.convert("RGB"))
        return tensor, row["label"]


def seed_worker(_worker_id):
    seed = torch.initial_seed() % (2 ** 32)
    random.seed(seed)
    np.random.seed(seed)


def build_dataloaders(root="data", splits_dir=DEFAULT_SPLITS, batch_size=32,
                      image_size=64, num_workers=0, seed=42):
    if batch_size < 1 or num_workers < 0:
        raise ValueError("batch_size must be positive and num_workers non-negative")
    torch.manual_seed(seed)
    random.seed(seed)
    np.random.seed(seed)
    splits_dir = Path(splits_dir)
    datasets = {name: TrafficSignDataset(root, splits_dir / f"{name}.csv",
                make_transforms(name == "train", image_size)) for name in ("train", "val", "test")}
    validate_splits({name: dataset.samples for name, dataset in datasets.items()})
    return {name: DataLoader(dataset, batch_size=batch_size, shuffle=name == "train",
                num_workers=num_workers, worker_init_fn=seed_worker,
                generator=torch.Generator().manual_seed(seed), drop_last=False)
            for name, dataset in datasets.items()}
