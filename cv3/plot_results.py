"""Plot measured training/validation curves and held-out test results."""

import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", type=Path, default=Path("runs/cv3"))
    args = parser.parse_args()
    with (args.run / "history.csv").open() as handle:
        rows = list(csv.DictReader(handle))
    epochs = [int(row["epoch"]) for row in rows]
    fig, axes = plt.subplots(1, 2, figsize=(10, 4))
    for axis, metric, ylabel in zip(axes, ("loss", "accuracy"), ("Cross-entropy loss", "Accuracy")):
        for split, label in (("train", "Train"), ("val", "Validation")):
            axis.plot(epochs, [float(row[f"{split}_{metric}"]) for row in rows], marker="o", label=label)
        axis.set(xlabel="Epoch", ylabel=ylabel)
        axis.legend()
        axis.grid(alpha=0.25)
    axes[1].set_ylim(0, 1)
    fig.tight_layout()
    fig.savefig(args.run / "learning_curves.png", dpi=160)
    plt.close(fig)
    if (args.run / "test_metrics.json").exists():
        test = json.loads((args.run / "test_metrics.json").read_text())
        best_epoch = test["checkpoint_epoch"]
        selected = next(row for row in rows if int(row["epoch"]) == best_epoch)
        fig, ax = plt.subplots(figsize=(6, 4))
        ax.bar(("Train*", "Validation*", "Test"),
               (float(selected["train_accuracy"]), float(selected["val_accuracy"]), test["accuracy"]),
               color=("#2761a8", "#e09535", "#34835c"))
        ax.set(ylim=(0, 1), ylabel="Accuracy", title=f"Selected checkpoint: epoch {best_epoch}")
        fig.text(0.04, 0.02, "*Epoch logs: train uses augmentation/dropout; test uses the frozen checkpoint.", fontsize=7)
        fig.tight_layout(rect=(0, 0.05, 1, 1))
        fig.savefig(args.run / "split_results.png", dpi=160)
        plt.close(fig)
        confusion = np.loadtxt(args.run / "test_confusion.csv", delimiter=",")
        normalized = confusion / np.maximum(confusion.sum(1, keepdims=True), 1)
        fig, ax = plt.subplots(figsize=(9, 8))
        image = ax.imshow(normalized, vmin=0, vmax=1, cmap="Blues")
        ax.set(xlabel="Predicted class ID", ylabel="True class ID", title="GTSRB test — row-normalized confusion matrix")
        fig.colorbar(image, ax=ax, label="Fraction of true class")
        fig.tight_layout()
        fig.savefig(args.run / "test_confusion.png", dpi=160)
        plt.close(fig)
    print(f"Plots saved to {args.run}")


if __name__ == "__main__":
    main()
