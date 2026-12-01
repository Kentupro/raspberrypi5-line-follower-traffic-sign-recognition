"""Epoch-boundary checkpoint with optimizer, scheduler and random states."""

import os
import random
import gzip
from pathlib import Path

import numpy as np
import torch

from .data import CLASSES


def seed_everything(seed):
    os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    if torch.cuda.is_available():
        torch.cuda.manual_seed_all(seed)
    torch.use_deterministic_algorithms(True)
    torch.backends.cudnn.benchmark = False


def random_states(loaders):
    numpy_state = np.random.get_state()
    return {"python": random.getstate(), "torch": torch.get_rng_state(),
            "numpy": {"name": numpy_state[0], "keys": torch.tensor(numpy_state[1].astype(np.int64)),
                      "position": numpy_state[2], "has_gauss": numpy_state[3], "cached_gauss": numpy_state[4]},
            "cuda": torch.cuda.get_rng_state_all() if torch.cuda.is_available() else [],
            "loaders": {name: loader.generator.get_state() for name, loader in loaders.items()}}


def restore_random_states(state, loaders):
    random.setstate(state["python"])
    torch.set_rng_state(state["torch"])
    n = state["numpy"]
    np.random.set_state((n["name"], n["keys"].numpy().astype(np.uint32),
                         n["position"], n["has_gauss"], n["cached_gauss"]))
    if state["cuda"] and torch.cuda.is_available():
        torch.cuda.set_rng_state_all(state["cuda"])
    for name, generator_state in state["loaders"].items():
        loaders[name].generator.set_state(generator_state)


def save_checkpoint(path, model, optimizer, scheduler, epoch, best_val_loss, history, config, loaders):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    state = {"format_version": 1, "architecture": "TrafficSignCNN", "classes": list(CLASSES),
             "model": model.state_dict(), "optimizer": optimizer.state_dict(),
             "scheduler": scheduler.state_dict(), "epoch": epoch,
             "best_val_loss": best_val_loss, "history": history, "config": config,
             "rng": random_states(loaders)}
    temporary = path.with_suffix(path.suffix + ".tmp")
    torch.save(state, temporary)
    os.replace(temporary, path)


def read_checkpoint(path):
    # Only tensors and primitive Python values are needed, no unpickled model objects.
    opener = gzip.open if str(path).endswith(".gz") else open
    with opener(path, "rb") as handle:
        state = torch.load(handle, map_location="cpu", weights_only=True)
    if state.get("format_version") != 1 or state.get("architecture") != "TrafficSignCNN":
        raise ValueError("Unsupported checkpoint format or architecture")
    if state.get("classes") != list(CLASSES):
        raise ValueError("Checkpoint class mapping does not match GTSRB")
    return state


def restore_training(state, model, optimizer, scheduler, loaders, config):
    if state["config"] != config:
        raise ValueError("Resume configuration/data differ from checkpoint; use the original settings")
    model.load_state_dict(state["model"])
    # The scheduler must exist before loading the optimizer state.
    scheduler.load_state_dict(state["scheduler"])
    optimizer.load_state_dict(state["optimizer"])
    restore_random_states(state["rng"], loaders)
    return state["epoch"] + 1, state["best_val_loss"], state["history"]
