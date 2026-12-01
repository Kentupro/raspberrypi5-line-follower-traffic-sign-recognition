"""Shared train/evaluation loop and sample-weighted classification metrics."""

import torch
from torch import nn


def classification_metrics(confusion):
    confusion = confusion.to(torch.float64)
    diagonal = confusion.diag()
    support = confusion.sum(1)
    predicted = confusion.sum(0)
    precision = diagonal / predicted.clamp_min(1)
    recall = diagonal / support.clamp_min(1)
    f1 = 2 * precision * recall / (precision + recall).clamp_min(1e-12)
    present = support > 0
    return {"accuracy": float(diagonal.sum() / support.sum().clamp_min(1)),
            "macro_f1": float(f1[present].mean()) if present.any() else 0.0,
            "per_class": [{"class_id": i, "support": int(support[i]),
                           "precision": float(precision[i]), "recall": float(recall[i]),
                           "f1": float(f1[i])} for i in range(len(support))]}


def run_epoch(model, loader, device="cpu", optimizer=None, num_classes=43):
    training = optimizer is not None
    model.train(training)
    loss_function = nn.CrossEntropyLoss()
    total_loss = count = 0
    confusion = torch.zeros(num_classes, num_classes, dtype=torch.int64)
    with torch.set_grad_enabled(training):
        for images, labels in loader:
            images, labels = images.to(device), labels.to(device)
            if training:
                optimizer.zero_grad(set_to_none=True)
            logits = model(images)
            loss = loss_function(logits, labels)
            if not torch.isfinite(loss):
                raise ValueError("Non-finite loss")
            if training:
                loss.backward()
                optimizer.step()
            batch_size = labels.shape[0]
            count += batch_size
            total_loss += loss.item() * batch_size
            encoded = (labels * num_classes + logits.argmax(1)).detach().cpu()
            confusion += torch.bincount(encoded, minlength=num_classes ** 2).reshape(num_classes, num_classes)
    if not count:
        raise ValueError("Empty DataLoader")
    metrics = classification_metrics(confusion)
    metrics.update(loss=total_loss / count, samples=count)
    return metrics, confusion
