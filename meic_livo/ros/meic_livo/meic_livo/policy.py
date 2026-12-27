import math

import numpy as np
import yaml

from .grid import fingerprint


ACTIONS = {"wait": 0, "acquire": 1, "build": 2, "inspect": 3}
FORMAT = 1
POOL = 8


class Field:
    def __init__(self, path):
        with open(path, encoding="utf-8") as handle:
            data = yaml.safe_load(handle)
        self.frame = data["frame"]
        self.surveyed = data.get("surveyed") is True
        self.anchors = {}
        for name, coords in data.get("anchors", {}).items():
            if (not isinstance(name, str) or not name.replace("-", "_").isidentifier()
                    or len(coords) != 4 or not all(map(math.isfinite, coords))):
                raise ValueError(f"Invalid field anchor: {name}")
            self.anchors[name] = tuple(coords)
        self.targets = {}
        self.options = {"wait": (0, 0)}
        for item in data["targets"]:
            target = item["id"]
            pose = tuple(item["pose"])
            name = item["name"]
            if (type(target) is not int or not 1 <= target <= 65535 or target in self.targets
                    or not name.isidentifier() or len(pose) != 3 or not all(map(math.isfinite, pose))):
                raise ValueError(f"Invalid field target: {item}")
            self.targets[target] = pose
            for action in item["actions"]:
                label = f"{action}:{name}"
                if action not in ("acquire", "build", "inspect") or label in self.options:
                    raise ValueError(f"Invalid or duplicate action: {label}")
                self.options[label] = (ACTIONS[action], target)
        if len(self.options) < 2:
            raise ValueError("Field must provide at least one non-WAIT action")
        self.labels = sorted(self.options)
        self.id = fingerprint({"frame": self.frame, "targets": data["targets"]})


def tensor(bev):
    return np.frombuffer(bytes(bev.cells), dtype=np.uint8).reshape(bev.layers, bev.rows, bev.cols, 7)


def features(cells, x, y, yaw, holding, remaining_s, last_status):
    if cells.ndim != 4 or cells.shape[-1] != 7 or min(cells.shape[1:3]) < POOL:
        raise ValueError("Unexpected BEV shape")
    # Keep a fixed spatial layout and both average and peak evidence in each tile.
    pooled = []
    for rows in np.array_split(cells, POOL, axis=1):
        for tile in np.array_split(rows, POOL, axis=2):
            pooled.extend((tile.mean(axis=(1, 2)), tile.max(axis=(1, 2))))
    grid = np.concatenate(pooled, axis=0).astype(np.float32).ravel() / 255
    state = np.asarray([
        x / 10, y / 10, math.sin(yaw), math.cos(yaw),
        float(holding), np.clip(remaining_s / 300, -1, 2) if remaining_s >= 0 else -1,
        *[float(last_status == i) for i in range(4)],
    ], dtype=np.float32)
    if not np.isfinite(state).all():
        raise ValueError("Non-finite BR pose or state")
    return np.concatenate((grid, state))


def probabilities(x, w1, b1, w2, b2, *, trained=None):
    hidden = np.maximum(x @ w1 + b1, 0)
    logits = hidden @ w2 + b2
    if trained is not None:
        logits[..., ~trained] = -np.inf
    exp = np.exp(logits - logits.max(axis=-1, keepdims=True))
    return hidden, exp / exp.sum(axis=-1, keepdims=True)


class Model:
    def __init__(self, path, field):
        self.field = field
        with np.load(path, allow_pickle=False) as f:
            if int(f["format"]) != FORMAT or str(f["field"]) != field.id:
                raise ValueError("Model format or field configuration differs from training")
            self.grid_id = str(f["grid"])
            self.params = [f[key] for key in ("w1", "b1", "w2", "b2")]
        w1, b1, w2, b2 = self.params
        if (w1.ndim != 2 or b1.shape != (w1.shape[1],)
                or w2.shape != (w1.shape[1], len(field.labels)) or b2.shape != (len(field.labels),)
                or not all(np.isfinite(p).all() for p in self.params)):
            raise ValueError("Invalid model weights")

    def select(self, x, holding, minimum):
        _, scores = probabilities(x, *self.params)
        allowed = np.array([
            (self.field.options[label][0] != ACTIONS["acquire"] or not holding)
            and (self.field.options[label][0] != ACTIONS["build"] or holding)
            for label in self.field.labels
        ])
        i = int(np.argmax(np.where(allowed, scores, -1)))
        return (self.field.labels[i] if scores[i] >= minimum else "wait"), float(scores[i])
