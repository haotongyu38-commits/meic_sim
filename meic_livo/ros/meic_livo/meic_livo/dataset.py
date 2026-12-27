import argparse
import json
from pathlib import Path

import numpy as np

from .policy import Field, FORMAT, features, probabilities


def read_sample(sample):
    with np.load(sample, allow_pickle=False) as f:
        return f["cells"], json.loads(str(f["metadata"]))


def read_sessions(sessions, field, expected_grid=None):
    x, labels = [], []
    for session in sessions:
        count = 0
        for path in sorted(session.glob("*.npz")):
            annotation = path.with_suffix(".label")
            if not annotation.is_file():
                continue
            cells, m = read_sample(path)
            label = annotation.read_text(encoding="utf-8").strip()
            if expected_grid is None:
                expected_grid = m["grid"]
            if (m["format"] != FORMAT or m["field"] != field.id or m["grid"] != expected_grid
                    or label not in field.options):
                raise ValueError(f"Incompatible sample or label: {path}")
            action = field.options[label][0]
            if (action == 1 and m["holding"]) or (action == 2 and not m["holding"]):
                raise ValueError(f"Label conflicts with held-object state: {path}")
            x.append(features(cells, *(m[key] for key in (
                "x", "y", "yaw", "holding", "remaining_s", "last_status"))))
            labels.append(field.labels.index(label))
            count += 1
        if not count:
            raise ValueError(f"Session has no labeled samples: {session}")
    return np.stack(x), np.asarray(labels), expected_grid


def train(args):
    field = Field(args.field)
    train_dirs = [p.resolve() for p in args.train]
    val_dirs = [p.resolve() for p in args.val]
    all_dirs = train_dirs + val_dirs
    if len(set(all_dirs)) != len(all_dirs):
        raise ValueError("Use distinct session directories for training and validation")
    x, y, grid = read_sessions(train_dirs, field)
    xv, yv, _ = read_sessions(val_dirs, field, grid)
    n_classes = len(field.labels)
    trained = np.bincount(y, minlength=n_classes) > 0
    if np.count_nonzero(trained) < 2:
        raise ValueError("Training needs examples of at least two actions")
    missing = sorted(set(yv) - set(y))
    if missing:
        raise ValueError(f"Validation action absent in training: {[field.labels[i] for i in missing]}")
    rng = np.random.default_rng(args.seed)
    width = 48
    w1 = (rng.standard_normal((x.shape[1], width)) * np.sqrt(2 / x.shape[1])).astype(np.float32)
    w2 = (rng.standard_normal((width, n_classes)) * np.sqrt(1 / width)).astype(np.float32)
    b1 = np.zeros(width, dtype=np.float32)
    b2 = np.zeros(n_classes, dtype=np.float32)
    best = (-1.0, None)
    for epoch in range(args.epochs):
        for batch in np.array_split(rng.permutation(len(y)), (len(y) + 31) // 32):
            hidden, p = probabilities(x[batch], w1, b1, w2, b2, trained=trained)
            if not np.isfinite(p).all():
                raise ValueError("Training became non-finite. Check the data and reduce --lr.")
            p[np.arange(len(batch)), y[batch]] -= 1
            p /= len(batch)
            dh = (p @ w2.T) * (hidden > 0)
            w2 -= args.lr * (hidden.T @ p)
            b2 -= args.lr * p.sum(axis=0)
            w1 -= args.lr * (x[batch].T @ dh)
            b1 -= args.lr * dh.sum(axis=0)
        stored_b2 = b2.copy()
        stored_b2[~trained] = -1e6
        pred = probabilities(xv, w1, b1, w2, stored_b2)[1].argmax(axis=1)
        acc = float(np.mean(pred == yv))
        if acc > best[0]:
            best = (acc, [arr.copy() for arr in (w1, b1, w2, stored_b2)])
        if epoch == 0 or (epoch + 1) % 10 == 0 or epoch + 1 == args.epochs:
            print(f"epoch={epoch+1} validation_accuracy={acc:.3f}")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("xb") as handle:
        np.savez_compressed(handle, format=FORMAT, grid=grid, field=field.id,
                            **dict(zip(("w1", "b1", "w2", "b2"), best[1])))
    print(f"train={len(y)} val={len(yv)} best_validation_accuracy={best[0]:.3f} model={args.out}")


def main():
    parser = argparse.ArgumentParser()
    sub = parser.add_subparsers(dest="command", required=True)
    inspect = sub.add_parser("inspect")
    inspect.add_argument("sample", type=Path)
    label = sub.add_parser("label")
    label.add_argument("sample", type=Path)
    label.add_argument("action")
    label.add_argument("--replace", action="store_true")
    fit = sub.add_parser("train")
    fit.add_argument("--field", type=Path, required=True)
    fit.add_argument("--train", type=Path, nargs="+", required=True)
    fit.add_argument("--val", type=Path, nargs="+", required=True)
    fit.add_argument("--out", type=Path, required=True)
    fit.add_argument("--epochs", type=int, default=30)
    fit.add_argument("--lr", type=float, default=0.025)
    fit.add_argument("--seed", type=int, default=42)
    args = parser.parse_args()
    try:
        if args.command == "train":
            if args.epochs < 1 or not np.isfinite(args.lr) or args.lr <= 0 or args.out.suffix != ".npz":
                raise ValueError("Use positive training parameters and an .npz output")
            train(args)
        else:
            cells, meta = read_sample(args.sample)
            if args.command == "inspect":
                print(json.dumps({**meta, "shape": cells.shape}, ensure_ascii=False, indent=2))
            elif args.action not in meta["labels"]:
                raise ValueError(f"Choose one of {meta['labels']}")
            else:
                with args.sample.with_suffix(".label").open("w" if args.replace else "x",
                                                             encoding="utf-8") as file:
                    file.write(args.action + "\n")
    except (OSError, ValueError, KeyError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
