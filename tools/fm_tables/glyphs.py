"""Digit classifier for the TP-1538 line-printer font.

Nearest-neighbour matching against a stored set of labelled glyphs
(glyphs.npz). The training glyphs were cut from the scans themselves and
labelled by clustering plus visual check (see README.md, "Glyph set"). The
classifier reports a margin (second-best distance minus best); low-margin
digits are listed for review instead of being trusted.
"""
from __future__ import annotations

from pathlib import Path

import cv2
import numpy as np

W, H = 18, 24
STORE = Path(__file__).with_name("glyphs.npz")


def normalise(mask: np.ndarray) -> np.ndarray:
    """Glyph mask -> fixed-size float vector, aspect kept, centred."""
    h, w = mask.shape
    side = max(w, int(round(h * 0.75)))
    canvas = np.zeros((h, side), np.uint8)
    off = (side - w) // 2
    canvas[:, off:off + w] = mask
    small = cv2.resize(canvas, (W, H), interpolation=cv2.INTER_AREA)
    return (small.astype(np.float32) / 255.0).ravel()


class Classifier:
    def __init__(self, store: Path = STORE):
        d = np.load(store)
        self.X = d["X"].astype(np.float32) / 255.0
        self.y = d["y"]

    def classify(self, vec: np.ndarray) -> tuple[str, float, float]:
        """(digit, distance, margin to the best other digit)."""
        dist = np.sqrt(((self.X - vec) ** 2).mean(axis=1))
        best: dict[str, float] = {}
        for lab in np.unique(self.y):
            best[str(lab)] = float(dist[self.y == lab].min())
        order = sorted(best, key=best.get)
        return order[0], best[order[0]], best[order[1]] - best[order[0]]


def save_store(X: np.ndarray, y: np.ndarray, store: Path = STORE) -> None:
    np.savez_compressed(store, X=np.round(X * 255).astype(np.uint8), y=y)
