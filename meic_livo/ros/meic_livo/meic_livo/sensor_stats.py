from time import monotonic

import numpy as np


class SensorStats:
    COUNTS = (
        "rgb", "depth", "cloud", "mapped", "paired", "colored", "projection", "bev",
        "no_rgb", "camera_tf", "cloud_tf", "invalid_cloud", "projection_error",
        "cloud_queue_drop", "pair_queue_drop",
    )

    def __init__(self, now=None):
        self.begin = monotonic() if now is None else now
        self.counts = dict.fromkeys(self.COUNTS, 0)
        self.skews = []
        self.latencies = []
        self.pair_time = []

    def count(self, key):
        self.counts[key] += 1

    def paired(self, skew, latency, runtime, colored):
        self.count("paired")
        self.counts["colored"] += int(colored)
        self.skews.append(skew * 1000)
        self.latencies.append(latency * 1000)
        self.pair_time.append(runtime * 1000)

    def report(self, now=None):
        dt = (monotonic() if now is None else now) - self.begin

        def p95(values):
            return float(np.percentile(values, 95)) if values else None

        return {
            "interval_s": dt,
            "counts": self.counts.copy(),
            "hz": {key: count / dt if dt > 0 else 0.0 for key, count in self.counts.items()},
            "pair_abs_p95_ms": p95(np.abs(self.skews).tolist()),
            "pair_abs_max_ms": max(map(abs, self.skews), default=None),
            "pair_signed_median_ms": float(np.median(self.skews)) if self.skews else None,
            "pair_latency_p95_ms": p95(self.latencies),
            "pair_compute_p95_ms": p95(self.pair_time),
        }
