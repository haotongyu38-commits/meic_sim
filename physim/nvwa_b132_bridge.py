# -*- coding: utf-8 -*-
"""NVWA b132 vision output -> meic_sim observation bridge.

Upstream: https://github.com/haotongyu38-commits/nvwa branch b132-seg-v3
(commit b9652de46a, 2026-12-27). The actual b132 stack is ROS 2 + TensorRT C++;
this machine does not have ROS 2 / the .engine weights, so it cannot be executed
here. This module is the integration seam: dump `/br/world/eight_towers`
(nvwa_interfaces/EightTowerWorld) to JSON (or use the ROS-side agent), and the
simulation consumes the *real vision* fields:

  observed[i].tower_id, site_id, layers_bottom_to_top, top_orientation,
  confidence, verified, header.stamp + observed_fresh[i]

`top_orientation` is RED_UP / BLUE_UP / MIXED / UNKNOWN (nvwa_common/top_orientation).
The bridge keeps b132's layer order (bottom->top) and lets top_orientation correct the
top layer owner, as b132 says ownership is judged by the top orientation.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

from .props import SNAPSHOT

DEFAULT_SITE_MAP = Path(__file__).resolve().parents[1] / "config" / "b132_site_map.json"


def load_site_map(path=None):
    """Optional mapping {"b132 tower_id or site_id": our tower slot id}."""
    p = Path(path) if path else DEFAULT_SITE_MAP
    if not p.exists():
        return {}
    d = json.loads(p.read_text())
    return {str(k): int(v) for k, v in d.get("tower_id_to_slot", d).items()}


def observation_from_b132_world(world, *, side="red", remaining_s=60.0, id_map=None,
                                layout=None, base_xy=(0.0, 0.0), yaw=0.0):
    """Convert an EightTowerWorld-like dict (or ROS msg dump) to observation v2."""
    snap = json.loads(SNAPSHOT.read_text())
    tower_layout = layout or [{"id": i, "x": float(t["x"]), "z": float(t["z"]), "level": int(t["level"])}
                              for i, t in enumerate(snap["towers"])]
    by_id = {int(t["id"]): t for t in tower_layout}
    id_map = {str(k): int(v) for k, v in (id_map or load_site_map()).items()}
    obs_arr = world.get("observed") or []
    fresh_arr = world.get("observed_fresh") or [True] * len(obs_arr)
    bx, by = float(base_xy[0]), float(base_xy[1])
    towers = []
    for i, st in enumerate(obs_arr):
        tid = int(st.get("tower_id", i + 1)); site = int(st.get("site_id", tid))
        # explicit map preferred by tower_id, then site_id; otherwise same id if valid
        mapped = id_map.get(str(tid), id_map.get(str(site)))
        if mapped is None:
            # README/field_geometry.yaml: tower_sites currently empty, so there is no
            # official site_id->field slot table. If b132 supplies a map-frame
            # observed_pose, use nearest tower site (same map frame) instead of guessing.
            pos = ((st.get("observed_pose") or {}).get("pose") or {}).get("position") or {}
            if all(isinstance(pos.get(k), (int, float)) for k in ("x", "y")):
                px, py = float(pos["x"]), float(pos["y"])
                # b132's map y convention vs web z is not fixed by its empty field template;
                # accept either y=-z (MuJoCo/map-north) or y=z (web z), choosing nearest.
                def _d2(q, use_web_z):
                    qy = q["z"] if use_web_z else -q["z"]
                    return (q["x"] - px) ** 2 + (qy - py) ** 2
                cand = min(tower_layout, key=lambda q: min(_d2(q, False), _d2(q, True)))
                d2 = min(_d2(cand, False), _d2(cand, True))
                if d2 <= 1.2 ** 2:
                    mapped = int(cand["id"])
        if mapped is None:
            # final identity fallback only when it is already a real slot id
            mapped = tid if tid in by_id else site if site in by_id else None
        if mapped is None or mapped not in by_id:
            continue
        t = by_id[mapped]
        layers = list(st.get("layers_bottom_to_top") or [])
        layers = [str(x).lower() for x in layers if str(x).lower() in ("red", "blue")]
        top = str(st.get("top_orientation", "UNKNOWN"))
        if layers and top in ("RED_UP", "BLUE_UP"):
            layers[-1] = "red" if top == "RED_UP" else "blue"
        fresh = bool(fresh_arr[i]) if i < len(fresh_arr) else bool(st.get("verified", True))
        conf = float(st.get("confidence", 0.0) or 0.0)
        known = bool(fresh and conf >= 0.5 and (layers or st.get("verified", False)))
        tx, ty = float(t["x"]), -float(t["z"])
        dist = math.hypot(tx - bx, ty - by)
        bearing = math.atan2(tx - bx, (-ty) - (-by)) - yaw
        bearing = math.atan2(math.sin(bearing), math.cos(bearing))
        towers.append({"id": mapped, "level": int(t["level"]),
                       "bearing_rad": round(bearing, 4), "distance_m": round(dist, 3),
                       "observed_layers": layers if known else None,
                       "visible": known, "occluded": False,
                       "state": "visible" if known else "unknown",
                       "evidence_age_s": 0.0 if known else None})
    return {"schema": "meic_sim.observation.v2", "side": side, "remaining_s": float(remaining_s),
            "received_at_s": 0.0,
            "ego": {"pose": {"x": round(bx, 3), "z": round(-by, 3), "yaw": round(yaw, 3), "level": 1},
                    "confidence": 0.95, "vx": 0.0, "vz": 0.0, "omega": 0.0, "docked": False,
                    "upper": True, "penalty_s": 0.0},
            "cargo": [], "mechanism": {"task": None, "progress": 0.0, "gripper_open": 0.8, "faults": []},
            "towers": towers,
            "transfer_pad": {"bearing_rad": 0.0, "distance_m": 3.0, "blocks": None, "caps": None,
                             "visible": False, "state": "unknown", "evidence_age_s": None},
            "ball": {"status": "unknown", "body_position": None, "visible": False, "state": "unknown",
                     "bearing_rad": None, "distance_m": None, "evidence_age_s": None},
            "opponent": None, "static": {"tower_layout": tower_layout}, "history": []}


def observation_from_b132_file(path, **kw):
    return observation_from_b132_world(json.loads(Path(path).read_text()), **kw)
