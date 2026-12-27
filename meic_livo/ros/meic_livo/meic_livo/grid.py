import hashlib
import json

import numpy as np


def fingerprint(value):
    payload = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(payload.encode()).hexdigest()


class Grid:
    """Fixed field grid with independent sensor clocks for geometry and color."""

    def __init__(self, x_min, y_min, rows, cols, resolution, z_edges, geometry_ttl_s, color_ttl_s):
        self.x_min, self.y_min = x_min, y_min
        self.resolution = resolution
        self.z = np.asarray(z_edges, dtype=float)
        self.shape = (len(z_edges) - 1, rows, cols)
        if not (1 <= self.shape[0] <= 16 and 8 <= rows <= 512 and 8 <= cols <= 512
                and np.all(np.isfinite([x_min, y_min, resolution, *z_edges,
                                        geometry_ttl_s, color_ttl_s]))
                and np.all(np.diff(self.z) > 0) and min(resolution, geometry_ttl_s, color_ttl_s) > 0):
            raise ValueError("Invalid BEV dimensions, Z boundaries, resolution, or TTL")
        self.geometry_ttl = geometry_ttl_s
        self.color_ttl = color_ttl_s
        self.id = fingerprint([1, x_min, y_min, rows, cols, resolution, list(z_edges),
                               geometry_ttl_s, color_ttl_s])
        self.reset()

    def reset(self):
        self.geom = np.full(self.shape, -np.inf)
        self.color = np.full(self.shape, -np.inf)
        self.rgb = np.zeros((*self.shape, 3), dtype=np.uint8)

    def cells_for(self, xyz):
        layer = np.searchsorted(self.z, xyz[:, 2], side="right") - 1
        col = np.floor((xyz[:, 0] - self.x_min) / self.resolution).astype(int)
        row = np.floor((xyz[:, 1] - self.y_min) / self.resolution).astype(int)
        indices = np.column_stack((layer, row, col))
        valid = ((indices >= 0) & (indices < self.shape)).all(axis=1)
        return valid, np.ravel_multi_index(indices[valid].T, self.shape)

    def hit(self, cells, stamp):
        previous = self.geom.ravel()[cells]
        expired = cells[stamp - previous > self.geometry_ttl]
        self.color.ravel()[expired] = -np.inf
        np.maximum.at(self.geom.ravel(), cells, stamp)

    def paint(self, cells, rgb, stamp):
        # One vote per point in this scan, with the mean stored per voxel.
        if not len(cells):
            return
        unique, inverse, counts = np.unique(cells, return_inverse=True, return_counts=True)
        sums = np.stack([np.bincount(inverse, weights=rgb[:, i]) for i in range(3)], axis=1)
        geometry = self.geom.ravel()[unique]
        newer = (stamp >= self.color.ravel()[unique]) & (geometry <= stamp + self.geometry_ttl)
        newer &= np.isfinite(geometry)
        self.rgb.reshape(-1, 3)[unique[newer]] = np.rint(sums[newer] / counts[newer, None]).astype(np.uint8)
        self.color.ravel()[unique[newer]] = stamp

    def clear_visible(self, stamp, project, depth_at, margin):
        mask = (self.geom < stamp) & (self.geom >= stamp - self.geometry_ttl)
        layer, row, col = np.where(mask)
        if not len(layer):
            return
        xyz = np.column_stack((
            self.x_min + (col + 0.5) * self.resolution,
            self.y_min + (row + 0.5) * self.resolution,
            (self.z[layer] + self.z[layer + 1]) / 2,
        ))
        point, u, v, distance = project(xyz)
        # Only explicit depth behind the entire voxel can invalidate a previous hit.
        radius = np.sqrt(2 * self.resolution**2 + np.diff(self.z)[layer[point]]**2) / 2
        cleared = point[depth_at(u, v) > distance + radius + margin]
        idx = (layer[cleared], row[cleared], col[cleared])
        self.geom[idx] = -np.inf
        self.color[idx] = -np.inf

    def render(self, now):
        geom_age = now - self.geom
        color_age = now - self.color
        occupied = geom_age <= self.geometry_ttl
        colored = occupied & (color_age <= self.color_ttl)
        channels = np.zeros((*self.shape, 7), dtype=np.uint8)
        channels[..., :3][colored] = self.rgb[colored]
        channels[..., 3] = occupied * 255
        channels[..., 4] = colored * 255
        channels[..., 5] = np.rint(np.clip(1 - geom_age / self.geometry_ttl, 0, 1) * 255)
        channels[..., 6][colored] = np.rint(
            np.clip(1 - color_age[colored] / self.color_ttl, 0, 1) * 255)
        return channels


def rotation(q):
    x, y, z, w = q
    norm = np.dot(q, q)
    if not np.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid TF quaternion")
    s = 2 / norm
    return np.array([
        [1 - s*(y*y + z*z), s*(x*y - z*w), s*(x*z + y*w)],
        [s*(x*y + z*w), 1 - s*(x*x + z*z), s*(y*z - x*w)],
        [s*(x*z - y*w), s*(y*z + x*w), 1 - s*(x*x + y*y)],
    ])


def cloud_xyz(msg, limit):
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    dtype = np.dtype({
        "names": ["x", "y", "z"],
        "formats": [">f4" if msg.is_bigendian else "<f4"] * 3,
        "offsets": [offsets[axis] for axis in ("x", "y", "z")],
        "itemsize": msg.point_step,
    })
    layout = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                        strides=(msg.row_step, msg.point_step))
    stride = max(1, int(np.ceil(layout.size / limit)))
    flat = np.arange(0, layout.size, stride)
    row, col = np.divmod(flat, msg.width) if msg.width else (flat, flat)
    points = layout[row, col]
    xyz = np.column_stack([points[name] for name in ("x", "y", "z")])
    return xyz[np.isfinite(xyz).all(axis=1)]


def visible_points(u, v, z, shape, margin):
    """Retain the nearest projected surfaces, including occluders outside the BEV grid."""
    nearest = np.full(shape, np.inf, dtype=z.dtype)
    np.minimum.at(nearest, (v, u), z)
    return z <= nearest[v, u] + margin
