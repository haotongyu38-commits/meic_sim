import numpy as np


def rectilinear_pixels(points, k, d):
    """OpenCV pinhole projection for 0/4/5/8-coefficient calibration models."""
    x = points[:, 0] / points[:, 2]
    y = points[:, 1] / points[:, 2]
    if d.any():
        k1, k2, p1, p2, k3, k4, k5, k6 = np.pad(d, (0, 8 - d.size))
        xx, yy, xy = x*x, y*y, x*y
        r2 = xx + yy
        with np.errstate(divide="ignore", invalid="ignore", over="ignore"):
            radial = ((1 + r2 * (k1 + r2 * (k2 + r2 * k3))) /
                      (1 + r2 * (k4 + r2 * (k5 + r2 * k6))))
            x, y = (x * radial + 2*p1*xy + p2*(r2 + 2*xx),
                    y * radial + p1*(r2 + 2*yy) + 2*p2*xy)
    return k[0, 0] * x + k[0, 2], k[1, 1] * y + k[1, 2]
