import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def field_transform(anchor, odom_pose):
    """Planar map<-odom offset using the same base_link pose in both frames."""
    mx, my, mz, map_yaw = anchor
    ox, oy, oz, odom_yaw = odom_pose
    yaw = wrap(map_yaw - odom_yaw)
    cos, sin = math.cos(yaw), math.sin(yaw)
    return mx - (cos * ox - sin * oy), my - (sin * ox + cos * oy), mz - oz, yaw


def stable_pose(poses, now, window, max_age, distance_limit, yaw_limit):
    if len(poses) < 3:
        return None
    latest, pose = poses[-1]
    if not 0 <= now - latest <= max_age or latest - poses[0][0] < window:
        return None
    previous = poses[0][0]
    for stamp, sample in poses:
        if stamp - previous > max_age or math.dist(pose[:3], sample[:3]) > distance_limit:
            return None
        if abs(wrap(sample[3] - pose[3])) > yaw_limit:
            return None
        previous = stamp
    return pose
