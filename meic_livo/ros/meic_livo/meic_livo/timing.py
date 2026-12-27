def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def latest_at(messages, stamp, max_age, *, offset=0.0, frame=None, allow_static=False):
    """Latest matching observation at or before a reference time."""
    latest, latest_stamp = None, float("-inf")
    for item in messages:
        if frame is not None and item.header.frame_id != frame:
            continue
        raw = seconds(item.header.stamp)
        corrected = raw + offset
        if raw == 0 and allow_static and latest is None:
            latest = item
        elif raw > 0 and 0 <= stamp - corrected <= max_age and corrected >= latest_stamp:
            latest, latest_stamp = item, corrected
    return latest


def rgb_candidate(messages, cloud_stamp, now, max_skew, wait, offset=0.0):
    """Wait briefly for the next RGB exposure, then choose the nearest valid one."""
    nearest, rank = None, (float("inf"), float("inf"))
    observed_after = False
    for msg in messages:
        raw = seconds(msg.header.stamp)
        stamp = raw + offset
        if raw <= 0 or stamp <= 0 or stamp > now:
            continue
        delta = stamp - cloud_stamp
        observed_after |= delta >= 0
        key = (abs(delta), delta)
        if abs(delta) <= max_skew and key < rank:
            nearest, rank = msg, key
    if not observed_after and now - cloud_stamp < wait:
        return None
    return nearest
