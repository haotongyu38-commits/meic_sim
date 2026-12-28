"""Entry to the contact-driven BR stair mechanism bench."""

from .contact_stairs import run_contact_stairs


def run_stairs(seed=7, trace=None, *, max_time_s=35., section="entry",
               lift_capable=True, observer=None):
    """Run staircase contact mechanics with serialized virtual-MCU authorization."""
    result = run_contact_stairs(section, max_time_s=max_time_s, observer=observer,
                                lift_capable=lift_capable)
    if isinstance(trace, list):
        trace.extend(result["trace"])
    return result
