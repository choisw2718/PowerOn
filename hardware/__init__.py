"""Default vehicle parameters shared by simulation and control."""

import json
import math
from pathlib import Path


_profile = json.loads(Path(__file__).with_name("control_profile.json").read_text(encoding="utf-8"))
PARAMETERS = {
    section: {name: entry["value"] for name, entry in fields.items()}
    for section, fields in _profile.items()
}


def straight_encoder_scales(rear):
    """Signed metres per raw count from one forward roll, or None for older profiles."""
    distance = rear.get("straight_distance_m", 0)
    counts = (rear.get("left_straight_counts", 0), rear.get("right_straight_counts", 0))
    if distance == 0 and counts == (0, 0):
        return None
    if (type(distance) not in (int, float) or not math.isfinite(distance) or distance < 0.20
            or any(type(n) is not int or not 10 <= abs(n) < 2**31 for n in counts)):
        raise ValueError("Straight calibration needs forward travel >= 0.20 m and both signed count changes (at least 10 each)")
    scales = tuple(distance / n for n in counts)
    # The largest float32 below 2**31 still fits the signed nanometres/count in STATUS.
    if not all(1 <= abs(k) * 1e9 <= 2**31 - 128 for k in scales):
        raise ValueError("Straight calibration exceeds the Nano encoder scale range")
    return scales


def encoder_scales(rear):
    scales = straight_encoder_scales(rear)
    if scales is not None:
        return scales
    result = []
    for side in ("left", "right"):
        rollout = rear[f"{side}_rollout_m"]
        counts = rear[f"{side}_counts_per_rev"]
        sign = rear[f"{side}_encoder_sign"]
        calibrated = (math.isfinite(rollout) and rollout > 0 and math.isfinite(counts)
                      and counts > 0 and sign in (-1, 1))
        result.append(sign * rollout / counts if calibrated else 0.0)
    return tuple(result)
