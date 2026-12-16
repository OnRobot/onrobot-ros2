"""Validate simulated fingertip samples without replacing their timestamps or frames."""
from collections.abc import Mapping, Sequence
import math
from numbers import Real
import re


def validate_frame_prefix(prefix: str) -> None:
    """Validate a relative TF frame prefix before adding it to a link name."""
    if not isinstance(prefix, str) or (
            prefix and not re.fullmatch(r'[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*/?', prefix)):
        raise ValueError('Use a relative frame prefix with ASCII letters, numbers, underscores and single slashes')


def _mapping_get(mapping, key, default=None):
    try:
        return mapping.get(key, default)
    except Exception:
        return default


def _finite_float(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        return None
    try:
        result = float(value)
    except Exception:
        return None
    return result if math.isfinite(result) else None


def _vector(value):
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes, bytearray)):
        return None
    try:
        if len(value) != 3:
            return None
        items = [value[index] for index in range(3)]
    except Exception:
        return None

    result = [_finite_float(item) for item in items]
    return result if all(item is not None for item in result) else None


def _check_flags(value, missing):
    if value is missing:
        return True, False
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes, bytearray)):
        return False, False

    warning = False
    valid = True
    try:
        length = len(value)
        if length != 6:
            return False, False
        for index in range(length):
            flag = value[index]
            if flag is True:
                warning = True
            if type(flag) is not bool:
                valid = False
    except Exception:
        return False, warning
    return length == 6 and valid, warning


def _frame_matches(frame, side):
    if not isinstance(frame, str):
        return False
    suffix = (f"/{side}_finger_tip_link/frames/{side}_finger_tip_center_link"
              f"/{side}_ft_sensor_link")
    try:
        return bool(frame.endswith(suffix))
    except Exception:
        return False


def _proximity(sensor, frame_valid):
    if not frame_valid:
        return math.nan, False

    proximity = _mapping_get(sensor, "proximity")
    if not isinstance(proximity, Mapping):
        return math.nan, False
    if _mapping_get(proximity, "valid") is not True:
        return math.nan, False

    distance = _finite_float(_mapping_get(proximity, "distance_m"))
    if distance is None or not 0.0 <= distance <= 0.100:
        return math.nan, False
    return distance, True


def _invalid_side(side, prefix):
    return {
        "frame_id": f"{prefix}{side}_ft_sensor_link",
        "force_n": [math.nan, math.nan, math.nan],
        "torque_nm": [math.nan, math.nan, math.nan],
        "wrench_valid": False,
        "warning": False,
        "distance_m": math.nan,
        "proximity_valid": False,
    }


def convert_fingertip_sample(sample, *, prefix="") -> dict:
    """Convert one native fingertip sample into a ROS-friendly mapping."""
    validate_frame_prefix(prefix)
    if not isinstance(sample, Mapping):
        raise ValueError("sample must be a mapping")

    sequence = _mapping_get(sample, "sequence")
    time_s = _finite_float(_mapping_get(sample, "time_s"))
    window_s = _finite_float(_mapping_get(sample, "window_s"))
    if (
        isinstance(sequence, bool)
        or not isinstance(sequence, int)
        or not 1 <= sequence <= 2**53 - 1
        or time_s is None
        or time_s < 0.0
        or window_s is None
        or window_s <= 0.0
        or window_s > time_s + 1e-9
    ):
        raise ValueError("sample sequence, time_s, or window_s is invalid")

    missing = object()
    # Pad-normal loads drive the grip. Only the measurement view has F/T axes.
    sensors = _mapping_get(sample, "measurement_sensors")
    result = {
        "sequence": int(sequence),
        "time_s": time_s,
        "window_s": window_s,
    }

    for side in ("left", "right"):
        sensor = _mapping_get(sensors, side) if isinstance(sensors, Mapping) else None
        if not isinstance(sensor, Mapping):
            result[side] = _invalid_side(side, prefix)
            continue

        frame_valid = _frame_matches(_mapping_get(sensor, "frame"), side)
        force = _vector(_mapping_get(sensor, "force_n"))
        torque = _vector(_mapping_get(sensor, "torque_nm"))

        nominal_valid, nominal_warning = _check_flags(
            _mapping_get(sensor, "nominal_capacity_exceeded", missing), missing
        )
        axis_valid, axis_warning = _check_flags(
            _mapping_get(sensor, "single_axis_200pct_exceeded", missing), missing
        )
        warning = nominal_warning or axis_warning
        wrench_valid = (
            frame_valid
            and force is not None
            and torque is not None
            and nominal_valid
            and axis_valid
        )
        if not wrench_valid:
            force = [math.nan, math.nan, math.nan]
            torque = [math.nan, math.nan, math.nan]

        distance, proximity_valid = _proximity(sensor, frame_valid)
        result[side] = {
            "frame_id": f"{prefix}{side}_ft_sensor_link",
            "force_n": force,
            "torque_nm": torque,
            "wrench_valid": wrench_valid,
            "warning": warning,
            "distance_m": distance,
            "proximity_valid": proximity_valid,
        }

    return result
