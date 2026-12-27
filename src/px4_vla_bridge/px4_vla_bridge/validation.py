"""Shared numeric validation helpers (reject bool/NaN/inf)."""
from __future__ import annotations
import math

def finite_float(value: object, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError(f'{name} must be a finite number.')
    try:
        result = float(value)  # type: ignore[arg-type]
    except (TypeError, ValueError) as exc:
        raise ValueError(f'{name} must be a finite number.') from exc
    if not math.isfinite(result):
        raise ValueError(f'{name} must be a finite number.')
    return result

def positive_float(value: object, name: str) -> float:
    result = finite_float(value, name)
    if result <= 0.0:
        raise ValueError(f'{name} must be greater than zero.')
    return result
