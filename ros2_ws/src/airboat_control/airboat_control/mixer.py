"""Differential thrust mixer. Note: the safe PWM differs by mode (1000 us unidir, 1500 us bidir)."""


def mix(throttle: float, steer: float, mode: str = "unidir") -> tuple:
    """Return (left, right) commands. The differential is kept when possible."""
    if mode not in ("unidir", "bidir"):
        raise ValueError(mode)
    lo = 0.0 if mode == "unidir" else -1.0
    steer = max(-1.0, min(1.0, steer))
    left, right = throttle - steer, throttle + steer
    shift = max(0.0, lo - min(left, right)) - max(0.0, max(left, right) - 1.0)
    clip = lambda c: max(lo, min(1.0, c + shift))
    return clip(left), clip(right)


def to_pwm_us(command: float, mode: str = "unidir") -> int:
    if mode == "unidir":
        return round(1000 + 1000 * max(0.0, min(1.0, command)))
    return round(1500 + 400 * max(-1.0, min(1.0, command)))


def safe_pwm_us(mode: str) -> int:
    return to_pwm_us(0.0, mode)
