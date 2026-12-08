"""Receipt-timing and actual command continuity metrics for motion workloads."""
import math


def percentile(values, fraction):
    ordered = sorted(value for value in values if math.isfinite(value))
    if not ordered:
        return None
    position = (len(ordered) - 1) * fraction
    lower = int(position)
    upper = min(lower + 1, len(ordered) - 1)
    return ordered[lower] + (ordered[upper] - ordered[lower]) * (position - lower)


def interval_statistics(timestamps):
    intervals = [(b - a) * 1000.0 for a, b in zip(timestamps, timestamps[1:]) if b >= a]
    return {
        'samples': len(timestamps),
        'p95_ms': round(percentile(intervals, 0.95), 3) if intervals else None,
        'p99_ms': round(percentile(intervals, 0.99), 3) if intervals else None,
        'max_ms': round(max(intervals), 3) if intervals else None,
        'gaps_over_100ms': sum(value > 100.0 for value in intervals),
    }


def command_motion_statistics(events):
    expected = sum(bool(event[4]) for event in events)
    zeros = 0
    longest = 0.0
    zero_started = None
    max_linear_step, max_angular_step = 0.0, 0.0
    previous = None
    for timestamp, vx, vy, wz, motion_expected in events:
        zero = max(abs(vx), abs(vy), abs(wz)) < 0.005
        if motion_expected and zero:
            zeros += 1
            if zero_started is None:
                zero_started = timestamp
        elif zero_started is not None:
            longest = max(longest, timestamp - zero_started)
            zero_started = None
        if previous is not None and motion_expected and previous[4]:
            max_linear_step = max(max_linear_step, math.hypot(vx - previous[1], vy - previous[2]))
            max_angular_step = max(max_angular_step, abs(wz - previous[3]))
        previous = (timestamp, vx, vy, wz, motion_expected)
    if zero_started is not None:
        longest = max(longest, events[-1][0] - zero_started)
    return {
        'expected_motion_samples': expected,
        'zero_motion_ratio': round(zeros / expected, 4) if expected else None,
        'longest_motion_interruption_ms': round(longest * 1000.0, 3),
        'max_linear_step_mps': round(max_linear_step, 4),
        'max_angular_step_rps': round(max_angular_step, 4),
    }
