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


def interval_statistics(timestamps, window_start=None, window_end=None):
    observed = list(timestamps)
    boundaries = list(observed)
    if window_start is not None:
        boundaries.insert(0, window_start)
    if window_end is not None:
        boundaries.append(window_end)
    intervals = [(b - a) * 1000.0 for a, b in zip(boundaries, boundaries[1:]) if b >= a]
    duration = window_end - window_start if window_start is not None and window_end is not None else 0.0
    largest_gaps = sorted(((a, b) for a, b in zip(boundaries, boundaries[1:])
                           if b - a > 0.1), key=lambda pair: pair[1] - pair[0], reverse=True)[:10]
    return {
        'samples': len(timestamps),
        'p95_ms': round(percentile(intervals, 0.95), 3) if intervals else None,
        'p99_ms': round(percentile(intervals, 0.99), 3) if intervals else None,
        'max_ms': round(max(intervals), 3) if intervals else None,
        'gaps_over_100ms': sum(value > 100.0 for value in intervals),
        'observed_hz': round(len(observed) / duration, 3) if duration > 0.0 else None,
        'largest_gaps': [{'start_sec': round(a, 6), 'end_sec': round(b, 6),
                          'duration_ms': round((b-a)*1000, 3)} for a,b in largest_gaps],
    }


def command_motion_statistics(events):
    expected = sum(bool(event[4]) for event in events)
    zeros = 0
    longest = 0.0
    zero_started = None
    interruptions = []

    def record_interruption(start, end, end_reason):
        duration = end - start
        interruptions.append((start, end, duration, end_reason))
        return duration

    max_linear_step, max_angular_step = 0.0, 0.0
    max_continuous_linear, max_continuous_angular = 0.0, 0.0
    previous = None
    for timestamp, vx, vy, wz, motion_expected in events:
        zero = max(abs(vx), abs(vy), abs(wz)) < 0.005
        if motion_expected and zero:
            zeros += 1
            if zero_started is None:
                zero_started = timestamp
        elif zero_started is not None:
            reason = 'motion_resumed' if motion_expected else 'motion_no_longer_expected'
            longest = max(longest, record_interruption(zero_started, timestamp, reason))
            zero_started = None
        if previous is not None and motion_expected and previous[4]:
            linear_step = math.hypot(vx - previous[1], vy - previous[2])
            angular_step = abs(wz - previous[3])
            max_linear_step = max(max_linear_step, linear_step)
            max_angular_step = max(max_angular_step, angular_step)
            previous_zero = max(abs(value) for value in previous[1:4]) < 0.005
            if not zero and not previous_zero:
                max_continuous_linear = max(max_continuous_linear, linear_step)
                max_continuous_angular = max(max_continuous_angular, angular_step)
        previous = (timestamp, vx, vy, wz, motion_expected)
    if zero_started is not None:
        longest = max(longest, record_interruption(
            zero_started, events[-1][0], 'end_of_observed_samples'))
    longest_spans = sorted(interruptions, key=lambda span: span[2], reverse=True)[:10]
    return {
        'expected_motion_samples': expected,
        'zero_motion_ratio': round(zeros / expected, 4) if expected else None,
        'longest_motion_interruption_ms': round(longest * 1000.0, 3),
        'motion_interruption_count': len(interruptions),
        'largest_motion_interruptions': [
            {'start_sec': round(start, 6), 'end_sec': round(end, 6),
             'duration_ms': round(duration * 1000.0, 3), 'end_reason': reason}
            for start, end, duration, reason in longest_spans
        ],
        'max_linear_step_mps': round(max_linear_step, 4),
        'max_angular_step_rps': round(max_angular_step, 4),
        'max_continuous_linear_step_mps': round(max_continuous_linear, 4),
        'max_continuous_angular_step_rps': round(max_continuous_angular, 4),
    }
