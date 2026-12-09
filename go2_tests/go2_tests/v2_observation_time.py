"""Align visual identity evidence to its acquisition time, never receipt time."""


def pose_at_image(history, stamp, tolerance=.05):
    if not history:
        raise ValueError('No actual pose coverage for image acquisition time')
    timestamp, pose = min(history, key=lambda entry: abs(entry[0]-stamp))
    if abs(timestamp-stamp) > tolerance:
        raise ValueError('Actual pose coverage too far from image acquisition time')
    return timestamp, pose
