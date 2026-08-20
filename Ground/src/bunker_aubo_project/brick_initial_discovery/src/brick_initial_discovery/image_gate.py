import numpy as np


def mask_touches_border(mask, margin):
    image = np.asarray(mask)
    margin = int(margin)
    if image.ndim != 2:
        raise ValueError('mask must be two-dimensional')
    if margin < 1 or margin * 2 >= min(image.shape):
        raise ValueError('invalid border margin')
    return bool(np.any(image[:margin, :]) or np.any(image[-margin:, :]) or
                np.any(image[:, :margin]) or np.any(image[:, -margin:]))


def geometry_is_acceptable(border_touched, length_coverage, width_coverage,
                           complete_threshold):
    if not border_touched:
        return True
    threshold = float(complete_threshold)
    return (float(length_coverage) >= threshold and
            float(width_coverage) >= threshold)
