"""HSV colour learning and blob detection, ported from the ROS1 dofbot-tracker's vision_lib.

No ROS here, so it is unit-tested with synthetic images. Changes from the ROS1 version:
- OpenCV hue is 0..179 (the old code clamped to 255).
- Hue is circular: red straddles 0/179. A red patch used to learn H 0..179 (every colour);
  here a range may wrap, stored as h_min > h_max, and detect() ORs the two halves.
- Only saturated pixels vote. Grey/white pixels (lettering, glare, edges) have a meaningless hue:
  a click on a blue package with white text learned H 97..167, S >= 14 and matched the whole wall
  (2026-09-30). Now: pixels with S >= min_sat and V >= min_val only (near-black hue is noise too:
  the retry learned V >= 5), 10-90 % trimmed, and too little colour = refuse.
"""
from dataclasses import dataclass

import cv2
import numpy as np

H_MAX = 179


@dataclass
class Tolerances:
    """Adaptive by patch brightness, as in the ROS1 tracker: tight when bright, loose when dark."""
    bright: tuple = (3, 15, 15)
    normal: tuple = (5, 20, 20)
    dark: tuple = (8, 25, 30)
    dark_below: int = 100
    bright_above: int = 200
    min_sat: int = 60             # below this a pixel is grey: its hue is noise
    min_val: int = 50             # below this a pixel is near-black: its hue is noise too
    min_colored_frac: float = 0.3  # of the patch, else it isn't a coloured target


def _hue_span(h):
    """(lo, hi) of the hue samples, 10 % trimmed at each end, taking the shorter way round the circle."""
    lo, hi = np.percentile(h, [10, 90])
    shifted = (h.astype(int) + 90) % (H_MAX + 1)          # move the 0/179 seam to the middle
    slo, shi = np.percentile(shifted, [10, 90])
    if shi - slo < hi - lo:                               # tighter when viewed across the seam: it wraps
        return int(slo - 90) % (H_MAX + 1), int(shi - 90) % (H_MAX + 1), True
    return int(lo), int(hi), False


def learn_hsv(bgr_patch, tol=Tolerances()):
    """Learn an HSV range from a patch of the target. Returns ((h, s, v)_min, (h, s, v)_max),
    or None if too little of the patch is coloured to learn from.

    S and V upper bounds stay open (253/255), as in the ROS1 tracker: highlights on the object
    only raise S/V, so capping them lost the shiny side of a block.
    """
    hsv = cv2.cvtColor(bgr_patch, cv2.COLOR_BGR2HSV).reshape(-1, 3)
    hsv = hsv[(hsv[:, 1] >= tol.min_sat) & (hsv[:, 2] >= tol.min_val)]
    if len(hsv) < 10 or len(hsv) < tol.min_colored_frac * bgr_patch.shape[0] * bgr_patch.shape[1]:
        return None
    v_mean = hsv[:, 2].mean()
    ht, st, vt = tol.bright if v_mean > tol.bright_above else tol.dark if v_mean < tol.dark_below else tol.normal
    h_lo, h_hi, wraps = _hue_span(hsv[:, 0])
    s_lo = max(tol.min_sat, np.percentile(hsv[:, 1], 10))
    v_lo = max(tol.min_val, np.percentile(hsv[:, 2], 10))
    if wraps:
        h_lo, h_hi = (h_lo - ht) % (H_MAX + 1), (h_hi + ht) % (H_MAX + 1)
    else:
        h_lo, h_hi = max(0, h_lo - ht), min(H_MAX, h_hi + ht)
    return ((int(h_lo), max(tol.min_sat // 2, int(s_lo) - st), max(tol.min_val // 2, int(v_lo) - vt)), (int(h_hi), 253, 255))


def mask_for(bgr, hsv_min, hsv_max):
    """Binary mask of pixels in range; a wrapped hue range (h_min > h_max) is two inRange calls."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    (h0, s0, v0), (h1, s1, v1) = hsv_min, hsv_max
    if h0 <= h1:
        mask = cv2.inRange(hsv, np.array([h0, s0, v0], np.uint8), np.array([h1, s1, v1], np.uint8))
    else:
        mask = cv2.inRange(hsv, np.array([h0, s0, v0], np.uint8), np.array([H_MAX, s1, v1], np.uint8)) \
             | cv2.inRange(hsv, np.array([0, s0, v0], np.uint8), np.array([h1, s1, v1], np.uint8))
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_RECT, (5, 5)))


def detect(bgr, hsv_min, hsv_max, min_area_frac=0.0015):
    """Largest in-range blob as (x, y, radius) pixels, or None. Blobs under min_area_frac of the frame are noise."""
    mask = mask_for(bgr, hsv_min, hsv_max)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        return None, mask
    largest = max(contours, key=cv2.contourArea)
    if cv2.contourArea(largest) < min_area_frac * bgr.shape[0] * bgr.shape[1]:
        return None, mask
    (x, y), r = cv2.minEnclosingCircle(largest)
    return (float(x), float(y), float(r)), mask
