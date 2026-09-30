import cv2
import numpy as np

from dofbot_perception.color import detect, learn_hsv


def hsv_image(h, s=200, v=180, size=(480, 640)):
    img = np.zeros((*size, 3), np.uint8)
    img[:] = (h, s, v)
    return cv2.cvtColor(img, cv2.COLOR_HSV2BGR)


def scene(block_h, x=400, y=150, r=40, bg_h=100):
    """A background of one hue with a square 'block' of another."""
    img = hsv_image(bg_h, s=40, v=120)
    img[y - r:y + r, x - r:x + r] = hsv_image(block_h, size=(2 * r, 2 * r))
    return img


def test_learn_and_find_green_block():
    img = scene(60)
    lo, hi = learn_hsv(img[140:160, 390:410])
    assert lo[0] <= 60 <= hi[0] and hi[0] - lo[0] < 20
    found, _ = detect(img, lo, hi)
    x, y, r = found
    assert abs(x - 400) < 2 and abs(y - 150) < 2 and 50 < r < 60   # square 80 px -> circle r ~ 56


def test_red_wraps_instead_of_spanning_every_hue():
    img = scene(0)
    patch = img[140:160, 390:410].copy()
    patch[:, :10] = hsv_image(177, size=(20, 10))                   # half the patch at H=177, half at H=0
    lo, hi = learn_hsv(patch)
    assert lo[0] > hi[0], f"expected a wrapped range, got {lo}..{hi}"
    assert (180 - lo[0]) + hi[0] < 25
    found, _ = detect(img, lo, hi)
    assert found and abs(found[0] - 400) < 2


def test_other_colours_are_ignored():
    img = scene(60)
    lo, hi = learn_hsv(hsv_image(120, size=(20, 20)))                # learn blue
    assert detect(img, lo, hi)[0] is None


def test_small_blobs_are_noise():
    img = scene(60, r=5)                                             # 10x10 px block
    lo, hi = learn_hsv(hsv_image(60, size=(20, 20)))
    assert detect(img, lo, hi)[0] is None


def test_white_lettering_does_not_widen_the_range():
    """The 2026-09-30 failure: a blue package with white text learned S >= 14 and matched the wall."""
    img = scene(110)
    patch = img[130:170, 380:420].copy()
    patch[15:25, :] = (255, 255, 255)                                # a stripe of white text
    patch[:5, :] = hsv_image(20, s=30, v=150, size=(5, 40))          # and some greyish edge
    patch[-5:, :] = hsv_image(60, s=200, v=20, size=(5, 40))         # and a near-black shadow
    lo, hi = learn_hsv(patch)
    assert lo[1] >= 30 and lo[2] >= 25 and hi[0] - lo[0] < 20, f"{lo}..{hi}"
    found, _ = detect(img, lo, hi)
    assert found and found[2] < 70                                   # the block, not the background


def test_grey_patch_is_refused():
    assert learn_hsv(hsv_image(0, s=10, v=200, size=(20, 20))) is None
