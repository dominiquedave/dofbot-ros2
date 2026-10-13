#!/usr/bin/env python3
"""Printable calibration targets for unit 7 -> dofbot-calibration-targets.pdf.

Everything is drawn as vector rectangles at true scale on US Letter landscape, so the
printout is exact when printed at 100% / "Actual size". Each page has a 100 mm check ruler.

  page 1  checkerboard  10 x 7 squares = 9 x 6 inner corners, 24 mm squares
          cameracalibrator --size 9x6 --square 0.024
          (even x odd squares, so the board has no 180-degree symmetry and its origin is unambiguous)
  page 2  ArUco DICT_4X4_50 id 0, 100 mm black edge, with centre ticks for placing it on the table
"""
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle

W, H = 279.4, 215.9          # US Letter landscape, mm
MM = 1 / 25.4                # inches per mm

SQUARE, NX, NY = 24.0, 10, 7
MARKER = 100.0
# DICT_4X4_50 id 0 as cv2.aruco.generateImageMarker(d, 0, 6) // 255 (1 = white), border included
ARUCO_ID0 = [[0, 0, 0, 0, 0, 0],
             [0, 1, 0, 1, 1, 0],
             [0, 0, 1, 0, 1, 0],
             [0, 0, 0, 1, 1, 0],
             [0, 0, 0, 1, 0, 0],
             [0, 0, 0, 0, 0, 0]]


def page(pdf, draw):
    fig = plt.figure(figsize=(W * MM, H * MM))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, W)
    ax.set_ylim(0, H)
    ax.set_aspect("equal")
    ax.axis("off")
    draw(ax)
    pdf.savefig(fig)
    plt.close(fig)


def box(ax, x, y, w, h):
    # antialiased=False so neighbouring black squares share a crisp edge, no hairline gaps
    ax.add_patch(Rectangle((x, y), w, h, facecolor="k", edgecolor="none", antialiased=False))


def ruler(ax, y):
    x = (W - 100) / 2
    ax.plot([x, x + 100], [y, y], "k", lw=0.6)
    for t in range(0, 101, 10):
        h = 2.5 if t % 50 == 0 else 1.2
        ax.plot([x + t, x + t], [y, y + h], "k", lw=0.6)
    ax.text(W / 2, y - 4, "Check: this ruler must measure exactly 100 mm", ha="center", fontsize=7)


def footer(ax, text):
    ax.text(W / 2, 22, text, ha="center", fontsize=7.5)
    ax.text(W / 2, 18, "Print at 100% / Actual size (NOT Fit to page). Tape flat to something rigid. "
            "Keep the white margin.", ha="center", fontsize=7.5)
    ruler(ax, 9)


def checkerboard(ax):
    bw, bh = NX * SQUARE, NY * SQUARE
    x0, y0 = (W - bw) / 2, 28 + (H - 28 - bh) / 2
    for i in range(NX):
        for j in range(NY):
            if (i + j) % 2 == 0:
                box(ax, x0 + i * SQUARE, y0 + j * SQUARE, SQUARE, SQUARE)
    footer(ax, f"DOFBOT checkerboard: {NX} x {NY} squares = {NX - 1} x {NY - 1} inner corners, "
               f"{SQUARE:g} mm squares  ->  cameracalibrator --size {NX - 1}x{NY - 1} --square {SQUARE / 1000:g}")


def aruco(ax):
    cell = MARKER / 6
    x0, y0 = (W - MARKER) / 2, 28 + (H - 28 - MARKER) / 2
    for r, row in enumerate(ARUCO_ID0):
        for c, white in enumerate(row):
            if not white:
                box(ax, x0 + c * cell, y0 + (5 - r) * cell, cell, cell)
    # centre ticks outside the white quiet zone, for measuring where the marker centre sits
    cx, cy, gap, ln = x0 + MARKER / 2, y0 + MARKER / 2, 20, 12
    for (ax0, ay0, ax1, ay1) in ((cx, y0 - gap, cx, y0 - gap - ln), (cx, y0 + MARKER + gap, cx, y0 + MARKER + gap + ln),
                                 (x0 - gap, cy, x0 - gap - ln, cy), (x0 + MARKER + gap, cy, x0 + MARKER + gap + ln, cy)):
        ax.plot([ax0, ax1], [ay0, ay1], "k", lw=0.6)
    footer(ax, f"ArUco DICT_4X4_50, id 0, black edge = {MARKER:g} mm  ->  marker_size 0.1.  "
               "Ticks mark the marker centre.")


if __name__ == "__main__":
    with PdfPages("dofbot-calibration-targets.pdf") as pdf:
        page(pdf, checkerboard)
        page(pdf, aruco)
    print("wrote dofbot-calibration-targets.pdf")
