"""Time YOLO inference on one saved frame, no ROS (plan Phase 3 benchmark: Pi CPU vs laptop GPU).

    python3 tools/bench_yolo.py models/yolo11n.pt models/bench.jpg 0      # laptop GPU
    python3 tools/bench_yolo.py models/yolo11n.pt models/bench.jpg cpu    # any CPU
"""
import statistics
import sys
import time

import cv2
from ultralytics import YOLO


def main():
    weights, image, device = sys.argv[1], sys.argv[2], sys.argv[3]
    runs = int(sys.argv[4]) if len(sys.argv) > 4 else 50
    img = cv2.imread(image)
    model = YOLO(weights)
    for _ in range(5):                                   # warm-up (CUDA init, allocator)
        model(img, device=device, imgsz=640, verbose=False)
    ms = []
    for _ in range(runs):
        t = time.perf_counter()
        r = model(img, device=device, imgsz=640, verbose=False)[0]
        ms.append(1000 * (time.perf_counter() - t))
    found = ", ".join(f"{r.names[int(c)]} {s:.2f}" for c, s in zip(r.boxes.cls, r.boxes.conf))
    print(f"device {device}: median {statistics.median(ms):.1f} ms ({1000 / statistics.median(ms):.1f} fps), "
          f"min {min(ms):.1f}, max {max(ms):.1f} over {runs} runs | found: {found or 'nothing'}")


if __name__ == "__main__":
    main()
