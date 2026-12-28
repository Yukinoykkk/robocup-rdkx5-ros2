"""Synthetic comparison on the current machine; not a camera FPS benchmark."""
import argparse
from pathlib import Path
import time
import numpy as np
import yaml
from carbot_vision.vision_utils import RoadLaneDetector


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=200)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error('--frames must be positive')
    path = Path(__file__).resolve().parents[1] / 'src/carbot_launch/config/road_vision.yaml'
    cfg = yaml.safe_load(path.read_text(encoding='utf-8'))['/carbot_vision_node']['ros__parameters']
    masks = []
    for i in range(20):
        mask = np.zeros((260, 640), np.uint8)
        for y in range(260):
            x = int(140 + 15 * np.sin(i * 0.2) + 0.0003 * (y - 130) ** 2)
            mask[y, x:x+8] = 255
            mask[y, x+320:x+328] = 255
        masks.append(mask)
    print('Synthetic 640-column, 130-scan-row benchmark; includes Python/native call and result conversion.')
    for backend in ('python', 'cpp'):
        detector = RoadLaneDetector(dict(cfg, scan_backend=backend))
        timings = []
        for i in range(args.frames + 20):
            start = time.perf_counter_ns()
            detector._choose_points(masks[i % len(masks)], 144)
            elapsed = (time.perf_counter_ns() - start) / 1e6
            if i >= 20:
                timings.append(elapsed)
        print(f'{backend}: median={np.median(timings):.3f} ms p95={np.percentile(timings, 95):.3f} ms')


if __name__ == '__main__':
    main()
