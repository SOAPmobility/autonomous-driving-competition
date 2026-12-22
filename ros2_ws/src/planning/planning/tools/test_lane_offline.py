"""녹화한 사진 폴더(또는 동영상)로 차로 인식과 조향 계산을 오프라인 시험합니다.

  ros2 run planning test_lane_offline \
      --params /home/soap/autonomous-driving-competition/ros2_ws/src/bringup/config/params.yaml \
      --input ~/cle53_data/20261222_100000 --out ~/lane_check
"""
import argparse
import glob
import os
import cv2
import numpy as np

from perception.core.config import load_yaml_params, build_birdeye, build_dataclass
from perception.core.lane import LaneDetector, LaneParams
from ..core.control import PurePursuit, ControlParams
from ..core.config import control_defaults


def frames(path):
    if os.path.isdir(path):
        for f in sorted(glob.glob(os.path.join(path, '*'))):
            if f.lower().endswith(('.jpg', '.jpeg', '.png')):
                yield os.path.basename(f), cv2.imread(f)
    else:
        cap = cv2.VideoCapture(path)
        i = 0
        while True:
            ok, fr = cap.read()
            if not ok:
                break
            i += 1
            yield f'{i:06d}', fr


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--params', required=True)
    ap.add_argument('--input', required=True)
    ap.add_argument('--out', default='lane_check')
    ap.add_argument('--every', type=int, default=1, help='N장마다 하나씩 저장')
    args = ap.parse_args()

    prm = dict(control_defaults())
    prm.update(load_yaml_params(args.params))
    get = prm.__getitem__

    det = LaneDetector(build_birdeye(get), build_dataclass(LaneParams, 'lane', get))
    ctrl = PurePursuit(build_dataclass(ControlParams, 'control', get))
    os.makedirs(args.out, exist_ok=True)
    rows = ['frame,ok,confidence,crosswalk,target_x_m,steer']
    n_ok = n = 0
    for i, (name, img) in enumerate(frames(args.input)):
        if img is None:
            continue
        est = det.detect_from_lines(img)
        s, _, _ = ctrl.update(est, 0.05)
        n += 1
        n_ok += int(est.ok)
        tx = f'{ctrl.last_debug["x"]:.3f}' if 'x' in ctrl.last_debug else ''
        rows.append(f'{name},{int(est.ok)},{est.confidence:.2f},{int(det.crosswalk)},{tx},{s}')
        if i % args.every == 0:
            h = img.shape[0]
            dbg = det.debug
            dbg = cv2.resize(dbg, (int(dbg.shape[1] * h / dbg.shape[0]), h))
            cv2.putText(dbg, f'steer {s:+d}', (5, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            cv2.imwrite(os.path.join(args.out, f'{os.path.splitext(name)[0]}.jpg'), np.hstack([img, dbg]))
    with open(os.path.join(args.out, 'summary.csv'), 'w', encoding='utf-8') as fp:
        fp.write('\n'.join(rows))
    print(f'{n}장 중 {n_ok}장 인식 ({100 * n_ok / max(n, 1):.0f}%) → {args.out}')


if __name__ == '__main__':
    main()
