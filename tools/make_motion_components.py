#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""为运动矩阵生成 Ochi-Hubble 双峰分量表（YAML，供 rosparam load）。

R5.9 的 `wave_gen_local_r210.launch` 在生成端内部按 ochi_* 参数离散分量；
`wave_irregular_publisher.py`（带平台姿态运动的那一个）只接受显式 ~components。
本工具复用便携版的 `generate_ochi_components`，用同一套谱型参数把分量算出来，
保证运动矩阵与被测的 R5.9 波场完全同谱同相位。

用法:
  python3 tools/make_motion_components.py --hs 4.0 --spread 0 --nsub 1 \
      --seed 50 --dir 45 --node wave_motion_pub --out /tmp/wave_motion_h40L.yaml
"""
import argparse
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src/chapter10_tutorials/src"))

from wave_irregular_publisher_portable import generate_ochi_components  # noqa: E402


def main(argv):
    ap = argparse.ArgumentParser()
    ap.add_argument("--hs", type=float, required=True)
    ap.add_argument("--spread", type=float, default=0.0)
    ap.add_argument("--nsub", type=int, default=1)
    ap.add_argument("--dir", type=float, default=45.0)
    ap.add_argument("--seed", type=int, default=50)
    ap.add_argument("--ncomp", type=int, default=10)
    ap.add_argument("--tp-ratio", type=float, default=2.0)
    ap.add_argument("--tp-coeff", type=float, default=5.1)
    ap.add_argument("--frac2", type=float, default=0.35)
    ap.add_argument("--lam1", type=float, default=1.5)
    ap.add_argument("--lam2", type=float, default=3.0)
    ap.add_argument("--node", default="wave_motion_pub")
    ap.add_argument("--out", required=True)
    args = ap.parse_args(argv)

    tp1 = args.tp_coeff * (max(args.hs, 0.0) ** 0.5)
    comps = generate_ochi_components(
        hs=args.hs,
        tp=tp1,
        dir_deg=args.dir,
        n_comp=args.ncomp,
        seed=args.seed,
        equal_energy=True,
        dir_spread_deg=args.spread,
        dir_n_sub=max(1, args.nsub),
        tp2=args.tp_ratio * tp1,
        frac2=args.frac2,
        lam1=args.lam1,
        lam2=args.lam2,
    )
    body = ",\n".join(
        "    [%.9g, %.9g, %.9g, %.9g, %.9g]" % tuple(c) for c in comps
    )
    with open(args.out, "w", encoding="utf-8") as fh:
        fh.write("%s:\n  components: [\n%s\n  ]\n" % (args.node, body))
    print("%s: %d components -> %s" % (args.node, len(comps), args.out))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
