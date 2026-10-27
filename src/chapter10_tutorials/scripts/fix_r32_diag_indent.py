#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""修 diag 块缩进（对齐 import 行）。"""
P = "/home/ouc/catkin_ws/src/chapter10_tutorials/src/wave_reconstruction.py"
src = open(P).read()
old = (
    '                                _lns = [len(s) if s is not None else -1 for s in series_list]\n'
    '\t\t\t\t\t_spns = []\n'
    '\t\t\t\t\tfor _s in series_list:\n'
    '\t\t\t\t\t\ttry:\n'
    '\t\t\t\t\t\t\t_spns.append(round(_s[-1][0] - _s[0][0], 1) if len(_s) > 1 else 0.0)\n'
    '\t\t\t\t\t\texcept Exception:\n'
    '\t\t\t\t\t\t\t_spns.append(-1)\n'
    '\t\t\t\t\trospy.loginfo_throttle(10.0, "[r32diag] ZC序列 len=%s span=%s", _lns, _spns)\n'
)
new = (
    '                                _lns = [len(s) if s is not None else -1 for s in series_list]\n'
    '                                _spns = []\n'
    '                                for _s in series_list:\n'
    '                                        try:\n'
    '                                                _spns.append(round(_s[-1][0] - _s[0][0], 1) if len(_s) > 1 else 0.0)\n'
    '                                        except Exception:\n'
    '                                                _spns.append(-1)\n'
    '                                rospy.loginfo_throttle(10.0, "[r32diag] ZC序列 len=%s span=%s", _lns, _spns)\n'
)
n = src.count(old)
print("匹配:", n)
if n:
    src = src.replace(old, new, 1)
    open(P, "w").write(src)
    print("缩进已修")
else:
    # 混合缩进：按行前缀规范化
    lines = src.split("\n")
    out = []
    in_blk = False
    for l in lines:
        if "_lns = [len(s)" in l:
            in_blk = True
            base = l[: len(l) - len(l.lstrip())]
            out.append(l)
            continue
        if in_blk:
            if "rospy.loginfo_throttle" in l and "r32diag" in l:
                out.append(base + l.strip())
                in_blk = False
                continue
            out.append(base + l.strip())
            continue
        out.append(l)
    open(P, "w").write("\n".join(out))
    print("缩进已按基准规范化")
